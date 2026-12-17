use std::collections::HashMap;
use std::f32::consts::{FRAC_PI_2, PI, TAU};
use std::path::Path;

use glam::{Affine3A, Quat, Vec2, Vec3};

use crate::parts::images;
use crate::parts::lettering;
use crate::parts::materials::srgb;
use crate::parts::mesh::wind_to_normals;
use crate::parts::mesh::{self, MeshBuilder, rounded_box, rounded_rect};
use crate::parts::noise::{fbm2, hash, noise2, pfbm, pnoise, smooth};
use crate::parts::place::at;
use crate::parts::sdf;
use crate::parts::shapes::{band, spline, sweep};
use rrender::scene::{Camera, Environment, Light, MaterialId, MeshId, Scene};
use rrender_model::{AlphaMode, FinishLayer, Mask, Material, Mesh, Rng, Texture, TextureId};

const TOP: f32 = 0.9;
const FRONT: f32 = 0.73;
const BOARD_Z: f32 = 0.025;
const PITCH: f32 = 0.0254;
const BOARD_X0: f32 = -0.9144;
const BOARD_Y0: f32 = 0.98;
const BOARD_COLS: u32 = 72;
const BOARD_ROWS: u32 = 36;
const WIRE: f32 = 0.0024;
const HOOK_TILT: f32 = 0.14;
const KEEP_OUT: [(Vec2, Vec2); 3] = [
    (Vec2::new(-0.9, 0.41), Vec2::new(-0.9, 0.53)),
    (Vec2::new(-0.8, 0.58), Vec2::new(-0.55, 0.52)),
    (Vec2::new(-0.87, 0.47), Vec2::new(-0.62, 0.47)),
];
const GRINDER_X: f32 = 0.66;
const PLANE_AT: Vec2 = Vec2::new(-0.3, 0.55);

type Parts = Vec<(MeshId, MaterialId)>;

pub fn build(assets: &Path, width: u32, height: u32) -> rrender::Result<(Scene, Camera)> {
    let mut w = W::new(assets);
    let m = M::new(&mut w)?;
    room(&mut w, &m)?;
    bench(&mut w, &m)?;
    pegboard(&mut w, &m)?;
    saw(&mut w, &m)?;
    hammers(&mut w, &m)?;
    level_and_clamps(&mut w, &m)?;
    rope_and_square(&mut w, &m)?;
    hacksaw_and_note(&mut w, &m)?;
    ear_muffs(&mut w, &m)?;
    side_shelves(&mut w, &m)?;
    soft_goods(&mut w, &m)?;
    left_wall(&mut w, &m)?;
    wall_shelf(&mut w, &m)?;
    wrenches(&mut w, &m)?;
    pliers(&mut w, &m)?;
    screwdrivers(&mut w, &m)?;
    vise(&mut w, &m)?;
    let lamp = clamp_lamp(&mut w, &m)?;
    f_clamp(&mut w, &m)?;
    offcuts(&mut w, &m)?;
    shavings(&mut w, &m)?;
    debris(&mut w, &m)?;
    jars_and_hardware(&mut w, &m)?;
    cable(&mut w, &m)?;
    desk_items(&mut w, &m)?;
    small_clutter(&mut w, &m)?;
    hand_plane(&mut w, &m)?;
    grinder(&mut w, &m)?;
    extras(&mut w, &m)?;
    floor_right(&mut w, &m)?;
    ycb(&mut w)?;
    lights(&mut w, lamp)?;

    let (eye, target) = (Vec3::new(0.14, 1.52, 1.48), Vec3::new(-0.12, 1.24, 0.3));
    let camera = Camera::look_at(eye, target, Vec3::Y, 0.86, width, height).with_depth_of_field(0.0025, (target - eye).length());
    Ok((w.s, camera))
}

struct W<'a> {
    s: Scene,
    rng: Rng,
    assets: &'a Path,
    masks: HashMap<&'static str, Option<TextureId>>,
    surfaces: HashMap<Surf, (TextureId, TextureId, TextureId, f32)>,
}

impl<'a> W<'a> {
    fn new(assets: &'a Path) -> Self {
        let mut s = Scene::new();
        let loaded = rrender_model::par_map(&MASKS, |name| {
            let dir = assets.join("ambientcg").join(name);
            ["jpg", "png"]
                .iter()
                .map(|e| dir.join(format!("mask.{e}")))
                .find(|p| p.exists())
                .and_then(|p| Texture::load(p).ok())
                .map(|t| t.downscaled(1024))
        });
        let masks = MASKS.iter().zip(loaded).map(|(&name, t)| (name, t.and_then(|t| s.add_texture(t).ok()))).collect();
        Self { s, rng: Rng::new(0x5eed_b0a7), assets, masks, surfaces: HashMap::new() }
    }

    fn mat(&mut self, m: Material) -> MaterialId {
        let untextured = m.base_color_texture.is_none() && m.normal_texture.is_none() && m.metallic_roughness_texture.is_none();
        if !untextured || m.transmission > 0.0 || m.emission_strength * m.emission.max_element() > 0.0 {
            return self.s.add_material(m);
        }
        let kind = if m.finish.contains(&paint_chips()) {
            Surf::Cast
        } else if m.metallic > 0.5 {
            if m.roughness < 0.1 {
                return self.s.add_material(m);
            }
            Surf::Brushed
        } else if m.roughness >= 0.65 {
            if m.base_color.max_element() < 0.07 { Surf::Rubber } else { Surf::Matte }
        } else {
            Surf::Plastic
        };
        self.mat_surf(m, kind)
    }

    fn mat_surf(&mut self, m: Material, kind: Surf) -> MaterialId {
        let (c, a, n, tile) = match self.surfaces.get(&kind) {
            Some(&t) => t,
            None => {
                let (tex, tile) = surface_texture(kind);
                let ids = (
                    self.s.add_texture(tex.color).expect("valid texture"),
                    self.s.add_texture(tex.arm).expect("valid texture"),
                    self.s.add_texture(tex.normal).expect("valid texture"),
                    tile,
                );
                self.surfaces.insert(kind, ids);
                ids
            }
        };
        self.s.add_material(textured(m, (c, a, n)).uv_scale(Vec2::splat(1.0 / tile)))
    }

    fn add_pbr(&mut self, t: Pbr) -> rrender::Result<(TextureId, TextureId, TextureId)> {
        Ok((self.s.add_texture(t.color)?, self.s.add_texture(t.arm)?, self.s.add_texture(t.normal)?))
    }

    fn mesh(&mut self, m: Mesh) -> rrender::Result<MeshId> {
        self.s.add_mesh(m)
    }

    fn put(&mut self, mesh: MeshId, mat: MaterialId, xf: Affine3A, name: &str) {
        let id = self.s.add_instance(mesh, mat, xf);
        self.s.instance_mut(id).name = name.to_string();
    }

    fn put_parts(&mut self, parts: &Parts, xf: Affine3A, name: &str) {
        for &(mesh, mat) in parts {
            self.put(mesh, mat, xf, name);
        }
    }

    fn parts(&mut self, list: Vec<(MeshBuilder, MaterialId)>) -> rrender::Result<Parts> {
        let mut out = Vec::new();
        for (b, mat) in list {
            if !b.is_empty() {
                out.push((self.s.add_mesh(b.build())?, mat));
            }
        }
        Ok(out)
    }

    fn r(&mut self, a: f32, b: f32) -> f32 {
        self.rng.range(&(a..b))
    }

    fn j(&mut self, amp: f32) -> f32 {
        (self.rng.f32() * 2.0 - 1.0) * amp
    }

    fn mask(&self, name: &'static str) -> Option<TextureId> {
        self.masks.get(name).copied().flatten()
    }

    fn grime(&self, name: &'static str, amount: f32, scale: f32) -> FinishLayer {
        match self.mask(name) {
            Some(t) => FinishLayer::grime(t, amount).scale(scale),
            None => FinishLayer {
                threshold: 0.55,
                softness: 0.25,
                strength: amount,
                color: Some(Vec3::new(0.09, 0.08, 0.07)),
                roughness: Some(0.75),
                ..FinishLayer::new(Mask::Noise, scale * 0.3)
            },
        }
    }

    fn prints(&self, name: &'static str, amount: f32) -> FinishLayer {
        match self.mask(name) {
            Some(t) => FinishLayer::prints(t, amount).scale(0.08),
            None => FinishLayer::smudges(amount),
        }
    }
}

const MASKS: [&str; 16] = [
    "Fingerprints002",
    "Fingerprints005",
    "Fingerprints007",
    "Smear001",
    "Smear003",
    "Smear005",
    "SurfaceImperfections001",
    "SurfaceImperfections002",
    "SurfaceImperfections003",
    "SurfaceImperfections004",
    "SurfaceImperfections008",
    "SurfaceImperfections013",
    "SurfaceImperfections017",
    "SurfaceImperfections018",
    "SurfaceImperfections019",
    "SurfaceImperfections020",
];

struct M {
    chrome: MaterialId,
    steel: MaterialId,
    forged: MaterialId,
    zinc: MaterialId,
    black_oxide: MaterialId,
    brass: MaterialId,
    rubber: MaterialId,
    hickory: MaterialId,
    pine: MaterialId,
    pine_dark: MaterialId,
    glass: MaterialId,
    shaving: MaterialId,
    black_plastic: MaterialId,
    red_paint: MaterialId,
}

impl M {
    fn new(w: &mut W) -> rrender::Result<Self> {
        let pine = wood_texture(1024, 0.6, 11);
        let pine = w.add_pbr(pine)?;
        let wood = |tint: Vec3| textured(Material::plastic(tint, 1.0), pine).uv_scale(Vec2::splat(1.0 / 0.6));
        let prints = w.prints("Fingerprints002", 0.6);
        let prints2 = w.prints("Smear003", 0.5);
        let grime = w.grime("SurfaceImperfections003", 0.5, 0.15);
        let chrome = w.mat(
            Material::metal(Vec3::new(0.86, 0.87, 0.89), 0.05)
                .with_finish(FinishLayer::scratches(0.35).scale(0.01))
                .with_finish(prints.clone())
                .with_finish(grime.clone().strength(0.3)),
        );
        let steel = w.mat(
            Material::metal(Vec3::new(0.62, 0.62, 0.64), 0.22)
                .with_finish(FinishLayer::scratches(0.7).scale(0.008))
                .with_finish(prints2.clone())
                .with_finish(grime.clone()),
        );
        let forged = w.mat(
            Material::metal(Vec3::new(0.42, 0.42, 0.44), 0.32)
                .with_finish(FinishLayer::scratches(0.8).scale(0.006))
                .with_finish(grime.clone().strength(0.7))
                .with_finish(prints),
        );
        let zinc = w.mat(Material::metal(Vec3::new(0.70, 0.72, 0.74), 0.32).with_finish(grime.clone().strength(0.4)));
        let black_oxide = w.mat(Material::metal(Vec3::new(0.10, 0.10, 0.11), 0.38).with_finish(FinishLayer::scratches(0.4)));
        let brass = w.mat(Material::metal(Vec3::new(0.88, 0.70, 0.40), 0.28).with_finish(grime.clone().strength(0.5)));
        let rubber = w.mat(Material::plastic(Vec3::splat(0.025), 0.72).with_finish(dust(0.4)).with_finish(prints2));
        let hickory = w.mat(
            Material { clearcoat: 0.6, clearcoat_roughness: 0.25, ..wood(Vec3::new(0.95, 0.78, 0.6)) }
                .with_finish(grime.clone().strength(0.8))
                .with_finish(FinishLayer::scratches(0.3)),
        );
        let pine_m = w.mat(wood(Vec3::ONE).with_finish(dust(0.5)).with_finish(grime.clone().strength(0.25)));
        let pine_dark = w.mat(wood(Vec3::new(0.62, 0.5, 0.4)).with_finish(dust(0.8)).with_finish(grime.strength(0.6)));
        let glass = w.mat(Material::glass(1.5).tint(Vec3::new(0.94, 0.97, 0.95)).with_finish(dust(0.25)));
        let shaving = w.mat(Material { roughness: 1.0, transmission: 0.3, thin_walled: true, ..wood(Vec3::new(1.35, 1.28, 1.15)) });
        let black_plastic = w.mat(Material::plastic(Vec3::splat(0.03), 0.4).with_finish(FinishLayer::scratches(0.3)));
        let chips = w.grime("SurfaceImperfections008", 0.6, 0.2);
        let red_paint =
            w.mat(Material::plastic(Vec3::new(0.45, 0.03, 0.02), 0.35).clearcoat(0.5, 0.2).with_finish(paint_chips()).with_finish(chips));
        Ok(Self {
            chrome,
            steel,
            forged,
            zinc,
            black_oxide,
            brass,
            rubber,
            hickory,
            pine: pine_m,
            pine_dark,
            glass,
            shaving,
            black_plastic,
            red_paint,
        })
    }
}

fn dust(amount: f32) -> FinishLayer {
    FinishLayer { threshold: 0.42, softness: 0.35, strength: 0.6 * amount, ..FinishLayer::dust(amount) }
}

fn paint_chips() -> FinishLayer {
    FinishLayer {
        threshold: 0.74,
        softness: 0.04,
        color: Some(Vec3::new(0.5, 0.5, 0.52)),
        metallic: Some(1.0),
        roughness: Some(0.35),
        clearcoat: Some(0.0),
        ..FinishLayer::new(Mask::Noise, 0.012)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
enum Surf {
    Brushed,
    Cast,
    Plastic,
    Rubber,
    Matte,
    Cardboard,
    Leather,
}

fn surface_texture(kind: Surf) -> (Pbr, f32) {
    let size = 512;
    let f = move |u: f32, v: f32| -> (f32, f32, f32) {
        let p = Vec2::new(u, v);
        match kind {
            Surf::Brushed => {
                let streak = pfbm(p, [3, 220], 3, 1);
                let fine = pnoise(p * Vec2::new(8.0, 700.0), [8, 700], 2);
                let blotch = pfbm(p, [4, 4], 3, 3);
                (0.86 + 0.1 * streak + 0.04 * blotch, 0.6 + 0.3 * streak + 0.15 * fine, 0.6 * streak + 0.4 * fine)
            }
            Surf::Cast => {
                let blotch = pfbm(p, [6, 6], 4, 4);
                let pits = smooth(0.68, 0.85, pnoise(p * 90.0, [90, 90], 5)) + 0.6 * smooth(0.75, 0.9, pnoise(p * 37.0, [37, 37], 6));
                let sand = pnoise(p * 220.0, [220, 220], 7);
                (0.86 + 0.14 * blotch - 0.25 * pits, 0.8 + 0.2 * blotch + 0.2 * pits, -1.5 * pits + 0.4 * sand + 0.6 * blotch)
            }
            Surf::Plastic => {
                let peel = pfbm(p, [40, 40], 2, 8);
                let tone = pfbm(p, [3, 3], 3, 9);
                (0.94 + 0.06 * tone, 0.85 + 0.15 * pfbm(p, [6, 6], 3, 10), 0.35 * peel)
            }
            Surf::Rubber => {
                let st = pnoise(p * 120.0, [120, 120], 11);
                let tone = pfbm(p, [4, 4], 3, 12);
                (0.85 + 0.15 * tone, 0.85 + 0.15 * st, 0.8 * st)
            }
            Surf::Matte => {
                let fib = pfbm(p, [60, 60], 3, 13);
                let roll = pfbm(p, [5, 12], 3, 14);
                (0.88 + 0.08 * roll + 0.04 * fib, 0.9 + 0.1 * fib, 0.5 * fib + 0.3 * roll)
            }
            Surf::Cardboard => {
                let fibers = pnoise(p * Vec2::new(40.0, 300.0), [40, 300], 15);
                let tone = pfbm(p, [5, 5], 4, 16);
                let flute = (p.y * 30.0 * TAU).sin() * 0.5 + 0.5;
                (0.82 + 0.15 * tone + 0.05 * fibers, 0.95 + 0.05 * fibers, 0.6 * flute + 0.3 * fibers)
            }
            Surf::Leather => {
                let pebble = smooth(0.35, 0.7, pnoise(p * 70.0, [70, 70], 17));
                let crease = 1.0 - (2.0 * pfbm(p, [5, 5], 3, 18) - 1.0).abs();
                let tone = pfbm(p, [4, 4], 4, 19);
                (0.75 + 0.25 * tone - 0.15 * smooth(0.85, 1.0, crease), 0.75 + 0.25 * pebble, pebble - 1.5 * smooth(0.9, 1.0, crease))
            }
        }
    };
    let strength = match kind {
        Surf::Brushed => 1.2,
        Surf::Cast => 2.5,
        Surf::Plastic => 0.6,
        Surf::Rubber => 1.5,
        Surf::Matte => 1.0,
        Surf::Cardboard => 1.2,
        Surf::Leather => 2.5,
    };
    let tile = match kind {
        Surf::Brushed => 0.05,
        Surf::Cast => 0.08,
        Surf::Plastic => 0.04,
        Surf::Rubber => 0.02,
        Surf::Matte => 0.15,
        Surf::Cardboard => 0.12,
        Surf::Leather => 0.06,
    };
    let mut t = pbr(size, size, strength, |u, v| {
        let (c, r, h) = f(u, v);
        (Vec3::splat(c.clamp(0.0, 1.0).powf(2.2)), r.clamp(0.0, 1.0), h)
    });
    for px in t.arm.data.chunks_mut(4) {
        px[2] = 255;
    }
    (t, tile)
}

fn axial(mut m: Mesh) -> Mesh {
    for uv in &mut m.uvs {
        *uv = Vec2::new(uv.y, uv.x);
    }
    m
}

fn lathe(profile: &[Vec2], segments: u32) -> Mesh {
    let mut m = mesh::lathe(profile, segments);
    let r = profile.iter().map(|p| p.x).sum::<f32>() / profile.len().max(1) as f32;
    for uv in &mut m.uvs {
        uv.x *= TAU * r.max(0.002);
    }
    m
}

fn cyl(r: f32, h: f32, segments: u32) -> Mesh {
    let mut m = Mesh::cylinder(r, h, segments);
    for (uv, n) in m.uvs.iter_mut().zip(&m.normals) {
        *uv *= if n.y.abs() > 0.5 { Vec2::splat(2.0 * r) } else { Vec2::new(TAU * r, h) };
    }
    m
}

fn sphere(r: f32, segments: u32, rings: u32) -> Mesh {
    let mut m = Mesh::uv_sphere(r, segments, rings);
    for uv in &mut m.uvs {
        *uv *= Vec2::new(TAU * r, PI * r);
    }
    m
}

fn cuboid(size: Vec3) -> Mesh {
    let mut m = Mesh::cuboid(size);
    for (uv, n) in m.uvs.iter_mut().zip(&m.normals) {
        let a = n.abs();
        *uv *= if a.x > 0.5 {
            Vec2::new(size.z, size.y)
        } else if a.y > 0.5 {
            Vec2::new(size.x, size.z)
        } else {
            Vec2::new(size.x, size.y)
        };
    }
    m
}

trait BuilderExt {
    fn lathe_m(&mut self, profile: &[Vec2], segments: u32, transform: Affine3A) -> &mut Self;
    fn cuboid_m(&mut self, min: Vec3, max: Vec3) -> &mut Self;
}

impl BuilderExt for MeshBuilder {
    fn lathe_m(&mut self, profile: &[Vec2], segments: u32, transform: Affine3A) -> &mut Self {
        self.add(&lathe(profile, segments), transform)
    }

    fn cuboid_m(&mut self, min: Vec3, max: Vec3) -> &mut Self {
        self.add(&cuboid(max - min), at((min + max) * 0.5))
    }
}

fn xf(t: Vec3, q: Quat) -> Affine3A {
    Affine3A::from_rotation_translation(q, t)
}

fn xfs(t: Vec3, q: Quat, s: f32) -> Affine3A {
    Affine3A::from_scale_rotation_translation(Vec3::splat(s), q, t)
}

fn transformed(m: &Mesh, t: Affine3A) -> Mesh {
    let mut b = MeshBuilder::new();
    b.add(m, t);
    b.build()
}

fn min_y(m: &Mesh, t: Affine3A) -> f32 {
    m.positions.iter().map(|&p| t.transform_point3(p).y).fold(f32::INFINITY, f32::min)
}

fn circ(n: u32) -> Vec<Vec2> {
    mesh::circle(1.0, n)
}

fn rrect(size: Vec2, r: f32) -> Vec<Vec2> {
    rounded_rect(size, r, 3)
}

fn walls(mesh: &mut Mesh, outline: &[Vec2], z0: f32, z1: f32, outward: bool, smooth: bool) {
    let m = outline.len();
    let area: f32 = (0..m).map(|k| outline[k].perp_dot(outline[(k + 1) % m])).sum();
    let s = if (area >= 0.0) == outward { 1.0 } else { -1.0 };
    let edge_n = |k: usize| {
        let d = outline[(k + 1) % m] - outline[k];
        Vec2::new(d.y, -d.x).normalize_or(Vec2::X) * s
    };
    let mut u = 0.0;
    for k in 0..m {
        let (a, b) = (outline[k], outline[(k + 1) % m]);
        let (na, nb) = if smooth {
            let n0 = (edge_n((k + m - 1) % m) + edge_n(k)).normalize_or(edge_n(k));
            let n1 = (edge_n(k) + edge_n((k + 1) % m)).normalize_or(edge_n(k));
            (n0, n1)
        } else {
            (edge_n(k), edge_n(k))
        };
        let base = mesh.positions.len() as u32;
        let len = a.distance(b);
        for (p, nn, uu) in [(a, na, u), (b, nb, u + len)] {
            for z in [z0, z1] {
                mesh.positions.push(Vec3::new(p.x, p.y, z));
                mesh.normals.push(Vec3::new(nn.x, nn.y, 0.0));
                mesh.uvs.push(Vec2::new(uu, z));
            }
        }
        mesh.indices.extend([base, base + 2, base + 3, base, base + 3, base + 1]);
        u += len;
    }
}

fn plate(outline: &[Vec2], t: f32) -> Mesh {
    let flipped: Vec<Vec2> = outline.iter().map(|p| Vec2::new(p.x, -p.y)).collect();
    transformed(&mesh::extrude(&flipped, t), at(Vec3::new(0.0, 0.0, -t * 0.5)) * Affine3A::from_rotation_x(FRAC_PI_2))
}

fn ring_plate(outer: &[Vec2], inner: &[Vec2], t: f32) -> Mesh {
    let ang = |p: Vec2| {
        let a = p.y.atan2(p.x);
        if a < 0.0 { a + TAU } else { a }
    };
    let ccw_from_min = |l: &[Vec2]| -> Vec<Vec2> {
        let mut v = l.to_vec();
        let area: f32 = (0..v.len()).map(|k| v[k].perp_dot(v[(k + 1) % v.len()])).sum();
        if area < 0.0 {
            v.reverse();
        }
        let start = (0..v.len()).min_by(|&a, &b| ang(v[a]).total_cmp(&ang(v[b]))).unwrap_or(0);
        v.rotate_left(start);
        v
    };
    let (o, i) = (ccw_from_min(outer), ccw_from_min(inner));
    let (no, ni) = (o.len(), i.len());
    let unwrap = |l: &[Vec2], k: usize| if k >= l.len() { ang(l[0]) + TAU } else { ang(l[k]) };
    let mut mesh = Mesh::default();
    for (z, nz) in [(t * 0.5, 1.0f32), (-t * 0.5, -1.0)] {
        let base = mesh.positions.len() as u32;
        for p in o.iter().chain(&i) {
            mesh.positions.push(p.extend(z));
            mesh.normals.push(Vec3::Z * nz);
            mesh.uvs.push(*p);
        }
        let (mut a, mut b) = (0usize, 0usize);
        let oi = |k: usize| base + (k % no) as u32;
        let ii = |k: usize| base + no as u32 + (k % ni) as u32;
        while a < no || b < ni {
            let adv_o = b >= ni || (a < no && unwrap(&o, a + 1) <= unwrap(&i, b + 1));
            if adv_o {
                mesh.indices.extend([oi(a), oi(a + 1), ii(b)]);
                a += 1;
            } else {
                mesh.indices.extend([oi(a), ii(b + 1), ii(b)]);
                b += 1;
            }
        }
    }
    walls(&mut mesh, &o, -t * 0.5, t * 0.5, true, no > 12);
    walls(&mut mesh, &i, -t * 0.5, t * 0.5, false, ni > 12);
    wind_to_normals(&mut mesh);
    mesh
}

fn quad(o: Vec3, eu: Vec3, ev: Vec3, normal: Vec3) -> Mesh {
    let (du, dv) = (eu.normalize(), ev.normalize());
    let pts = [o, o + eu, o + eu + ev, o + ev];
    let mut m = Mesh {
        positions: pts.to_vec(),
        normals: vec![normal; 4],
        uvs: pts.iter().map(|p| Vec2::new(p.dot(du), -p.dot(dv))).collect(),
        indices: vec![0, 1, 2, 0, 2, 3],
        ..Default::default()
    };
    wind_to_normals(&mut m);
    m
}

fn wood_uv(mesh: &mut Mesh, axis: usize, offset: Vec2) {
    for (k, p) in mesh.positions.iter().enumerate() {
        let n = mesh.normals[k].abs();
        let normal_axis = if n.x >= n.y && n.x >= n.z {
            0
        } else if n.y >= n.z {
            1
        } else {
            2
        };
        let other = (0..3).find(|&a| a != axis && a != normal_axis).unwrap_or((axis + 1) % 3);
        let (u, v) = if normal_axis == axis {
            let q = Vec2::new(p[(axis + 1) % 3], p[(axis + 2) % 3]) - Vec2::new(-0.03 + 0.1 * offset.x.fract(), -0.09);
            (q.y.atan2(q.x) * 0.002, q.length())
        } else {
            (p[axis], p[other])
        };
        mesh.uvs[k] = Vec2::new(u, v) + offset;
    }
}

fn board(size: Vec3, r: f32, seed: f32) -> Mesh {
    let mut m = rounded_box(size, r, 2);
    wood_uv(&mut m, 0, Vec2::new(seed * 0.37, seed * 0.61));
    m
}

fn puffy(sdf: impl Fn(Vec2) -> f32, min: Vec2, max: Vec2, cells: [u32; 2], half: impl Fn(f32) -> f32) -> Mesh {
    let [nx, ny] = cells;
    let w = nx + 1;
    let mut mesh = Mesh::default();
    let mut inside = Vec::new();
    for side in [1.0f32, -1.0] {
        for j in 0..=ny {
            for i in 0..=nx {
                let p = min + (max - min) * Vec2::new(i as f32 / nx as f32, j as f32 / ny as f32);
                let d = sdf(p);
                let z = if d < 0.0 { half(-d) * side } else { 0.0 };
                mesh.positions.push(p.extend(z));
                mesh.uvs.push(p);
                if side > 0.0 {
                    inside.push(d < 0.0);
                }
            }
        }
    }
    let back = w * (ny + 1);
    for j in 0..ny {
        for i in 0..nx {
            let (a, b, c, d) = (j * w + i, j * w + i + 1, (j + 1) * w + i, (j + 1) * w + i + 1);
            if ![a, b, c, d].iter().any(|&k| inside[k as usize]) {
                continue;
            }
            mesh.indices.extend([a, b, d, a, d, c]);
            mesh.indices.extend([a + back, d + back, b + back, a + back, c + back, d + back]);
        }
    }
    mesh.compute_normals();
    mesh
}

fn drape(mesh: &Mesh, c: Vec3, r: f32, fold: f32, lean: f32) -> Mesh {
    let (sa, sb) = (fold - PI * r * 0.5, fold + PI * r * 0.5);
    let mut out = mesh.clone();
    for (k, p) in mesh.positions.iter().enumerate() {
        let (s, n) = (p.y, p.z);
        let (pos, nrm) = if s < sa {
            let drop = sa - s;
            (Vec2::new(-r - lean * drop, -drop), Vec2::new(-1.0, lean).normalize())
        } else if s > sb {
            let drop = s - sb;
            (Vec2::new(r + lean * drop, -drop), Vec2::new(1.0, lean).normalize())
        } else {
            let a = PI - (s - sa) / r;
            (Vec2::from_angle(a) * r, Vec2::from_angle(a))
        };
        let q = pos + nrm * n;
        out.positions[k] = c + Vec3::new(q.x, q.y, p.x);
    }
    out.compute_normals();
    wind_to_normals(&mut out);
    out
}

struct HeightGrid {
    min: Vec2,
    cell: f32,
    nx: usize,
    nz: usize,
    base: f32,
    h: Vec<f32>,
}

impl HeightGrid {
    fn new(min: Vec2, max: Vec2, cell: f32, base: f32) -> Self {
        let nx = ((max.x - min.x) / cell).ceil() as usize + 1;
        let nz = ((max.y - min.y) / cell).ceil() as usize + 1;
        Self { min, cell, nx, nz, base, h: vec![base; nx * nz] }
    }

    fn cells(&self, a: Vec2, b: Vec2, r: f32) -> Vec<usize> {
        let lo = (a.min(b) - Vec2::splat(r) - self.min) / self.cell;
        let hi = (a.max(b) + Vec2::splat(r) - self.min) / self.cell;
        let mut out = Vec::new();
        for z in lo.y.floor().max(0.0) as usize..=(hi.y.ceil() as usize).min(self.nz - 1) {
            for x in lo.x.floor().max(0.0) as usize..=(hi.x.ceil() as usize).min(self.nx - 1) {
                let c = self.min + Vec2::new(x as f32, z as f32) * self.cell;
                if sdf::segment(c, a, b) <= r + self.cell * 0.5 {
                    out.push(z * self.nx + x);
                }
            }
        }
        out
    }

    fn top(&self, a: Vec2, b: Vec2, r: f32) -> f32 {
        self.cells(a, b, r).iter().map(|&k| self.h[k]).fold(self.base, f32::max)
    }

    fn mean(&self, c: Vec2, r: f32) -> f32 {
        let cells = self.cells(c, c, r);
        cells.iter().map(|&k| self.h[k]).sum::<f32>() / cells.len().max(1) as f32
    }

    fn raise(&mut self, a: Vec2, b: Vec2, r: f32, y: f32) {
        for k in self.cells(a, b, r) {
            self.h[k] = self.h[k].max(y);
        }
    }
}

fn textured(m: Material, (c, a, n): (TextureId, TextureId, TextureId)) -> Material {
    Material { base_color_texture: Some(c), metallic_roughness_texture: Some(a), normal_texture: Some(n), ..m }
}

struct Pbr {
    color: Texture,
    arm: Texture,
    normal: Texture,
}

fn pbr(w: u32, h: u32, strength: f32, f: impl Fn(f32, f32) -> (Vec3, f32, f32) + Sync) -> Pbr {
    pbr_alpha(w, h, strength, |u, v| {
        let (c, r, hgt) = f(u, v);
        (c, r, hgt, 1.0)
    })
}

fn pbr_alpha(w: u32, h: u32, strength: f32, f: impl Fn(f32, f32) -> (Vec3, f32, f32, f32) + Sync) -> Pbr {
    let rows: Vec<u32> = (0..h).collect();
    let samples: Vec<Vec<(Vec3, f32, f32, f32)>> =
        rrender_model::par_map(&rows, |&y| (0..w).map(|x| f((x as f32 + 0.5) / w as f32, (y as f32 + 0.5) / h as f32)).collect());
    let (wu, hu) = (w as usize, h as usize);
    let mut color = Vec::with_capacity(wu * hu * 4);
    let mut arm = Vec::with_capacity(wu * hu * 4);
    let mut normal = Vec::with_capacity(wu * hu * 4);
    let byte = |v: f32| (v.clamp(0.0, 1.0) * 255.0 + 0.5) as u8;
    for y in 0..hu {
        for x in 0..wu {
            let (c, r, _, alpha) = samples[y][x];
            let s = srgb(c);
            color.extend([byte(s[0]), byte(s[1]), byte(s[2]), byte(alpha)]);
            arm.extend([255, byte(r), 0, 255]);
            let hx = samples[y][(x + 1) % wu].2 - samples[y][(x + wu - 1) % wu].2;
            let hy = samples[(y + 1) % hu][x].2 - samples[(y + hu - 1) % hu][x].2;
            let n = Vec3::new(-hx * 0.5 * strength, hy * 0.5 * strength, 1.0).normalize();
            normal.extend([byte(n.x * 0.5 + 0.5), byte(n.y * 0.5 + 0.5), byte(n.z * 0.5 + 0.5), 255]);
        }
    }
    Pbr {
        color: Texture { width: w, height: h, data: color },
        arm: Texture { width: w, height: h, data: arm },
        normal: Texture { width: w, height: h, data: normal },
    }
}

fn sd_polygon(p: Vec2, v: &[Vec2]) -> f32 {
    let n = v.len();
    let mut d = (p - v[0]).length_squared();
    let mut s = 1.0f32;
    let mut j = n - 1;
    for i in 0..n {
        let e = v[j] - v[i];
        let wv = p - v[i];
        let b = wv - e * (wv.dot(e) / e.length_squared()).clamp(0.0, 1.0);
        d = d.min(b.length_squared());
        let c = [p.y >= v[i].y, p.y < v[j].y, e.x * wv.y > e.y * wv.x];
        if c.iter().all(|&x| x) || c.iter().all(|&x| !x) {
            s = -s;
        }
        j = i;
    }
    s * d.sqrt()
}

fn digit_strokes(d: u32, o: Vec2, size: f32) -> Vec<(Vec2, Vec2)> {
    let (w, h) = (size * 0.55, size * 0.5);
    let slant = Vec2::new(size * 0.12, 0.0);
    let pts = [
        o + Vec2::new(0.0, 2.0 * h) + slant * 2.0,
        o + Vec2::new(w, 2.0 * h) + slant * 2.0,
        o + Vec2::new(0.0, h) + slant,
        o + Vec2::new(w, h) + slant,
        o,
        o + Vec2::new(w, 0.0),
    ];
    let segs = [(0, 1), (0, 2), (1, 3), (2, 3), (2, 4), (3, 5), (4, 5)];
    let on: [u8; 10] = [0b1110111, 0b0010010, 0b1011101, 0b1011011, 0b0111010, 0b1101011, 0b1101111, 0b1010010, 0b1111111, 0b1111011];
    let bits = on[(d % 10) as usize];
    (0..7).filter(|k| bits & (1 << (6 - k)) != 0).map(|k| (pts[segs[k].0], pts[segs[k].1])).collect()
}

fn number_strokes(n: u32, o: Vec2, size: f32) -> Vec<(Vec2, Vec2)> {
    let digits: Vec<u32> = n.to_string().chars().filter_map(|c| c.to_digit(10)).collect();
    digits.iter().enumerate().flat_map(|(k, &d)| digit_strokes(d, o + Vec2::new(k as f32 * size * 0.85, 0.0), size)).collect()
}

fn wood_texture(size: u32, meters: f32, seed: u32) -> Pbr {
    let knots: Vec<Vec2> = (0..3).map(|k| Vec2::new(hash(k, 1, seed), hash(k, 2, seed)) * meters).collect();
    pbr(size, size, 1.2, move |u, v| {
        let p = Vec2::new(u, v) * meters;
        let mut warp = 0.0;
        for k in &knots {
            let mut d = p - *k;
            d -= (d / meters).round() * meters;
            let r = d.length();
            warp += 0.012 * (-r * r / 0.0009).exp() * d.y.signum() * 2.0;
        }
        let ring_coord = p.y + warp + 0.03 * fbm2(Vec2::new(p.x * 1.5, p.y * 4.0), 4, seed);
        let density = 60.0 + 50.0 * fbm2(Vec2::new(p.y * 3.0, 0.5), 3, seed + 11);
        let rings = (ring_coord * density + 4.0 * fbm2(Vec2::new(p.x * 0.6, p.y * 2.0), 3, seed + 7)).fract();
        let late = smooth(0.6, 0.92, rings) * (1.0 - smooth(0.92, 1.0, rings)) * (0.6 + 0.4 * fbm2(p * 8.0, 2, seed + 13));
        let pores = noise2(Vec2::new(p.x * 30.0, p.y * 1400.0), seed + 3);
        let tone = 0.85 + 0.3 * fbm2(p * 3.0, 3, seed + 5);
        let mut c = Vec3::new(0.62, 0.42, 0.22) * tone;
        c = c.lerp(Vec3::new(0.40, 0.22, 0.09), late * 0.6);
        c *= 0.93 + 0.07 * pores;
        let mut knot_dark = 0.0f32;
        for k in &knots {
            let mut d = p - *k;
            d -= (d / meters).round() * meters;
            let r = (d * Vec2::new(0.6, 1.0)).length();
            knot_dark = knot_dark.max(1.0 - smooth(0.004, 0.009, r));
        }
        c = c.lerp(Vec3::new(0.22, 0.11, 0.04), knot_dark * 0.85);
        (c, 0.62 - 0.12 * late, -late * 0.3 - pores * 0.12 - knot_dark * 0.3)
    })
}

fn butcher_block() -> Pbr {
    let mut rng = Rng::new(77);
    let cuts: Vec<(Vec2, Vec2)> = (0..120)
        .map(|_| {
            let a = Vec2::new(rng.f32() * 2.0, rng.f32() * 0.72);
            let ang = if rng.chance(0.5) { rng.range(&(-0.4..0.4)) } else { rng.f32() * PI };
            let len = rng.log_range(&(0.008..0.12));
            (a, a + Vec2::from_angle(ang) * len)
        })
        .collect();
    let rings = [
        (Vec2::new(0.6, 0.24), 0.041),
        (Vec2::new(0.68, 0.27), 0.041),
        (Vec2::new(1.1, 0.16), 0.042),
        (Vec2::new(1.25, 0.14), 0.038),
        (Vec2::new(0.9, 0.2), 0.045),
        (Vec2::new(1.62, 0.33), 0.085),
        (Vec2::new(0.42, 0.5), 0.038),
    ];
    let kerfs: Vec<(f32, f32)> = (0..16).map(|_| (rng.range(&(0.15..1.95)), rng.range(&(0.01..0.05)))).collect();
    let holes: Vec<(Vec2, f32)> =
        (0..9).map(|_| (Vec2::new(rng.range(&(0.2..1.9)), rng.range(&(0.55..0.69))), rng.range(&(0.0018..0.005)))).collect();
    let drips: Vec<(Vec2, f32, Vec3, f32)> = (0..12)
        .map(|i| {
            let (color, gloss) = match i % 4 {
                0 => (Vec3::new(0.62, 0.42, 0.08), 0.12),
                1 => (Vec3::new(0.08, 0.25, 0.12), 0.3),
                2 => (Vec3::new(0.45, 0.05, 0.03), 0.3),
                _ => (Vec3::new(0.75, 0.74, 0.7), 0.35),
            };
            (Vec2::new(rng.range(&(0.1..1.9)), rng.range(&(0.08..0.66))), rng.range(&(0.0015..0.006)), color, gloss)
        })
        .collect();
    let mut drips = drips;
    for (c, r) in [(Vec2::new(0.7, 0.3), 0.004f32), (Vec2::new(0.715, 0.32), 0.0025), (Vec2::new(0.735, 0.34), 0.003)] {
        drips.push((c, r, Vec3::new(0.06, 0.03, 0.015), 0.35));
    }
    for (c, r) in [(Vec2::new(1.33, 0.13), 0.007f32), (Vec2::new(1.27, 0.14), 0.005), (Vec2::new(1.36, 0.16), 0.004)] {
        drips.push((c, r, Vec3::new(0.66, 0.46, 0.1), 0.1));
    }
    let gouges: Vec<(Vec2, Vec2, f32)> = (0..22)
        .map(|_| {
            let a = Vec2::new(rng.range(&(0.1..1.95)), rng.range(&(0.62..0.7)));
            let len = rng.range(&(0.0..0.03));
            (a, a + Vec2::from_angle(rng.range(&(-0.5..0.5))) * len, rng.range(&(0.0015..0.004)))
        })
        .collect();
    let mut numbers: Vec<(Vec2, Vec2)> = Vec::new();
    for k in 0..9 {
        let x = 1.08 + k as f32 * 0.008 + if k >= 5 { 0.01 } else { 0.0 };
        numbers.push((Vec2::new(x, 0.655), Vec2::new(x + 0.002, 0.675)));
    }
    numbers.push((Vec2::new(1.075, 0.668), Vec2::new(1.12, 0.66)));
    for k in 0..4 {
        let y = 0.3 + k as f32 * 0.09;
        numbers.push((Vec2::new(0.05, y), Vec2::new(0.25 + 0.1 * hash(k, 0, 40), y + 0.004)));
    }
    for (n, o, sz) in [
        (450u32, Vec2::new(1.3, 0.62), 0.016f32),
        (38, Vec2::new(0.55, 0.64), 0.014),
        (1200, Vec2::new(1.72, 0.5), 0.018),
        (95, Vec2::new(0.2, 0.3), 0.015),
    ] {
        numbers
            .extend(number_strokes(n, o, sz).into_iter().map(|(a, b)| (Vec2::new(a.x, 2.0 * o.y - a.y), Vec2::new(b.x, 2.0 * o.y - b.y))));
    }
    let marks: Vec<(Vec2, Vec2, f32)> = (0..14)
        .map(|i| {
            let a = Vec2::new(0.1 + 1.8 * hash(i, 0, 26), 0.2 + 0.5 * hash(i, 1, 26));
            (a, a + Vec2::from_angle(hash(i, 2, 26) * PI) * (0.03 + 0.1 * hash(i, 3, 26)), 0.4 + 0.6 * hash(i, 4, 26))
        })
        .collect();
    let strip = 0.044;
    pbr(2048, 1024, 1.2, move |u, v| {
        let p = Vec2::new(u * 2.0, v);
        let k = (p.y / strip).floor();
        let ki = k as i32;
        let seg_len = 0.3 + 0.55 * hash(ki, 1, 9);
        let off = hash(ki, 2, 9) * seg_len;
        let sx = (p.x + off) / seg_len;
        let s = sx.floor() as i32;
        let piece_tone = 0.62 + 0.55 * hash(ki, s, 3);
        let hue = hash(ki, s, 4);
        let base = Vec3::new(0.3, 0.14, 0.045).lerp(Vec3::new(0.4, 0.21, 0.07), hue) * piece_tone;
        let seed = (ki * 31 + s) as u32;
        let ring = (p.y * 160.0 + 2.5 * fbm2(Vec2::new(p.x * 1.2, p.y * 12.0), 3, seed) + hash(ki, s, 5) * 10.0).fract();
        let grain = smooth(0.7, 1.0, ring);
        let pores = noise2(Vec2::new(p.x * 25.0, p.y * 1800.0), 7);
        let mut c = base * (1.0 - 0.18 * grain) * (0.94 + 0.06 * pores);
        let dy = (p.y / strip - k).min(1.0 - (p.y / strip - k)) * strip;
        let dx = (sx - s as f32).min(1.0 - (sx - s as f32)) * seg_len;
        let joint = 1.0 - smooth(0.0002, 0.0007, dy.min(dx));
        c *= 1.0 - 0.45 * joint;
        let mut height = -grain * 0.25 - pores * 0.08 - joint * 0.5;
        let wear = smooth(0.35, 0.72, p.y) * (0.5 + 0.5 * fbm2(p * 6.0, 4, 21)) + 0.4 * smooth(0.55, 0.8, fbm2(p * 2.5, 3, 22));
        c = c.lerp(c * Vec3::new(0.5, 0.4, 0.33), wear.clamp(0.0, 1.0) * 0.85);
        c *= 0.72 + 0.4 * fbm2(p * 1.7, 4, 23);
        c *= 1.0 - 0.35 * (1.0 - smooth(0.02, 0.12, p.y)) * fbm2(p * 20.0, 3, 24);
        let scorch = 1.0 - smooth(0.004, 0.02, p.distance(Vec2::new(0.78, 0.42)) * (1.0 + 0.6 * fbm2(p * 80.0, 3, 25)));
        c = c.lerp(Vec3::new(0.03, 0.02, 0.015), scorch * 0.9);
        let marks = marks
            .iter()
            .filter(|(a, b, _)| {
                p.x > a.x.min(b.x) - 0.001 && p.x < a.x.max(b.x) + 0.001 && p.y > a.y.min(b.y) - 0.001 && p.y < a.y.max(b.y) + 0.001
            })
            .map(|(a, b, k)| (1.0 - smooth(0.0003, 0.0008, sdf::segment(p, *a, *b))) * k)
            .fold(0.0, f32::max);
        c = c.lerp(Vec3::new(0.06, 0.06, 0.07), marks * 0.6);
        let spots = smooth(0.78, 0.86, noise2(p * 90.0, 27)) * smooth(0.4, 0.7, fbm2(p * 4.0, 2, 28));
        c *= 1.0 - 0.5 * spots;
        let mut rough = 0.6 - 0.2 * wear.clamp(0.0, 1.0) + 0.08 * grain - 0.2 * spots;
        for (a, b) in &cuts {
            if p.x < a.x.min(b.x) - 0.002 || p.x > a.x.max(b.x) + 0.002 || p.y < a.y.min(b.y) - 0.002 || p.y > a.y.max(b.y) + 0.002 {
                continue;
            }
            let d = sdf::segment(p, *a, *b);
            let cut = 1.0 - smooth(0.00015, 0.0006, d);
            c *= 1.0 - 0.35 * cut;
            height -= cut * 1.2;
            rough += cut * 0.1;
        }
        for (ctr, r) in rings {
            let d = (p.distance(ctr) - r).abs();
            let ringv = (1.0 - smooth(0.0, 0.003, d)) * (0.5 + 0.5 * noise2(p * 300.0, 3));
            c *= 1.0 - 0.35 * ringv;
        }
        let oil = 1.0 - smooth(0.03, 0.09, p.distance(Vec2::new(1.55, 0.58)) + 0.03 * fbm2(p * 40.0, 3, 5));
        let vise_oil = 1.0 - smooth(0.06, 0.2, (p - Vec2::new(0.4, 0.62)).length() + 0.06 * fbm2(p * 25.0, 3, 6));
        let oil = oil.max(vise_oil * 0.85);
        let grinder_oil = 1.0 - smooth(0.05, 0.14, (p - Vec2::new(1.66, 0.2)).length() + 0.05 * fbm2(p * 30.0, 3, 31));
        let can_oil = 1.0 - smooth(0.03, 0.08, (p - Vec2::new(0.62, 0.05)).length() + 0.03 * fbm2(p * 40.0, 3, 32));
        let oil = oil.max(grinder_oil * 0.8).max(can_oil);
        c *= 1.0 - 0.55 * oil;
        rough -= 0.25 * oil;
        let edge = smooth(0.6, 0.7, p.y) * (1.0 - smooth(0.7, 0.72, p.y));
        c *= 1.0 - 0.2 * edge;
        rough -= 0.2 * edge;
        for &(x, len) in &kerfs {
            let on_top = (p.x - x).abs() < 0.0012 && p.y > 0.7 - len && p.y < 0.705;
            let on_face = (p.x - x).abs() < 0.0012 && p.y > 0.724 && p.y < 0.724 + len * 0.6;
            if on_top || on_face {
                c *= 0.45;
                height -= 1.0;
                rough += 0.1;
            }
        }
        for &(hc, hr) in &holes {
            let d = p.distance(hc);
            if d < hr * 1.6 {
                let rim = 1.0 - smooth(hr, hr * 1.6, d);
                c *= 1.0 - 0.3 * rim;
                if d < hr {
                    c *= 0.15;
                    height -= 2.0;
                }
            }
        }
        let pencil = numbers
            .iter()
            .filter(|(a, b)| {
                p.x > a.x.min(b.x) - 0.002 && p.x < a.x.max(b.x) + 0.002 && p.y > a.y.min(b.y) - 0.002 && p.y < a.y.max(b.y) + 0.002
            })
            .map(|(a, b)| 1.0 - smooth(0.0004, 0.0009, sdf::segment(p, *a, *b)))
            .fold(0.0f32, f32::max);
        c = c.lerp(Vec3::splat(0.04), pencil * 0.6);
        for &(g0, g1, gw) in &gouges {
            let d = sdf::segment(p, g0, g1);
            if d < gw {
                let t = 1.0 - d / gw;
                c *= 1.0 - 0.35 * t;
                height -= 1.6 * t;
                rough += 0.1 * t;
            }
        }
        let film = (1.0 - smooth(0.05, 0.2, (p - Vec2::new(0.4, 0.66)).length()))
            .max(1.0 - smooth(0.03, 0.12, (p - Vec2::new(0.58, 0.63)).length()))
            * smooth(0.3, 0.6, fbm2(p * 18.0, 3, 33))
            * (0.6 + 0.4 * noise2(p * 900.0, 34));
        c = c.lerp(Vec3::new(0.55, 0.4, 0.24), film * 0.85);
        rough = rough * (1.0 - film) + 0.95 * film;
        height += film * 0.3 * noise2(p * 1500.0, 35);
        for &(dc, dr, color, gloss) in &drips {
            let d = p.distance(dc) * (1.0 + 0.4 * noise2(p * 600.0, 30));
            if d < dr {
                c = color;
                rough = gloss;
                height += 1.2 * (1.0 - d / dr);
            }
        }
        let paint = (0..5)
            .map(|i| {
                let ctr = Vec2::new(0.25 + 0.05 * i as f32 + 0.03 * hash(i, 0, 8), 0.12 + 0.04 * hash(i, 1, 8));
                1.0 - smooth(0.002, 0.003, p.distance(ctr) * (1.0 + 2.0 * hash(i, 2, 8)))
            })
            .fold(0.0, f32::max);
        c = c.lerp(Vec3::new(0.08, 0.25, 0.12), paint);
        rough = rough * (1.0 - paint) + 0.3 * paint;
        height += paint * 1.5;
        (c, rough.clamp(0.25, 0.9), height)
    })
}

fn cinder_blocks() -> Pbr {
    let pit = |p: Vec2, cell: f32, chance: f32, rmin: f32, rmax: f32, seed: u32| {
        let c = (p / cell).floor();
        let mut best = 0.0f32;
        for dy in -1..=1 {
            for dx in -1..=1 {
                let (ix, iy) = (c.x as i32 + dx, c.y as i32 + dy);
                if hash(ix, iy, seed) > chance {
                    continue;
                }
                let center = (Vec2::new(ix as f32, iy as f32) + Vec2::new(hash(ix, iy, seed + 1), hash(ix, iy, seed + 2))) * cell;
                let r = rmin + (rmax - rmin) * hash(ix, iy, seed + 3);
                best = best.max(1.0 - smooth(r * 0.6, r, p.distance(center)));
            }
        }
        best
    };
    pbr(2048, 2048, 2.0, move |u, v| {
        let p = Vec2::new(u, v) * 1.2;
        let row = (p.y / 0.2).floor();
        let x = p.x + if (row as i32) % 2 == 0 { 0.0 } else { 0.2 };
        let col = (x / 0.4).floor();
        let (fx, fy) = ((x / 0.4 - col) * 0.4, (p.y / 0.2 - row) * 0.2);
        let edge = fx.min(0.4 - fx).min(fy.min(0.2 - fy));
        let joint = 1.0 - smooth(0.004, 0.0075, edge);
        let pores = pit(p, 0.005, 0.45, 0.0004, 0.0012, 3).max(pit(p, 0.018, 0.25, 0.0012, 0.003, 7));
        let (ci, ri) = (col as i32, row as i32);
        let tone = 0.84 + 0.26 * hash(ci, ri, 5) + 0.06 * (fbm2(p * 3.0, 3, 6) - 0.5);
        let hue = Vec3::new(1.0, 1.0 + 0.04 * (hash(ci, ri, 9) - 0.5), 1.0 + 0.06 * (hash(ci, ri, 10) - 0.5));
        let roller = 0.96 + 0.04 * fbm2(Vec2::new(p.x * 12.0, p.y * 40.0), 3, 11);
        let mut c = Vec3::new(0.56, 0.58, 0.54) * tone * hue * roller;
        let mortar = Vec3::new(0.48, 0.48, 0.45) * (0.9 + 0.2 * noise2(p * 300.0, 12));
        c = c.lerp(mortar, joint);
        c *= 1.0 - 0.55 * pores;
        let undulate = 0.5 * fbm2(p * 20.0, 3, 13) + 0.2 * noise2(p * 140.0, 14);
        let height = -joint * 3.0 - pores * 2.5 + undulate * (1.0 - joint);
        (c, 0.85 + 0.1 * pores, height)
    })
}

fn concrete() -> Pbr {
    pbr(1024, 1024, 1.5, |u, v| {
        let p = Vec2::new(u, v) * 2.0;
        let m = fbm2(p * 3.0, 5, 41);
        let grit = noise2(p * 800.0, 42);
        let stain = smooth(0.6, 0.8, fbm2(p * 1.5, 4, 43));
        let c = Vec3::splat(0.32 + 0.12 * m) * (0.95 + 0.08 * grit) * (1.0 - 0.35 * stain) * Vec3::new(1.0, 0.98, 0.94);
        (c, 0.75 - 0.2 * stain, grit * 0.5)
    })
}

const WRENCH_SET: [(f32, u32, u32, f32); 7] = [
    (8.0, 26, 20, 0.016),
    (10.0, 26, 20, 0.03),
    (11.0, 29, 26, 0.024),
    (12.0, 31, 22, 0.02),
    (14.0, 35, 25, 0.028),
    (17.0, 38, 19, 0.022),
    (19.0, 41, 27, 0.026),
];
const WRENCH_13_HOLE: (u32, u32) = (33, 26);
const WRENCH_10_HOME: (u32, u32) = (28, 23);
const HAMMER_HOLES: [(u32, u32); 3] = [(13, 24), (19, 21), (23, 27)];
const PLIERS_HOLES: [(u32, u32); 3] = [(45, 17), (50, 21), (54, 15)];
const RACK_HOLE: (u32, u32) = (59, 17);
const RACK_SLOTS: [f32; 7] = [0.02, 0.05, 0.11, 0.155, 0.205, 0.228, 0.275];
const RACK_EMPTY: usize = 3;

fn hole_b(i: u32, j: u32) -> Vec2 {
    Vec2::new((i as f32 + 0.5) * PITCH, (j as f32 + 0.5) * PITCH)
}

fn sd_wrench(p: Vec2, c: Vec2, size: f32, a: f32) -> f32 {
    let s = size / 13.0;
    let end = c + Vec2::from_angle(a - FRAC_PI_2) * 0.172 * s;
    (p.distance(c) - 0.0112 * s).min(sdf::capsule(p, c, end, 0.006 * s)).min(p.distance(end) - 0.0145 * s)
}

fn sd_hammer(p: Vec2, c: Vec2) -> f32 {
    sdf::capsule(p, c - Vec2::new(0.075, 0.0), c + Vec2::new(0.09, -0.01), 0.017).min(sdf::capsule(p, c, c - Vec2::new(0.0, 0.33), 0.016))
}

type Sdf = Box<dyn Fn(Vec2) -> f32 + Sync>;

fn pegboard_texture() -> Pbr {
    let (bw, bh) = (BOARD_COLS as f32 * PITCH, BOARD_ROWS as f32 * PITCH);
    let mut rng = Rng::new(404);
    let mut outlines: Vec<Sdf> = Vec::new();
    let ring = |i: u32, j: u32| hole_b(i, j) - Vec2::new(0.0, 0.004);
    for &(size, i, j, _) in &WRENCH_SET[2..] {
        let c = ring(i, j) + Vec2::new(rng.range(&(-0.006..0.006)), rng.range(&(-0.004..0.004)));
        let a = rng.range(&(-0.08..0.08));
        outlines.push(Box::new(move |p| sd_wrench(p, c, size, a)));
    }
    let c13 = ring(WRENCH_13_HOLE.0, WRENCH_13_HOLE.1);
    outlines.push(Box::new(move |p| sd_wrench(p, c13, 13.0, 0.02)));
    let c10 = ring(WRENCH_10_HOME.0, WRENCH_10_HOME.1);
    outlines.push(Box::new(move |p| sd_wrench(p, c10, 10.0, -0.03)));
    let c8 = ring(WRENCH_SET[0].1, WRENCH_SET[0].2) + Vec2::new(0.004, 0.0);
    outlines.push(Box::new(move |p| sd_wrench(p, c8, 8.0, 0.05)));
    for (k, &(i, j)) in HAMMER_HOLES.iter().enumerate() {
        let c = (hole_b(i, j) + hole_b(i + 2, j)) * 0.5 + Vec2::new(0.006 * k as f32 - 0.004, 0.014);
        outlines.push(Box::new(move |p| sd_hammer(p, c)));
    }
    let rack_x = hole_b(RACK_HOLE.0, RACK_HOLE.1).x - 0.03 + RACK_SLOTS[RACK_EMPTY];
    let rack_top = hole_b(RACK_HOLE.0, RACK_HOLE.1).y + 0.012;
    outlines.push(Box::new(move |p| {
        sdf::round_box(p, Vec2::new(rack_x, rack_top + 0.05), Vec2::new(0.015, 0.048), 0.008).min(sdf::capsule(
            p,
            Vec2::new(rack_x, rack_top - 0.02),
            Vec2::new(rack_x, rack_top - 0.15),
            0.004,
        ))
    }));
    let mut marks: Vec<(Vec2, f32, f32)> = Vec::new();
    let mut busy: Vec<(u32, u32)> = WRENCH_SET.iter().map(|w| (w.1, w.2)).collect();
    busy.extend(HAMMER_HOLES[..2].iter().flat_map(|&(i, j)| [(i, j), (i + 2, j)]));
    busy.extend(PLIERS_HOLES);
    busy.extend([(5, 27), (27, 28), (45, 28), (59, 19), (66, 19), (63, 27)]);
    for (i, j) in busy {
        for _ in 0..2 {
            let c = hole_b(i, j) + Vec2::new(rng.range(&(-0.03..0.03)), rng.range(&(-0.04..0.02)));
            marks.push((c, rng.range(&(0.012..0.035)), rng.range(&(0.2..0.5))));
        }
    }
    let mut pencil: Vec<(Vec2, Vec2)> = Vec::new();
    let mut marker: Vec<(Vec2, Vec2)> = number_strokes(13, c13 + Vec2::new(-0.012, -0.215), 0.018);
    for (n, o, sz) in [
        (36u32, Vec2::new(0.05, 0.84), 0.014f32),
        (24, Vec2::new(0.05, 0.815), 0.014),
        (1825, Vec2::new(0.05, 0.79), 0.012),
        (750, Vec2::new(1.32, 0.86), 0.016),
        (12, Vec2::new(1.62, 0.36), 0.02),
        (9, Vec2::new(0.9, 0.08), 0.016),
    ] {
        pencil.extend(number_strokes(n, o, sz));
    }
    for k in 0..7 {
        let x = 1.5 + k as f32 * 0.007;
        pencil.push((Vec2::new(x, 0.1), Vec2::new(x + 0.002, 0.125)));
    }
    pencil.push((Vec2::new(1.495, 0.105), Vec2::new(1.55, 0.12)));
    for _ in 0..8 {
        let mut p0 = Vec2::new(rng.range(&(0.05..1.75)), rng.range(&(0.05..0.88)));
        for _ in 0..rng.below(8) + 3 {
            let p1 = p0 + Vec2::new(rng.range(&(0.004..0.014)), rng.range(&(-0.008..0.008)));
            pencil.push((p0, p1));
            p0 = p1;
        }
    }
    marker.push((Vec2::new(0.62, 0.035), Vec2::new(0.78, 0.04)));
    let tapes: Vec<(Vec2, Vec2, f32)> = vec![
        (Vec2::new(1.1, 0.8), Vec2::new(0.03, 0.01), 0.1),
        (Vec2::new(0.3, 0.6), Vec2::new(0.025, 0.009), -0.3),
        (Vec2::new(1.75, 0.55), Vec2::new(0.03, 0.01), 0.6),
        (Vec2::new(0.95, 0.45), Vec2::new(0.02, 0.008), 1.2),
    ];
    let torn = [hole_b(10, 3), hole_b(61, 31), hole_b(37, 9)];
    let strokes = |p: Vec2, list: &[(Vec2, Vec2)], width: f32| {
        list.iter()
            .filter(|(a, b)| {
                p.x > a.x.min(b.x) - width && p.x < a.x.max(b.x) + width && p.y > a.y.min(b.y) - width && p.y < a.y.max(b.y) + width
            })
            .map(|(a, b)| 1.0 - smooth(width * 0.5, width, sdf::segment(p, *a, *b)))
            .fold(0.0f32, f32::max)
    };
    pbr_alpha(2048, 1024, 1.5, move |u, v| {
        let p = Vec2::new(u * bw, (1.0 - v) * bh);
        let cell = p / PITCH;
        let d = (cell - cell.floor() - Vec2::splat(0.5)).length() * PITCH;
        let mut hole_r = 0.125 * PITCH;
        let mut tear = 0.0f32;
        for t in &torn {
            let q = p - *t;
            if q.length() < 0.012 {
                let a = q.y.atan2(q.x);
                let r = 0.0055 + 0.0025 * noise2(Vec2::new(a * 2.0 + t.x * 50.0, 0.0), 7);
                if q.length() < r {
                    hole_r = 1.0;
                }
                tear = tear.max(1.0 - smooth(r, r + 0.003, q.length()));
            }
        }
        let fiber = 0.93 + 0.07 * noise2(p * 2600.0, 3);
        let tone = 0.8 + 0.4 * fbm2(p * 2.2, 4, 4) + 0.06 * (noise2(Vec2::new(p.x * 40.0, p.y * 3.0), 5) - 0.5);
        let mut c = Vec3::new(0.2, 0.12, 0.065) * fiber * tone;
        c *= 1.0 - 0.25 * (1.0 - smooth(0.0, 0.18, p.y)) * fbm2(p * 9.0, 3, 6);
        let rim = 1.0 - smooth(0.125 * PITCH, 0.17 * PITCH, d);
        c *= 1.0 - 0.3 * rim;
        c = c.lerp(Vec3::new(0.28, 0.2, 0.13), tear * 0.7);
        let mut rough = 0.78;
        for (mc, r, k) in &marks {
            let dd = p.distance(*mc);
            if dd < r * 3.0 {
                let m = (-(dd / r).powi(2)).exp() * k * (0.5 + fbm2(p * 120.0, 2, 8));
                c *= 1.0 - m.min(0.8);
                rough -= m * 0.3;
            }
        }
        for (tc, th, ta) in &tapes {
            let q = Vec2::from_angle(-*ta).rotate(p - *tc);
            let sd = sdf::round_box(q, Vec2::ZERO, *th, 0.0) + 0.002 * (noise2(q * 900.0, 9) - 0.5);
            let t = 1.0 - smooth(-0.0005, 0.0005, sd);
            c = c.lerp(Vec3::new(0.42, 0.36, 0.22), t * (0.55 + 0.3 * noise2(q * 400.0, 10)));
            rough = rough * (1.0 - t) + 0.6 * t;
        }
        let ink = outlines.iter().map(|f| 1.0 - smooth(0.0006, 0.0011, (f(p) - 0.003).abs())).fold(0.0f32, f32::max);
        let ink = ink.max(strokes(p, &marker, 0.0018)) * (0.75 + 0.25 * noise2(p * 700.0, 11));
        c = c.lerp(Vec3::splat(0.015), ink * 0.92);
        let graphite = strokes(p, &pencil, 0.0011) * (0.6 + 0.4 * noise2(p * 1500.0, 12));
        c = c.lerp(Vec3::splat(0.07), graphite * 0.7);
        rough -= graphite * 0.25;
        let alpha = if d < hole_r { 0.0 } else { 1.0 };
        let height = -0.6 * rim - 0.2 * tear + 0.1 * noise2(p * 1800.0, 13);
        (c, rough.clamp(0.3, 0.9), height, alpha)
    })
}

fn page_texture(seed: u32) -> Texture {
    let mut rng = Rng::new(seed as u64);
    let mut lines: Vec<(Vec2, Vec2, f32)> = Vec::new();
    let o = Vec2::new(0.42, 0.42);
    let (a, b, c) = (Vec2::new(0.22, 0.1), Vec2::new(-0.16, 0.08), Vec2::new(0.0, -0.18));
    let notes = seed == 6;
    let box_edges: Vec<(Vec2, Vec2)> = if notes {
        let mut e = Vec::new();
        let (x0, y0, wd, rh) = (0.16, 0.5, 0.7, 0.0417);
        for r in 0..=6 {
            let y = y0 + r as f32 * rh;
            e.push((Vec2::new(x0, y), Vec2::new(x0 + wd, y)));
        }
        for c in [0.0, 0.32, 0.52, 0.7] {
            e.push((Vec2::new(x0 + c, y0), Vec2::new(x0 + c, y0 + 6.0 * rh)));
        }
        for r in 0..6 {
            let y = y0 + (r as f32 + 0.8) * rh;
            for (a, b) in number_strokes([450, 380, 620, 300, 450, 95][r], Vec2::new(x0 + 0.36, y), 0.022) {
                e.push((Vec2::new(a.x, 2.0 * y - a.y - 0.022), Vec2::new(b.x, 2.0 * y - b.y - 0.022)));
            }
            for (a, b) in number_strokes([2, 2, 1, 4, 1, 6][r], Vec2::new(x0 + 0.58, y), 0.022) {
                e.push((Vec2::new(a.x, 2.0 * y - a.y - 0.022), Vec2::new(b.x, 2.0 * y - b.y - 0.022)));
            }
        }
        e
    } else if seed == 5 {
        vec![
            (o, o + a),
            (o, o + b),
            (o, o + c),
            (o + a, o + a + c),
            (o + b, o + b + c),
            (o + c, o + a + c),
            (o + c, o + b + c),
            (o + a, o + a + b),
            (o + b, o + a + b),
        ]
    } else {
        let (p0, h, wd) = (Vec2::new(0.25, 0.25), 0.4, 0.45);
        let mut e = vec![
            (p0, p0 + Vec2::new(0.0, h)),
            (p0 + Vec2::new(0.05, 0.05), p0 + Vec2::new(0.05, h)),
            (p0, p0 + Vec2::new(wd, 0.0)),
            (p0 + Vec2::new(0.05, 0.05), p0 + Vec2::new(wd, 0.05)),
            (p0 + Vec2::new(wd, 0.0), p0 + Vec2::new(wd, 0.05)),
            (p0 + Vec2::new(0.0, h), p0 + Vec2::new(0.05, h)),
            (p0 + Vec2::new(0.05, h - 0.06), p0 + Vec2::new(wd - 0.06, 0.05)),
            (p0 + Vec2::new(0.05, h - 0.12), p0 + Vec2::new(wd - 0.12, 0.05)),
        ];
        for c in [p0 + Vec2::new(0.025, 0.12), p0 + Vec2::new(0.025, 0.3), p0 + Vec2::new(0.2, 0.025), p0 + Vec2::new(0.37, 0.025)] {
            for k in 0..8 {
                let (a0, a1) = (TAU * k as f32 / 8.0, TAU * (k + 1) as f32 / 8.0);
                e.push((c + Vec2::from_angle(a0) * 0.012, c + Vec2::from_angle(a1) * 0.012));
            }
        }
        e
    };
    for &(p, q) in &box_edges {
        for _ in 0..2 {
            let j = Vec2::new(rng.range(&(-0.004..0.004)), rng.range(&(-0.004..0.004)));
            lines.push((p + j, q + j * 1.5 + (q - p) * rng.range(&(0.0..0.06)), 0.0026));
        }
    }
    let d0 = o + c + Vec2::new(0.0, 0.05);
    lines.push((d0, d0 + a, 0.0009));
    lines.push((d0 - Vec2::new(0.0, 0.015), d0 + Vec2::new(0.0, 0.015), 0.0009));
    lines.push((d0 + a - Vec2::new(0.0, 0.015), d0 + a + Vec2::new(0.0, 0.015), 0.0009));
    for row in 0..if notes { 21 } else { 9 } {
        let y = 0.08 + row as f32 * 0.0417 + if row > 3 && !notes { 0.37 } else { 0.0 };
        if notes && (0.48..0.77).contains(&y) {
            continue;
        }
        if y > 0.95 {
            break;
        }
        let mut x = 0.14 + rng.range(&(0.0..0.03));
        let end = rng.range(&(0.5..0.9));
        while x < end {
            let len = rng.range(&(0.008..0.02));
            let h = rng.range(&(0.006..0.014));
            lines.push((Vec2::new(x, y - h * 0.5), Vec2::new(x + len, y + h * 0.5 - 0.01), 0.0009));
            lines.push((Vec2::new(x + len * 0.3, y + h * 0.4 - 0.01), Vec2::new(x + len, y - h * 0.4), 0.0009));
            x += len + rng.range(&(0.004..0.02));
        }
    }
    images::texture(1024, 1024, |u, v| {
        let (u, v) = if notes { (1.0 - u, 1.0 - v) } else { (u, v) };
        let p = Vec2::new(u, v);
        let mut c = Vec3::new(0.82, 0.80, 0.72) * (0.97 + 0.03 * noise2(p * 400.0, 1));
        let rule = (v * 24.0).fract();
        if v > 0.06 && (rule < 0.035 || rule > 0.965) {
            c = c.lerp(Vec3::new(0.45, 0.55, 0.75), 0.5);
        }
        if (u - 0.1).abs() < 0.0015 {
            c = c.lerp(Vec3::new(0.75, 0.25, 0.25), 0.6);
        }
        let mut ink = 0.0f32;
        for (a, b, wdt) in &lines {
            if p.x < a.x.min(b.x) - 0.004 || p.x > a.x.max(b.x) + 0.004 || p.y < a.y.min(b.y) - 0.004 || p.y > a.y.max(b.y) + 0.004 {
                continue;
            }
            ink = ink.max(1.0 - smooth(*wdt * 0.5, *wdt, sdf::segment(p, *a, *b)));
        }
        let grain = 0.75 + 0.25 * noise2(p * 1500.0, 2);
        c = c.lerp(Vec3::splat(0.05), ink * grain * 0.95);
        if seed == 5 {
            let d = (p.distance(Vec2::new(0.74, 0.78)) - 0.15).abs();
            let ring = (1.0 - smooth(0.0, 0.012, d)) * (0.5 + 0.5 * noise2(p * 90.0, 4));
            c = c.lerp(Vec3::new(0.45, 0.3, 0.16), ring * 0.5);
            let inside = 1.0 - smooth(0.13, 0.15, p.distance(Vec2::new(0.74, 0.78)));
            c = c.lerp(Vec3::new(0.62, 0.52, 0.38), inside * 0.12);
            let thumb = (-(p - Vec2::new(0.1, 0.92)).length_squared() / 0.004).exp() * (0.5 + 0.5 * noise2(p * 300.0, 5));
            c *= 1.0 - 0.25 * thumb;
        }
        srgb(c)
    })
}

fn rag_texture() -> (Texture, Texture) {
    let color = images::texture(512, 512, |u, v| {
        let p = Vec2::new(u, v);
        let weave = 0.85 + 0.15 * ((u * 600.0 * PI).sin() * (v * 600.0 * PI).sin()).abs();
        let oil = smooth(0.55, 0.75, fbm2(p * 5.0, 4, 12));
        let c = Vec3::new(0.42, 0.04, 0.03).lerp(Vec3::new(0.08, 0.04, 0.03), oil * 0.8) * weave;
        srgb(c)
    });
    let normal = images::normal_map(512, 512, 0.004, |u, v| ((u * 600.0 * PI).sin() + (v * 600.0 * PI).sin()) * 0.3);
    (color, normal)
}

fn room(w: &mut W, m: &M) -> rrender::Result<()> {
    let (x0, x1, z1, y1) = (-1.5, 1.8, 3.4, 2.6);
    let e = 0.05;
    let floor_set = w.assets.join("polyhaven/textures/scuffed_cement");
    let loaded = (|| -> rrender::Result<(Texture, Texture, Texture)> {
        Ok((
            Texture::load(floor_set.join("diff.jpg"))?.downscaled(2048),
            Texture::load(floor_set.join("arm.jpg"))?.downscaled(2048),
            Texture::load(floor_set.join("nor_gl.jpg"))?.downscaled(2048),
        ))
    })();
    let (fc, fa, fnm, fw) = match loaded {
        Ok(t) => (t.0, t.1, t.2, 1.62),
        Err(_) => {
            let c = concrete();
            (c.color, c.arm, c.normal, 2.0)
        }
    };
    let (fc, fa, fnm) = (w.s.add_texture(fc)?, w.s.add_texture(fa)?, w.s.add_texture(fnm)?);
    let oil = w.grime("SurfaceImperfections013", 0.8, 0.8);
    let floor_mat = w.mat(
        textured(Material::plastic(Vec3::new(0.8, 0.8, 0.78), 1.0), (fc, fa, fnm))
            .uv_scale(Vec2::splat(1.0 / fw))
            .with_finish(oil)
            .with_finish(dust(0.6).scale(0.1)),
    );
    let floor =
        w.mesh(quad(Vec3::new(x0 - e, 0.0, -e), Vec3::new(x1 - x0 + 2.0 * e, 0.0, 0.0), Vec3::new(0.0, 0.0, z1 + 2.0 * e), Vec3::Y))?;
    w.put(floor, floor_mat, Affine3A::IDENTITY, "floor");

    let cb = cinder_blocks();
    let (cc, ca, cn) = w.add_pbr(cb)?;
    let wall_grime = w.grime("SurfaceImperfections017", 0.6, 0.6);
    let wall_mat = w.mat(
        textured(Material::plastic(Vec3::ONE, 1.0), (cc, ca, cn))
            .uv_scale(Vec2::splat(1.0 / 1.2))
            .with_finish(wall_grime)
            .with_finish(dust(0.4)),
    );
    let ceiling_mat = w.mat(Material::diffuse(Vec3::splat(0.6)));
    let walls_q = [
        quad(Vec3::new(x0 - e, -e, 0.0), Vec3::new(x1 - x0 + 2.0 * e, 0.0, 0.0), Vec3::new(0.0, y1 + 2.0 * e, 0.0), Vec3::Z),
        quad(Vec3::new(x0, -e, -e), Vec3::new(0.0, 0.0, z1 + 2.0 * e), Vec3::new(0.0, y1 + 2.0 * e, 0.0), Vec3::X),
        quad(Vec3::new(x0 - e, -e, z1), Vec3::new(x1 - x0 + 2.0 * e, 0.0, 0.0), Vec3::new(0.0, y1 + 2.0 * e, 0.0), -Vec3::Z),
    ];
    for (k, q) in walls_q.into_iter().enumerate() {
        let id = w.mesh(q)?;
        w.put(id, wall_mat, Affine3A::IDENTITY, ["back wall", "left wall", "front wall"][k]);
    }
    let ceiling =
        w.mesh(quad(Vec3::new(x0 - e, y1, -e), Vec3::new(x1 - x0 + 2.0 * e, 0.0, 0.0), Vec3::new(0.0, 0.0, z1 + 2.0 * e), -Vec3::Y))?;
    w.put(ceiling, ceiling_mat, Affine3A::IDENTITY, "ceiling");

    let (wz0, wz1, wy0, wy1, depth) = (0.5, 1.7, 1.0, 2.1, 0.2);
    let mut rw = MeshBuilder::new();
    for (zz, yy) in [((-e, z1 + e), (-e, wy0)), ((-e, z1 + e), (wy1, y1 + e)), ((-e, wz0), (wy0, wy1)), ((wz1, z1 + e), (wy0, wy1))] {
        rw.add(
            &quad(Vec3::new(x1, yy.0, zz.0), Vec3::new(0.0, 0.0, zz.1 - zz.0), Vec3::new(0.0, yy.1 - yy.0, 0.0), -Vec3::X),
            Affine3A::IDENTITY,
        );
    }
    rw.add(&quad(Vec3::new(x1, wy0, wz0), Vec3::new(depth, 0.0, 0.0), Vec3::new(0.0, 0.0, wz1 - wz0), Vec3::Y), Affine3A::IDENTITY);
    rw.add(&quad(Vec3::new(x1, wy1, wz0), Vec3::new(depth, 0.0, 0.0), Vec3::new(0.0, 0.0, wz1 - wz0), -Vec3::Y), Affine3A::IDENTITY);
    rw.add(&quad(Vec3::new(x1, wy0, wz0), Vec3::new(depth, 0.0, 0.0), Vec3::new(0.0, wy1 - wy0, 0.0), Vec3::Z), Affine3A::IDENTITY);
    rw.add(&quad(Vec3::new(x1, wy0, wz1), Vec3::new(depth, 0.0, 0.0), Vec3::new(0.0, wy1 - wy0, 0.0), -Vec3::Z), Affine3A::IDENTITY);
    let rw = w.mesh(rw.build())?;
    w.put(rw, wall_mat, Affine3A::IDENTITY, "right wall");
    let frame_mat = w.mat(Material::plastic(Vec3::new(0.5, 0.5, 0.48), 0.6).with_finish(dust(0.8)));
    let mut fr = MeshBuilder::new();
    let fx = x1 + 0.1;
    let bar = 0.04;
    fr.cuboid_m(Vec3::new(fx - 0.02, wy0, wz0), Vec3::new(fx + 0.02, wy0 + bar, wz1));
    fr.cuboid_m(Vec3::new(fx - 0.02, wy1 - bar, wz0), Vec3::new(fx + 0.02, wy1, wz1));
    fr.cuboid_m(Vec3::new(fx - 0.02, wy0, wz0), Vec3::new(fx + 0.02, wy1, wz0 + bar));
    fr.cuboid_m(Vec3::new(fx - 0.02, wy0, wz1 - bar), Vec3::new(fx + 0.02, wy1, wz1));
    fr.cuboid_m(Vec3::new(fx - 0.015, wy0, (wz0 + wz1) * 0.5 - 0.015), Vec3::new(fx + 0.015, wy1, (wz0 + wz1) * 0.5 + 0.015));
    fr.cuboid_m(Vec3::new(fx - 0.015, (wy0 + wy1) * 0.5 - 0.015, wz0), Vec3::new(fx + 0.015, (wy0 + wy1) * 0.5 + 0.015, wz1));
    let fr = w.mesh(fr.build())?;
    w.put(fr, frame_mat, Affine3A::IDENTITY, "window frame");

    let gray = w.mat(Material::plastic(Vec3::new(0.35, 0.36, 0.36), 0.45).with_finish(dust(0.7)));
    let mut el = MeshBuilder::new();
    el.rounded_box(Vec3::new(0.075, 0.12, 0.045), 0.006, 2, at(Vec3::new(1.08, 1.06, 0.0225)));
    el.add(&cyl(0.01, 1.42, 16), at(Vec3::new(1.08, 1.12 + 0.71, 0.012)));
    let el = w.mesh(el.build())?;
    w.put(el, gray, Affine3A::IDENTITY, "outlet box");
    let mut sockets = MeshBuilder::new();
    for dy in [-0.025, 0.025] {
        sockets.rounded_box(Vec3::new(0.035, 0.03, 0.004), 0.004, 2, at(Vec3::new(1.08, 1.06 + dy, 0.046)));
    }
    let sockets = w.mesh(sockets.build())?;
    let socket_mat = w.mat(Material::plastic(Vec3::new(0.7, 0.68, 0.62), 0.4));
    w.put(sockets, socket_mat, Affine3A::IDENTITY, "outlet");
    let _ = m;
    Ok(())
}

fn bench(w: &mut W, m: &M) -> rrender::Result<()> {
    let bb = butcher_block();
    let (c, a, n) = w.add_pbr(bb)?;
    let grime = w.grime("SurfaceImperfections003", 0.7, 0.35);
    let prints = w.prints("Smear001", 0.6);
    let top_mat = w.mat(
        textured(Material::plastic(Vec3::ONE, 1.0), (c, a, n))
            .with_finish(grime)
            .with_finish(FinishLayer { color: Some(Vec3::new(0.5, 0.38, 0.25)), ..dust(0.25).scale(0.02) })
            .with_finish(prints)
            .with_finish(FinishLayer::scratches(0.25).scale(0.015)),
    );
    let mut slab = rounded_box(Vec3::new(2.0, 0.07, 0.7), 0.006, 3);
    for k in 0..slab.positions.len() {
        let (p, nn) = (slab.positions[k], slab.normals[k]);
        slab.uvs[k] = if nn.y.abs() > 0.5 {
            Vec2::new((p.x + 1.0) * 0.5, p.z + 0.35)
        } else if nn.z.abs() >= nn.x.abs() {
            Vec2::new((p.x + 1.0) * 0.5, 0.724 + (p.y + 0.035) * 0.5)
        } else {
            Vec2::new(0.3 + (p.y + 0.035), (p.z + 0.35) * 1.0)
        };
    }
    let slab = w.mesh(slab)?;
    w.put(slab, top_mat, at(Vec3::new(0.0, TOP - 0.035, 0.38)), "bench top");

    let mut frame = MeshBuilder::new();
    let leg_h = TOP - 0.07;
    for (x, z) in [(-0.92, 0.1), (0.92, 0.1), (-0.92, 0.66), (0.92, 0.66)] {
        let mut leg = rounded_box(Vec3::new(0.09, leg_h, 0.09), 0.006, 2);
        wood_uv(&mut leg, 1, Vec2::new(x, z));
        frame.add(&leg, at(Vec3::new(x, leg_h * 0.5, z)));
    }
    for z in [0.0925, 0.6675] {
        frame.add(&board(Vec3::new(1.75, 0.12, 0.025), 0.003, z), at(Vec3::new(0.0, leg_h - 0.06, z)));
        frame.add(&board(Vec3::new(1.75, 0.07, 0.025), 0.003, z + 1.0), at(Vec3::new(0.0, 0.14, z)));
    }
    for x in [-0.92, 0.92] {
        let mut side = rounded_box(Vec3::new(0.025, 0.12, 0.47), 0.003, 2);
        wood_uv(&mut side, 2, Vec2::splat(x));
        frame.add(&side, at(Vec3::new(x, leg_h - 0.06, 0.38)));
    }
    let frame = w.mesh(frame.build())?;
    w.put(frame, m.pine_dark, Affine3A::IDENTITY, "bench frame");
    let shelf = w.mesh(board(Vec3::new(1.75, 0.018, 0.55), 0.002, 3.0))?;
    w.put(shelf, m.pine_dark, at(Vec3::new(0.0, 0.184, 0.38)), "bench shelf");
    let toolbox_mat =
        w.mat(Material::plastic(Vec3::new(0.5, 0.05, 0.03), 0.4).clearcoat(0.6, 0.15).with_finish(paint_chips()).with_finish(dust(0.8)));
    let tb = w.mesh(rounded_box(Vec3::new(0.48, 0.2, 0.22), 0.012, 3))?;
    w.put(tb, toolbox_mat, xf(Vec3::new(-0.45, 0.193 + 0.1, 0.36), Quat::from_rotation_y(0.08)), "toolbox");
    let can = w.mesh(lathe(
        &[
            Vec2::new(0.0, 0.0),
            Vec2::new(0.083, 0.0),
            Vec2::new(0.085, 0.004),
            Vec2::new(0.085, 0.185),
            Vec2::new(0.082, 0.19),
            Vec2::new(0.0, 0.19),
        ],
        48,
    ))?;
    for (k, (x, z, col)) in [(0.35, 0.3, Vec3::new(0.7, 0.68, 0.6)), (0.55, 0.42, Vec3::new(0.1, 0.25, 0.45))].into_iter().enumerate() {
        let can_mat = w.mat(Material::metal(col, 0.35).with_finish(dust(0.9)).with_finish(paint_chips()));
        w.put(can, can_mat, at(Vec3::new(x, 0.193, z)), &format!("paint can {k}"));
    }
    Ok(())
}

fn hole(i: u32, j: u32) -> Vec3 {
    Vec3::new(BOARD_X0 + (i as f32 + 0.5) * PITCH, BOARD_Y0 + (j as f32 + 0.5) * PITCH, BOARD_Z)
}

fn hang_point(i: u32, j: u32, s: f32) -> Vec3 {
    hole(i, j) + Vec3::new(0.0, HOOK_TILT.sin() * s + WIRE, HOOK_TILT.cos() * s)
}

fn hook_mesh(len: f32, tip: f32) -> Mesh {
    let mut p =
        vec![Vec3::new(0.0, 0.024, -0.012), Vec3::new(0.0, 0.006, -0.012), Vec3::new(0.0, 0.001, -0.009), Vec3::new(0.0, 0.0, -0.005)];
    let d = Vec3::new(0.0, HOOK_TILT.sin(), HOOK_TILT.cos());
    for k in 0..=6 {
        p.push(d * (len * k as f32 / 6.0));
    }
    if tip > 0.0 {
        let e = d * len;
        p.push(e + Vec3::new(0.0, 0.003, 0.003));
        p.push(e + Vec3::new(0.0, tip * 0.6, 0.0045));
        p.push(e + Vec3::new(0.0, tip, 0.0045));
    }
    let r = WIRE;
    sweep(&p, &circ(10), |_| Vec2::splat(r), Vec3::X, true)
}

fn add_hook(w: &mut W, m: &M, i: u32, j: u32, len: f32, tip: f32) -> rrender::Result<()> {
    let h = w.mesh(hook_mesh(len, tip))?;
    w.put(h, m.zinc, at(hole(i, j)), "pegboard hook");
    Ok(())
}

fn pegboard(w: &mut W, m: &M) -> rrender::Result<()> {
    let tex = pegboard_texture();
    let (c, a, n) = w.add_pbr(tex)?;
    let grime = w.grime("SurfaceImperfections019", 0.5, 0.5);
    let mat = w.mat(
        textured(Material { alpha_mode: AlphaMode::Mask(0.5), ..Material::plastic(Vec3::ONE, 1.0) }, (c, a, n))
            .with_finish(grime)
            .with_finish(dust(0.5)),
    );
    let (x1, y1) = (BOARD_X0 + BOARD_COLS as f32 * PITCH, BOARD_Y0 + BOARD_ROWS as f32 * PITCH);
    let uv = |p: Vec3| Vec2::new((p.x - BOARD_X0) / (x1 - BOARD_X0), (y1 - p.y) / (y1 - BOARD_Y0));
    let mut mb = MeshBuilder::new();
    for (z, nz) in [(BOARD_Z, 1.0f32), (BOARD_Z - 0.005, -1.0)] {
        let pts = [Vec3::new(BOARD_X0, BOARD_Y0, z), Vec3::new(x1, BOARD_Y0, z), Vec3::new(x1, y1, z), Vec3::new(BOARD_X0, y1, z)];
        let mut q = Mesh {
            positions: pts.to_vec(),
            normals: vec![Vec3::Z * nz; 4],
            uvs: pts.iter().map(|&p| uv(p)).collect(),
            indices: vec![0, 1, 2, 0, 2, 3],
            ..Default::default()
        };
        wind_to_normals(&mut q);
        mb.add(&q, Affine3A::IDENTITY);
    }
    let mut screws = MeshBuilder::new();
    let washer = ring_plate(&mesh::circle(0.008, 32), &mesh::circle(0.0025, 16), 0.0012);
    let head = lathe(&[(0.0, 0.0), (0.0048, 0.0), (0.0048, 0.0015), (0.0035, 0.0032), (0.0, 0.0034)].map(|(a, b)| Vec2::new(a, b)), 24);
    for y in [BOARD_Y0 + 0.03, (BOARD_Y0 + y1) * 0.5, y1 - 0.03] {
        for x in [BOARD_X0 + 0.03, -0.3, 0.32, x1 - 0.03] {
            let p = Vec3::new(x + (y * 37.0).sin() * 0.003, y + (x * 23.0).cos() * 0.002, BOARD_Z);
            screws.add(&washer, at(p + Vec3::new(0.0, 0.0, 0.0006)));
            screws.add(&head, xf(p + Vec3::new(0.0, 0.0, 0.0012), Quat::from_rotation_x(FRAC_PI_2)));
        }
    }
    let screws = w.mesh(screws.build())?;
    w.put(screws, m.zinc, Affine3A::IDENTITY, "pegboard screws");
    let board_mesh = w.mesh(mb.build())?;
    w.put(board_mesh, mat, Affine3A::IDENTITY, "pegboard");
    let mut bat = MeshBuilder::new();
    for y in [BOARD_Y0 + 0.03, (BOARD_Y0 + y1) * 0.5, y1 - 0.03] {
        bat.add(&board(Vec3::new(x1 - BOARD_X0 - 0.04, 0.04, 0.02), 0.002, y), at(Vec3::new(0.0, y, 0.01)));
    }
    let bat = w.mesh(bat.build())?;
    w.put(bat, m.pine_dark, Affine3A::IDENTITY, "pegboard battens");
    let mut trim = MeshBuilder::new();
    let (t, tin) = (0.04, 0.0085);
    let tz = Vec3::new(0.0, 0.0, 0.017);
    trim.add(
        &board(Vec3::new(x1 - BOARD_X0 + 2.0 * (t - tin), t, 0.034), 0.004, 1.0),
        at(Vec3::new(0.0, BOARD_Y0 - t * 0.5 + tin, 0.0) + tz),
    );
    trim.add(&board(Vec3::new(x1 - BOARD_X0 + 2.0 * (t - tin), t, 0.034), 0.004, 2.0), at(Vec3::new(0.0, y1 + t * 0.5 - tin, 0.0) + tz));
    let mut side = rounded_box(Vec3::new(t, y1 - BOARD_Y0 - 2.0 * tin, 0.034), 0.004, 2);
    wood_uv(&mut side, 1, Vec2::ZERO);
    trim.add(&side, at(Vec3::new(BOARD_X0 - t * 0.5 + tin, (BOARD_Y0 + y1) * 0.5, 0.0) + tz));
    trim.add(&side, at(Vec3::new(x1 + t * 0.5 - tin, (BOARD_Y0 + y1) * 0.5, 0.0) + tz));
    let trim = w.mesh(trim.build())?;
    w.put(trim, m.pine, Affine3A::IDENTITY, "pegboard trim");
    for (i, j, len) in [(24, 12, 0.06), (14, 6, 0.07), (69, 23, 0.05), (3, 13, 0.05), (37, 33, 0.05), (66, 4, 0.04)] {
        add_hook(w, m, i, j, len, 0.012)?;
    }
    Ok(())
}

fn saw_parts(w: &mut W, m: &M) -> rrender::Result<(Parts, Vec2)> {
    let mut blade = vec![Vec2::new(-0.01, 0.118), Vec2::new(0.5, 0.078), Vec2::new(0.5, 0.004)];
    let pitch = 0.0042;
    let mut x = 0.5 - pitch * 0.5;
    while x > 0.0 {
        blade.push(Vec2::new(x, 0.0));
        blade.push(Vec2::new(x - pitch * 0.5, 0.0035));
        x -= pitch;
    }
    blade.push(Vec2::new(-0.01, 0.0035));
    let mut b = MeshBuilder::new();
    b.add(&plate(&blade, 0.0009), Affine3A::IDENTITY);
    let hole_c = Vec2::new(-0.075, 0.068);
    let corners = [
        (0.02, 0.0),
        (-0.03, -0.015),
        (-0.06, 0.0),
        (-0.1, 0.02),
        (-0.13, 0.03),
        (-0.14, 0.06),
        (-0.125, 0.1),
        (-0.1, 0.13),
        (-0.075, 0.12),
        (-0.05, 0.135),
        (-0.02, 0.13),
        (0.02, 0.12),
    ];
    let mut loop3: Vec<Vec3> = corners.iter().map(|&(x, y)| Vec3::new(x, y, 0.0)).collect();
    loop3.push(loop3[0]);
    let mut smooth = spline(&loop3, 4);
    smooth.pop();
    let outer: Vec<Vec2> = smooth.iter().map(|p| p.truncate() - hole_c).collect();
    let inner: Vec<Vec2> =
        (0..40).map(|k| Vec2::from_angle(0.6).rotate(Vec2::from_angle(TAU * k as f32 / 40.0) * Vec2::new(0.036, 0.016))).collect();
    let mut hdl = ring_plate(&outer, &inner, 0.022);
    wood_uv(&mut hdl, 0, Vec2::ZERO);
    let mut hb = MeshBuilder::new();
    hb.add(&hdl, at(hole_c.extend(0.0)));
    let mut br = MeshBuilder::new();
    let mut slots = MeshBuilder::new();
    for (k, p) in [Vec2::new(0.005, 0.03), Vec2::new(0.0, 0.1), Vec2::new(-0.035, 0.115)].into_iter().enumerate() {
        br.add(&cyl(0.0068, 0.0248, 24), xf(p.extend(0.0), Quat::from_rotation_x(FRAC_PI_2)));
        let q = Quat::from_rotation_z(0.7 * k as f32 + 0.3);
        slots.add(&cuboid(Vec3::new(0.0095, 0.0012, 0.0008)), xf(p.extend(0.0124), q));
    }
    let hole_world: Vec<Vec2> = inner.iter().map(|p| *p + hole_c).collect();
    let rest = hole_world.iter().copied().max_by(|a, b| a.y.total_cmp(&b.y)).unwrap_or(Vec2::ZERO);
    let tex = saw_blade_texture();
    let (bc, ba, bn) = w.add_pbr(tex)?;
    let saw_steel =
        w.mat(textured(Material::metal(Vec3::new(0.72, 0.72, 0.73), 1.0), (bc, ba, bn)).uv_scale(Vec2::new(1.0 / 0.52, 1.0 / 0.13)));
    let beech =
        w.mat(Material { clearcoat: 0.8, clearcoat_roughness: 0.2, ..w.s.material(m.hickory).clone() }.tint(Vec3::new(0.62, 0.34, 0.2)));
    let _ = hole_world;
    Ok((w.parts(vec![(b, saw_steel), (hb, beech), (br, m.brass), (slots, m.black_oxide)])?, rest))
}

fn saw_blade_texture() -> Pbr {
    pbr(1024, 256, 1.0, |u, v| {
        let (x, y) = (u * 0.52, (1.0 - v) * 0.13);
        let p = Vec2::new(x, y);
        let streak = noise2(Vec2::new(x * 6.0, y * 2500.0), 1) * 0.6 + noise2(Vec2::new(x * 30.0, y * 9000.0), 2) * 0.4;
        let mut c = Vec3::splat(0.92 + 0.08 * streak);
        let mut rough = 0.1 + 0.06 * streak;
        let e = Vec2::new((x - 0.12) / 0.05, (y - 0.07) / 0.022);
        let ring = (e.length() - 1.0).abs() < 0.08;
        let text = e.length() < 0.8 && e.y.abs() < 0.3 && (e.x * 6.0).fract() < 0.7 && hash((e.x * 6.0) as i32, 0, 3) > 0.2;
        let rule = (x - 0.12).abs() < 0.06 && (y - 0.042).abs() < 0.0012;
        if ring || text || rule {
            c *= 0.75;
            rough = 0.45;
        }
        let rust = smooth(
            0.55,
            0.75,
            noise2(p * 600.0, 4) * (1.0 - smooth(0.004, 0.02, y)) + 0.25 * fbm2(p * 80.0, 3, 5) * (1.0 - smooth(0.0, 0.05, y)),
        );
        c = c.lerp(Vec3::new(0.35, 0.14, 0.05), rust);
        rough = rough * (1.0 - rust) + 0.85 * rust;
        (c, rough, streak * 0.4 - rust * 0.5)
    })
    .with_metallic(
        |u, v| {
            let (x, y) = (u * 0.52, (1.0 - v) * 0.13);
            let p = Vec2::new(x, y);
            let rust = smooth(
                0.55,
                0.75,
                noise2(p * 600.0, 4) * (1.0 - smooth(0.004, 0.02, y)) + 0.25 * fbm2(p * 80.0, 3, 5) * (1.0 - smooth(0.0, 0.05, y)),
            );
            1.0 - rust
        },
        1024,
        256,
    )
}

fn saw(w: &mut W, m: &M) -> rrender::Result<()> {
    let (parts, mut rest) = saw_parts(w, m)?;
    let hole: Vec<Vec2> = (0..40)
        .map(|k| Vec2::from_angle(0.6).rotate(Vec2::from_angle(TAU * k as f32 / 40.0) * Vec2::new(0.036, 0.016)) + Vec2::new(-0.075, 0.068))
        .collect();
    let mut q = Quat::IDENTITY;
    for _ in 0..3 {
        let to_cg = Vec2::new(0.16, 0.055) - rest;
        q = Quat::from_rotation_z(-FRAC_PI_2 - to_cg.y.atan2(to_cg.x) + 0.03);
        rest = hole.iter().copied().max_by(|a, b| (q * a.extend(0.0)).y.total_cmp(&(q * b.extend(0.0)).y)).unwrap_or(rest);
    }
    let (i, j) = (5, 27);
    add_hook(w, m, i, j, 0.07, 0.014)?;
    let p = hang_point(i, j, 0.035);
    let t = p - q * rest.extend(0.0);
    w.put_parts(&parts, xf(t, q), "hand saw");
    Ok(())
}

fn hammer_parts(w: &mut W, m: &M, claw: bool) -> rrender::Result<(Parts, Mesh)> {
    let mut head = MeshBuilder::new();
    let face: Vec<Vec2> =
        [(0.0, 0.012), (0.0105, 0.012), (0.0105, 0.045), (0.0135, 0.055), (0.0148, 0.06), (0.0148, 0.0735), (0.013, 0.0757), (0.0, 0.0757)]
            .iter()
            .map(|&(r, d)| Vec2::new(r, d))
            .collect();
    head.lathe_m(&face, 40, Affine3A::from_rotation_z(FRAC_PI_2));
    head.rounded_box(Vec3::new(0.036, 0.04, 0.026), 0.004, 3, Affine3A::IDENTITY);
    if claw {
        for side in [-1.0f32, 1.0] {
            let path: Vec<Vec3> = (0..=16)
                .map(|k| {
                    let t = k as f32 / 16.0;
                    Vec3::new(0.012 + 0.085 * t, 0.009 - 0.048 * t * t, side * (0.0035 + 0.0035 * t))
                })
                .collect();
            let sec = rrect(Vec2::new(1.0, 1.0), 0.3);
            head.add(
                &sweep(&path, &sec, |t| Vec2::new(0.008 * (1.0 - 0.55 * t), 0.024 * (1.0 - t) + 0.005), Vec3::Z, true),
                Affine3A::IDENTITY,
            );
        }
    } else {
        let peen: Vec<Vec2> = [(0.0, 0.012), (0.0095, 0.012), (0.009, 0.04), (0.0, 0.04)].iter().map(|&(r, d)| Vec2::new(r, d)).collect();
        head.lathe_m(&peen, 32, Affine3A::from_rotation_z(-FRAC_PI_2));
        head.add(&sphere(0.0155, 32, 16), at(Vec3::new(0.052, 0.0, 0.0)));
    }
    let head_mesh = head.build();
    let mut hb = MeshBuilder::new();
    hb.add(&head_mesh, Affine3A::IDENTITY);
    let len = if claw { 0.33 } else { 0.3 };
    let path: Vec<Vec3> = (0..=24).map(|k| Vec3::new(0.0, 0.021 - len * k as f32 / 24.0, 0.0)).collect();
    let prof = move |t: f32| {
        let d = t * len;
        if d < 0.04 {
            Vec2::new(0.0088, 0.0115)
        } else {
            let g = smooth(0.04, 0.09, d);
            let flare = smooth(len - 0.05, len, d);
            Vec2::new(0.0088 + 0.0035 * g + 0.0015 * flare, 0.0115 + 0.0035 * g + 0.004 * flare - 0.0015 * smooth(0.1, 0.2, d))
        }
    };
    let handle = sweep(&path, &circ(28), prof, Vec3::Z, true);
    let mut hd = MeshBuilder::new();
    hd.add(&handle, Affine3A::IDENTITY);
    let mut grip = MeshBuilder::new();
    if !claw {
        let gpath: Vec<Vec3> = (0..=16).map(|k| Vec3::new(0.0, 0.021 - len + 0.13 * k as f32 / 16.0 - 0.002, 0.0)).collect();
        grip.add(
            &sweep(&gpath, &circ(28), move |t| prof(1.0 - 0.43 * (1.0 - t) - 0.0) * 1.0 + Vec2::splat(0.0018), Vec3::Z, true),
            Affine3A::IDENTITY,
        );
    }
    let paint = w.mat(Material::plastic(Vec3::new(0.02, 0.02, 0.025), 0.35).clearcoat(0.6, 0.2).with_finish(paint_chips()));
    let head_mat = if claw { m.forged } else { paint };
    let parts = w.parts(vec![(hb, head_mat), (hd, m.hickory), (grip, m.rubber)])?;
    Ok((parts, head_mesh))
}

fn hammers(w: &mut W, m: &M) -> rrender::Result<()> {
    let (i, j) = HAMMER_HOLES[2];
    add_hook(w, m, i, j, 0.055, 0.01)?;
    add_hook(w, m, i + 2, j, 0.055, 0.01)?;
    for (claw, (i, j), sway) in [(true, HAMMER_HOLES[0], 0.06f32), (false, HAMMER_HOLES[1], -0.09)] {
        let (parts, head) = hammer_parts(w, m, claw)?;
        let s = 0.028;
        let (a, b) = (hang_point(i, j, s), hang_point(i + 2, j, s));
        add_hook(w, m, i, j, 0.055, 0.01)?;
        add_hook(w, m, i + 2, j, 0.055, 0.01)?;
        let cx = (a.x + b.x) * 0.5;
        let q = Quat::from_rotation_z(sway);
        let contact = |x: f32| {
            head.positions
                .iter()
                .map(|&p| q * p)
                .filter(|p| (p.x - x).abs() < 0.016 && p.z.abs() < 0.016)
                .map(|p| p.y)
                .fold(f32::INFINITY, f32::min)
        };
        let lift = [a.x - cx, b.x - cx].map(|x| -contact(x)).into_iter().filter(|v| v.is_finite()).fold(f32::NEG_INFINITY, f32::max);
        let t = Vec3::new(cx, a.y + lift, a.z);
        w.put_parts(&parts, xf(t, q), if claw { "claw hammer" } else { "ball-peen hammer" });
    }
    Ok(())
}

fn wrench_mesh() -> (Mesh, f32) {
    let mut b = MeshBuilder::new();
    let outer = mesh::circle(0.0112, 48);
    let star = |a: f32| {
        let k = (a / (TAU / 24.0)).rem_euclid(2.0);
        let t = if k < 1.0 { k } else { 2.0 - k };
        0.0068 + 0.0009 * t
    };
    let inner: Vec<Vec2> = (0..48).map(|k| Vec2::from_angle(TAU * k as f32 / 48.0) * star(TAU * k as f32 / 48.0)).collect();
    b.add(&ring_plate(&outer, &inner, 0.0072), Affine3A::IDENTITY);
    let path: Vec<Vec3> = (0..=10).map(|k| Vec3::new(0.0, -0.009 - 0.15 * k as f32 / 10.0, 0.0)).collect();
    b.add(
        &sweep(&path, &rrect(Vec2::ONE, 0.25), |t| Vec2::new(0.0115 - 0.0015 * t, 0.0048 + 0.001 * (1.0 - t)), Vec3::X, true),
        Affine3A::IDENTITY,
    );
    let (r, half, depth) = (0.0145f32, 0.0066f32, 0.004f32);
    let dir = Vec2::from_angle(-FRAC_PI_2 + 0.26);
    let perp = Vec2::new(-dir.y, dir.x);
    let mut outline = Vec::new();
    let a0 = (half / r).asin();
    let base = dir.y.atan2(dir.x);
    for k in 0..=40 {
        let a = base + a0 + (TAU - 2.0 * a0) * k as f32 / 40.0;
        outline.push(Vec2::from_angle(a) * r);
    }
    let bottom = -dir * depth;
    outline.push(bottom - perp * half + dir * 0.0005);
    for k in 1..8 {
        let a = PI * k as f32 / 8.0;
        outline.push(bottom - dir * (half * a.sin() * 0.6) - perp * (half * a.cos()));
    }
    outline.push(bottom + perp * half + dir * 0.0005);
    let center = Vec3::new(0.0, -0.172, 0.0);
    b.add(&plate(&outline, 0.0058), at(center));
    (b.build(), star(FRAC_PI_2))
}

fn wrenches(w: &mut W, m: &M) -> rrender::Result<()> {
    let (mesh, inner_top) = wrench_mesh();
    let mesh = w.mesh(mesh)?;
    let mut hooks = vec![WRENCH_13_HOLE, WRENCH_10_HOME];
    add_hook(w, m, WRENCH_13_HOLE.0, WRENCH_13_HOLE.1, 0.045, 0.01)?;
    add_hook(w, m, WRENCH_10_HOME.0, WRENCH_10_HOME.1, 0.045, 0.01)?;
    for (k, &(size, i, j, along)) in WRENCH_SET.iter().enumerate() {
        let s = size / 13.0;
        if !hooks.contains(&(i, j)) {
            add_hook(w, m, i, j, 0.045, 0.01)?;
            hooks.push((i, j));
        }
        let p = hang_point(i, j, along);
        let swing = if size == 17.0 { -0.3 } else { w.j(0.15) };
        let q = Quat::from_rotation_z(swing) * Quat::from_rotation_y(w.j(0.15));
        let t = p - Vec3::new(0.0, inner_top * s, 0.0);
        let mat = if k == 5 { m.steel } else { m.chrome };
        w.put(mesh, mat, xfs(t, q, s), &format!("combination wrench {size} mm"));
    }
    let q = Quat::from_rotation_y(0.4) * Quat::from_rotation_x(-FRAC_PI_2);
    w.put(mesh, m.chrome, xf(Vec3::new(0.76, TOP + 0.022 + 0.0036, 0.665), q), "combination wrench 13 mm");
    let q = Quat::from_rotation_y(2.3) * Quat::from_rotation_x(FRAC_PI_2);
    w.put(mesh, m.steel, xfs(Vec3::new(-0.2, TOP + 0.0036 * 0.77, 0.62), q, 10.0 / 13.0), "combination wrench 10 mm");
    Ok(())
}

fn level_and_clamps(w: &mut W, m: &M) -> rrender::Result<()> {
    let (len, hgt, th) = (0.6, 0.056, 0.026);
    let mut body = MeshBuilder::new();
    body.rounded_box(Vec3::new(len - 0.03, hgt, th), 0.002, 2, Affine3A::IDENTITY);
    let mut caps = MeshBuilder::new();
    for s in [-1.0f32, 1.0] {
        caps.rounded_box(Vec3::new(0.02, hgt + 0.004, th + 0.004), 0.004, 3, at(Vec3::new(s * (len * 0.5 - 0.012), 0.0, 0.0)));
    }
    let mut vials = MeshBuilder::new();
    let mut frames = MeshBuilder::new();
    for x in [-0.2f32, 0.0, 0.2] {
        vials.add(&cyl(0.0055, 0.04, 24), xf(Vec3::new(x, 0.0, th * 0.5 - 0.004), Quat::from_rotation_z(FRAC_PI_2)));
        frames.rounded_box(Vec3::new(0.056, 0.024, 0.004), 0.002, 2, at(Vec3::new(x, 0.0, th * 0.5 + 0.0)));
    }
    let alu = w.mat(Material::metal(Vec3::new(0.8, 0.8, 0.82), 0.35).with_finish(FinishLayer::scratches(0.8)).with_finish(dust(0.6)));
    let yellow = w.mat(Material::plastic(Vec3::new(0.7, 0.45, 0.02), 0.4).with_finish(dust(0.5)));
    let vial = w.mat(Material::glass(1.45).absorption(Vec3::new(0.5, 0.9, 0.2), 0.01));
    let parts = w.parts(vec![(body, alu), (caps, yellow), (vials, vial), (frames, m.black_plastic)])?;
    let (a, b) = (27u32, 45u32);
    add_hook(w, m, a, 28, 0.05, 0.01)?;
    add_hook(w, m, b, 28, 0.05, 0.01)?;
    let p = (hang_point(a, 28, 0.025) + hang_point(b, 28, 0.025)) * 0.5;
    w.put_parts(&parts, at(p + Vec3::new(0.01, hgt * 0.5 + 0.002, 0.0)), "spirit level");

    let (i, j) = (63u32, 27u32);
    add_hook(w, m, i, j, 0.075, 0.012)?;
    for (k, size) in [1.0f32, 0.8, 0.62].into_iter().enumerate() {
        let (wd, ht) = (0.06 * size, 0.075 * size);
        let c = spline(
            &[
                Vec3::new(wd, ht * 0.5, 0.0),
                Vec3::new(0.0, ht * 0.5, 0.0),
                Vec3::new(-0.012 * size, 0.0, 0.0),
                Vec3::new(0.0, -ht * 0.5, 0.0),
                Vec3::new(wd, -ht * 0.5, 0.0),
            ],
            6,
        );
        let mut frame = MeshBuilder::new();
        frame.add(&sweep(&c, &rrect(Vec2::ONE, 0.3), |_| Vec2::new(0.012 * size, 0.009 * size), Vec3::Z, true), Affine3A::IDENTITY);
        frame.add(&cyl(0.009 * size, 0.012 * size, 16), at(Vec3::new(wd, -ht * 0.5, 0.0)));
        let mut screw = MeshBuilder::new();
        let screw_top = ht * 0.5 - 0.012 * size - w.r(0.0, 0.03) * size;
        screw.add(
            &cyl(0.0045 * size, screw_top + ht * 0.5 + 0.035 * size, 16),
            at(Vec3::new(wd, (screw_top - ht * 0.5 - 0.035 * size) * 0.5, 0.0)),
        );
        screw.add(&cyl(0.009 * size, 0.004, 20), at(Vec3::new(wd, screw_top, 0.0)));
        let ty = -ht * 0.5 - 0.03 * size;
        screw.add(&cyl(0.003 * size, 0.07 * size, 12), xf(Vec3::new(wd, ty, w.j(0.02) * size), Quat::from_rotation_x(FRAC_PI_2)));
        let paint = w.mat(
            Material::plastic([Vec3::new(0.02, 0.02, 0.02), Vec3::new(0.08, 0.1, 0.3), Vec3::new(0.45, 0.04, 0.02)][k], 0.4)
                .with_finish(paint_chips())
                .with_finish(dust(0.5)),
        );
        let parts = w.parts(vec![(frame, paint), (screw, m.zinc)])?;
        let tilt = -0.35 + w.j(0.08);
        let q = Quat::from_rotation_z(tilt);
        let contact = Vec3::new(wd * 0.45, ht * 0.5 - 0.0045 * size, 0.0);
        let p = hang_point(i, j, 0.016 + 0.021 * k as f32);
        w.put_parts(&parts, xf(p - q * contact, q), "C-clamp");
    }
    Ok(())
}

fn rope_and_square(w: &mut W, m: &M) -> rrender::Result<()> {
    let (i, j) = (21u32, 10u32);
    add_hook(w, m, i, j, 0.07, 0.012)?;
    let top = hang_point(i, j, 0.035);
    let r = 0.0052;
    let mut path = Vec::new();
    let loops = 10;
    for l in 0..loops {
        let (rx, ry) = (w.r(0.055, 0.07), w.r(0.1, 0.12));
        let z = -0.015 + 0.03 * l as f32 / (loops - 1) as f32;
        let sway = w.j(0.06);
        for k in 0..40 {
            let a = TAU * k as f32 / 40.0;
            let q = Quat::from_rotation_z(sway);
            let p = q * Vec3::new(rx * a.sin(), -ry * (1.0 - a.cos()), 0.0);
            path.push(top + p + Vec3::new(0.0, -r, z + 0.003 * (a * 2.0).sin()));
        }
    }
    path.push(path[0] + Vec3::new(0.0, -0.002, -0.002));
    let tail = *path.last().unwrap();
    for k in 1..8 {
        path.push(tail + Vec3::new(0.01 * k as f32, -0.03 * k as f32, 0.004 * k as f32));
    }
    let rope = spline(&path, 2);
    let mesh = w.mesh(sweep(&rope, &circ(10), |_| Vec2::splat(r), Vec3::Z, true))?;
    let rope_mat = w.mat(Material::plastic(Vec3::new(0.12, 0.25, 0.1), 0.8).with_finish(dust(0.4)));
    w.put(mesh, rope_mat, Affine3A::IDENTITY, "rope coil");

    let (i, j) = (45u32, 12u32);
    add_hook(w, m, i, j, 0.04, 0.01)?;
    let mut blade = MeshBuilder::new();
    let outer = rrect(Vec2::new(0.032, 0.25), 0.002);
    let hole_pts = mesh::circle(0.0045, 20);
    blade.add(&ring_plate(&rrect(Vec2::new(0.032, 0.03), 0.002), &hole_pts, 0.0012), at(Vec3::new(0.0, -0.015, 0.0)));
    blade.add(&plate(&outer.iter().map(|p| *p + Vec2::new(0.0, -0.155)).collect::<Vec<_>>(), 0.0012), Affine3A::IDENTITY);
    let mut stock = MeshBuilder::new();
    stock.rounded_box(Vec3::new(0.12, 0.03, 0.016), 0.003, 2, at(Vec3::new(0.044, -0.265, 0.0)));
    let mut rivets = MeshBuilder::new();
    for x in [0.02, 0.06, 0.09] {
        rivets.add(&cyl(0.003, 0.0165, 12), xf(Vec3::new(x, -0.265, 0.0), Quat::from_rotation_x(FRAC_PI_2)));
    }
    let rosewood =
        w.mat(Material { clearcoat: 0.8, clearcoat_roughness: 0.15, ..w.s.material(m.hickory).clone() }.tint(Vec3::new(0.35, 0.15, 0.08)));
    let parts = w.parts(vec![(blade, m.steel), (stock, rosewood), (rivets, m.brass)])?;
    let p = hang_point(i, j, 0.02);
    let q = Quat::from_rotation_z(0.06);
    w.put_parts(&parts, xf(p - q * Vec3::new(0.0, -0.015 + 0.0045, 0.0), q), "try square");
    Ok(())
}

fn hacksaw_and_note(w: &mut W, m: &M) -> rrender::Result<()> {
    let frame_path = spline(
        &[
            Vec3::new(0.33, 0.004, 0.0),
            Vec3::new(0.335, 0.09, 0.0),
            Vec3::new(0.3, 0.105, 0.0),
            Vec3::new(0.02, 0.105, 0.0),
            Vec3::new(-0.015, 0.08, 0.0),
            Vec3::new(-0.02, 0.0, 0.0),
        ],
        8,
    );
    let mut frame = MeshBuilder::new();
    frame.add(&sweep(&frame_path, &rrect(Vec2::ONE, 0.3), |_| Vec2::new(0.008, 0.018), Vec3::Z, true), Affine3A::IDENTITY);
    let mut blade = MeshBuilder::new();
    let mut outline = vec![Vec2::new(-0.012, 0.022), Vec2::new(0.335, 0.022)];
    let mut x = 0.335;
    while x > -0.012 {
        outline.push(Vec2::new(x, 0.01));
        outline.push(Vec2::new(x - 0.0009, 0.0115));
        x -= 0.0018;
    }
    blade.add(&plate(&outline, 0.0006), Affine3A::IDENTITY);
    let mut grip = MeshBuilder::new();
    grip.rounded_box(Vec3::new(0.032, 0.11, 0.026), 0.01, 3, xf(Vec3::new(-0.045, 0.0, 0.0), Quat::from_rotation_z(-0.35)));
    let mut nut = MeshBuilder::new();
    nut.add(&cyl(0.006, 0.02, 12), xf(Vec3::new(0.345, 0.016, 0.0), Quat::from_rotation_z(FRAC_PI_2)));
    nut.rounded_box(Vec3::new(0.004, 0.03, 0.01), 0.002, 1, at(Vec3::new(0.356, 0.016, 0.0)));
    let blue =
        w.mat(Material::plastic(Vec3::new(0.04, 0.1, 0.35), 0.35).clearcoat(0.5, 0.2).with_finish(paint_chips()).with_finish(dust(0.5)));
    let blade_mat = w.mat(Material::metal(Vec3::new(0.5, 0.5, 0.55), 0.3).with_finish(FinishLayer::scratches(0.5)));
    let parts = w.parts(vec![(frame, blue), (blade, blade_mat), (grip, m.rubber), (nut, m.zinc)])?;
    let (i, j) = (55u32, 6u32);
    add_hook(w, m, i, j, 0.05, 0.012)?;
    let rest = Vec3::new(0.17, 0.105 - 0.004, 0.0);
    let q = Quat::from_rotation_z(0.05);
    w.put_parts(&parts, xf(hang_point(i, j, 0.025) - q * rest, q), "hacksaw");

    let tex = w.s.add_texture(page_texture(9))?;
    let smear = w.grime("Smear005", 0.5, 0.15);
    let paper = w.mat(Material::plastic(Vec3::new(0.95, 0.95, 0.9), 0.85).base_texture(tex).with_finish(smear));
    let (pw, ph) = (0.148, 0.21);
    let mut sheet =
        mesh::heightfield(Vec2::new(pw, ph), [16, 24], |x, z| 0.004 * (x / (pw * 0.5)).powi(2) + 0.003 * (z / ph + 0.5).powi(2));
    for k in 0..sheet.positions.len() {
        let p = sheet.positions[k];
        sheet.uvs[k] = Vec2::new(p.x / pw + 0.5, p.z / ph + 0.5);
    }
    let mut b = MeshBuilder::new();
    b.add(&sheet, Affine3A::IDENTITY);
    b.add(&transformed(&sheet, at(Vec3::new(0.0, -0.0003, 0.0))), Affine3A::IDENTITY);
    let sheet = w.mesh(b.build())?;
    let (i, j) = (17u32, 34u32);
    add_hook(w, m, i, j, 0.03, 0.008)?;
    let q = Quat::from_rotation_z(0.04) * Quat::from_rotation_x(FRAC_PI_2);
    let hp = hang_point(i, j, 0.006);
    w.put(sheet, paper, xf(hp + Vec3::new(0.0, -ph * 0.5 + 0.008, 0.002), q), "cut list");
    Ok(())
}

fn ear_muffs(w: &mut W, m: &M) -> rrender::Result<()> {
    let (i, j) = (49u32, 31u32);
    add_hook(w, m, i, j, 0.06, 0.012)?;
    let top = hang_point(i, j, 0.03);
    let rb = 0.075;
    let band: Vec<Vec3> = (0..=30)
        .map(|k| {
            let a = 0.35 + (PI - 0.7) * k as f32 / 30.0;
            Vec3::new(rb * a.cos(), rb * a.sin() - rb, 0.0)
        })
        .collect();
    let mut bb = MeshBuilder::new();
    bb.add(&sweep(&band, &rrect(Vec2::ONE, 0.35), |_| Vec2::new(0.006, 0.026), Vec3::Y, true), Affine3A::IDENTITY);
    let mut cups = MeshBuilder::new();
    let mut pads = MeshBuilder::new();
    let cup = lathe(
        &[(0.0, 0.0), (0.03, 0.0), (0.036, 0.008), (0.037, 0.025), (0.034, 0.032), (0.02, 0.036), (0.0, 0.037)]
            .map(|(a, b)| Vec2::new(a, b)),
        40,
    );
    let pad = lathe(&[(0.0, 0.0), (0.033, 0.0), (0.036, 0.006), (0.033, 0.013), (0.0, 0.013)].map(|(a, b)| Vec2::new(a, b)), 40);
    for s in [-1.0f32, 1.0] {
        let a = if s > 0.0 { 0.35f32 } else { PI - 0.35 };
        let end = Vec3::new(rb * a.cos(), rb * a.sin() - rb, 0.0);
        let c = end + Vec3::new(-s * 0.012, -0.045, 0.0);
        let q = Quat::from_rotation_z(s * FRAC_PI_2);
        cups.add(&cup, xf(c, q));
        pads.add(&pad, xf(c - Vec3::new(s * 0.012, 0.0, 0.0), q));
        cups.rounded_box(Vec3::new(0.008, 0.05, 0.012), 0.003, 2, at((end + c) * 0.5 + Vec3::new(s * 0.004, 0.0, 0.0)));
    }
    let red = w.mat(Material::plastic(Vec3::new(0.55, 0.05, 0.03), 0.35).with_finish(FinishLayer::scratches(0.4)).with_finish(dust(0.6)));
    let parts = w.parts(vec![(bb, m.black_plastic), (cups, red), (pads, m.rubber)])?;
    let q = Quat::from_rotation_y(0.25) * Quat::from_rotation_z(0.05);
    w.put_parts(&parts, xf(top + Vec3::new(0.0, 0.003, 0.0), q), "ear defenders");
    Ok(())
}

fn side_shelves(w: &mut W, m: &M) -> rrender::Result<()> {
    let wall = -1.5;
    let (z0, z1, depth) = (1.0, 1.95, 0.28);
    let shelf = w.mesh(board(Vec3::new(z1 - z0, 0.02, depth), 0.002, 6.0))?;
    let mut brackets = MeshBuilder::new();
    let can =
        lathe(&[(0.0, 0.0), (0.083, 0.0), (0.085, 0.004), (0.085, 0.185), (0.082, 0.19), (0.0, 0.19)].map(|(a, b)| Vec2::new(a, b)), 48);
    let small_can =
        lathe(&[(0.0, 0.0), (0.05, 0.0), (0.052, 0.003), (0.052, 0.1), (0.05, 0.104), (0.0, 0.104)].map(|(a, b)| Vec2::new(a, b)), 40);
    let (can, small_can) = (w.mesh(can)?, w.mesh(small_can)?);

    let grime = w.grime("SurfaceImperfections013", 0.6, 0.2);
    for (k, y) in [1.25f32, 1.68].into_iter().enumerate() {
        let q = Quat::from_rotation_y(FRAC_PI_2);
        w.put(shelf, m.pine_dark, xf(Vec3::new(wall + depth * 0.5, y + 0.01, (z0 + z1) * 0.5), q), "wall shelf");
        for z in [z0 + 0.1, z1 - 0.1] {
            brackets.cuboid_m(Vec3::new(wall, y - 0.16, z - 0.01), Vec3::new(wall + 0.003, y, z + 0.01));
            brackets.cuboid_m(Vec3::new(wall, y - 0.003, z - 0.01), Vec3::new(wall + depth - 0.04, y, z + 0.01));
            brackets.tube(&[Vec3::new(wall + 0.003, y - 0.15, z), Vec3::new(wall + depth - 0.05, y - 0.003, z)], 0.004, 8, false);
        }
        let top = y + 0.02;
        let mut z = z0 + 0.02;
        let mut n = 0;
        while z < z1 - 0.12 {
            let kind = (k * 3 + n) % 4;
            n += 1;
            match kind {
                0 | 2 => {
                    let size = Vec3::new(w.r(0.15, 0.25), w.r(0.08, 0.22), w.r(0.12, 0.3));
                    let parts = carton(w, size, grime.clone())?;
                    let q = Quat::from_rotation_y(w.j(0.12));
                    let p = Vec3::new(wall + 0.02 + size.x * 0.5, top, z + size.z * 0.5);
                    w.put_parts(&parts, xf(p, q), "cardboard box");
                    z += size.z + w.r(0.01, 0.05);
                }
                1 => {
                    let color = [Vec3::new(0.6, 0.58, 0.5), Vec3::new(0.35, 0.05, 0.03), Vec3::new(0.05, 0.12, 0.3)][w.rng.below(3)];
                    let mat = w.mat(Material::metal(color, 0.35).with_finish(paint_chips()).with_finish(dust(0.9)));
                    w.put(can, mat, at(Vec3::new(wall + 0.12, top, z + 0.09)), "paint can");
                    z += 0.18 + w.r(0.01, 0.04);
                }
                _ => {
                    for d in 0..2 {
                        let mat = w.mat(Material::metal(Vec3::new(0.7, 0.68, 0.62), 0.4).with_finish(dust(1.0)));
                        w.put(small_can, mat, at(Vec3::new(wall + 0.07 + 0.11 * d as f32, top, z + 0.055)), "tin");
                    }
                    z += 0.11 + w.r(0.01, 0.04);
                }
            }
        }
    }
    let br = w.mesh(brackets.build())?;
    w.put(br, m.black_oxide, Affine3A::IDENTITY, "shelf brackets");
    Ok(())
}

fn soft_goods(w: &mut W, m: &M) -> rrender::Result<()> {
    let glove = |p: Vec2| {
        let mut d = sdf::round_box(p, Vec2::new(0.0, 0.105), Vec2::new(0.042, 0.045), 0.016);
        for (x, len) in [(-0.03f32, 0.06f32), (-0.01, 0.072), (0.01, 0.07), (0.03, 0.056)] {
            d = d.min(sdf::capsule(p, Vec2::new(x, 0.07), Vec2::new(x * 1.1, 0.07 - len), 0.0095));
        }
        d = d.min(sdf::capsule(p, Vec2::new(0.035, 0.1), Vec2::new(0.07, 0.055), 0.011));
        d.min(sdf::round_box(p, Vec2::new(0.0, 0.18), Vec2::new(0.047, 0.035), 0.006))
    };
    let flat =
        puffy(glove, Vec2::new(-0.06, -0.02), Vec2::new(0.09, 0.225), [60, 90], |t| (0.0055 * (t / 0.004).min(1.0).sqrt()).min(0.0055));
    let grime = w.grime("SurfaceImperfections020", 0.9, 0.12);
    let leather = w.mat_surf(
        Material::plastic(Vec3::new(0.5, 0.36, 0.2), 0.8).with_finish(grime).with_finish(FinishLayer {
            color: Some(Vec3::new(0.12, 0.09, 0.06)),
            threshold: 0.55,
            roughness: Some(0.5),
            ..FinishLayer::new(Mask::Noise, 0.03)
        }),
        Surf::Leather,
    );
    let (i, j) = HAMMER_HOLES[2];
    let wire = hole(i, j) + Vec3::new(0.0, HOOK_TILT.sin() * 0.045, HOOK_TILT.cos() * 0.045);
    for (k, fold) in [0.13f32, 0.1].into_iter().enumerate() {
        let r = WIRE + 0.0065 + 0.011 * k as f32;
        let src = if k == 0 { flat.clone() } else { transformed(&flat, Affine3A::from_scale(Vec3::new(-1.0, 1.0, 1.0))) };
        let g = drape(&src, wire + Vec3::new(0.0, 0.0, 0.003 * k as f32), r, fold, 0.12 + 0.08 * k as f32);
        let g = w.mesh(g)?;
        w.put(g, leather, Affine3A::IDENTITY, "work glove");
    }

    let nail = Vec3::new(-1.13, 1.42, 0.0);
    let mut nb = MeshBuilder::new();
    nb.add(&cyl(0.0016, 0.03, 8), xf(nail + Vec3::new(0.0, 0.0, 0.015), Quat::from_rotation_x(FRAC_PI_2)));
    nb.add(&cyl(0.0035, 0.0012, 12), xf(nail + Vec3::new(0.0, 0.0, 0.03), Quat::from_rotation_x(FRAC_PI_2)));
    let nb = w.mesh(nb.build())?;
    w.put(nb, m.zinc, Affine3A::IDENTITY, "nail");
    let cup = lathe(
        &[(0.0, 0.034), (0.02, 0.03), (0.036, 0.018), (0.045, 0.0), (0.0435, -0.001), (0.034, 0.016), (0.019, 0.0275), (0.0, 0.031)]
            .map(|(a, b)| Vec2::new(a, b)),
        40,
    );
    let mask_c = nail + Vec3::new(0.01, -0.1, 0.018);
    let mut mb = MeshBuilder::new();
    mb.add(&cup, xf(mask_c, Quat::from_rotation_x(FRAC_PI_2)) * Affine3A::from_scale(Vec3::new(1.0, 1.0, 1.15)));
    let mut strap = MeshBuilder::new();
    for s in [-1.0f32, 1.0] {
        let a = mask_c + Vec3::new(s * 0.042, 0.012, 0.004);
        let path = spline(
            &[a, a + Vec3::new(-s * 0.006, 0.03, -0.006), nail + Vec3::new(s * 0.004, 0.0035, 0.01), nail + Vec3::new(0.0, 0.0038, 0.012)],
            6,
        );
        strap.add(&sweep(&path, &rrect(Vec2::ONE, 0.3), |_| Vec2::new(0.0012, 0.004), Vec3::Z, true), Affine3A::IDENTITY);
    }
    let grime = w.grime("SurfaceImperfections008", 0.7, 0.08);
    let white = w.mat(Material::plastic(Vec3::new(0.7, 0.68, 0.62), 0.9).with_finish(dust(1.0)).with_finish(grime));
    let elastic = w.mat(Material::plastic(Vec3::new(0.55, 0.45, 0.1), 0.7));
    let parts = w.parts(vec![(mb, white), (strap, elastic)])?;
    w.put_parts(&parts, Affine3A::IDENTITY, "dust mask");

    let (i, j) = (2u32, 6u32);
    add_hook(w, m, i, j, 0.045, 0.01)?;
    let bag_sdf = |p: Vec2| sdf::round_box(p, Vec2::new(0.0, -0.07), Vec2::new(0.045, 0.065), 0.006);
    let bag = puffy(bag_sdf, Vec2::new(-0.05, -0.14), Vec2::new(0.05, 0.0), [30, 42], |t| (0.006 * (t / 0.01).min(1.0)).min(0.006));
    let top = hang_point(i, j, 0.02);
    let bq = Quat::from_rotation_z(0.04);
    let hole_off = Vec3::new(0.0, -0.008, 0.0);
    let bag_at = top - bq * hole_off + Vec3::new(0.0, -0.004, 0.0);
    let bag_mat = w.mat(Material { thin_walled: true, ..Material::glass(1.45).roughness(0.18) }.with_finish(dust(0.5)));
    let bag_id = w.mesh(bag)?;
    w.put(bag_id, bag_mat, xf(bag_at, bq), "parts bag");
    let mut header = MeshBuilder::new();
    header.add(&ring_plate(&rrect(Vec2::new(0.09, 0.018), 0.002), &mesh::circle(0.0035, 16), 0.0008), at(Vec3::new(0.0, -0.008, 0.0)));
    let header_tex = w.s.add_texture(images::texture(256, 64, |u, v| {
        let band = if v < 0.35 { Vec3::new(0.55, 0.05, 0.03) } else { Vec3::new(0.85, 0.84, 0.8) };
        let text = v > 0.5 && v < 0.8 && (u * 40.0).fract() < 0.6 && hash((u * 40.0) as i32, 0, 3) > 0.25;
        srgb(if text { Vec3::splat(0.05) } else { band })
    }))?;
    let header_mat = w.mat(Material::plastic(Vec3::ONE, 0.6).base_texture(header_tex).uv_scale(Vec2::new(1.0 / 0.09, 1.0 / 0.018)));
    let header = w.parts(vec![(header, header_mat)])?;
    w.put_parts(&header, xf(bag_at, bq), "parts bag header");
    let hw_mesh = w.mesh(ring_plate(&mesh::circle(0.0075, 6), &mesh::circle(0.004, 16), 0.0055))?;
    let washer = w.mesh(ring_plate(&mesh::circle(0.008, 24), &mesh::circle(0.0035, 16), 0.0012))?;
    for k in 0..7 {
        let p = bag_at + bq * Vec3::new(-0.03 + 0.01 * k as f32 + w.j(0.004), -0.125 + 0.008 * (k % 3) as f32, w.j(0.0015));
        let q = bq * Quat::from_rotation_z(w.r(0.0, TAU)) * Quat::from_rotation_y(w.j(0.4));
        w.put(if k % 2 == 0 { hw_mesh } else { washer }, m.zinc, xf(p, q), "bagged nut");
    }

    let mut segs: Vec<(Vec2, Vec2, f32)> = Vec::new();
    for day in 0..31u32 {
        let (cx, cy) = (day % 7, day / 7);
        let o = Vec2::new(0.01 + 0.98 * (cx as f32 + 0.1) / 7.0, 0.52 + 0.46 * (cy as f32 + 0.28) / 5.0);
        for (a, b) in number_strokes(day + 1, Vec2::ZERO, 0.02) {
            segs.push((o + Vec2::new(a.x, -a.y) * Vec2::new(1.0, 0.66), o + Vec2::new(b.x, -b.y) * Vec2::new(1.0, 0.66), 0.0025));
        }
    }
    let mut rng = Rng::new(31);
    for day in [4u32, 9, 15, 16, 22, 27] {
        let (cx, cy) = (day % 7, day / 7);
        let mut p = Vec2::new(0.01 + 0.98 * (cx as f32 + 0.1) / 7.0, 0.52 + 0.46 * (cy as f32 + 0.6) / 5.0);
        for _ in 0..rng.below(5) + 4 {
            let q = p + Vec2::new(rng.range(&(0.004..0.014)), rng.range(&(-0.008..0.008)));
            segs.push((p, q, 0.0035));
            p = q;
        }
    }
    let cal_strokes = Strokes::new(&segs, 24);
    let cal_tex = w.s.add_texture(images::texture(512, 768, move |u, v| {
        let c = if v < 0.45 {
            let q = Vec2::new(u, v);
            let ridge = |base: f32, amp: f32, f: f32, s: u32| base - amp * fbm2(Vec2::new(u * f, 0.5), 4, s);
            let (far, near, shore) =
                (ridge(0.22, 0.12, 3.0, 1), ridge(0.3, 0.1, 5.0, 2), 0.34 + 0.01 * noise2(Vec2::new(u * 30.0, 0.0), 3));
            let scene = |y: f32| -> Vec3 {
                if y < far {
                    let clouds = smooth(0.45, 0.75, fbm2(Vec2::new(u * 4.0, y * 9.0), 5, 4));
                    Vec3::new(0.3, 0.45, 0.72).lerp(Vec3::new(0.78, 0.8, 0.84), y / 0.3).lerp(Vec3::splat(0.9), clouds * 0.8)
                } else if y < near {
                    Vec3::new(0.38, 0.45, 0.55) * (0.85 + 0.25 * fbm2(Vec2::new(u, y) * 40.0, 3, 5))
                } else {
                    Vec3::new(0.08, 0.17, 0.08) * (0.6 + 0.8 * fbm2(Vec2::new(u, y) * 90.0, 3, 6))
                }
            };
            let c = if v < shore {
                scene(v)
            } else {
                let mirror = 2.0 * shore - v + 0.004 * (v * 300.0 + 6.0 * noise2(q * 40.0, 7)).sin();
                scene(mirror.max(0.0)) * Vec3::new(0.7, 0.78, 0.85)
            };
            let vignette = 1.0 - 0.25 * ((u - 0.5) * 2.0).powi(2) - 0.2 * ((v - 0.22) / 0.22).powi(2).min(1.0);
            c * vignette * (0.95 + 0.1 * hash((u * 512.0) as i32, (v * 768.0) as i32, 8))
        } else {
            let gx = (u * 0.98 - 0.01) * 7.0;
            let gy = (v - 0.52) / 0.46 * 5.0;
            let (cx, cy) = (gx.floor() as i32, gy.floor() as i32);
            let (fx, fy) = (gx.fract(), gy.fract());
            let mut c = Vec3::new(0.85, 0.84, 0.8);
            if v > 0.47 && v < 0.505 {
                c = Vec3::new(0.6, 0.1, 0.08);
            }
            if (0..5).contains(&cy) && (fx < 0.008 || fy < 0.008) {
                c = Vec3::splat(0.62);
            }

            let day = cy * 7 + cx;
            if (0..9).contains(&day) && fx > 0.72 && fx < 0.9 && fy > 0.7 && fy < 0.9 && ((fx - 0.72) - (0.9 - fy) * 0.5).abs() < 0.02 {
                c = Vec3::splat(0.3);
            }
            let ink = cal_strokes.ink(Vec2::new(u, v));
            c.lerp(Vec3::new(0.05, 0.08, 0.25), ink)
        };
        srgb(c)
    }))?;
    let (cw, ch) = (0.28, 0.42);
    let mut cal = mesh::heightfield(Vec2::new(cw, ch), [28, 40], |x, z| {
        0.003 * (x / (cw * 0.5)).powi(2) + 0.006 * smooth(0.1, 0.21, z) + 0.0015 * (z * 30.0 + x * 8.0).sin() * smooth(-0.2, 0.2, z)
    });
    for k in 0..cal.positions.len() {
        let p = cal.positions[k];
        cal.uvs[k] = Vec2::new(p.x / cw + 0.5, p.z / ch + 0.5);
    }
    let mut cb = MeshBuilder::new();
    cb.add(&cal, Affine3A::IDENTITY);
    cb.add(&transformed(&cal, at(Vec3::new(0.0, -0.0003, 0.0))), Affine3A::IDENTITY);
    let cal = w.mesh(cb.build())?;
    let paper = w.mat(Material::plastic(Vec3::ONE, 0.6).base_texture(cal_tex).with_finish(dust(0.6)));
    let cal_top = Vec3::new(-1.22, 1.88, 0.0015);
    let q = Quat::from_rotation_z(-0.03) * Quat::from_rotation_x(FRAC_PI_2);
    w.put(cal, paper, xf(cal_top + Vec3::new(0.0, -ch * 0.5, 0.0), q), "calendar");
    let mut cn = MeshBuilder::new();
    cn.add(&cyl(0.0016, 0.025, 8), xf(cal_top + Vec3::new(0.0, -0.008, 0.012), Quat::from_rotation_x(FRAC_PI_2)));
    let cn = w.mesh(cn.build())?;
    w.put(cn, m.zinc, Affine3A::IDENTITY, "nail");
    Ok(())
}

fn carton(w: &mut W, size: Vec3, grime: FinishLayer) -> rrender::Result<Parts> {
    let tint = w.r(0.75, 1.1);
    let board =
        w.mat_surf(Material::plastic(Vec3::new(0.45, 0.31, 0.17) * tint, 0.9).with_finish(grime).with_finish(dust(0.9)), Surf::Cardboard);
    let tape = w.mat(Material::plastic(Vec3::new(0.55, 0.42, 0.22), 0.3));
    let mut body = MeshBuilder::new();
    body.add(&rounded_box(size, 0.003, 1), at(Vec3::new(0.0, size.y * 0.5, 0.0)));
    let mut tb = MeshBuilder::new();
    let tw = 0.048;
    tb.cuboid_m(Vec3::new(-size.x * 0.5 - 0.0004, size.y - 0.0001, -tw * 0.5), Vec3::new(size.x * 0.5 + 0.0004, size.y + 0.0004, tw * 0.5));
    for s in [-1.0f32, 1.0] {
        tb.cuboid_m(Vec3::new(s * size.x * 0.5 - 0.0004, size.y - 0.06, -tw * 0.5), Vec3::new(s * size.x * 0.5 + 0.0004, size.y, tw * 0.5));
    }
    let mut lb = MeshBuilder::new();
    let (lw, lh) = ((size.z * 0.6).min(0.12), (size.y * 0.45).min(0.08));
    let mut label =
        quad(Vec3::new(size.x * 0.5 + 0.0006, size.y * 0.35, lw * 0.5), Vec3::new(0.0, 0.0, -lw), Vec3::new(0.0, lh, 0.0), Vec3::X);
    for (k, uv) in label.uvs.iter_mut().enumerate() {
        *uv = [Vec2::new(0.0, 1.0), Vec2::new(1.0, 1.0), Vec2::new(1.0, 0.0), Vec2::new(0.0, 0.0)][k];
    }
    lb.add(&label, Affine3A::IDENTITY);
    let label_tex = label_texture(w, (size.x * 1000.0) as u32)?;
    let label_mat = w.mat(Material::plastic(Vec3::ONE, 0.7).base_texture(label_tex).with_finish(dust(0.6)));
    w.parts(vec![(body, board), (tb, tape), (lb, label_mat)])
}

fn text_strokes(text: &str, o: Vec2, size: f32, spacing: f32) -> Vec<(Vec2, Vec2)> {
    text.chars().enumerate().flat_map(|(k, ch)| lettering::segments(ch, o + Vec2::new(k as f32 * spacing, 0.0), size * 0.6, size)).collect()
}

struct Strokes {
    bins: Vec<Vec<(Vec2, Vec2, f32)>>,
    n: usize,
}

impl Strokes {
    fn new(segs: &[(Vec2, Vec2, f32)], n: usize) -> Self {
        let mut bins = vec![Vec::new(); n * n];
        for &(a, b, r) in segs {
            let lo = ((a.min(b) - Vec2::splat(r)) * n as f32).floor().max(Vec2::ZERO);
            let hi = ((a.max(b) + Vec2::splat(r)) * n as f32).floor().min(Vec2::splat(n as f32 - 1.0));
            for y in lo.y as usize..=hi.y as usize {
                for x in lo.x as usize..=hi.x as usize {
                    bins[y * n + x].push((a, b, r));
                }
            }
        }
        Self { bins, n }
    }

    fn ink(&self, p: Vec2) -> f32 {
        let c = (p * self.n as f32).floor().clamp(Vec2::ZERO, Vec2::splat(self.n as f32 - 1.0));
        self.bins[c.y as usize * self.n + c.x as usize]
            .iter()
            .map(|&(a, b, r)| 1.0 - smooth(r * 0.6, r, sdf::segment(p, a, b)))
            .fold(0.0, f32::max)
    }
}

fn tape_label(text: &str, seed: u32) -> Texture {
    let mut strokes: Vec<(Vec2, Vec2)> = Vec::new();
    let mut rng = Rng::new(seed as u64 + 99);
    let (size, mut x) = (0.5, 0.08);
    for ch in text.chars() {
        let o = Vec2::new(x, 0.25 + rng.range(&(-0.03..0.03)));
        strokes.extend(match ch.to_digit(10) {
            Some(d) => digit_strokes(d, o, size * 0.85),
            None => lettering::segments(ch, o, size * 0.22, size),
        });
        x += size * 0.32;
    }
    images::texture(256, 112, move |u, v| {
        let p = Vec2::new(u * 256.0 / 112.0, 1.0 - v);
        let ink = strokes.iter().map(|(a, b)| 1.0 - smooth(0.025, 0.045, sdf::segment(p, *a, *b))).fold(0.0f32, f32::max);
        let edge = (u < 0.02 || u > 0.98) as u8 as f32 * 0.3;
        let c = Vec3::new(0.72, 0.64, 0.44) * (0.92 + 0.08 * noise2(Vec2::new(u, v) * 60.0, 2) - edge);
        srgb(c.lerp(Vec3::splat(0.02), ink * 0.95))
    })
}

fn label_texture(w: &mut W, seed: u32) -> rrender::Result<TextureId> {
    let mut rng = Rng::new(seed as u64 + 7);
    let band =
        [Vec3::new(0.5, 0.05, 0.03), Vec3::new(0.05, 0.15, 0.4), Vec3::new(0.65, 0.45, 0.03), Vec3::new(0.05, 0.3, 0.1)][rng.below(4)];
    let rows: Vec<f32> = (0..5).map(|_| rng.range(&(0.4..0.95))).collect();
    w.s.add_texture(images::texture(256, 192, move |u, v| {
        let mut c = Vec3::new(0.82, 0.8, 0.74);
        if v < 0.22 {
            c = band;
            if v > 0.06 && v < 0.16 && u > 0.08 && u < 0.7 && (u * 30.0).fract() < 0.75 {
                c = Vec3::splat(0.9);
            }
        } else {
            let row = ((v - 0.3) / 0.13).floor();
            let fy = ((v - 0.3) / 0.13).fract();
            if (0.0..5.0).contains(&row)
                && fy > 0.25
                && fy < 0.7
                && u > 0.38
                && u < rows[row as usize]
                && hash((u * 55.0) as i32, row as i32, 9) > 0.2
            {
                c = Vec3::splat(0.08);
            }
            if u > 0.06 && u < 0.32 && v > 0.32 && v < 0.85 {
                let edge = u < 0.075 || u > 0.305 || v < 0.335 || v > 0.835;
                let icon = (Vec2::new(u, v) - Vec2::new(0.19, 0.58)).length() < 0.07;
                if edge || icon {
                    c = Vec3::splat(0.08);
                }
            }
        }
        c *= 0.9 + 0.1 * noise2(Vec2::new(u, v) * 50.0, 3);
        srgb(c)
    }))
}

fn left_wall(w: &mut W, m: &M) -> rrender::Result<()> {
    let base = Vec3::new(-1.33, 0.98, 0.095);
    let body = mesh::lathe(
        &[(0.0, 0.0), (0.06, 0.0), (0.072, 0.012), (0.075, 0.03), (0.075, 0.34), (0.066, 0.37), (0.04, 0.39), (0.018, 0.4), (0.0, 0.4)]
            .map(|(a, b)| Vec2::new(a, b)),
        48,
    );
    let label = w.s.add_texture(images::texture(512, 512, |u, v| {
        let mut c = Vec3::new(0.5, 0.03, 0.02);
        if (0.35..0.62).contains(&v) && (0.25..0.75).contains(&u) {
            c = Vec3::new(0.85, 0.84, 0.8);
            let row = ((v - 0.37) / 0.035).floor() as i32;
            if (0..7).contains(&row)
                && ((v - 0.37) / 0.035).fract() > 0.4
                && u > 0.3
                && u < 0.5 + 0.2 * hash(row, 0, 2)
                && hash((u * 90.0) as i32, row, 3) > 0.25
            {
                c = Vec3::splat(0.06);
            }
            if (0.37..0.42).contains(&v) {
                c = Vec3::new(0.6, 0.05, 0.03);
            }
        }
        srgb(c)
    }))?;
    let red = w.mat(
        Material::plastic(Vec3::ONE, 0.3)
            .base_texture(label)
            .uv_scale(Vec2::new(1.0, 1.0 / 0.5))
            .clearcoat(0.8, 0.1)
            .with_finish(dust(0.8))
            .with_finish(FinishLayer::scratches(0.4)),
    );
    let body = w.mesh(body)?;
    w.put(body, red, at(base), "fire extinguisher");
    let mut valve = MeshBuilder::new();
    valve.add(&cyl(0.012, 0.03, 16), at(base + Vec3::new(0.0, 0.415, 0.0)));
    valve.rounded_box(Vec3::new(0.08, 0.008, 0.02), 0.003, 1, at(base + Vec3::new(0.02, 0.44, 0.0)));
    valve.add(&cyl(0.012, 0.006, 16), xf(base + Vec3::new(-0.012, 0.42, 0.016), Quat::from_rotation_x(FRAC_PI_2)));
    let mut hose = MeshBuilder::new();
    hose.add(
        &sweep(
            &spline(
                &[
                    base + Vec3::new(0.012, 0.42, 0.0),
                    base + Vec3::new(0.06, 0.4, 0.02),
                    base + Vec3::new(0.085, 0.25, 0.04),
                    base + Vec3::new(0.08, 0.1, 0.03),
                ],
                8,
            ),
            &circ(10),
            |_| Vec2::splat(0.007),
            Vec3::Z,
            true,
        ),
        Affine3A::IDENTITY,
    );
    let mut bracket = MeshBuilder::new();
    bracket.cuboid_m(Vec3::new(base.x - 0.03, base.y + 0.05, 0.0), Vec3::new(base.x + 0.03, base.y + 0.3, 0.004));
    bracket.add(
        &sweep(
            &(0..=20)
                .map(|k| {
                    let a = PI * k as f32 / 20.0;
                    base + Vec3::new(0.078 * a.cos(), 0.25, -(0.078 * a.sin()))
                })
                .collect::<Vec<_>>(),
            &rrect(Vec2::ONE, 0.2),
            |_| Vec2::new(0.02, 0.003),
            Vec3::Y,
            true,
        ),
        Affine3A::IDENTITY,
    );
    let parts = w.parts(vec![(valve, m.chrome), (hose, m.rubber), (bracket, m.black_oxide)])?;
    w.put_parts(&parts, Affine3A::IDENTITY, "fire extinguisher");

    let reel_c = Vec3::new(-1.5 + 0.075, 1.25, 0.42);
    let q = Quat::from_rotation_z(FRAC_PI_2);
    let mut flanges = MeshBuilder::new();
    for s in [-1.0f32, 1.0] {
        flanges.add(&cyl(0.13, 0.008, 48), xf(reel_c + Vec3::new(s * 0.05, 0.0, 0.0), q));
    }
    flanges.rounded_box(Vec3::new(0.11, 0.05, 0.03), 0.01, 2, at(reel_c + Vec3::new(0.0, 0.145, 0.0)));
    let mut wound = MeshBuilder::new();
    wound.add(
        &lathe(
            &[(0.04, -0.046), (0.1, -0.046), (0.108, -0.03), (0.11, 0.0), (0.108, 0.03), (0.1, 0.046), (0.04, 0.046)]
                .map(|(a, b)| Vec2::new(a, b)),
            64,
        ),
        xf(reel_c, Quat::from_rotation_z(-FRAC_PI_2)),
    );
    let mut sockets = MeshBuilder::new();
    sockets.rounded_box(Vec3::new(0.012, 0.05, 0.04), 0.005, 2, at(reel_c + Vec3::new(0.058, 0.02, 0.0)));
    let orange = w.mat(Material::plastic(Vec3::new(0.7, 0.18, 0.02), 0.45).with_finish(dust(0.7)));
    let gray = w.mat(Material::plastic(Vec3::new(0.12, 0.12, 0.13), 0.5).with_finish(dust(0.8)).with_finish(FinishLayer::scratches(0.4)));
    let parts = w.parts(vec![(flanges, gray), (wound, orange), (sockets, m.black_plastic)])?;
    w.put_parts(&parts, Affine3A::IDENTITY, "extension reel");
    let hook = w.mesh(sweep(
        &[Vec3::new(-1.5, 1.42, 0.42), Vec3::new(-1.43, 1.42, 0.42), Vec3::new(-1.425, 1.44, 0.42)],
        &circ(8),
        |_| Vec2::splat(0.004),
        Vec3::Y,
        true,
    ))?;
    w.put(hook, m.zinc, Affine3A::IDENTITY, "wall hook");

    let cb_c = Vec3::new(-1.5 + 0.004, 1.48, 0.82);
    let board_tex = w.s.add_texture(page_texture(7))?;
    let mut bb = MeshBuilder::new();
    bb.rounded_box(Vec3::new(0.004, 0.32, 0.23), 0.003, 1, at(cb_c));
    let mut sheet = quad(cb_c + Vec3::new(0.0025, -0.15, 0.105), Vec3::new(0.0, 0.0, -0.21), Vec3::new(0.0, 0.28, 0.0), Vec3::X);
    for (k, uv) in sheet.uvs.iter_mut().enumerate() {
        *uv = [Vec2::new(0.0, 1.0), Vec2::new(1.0, 1.0), Vec2::new(1.0, 0.0), Vec2::new(0.0, 0.0)][k];
    }
    let mut clip = MeshBuilder::new();
    clip.rounded_box(Vec3::new(0.012, 0.03, 0.09), 0.004, 2, at(cb_c + Vec3::new(0.006, 0.14, 0.0)));
    let hardboard = w.mat(Material::plastic(Vec3::new(0.3, 0.18, 0.1), 0.7));
    let paper = w.mat(Material::plastic(Vec3::ONE, 0.85).base_texture(board_tex).with_finish(dust(0.5)));
    let mut sb = MeshBuilder::new();
    sb.add(&sheet, Affine3A::IDENTITY);
    let parts = w.parts(vec![(bb, hardboard), (sb, paper), (clip, m.zinc)])?;
    w.put_parts(&parts, Affine3A::IDENTITY, "clipboard");
    Ok(())
}

fn wall_shelf(w: &mut W, m: &M) -> rrender::Result<()> {
    let (x0, x1, y, depth) = (-0.26, 0.08, BOARD_Y0 + 5.5 * PITCH + 0.004, 0.13);
    let sh = w.mesh(board(Vec3::new(x1 - x0, 0.016, depth), 0.002, 4.0))?;
    w.put(sh, m.pine, at(Vec3::new((x0 + x1) * 0.5, y + 0.008, BOARD_Z + 0.034 + depth * 0.5 - 0.01)), "wall shelf");
    let mut br = MeshBuilder::new();
    for x in [x0 + 0.04, x1 - 0.04] {
        br.cuboid_m(Vec3::new(x - 0.008, y - 0.08, BOARD_Z), Vec3::new(x + 0.008, y, BOARD_Z + 0.002));
        br.cuboid_m(Vec3::new(x - 0.008, y - 0.002, BOARD_Z), Vec3::new(x + 0.008, y, BOARD_Z + 0.1));
        br.add(
            &sweep(
                &[Vec3::new(x, y - 0.075, BOARD_Z + 0.002), Vec3::new(x, y - 0.002, BOARD_Z + 0.095)],
                &circ(8),
                |_| Vec2::splat(0.003),
                Vec3::X,
                true,
            ),
            Affine3A::IDENTITY,
        );
    }
    let br = w.mesh(br.build())?;
    w.put(br, m.black_oxide, Affine3A::IDENTITY, "shelf brackets");
    let top = y + 0.016;
    let can_profile = |h: f32| -> Vec<Vec2> {
        [
            (0.0, 0.002),
            (0.027, 0.0),
            (0.031, 0.002),
            (0.0336, 0.006),
            (0.0326, 0.009),
            (0.033, 0.012),
            (0.033, h - 0.04),
            (0.0339, h - 0.037),
            (0.033, h - 0.033),
            (0.03, h - 0.025),
            (0.022, h - 0.014),
            (0.0142, h - 0.008),
            (0.0142, h - 0.004),
            (0.0125, h - 0.001),
            (0.008, h),
            (0.0, h),
        ]
        .map(|(a, b)| Vec2::new(a, b))
        .to_vec()
    };
    let arc_of = |p: &[Vec2]| {
        let mut a = vec![0.0f32];
        for w in p.windows(2) {
            a.push(a.last().unwrap() + w[0].distance(w[1]));
        }
        a
    };
    let cap =
        w.mesh(lathe(&[(0.0, 0.0), (0.0345, 0.0), (0.0345, 0.048), (0.032, 0.054), (0.0, 0.055)].map(|(a, b)| Vec2::new(a, b)), 48))?;
    for (k, (x, paint, accent, capped, name, h)) in [
        (-0.21, Vec3::new(0.5, 0.06, 0.02), Vec3::new(0.85, 0.55, 0.05), false, "ENAMEL", 0.2f32),
        (-0.135, Vec3::new(0.05, 0.22, 0.09), Vec3::new(0.9, 0.9, 0.85), true, "PRIMER", 0.2),
        (0.0, Vec3::new(0.025, 0.025, 0.025), Vec3::new(0.7, 0.1, 0.05), false, "MATT BLACK", 0.15),
    ]
    .into_iter()
    .enumerate()
    {
        let prof = can_profile(h);
        let arc = arc_of(&prof);
        let total = *arc.last().unwrap();
        let mut mesh = mesh::lathe(&prof, 48);
        for uv in &mut mesh.uvs {
            uv.y /= total;
        }
        let can = w.mesh(mesh)?;
        let side = (arc[5] / total, arc[6] / total);
        let print = spray_label(paint, accent, k as u32, side, name);
        let (pc, pa, pn) = w.add_pbr(print)?;
        let mat = w.mat(
            textured(Material::metal(Vec3::ONE, 1.0), (pc, pa, pn))
                .clearcoat(0.6, 0.12)
                .with_finish(dust(0.8))
                .with_finish(FinishLayer::scratches(0.4)),
        );
        let on_bench = k == 2;
        let pos = if on_bench { Vec3::new(0.235, TOP, 0.07) } else { Vec3::new(x + w.j(0.006), top, BOARD_Z + 0.075 + w.j(0.012)) };
        let q = Quat::from_rotation_y(if on_bench { 2.2 } else { w.r(-0.9, 0.9) });
        w.put(can, mat, xf(pos, q), &format!("spray can {k}"));
        if capped {
            let cap_mat = w.mat(Material::plastic(Vec3::new(0.85, 0.84, 0.8), 0.3).with_finish(FinishLayer::scratches(0.3)));
            w.put(cap, cap_mat, at(pos + Vec3::new(0.0, h - 0.04, 0.0)), "spray can cap");
        } else {
            let mut act = MeshBuilder::new();
            act.add(&cyl(0.004, 0.008, 12), at(Vec3::new(0.0, h + 0.003, 0.0)));
            act.rounded_box(Vec3::new(0.017, 0.013, 0.019), 0.005, 3, at(Vec3::new(0.0, h + 0.011, 0.0)));
            let mut nozzle = MeshBuilder::new();
            nozzle.add(&cyl(0.0015, 0.002, 8), xf(Vec3::new(0.0, h + 0.0125, 0.0096), Quat::from_rotation_x(FRAC_PI_2)));
            let tip = w.mat(Material::plastic(Vec3::new(0.82, 0.8, 0.75), 0.4).with_finish(FinishLayer {
                color: Some(paint),
                threshold: 0.5,
                softness: 0.15,
                ..FinishLayer::new(Mask::Noise, 0.002)
            }));
            let parts = w.parts(vec![(act, tip), (nozzle, m.black_plastic)])?;
            w.put_parts(&parts, xf(pos, q), "spray can actuator");
        }
    }
    let weave_n =
        w.s.add_texture(images::normal_map(256, 256, 0.004, |u, v| ((u * 24.0 * TAU).sin() * 0.5 + (v * 24.0 * TAU).cos() * 0.5) * 0.5))?;
    let weave_r = w.s.add_texture(images::texture(256, 256, |u, v| {
        let g = 0.75 + 0.25 * ((u * 24.0 * TAU).sin() * (v * 24.0 * TAU).cos()).abs();
        [1.0, g, 1.0, 1.0]
    }))?;
    let duct_mat = w.mat(
        Material {
            normal_texture: Some(weave_n),
            metallic_roughness_texture: Some(weave_r),
            uv_scale: Vec2::splat(1.0 / 0.012),
            ..Material::metal(Vec3::new(0.58, 0.59, 0.6), 0.45)
        }
        .with_finish(dust(0.7))
        .with_finish(w.grime("SurfaceImperfections001", 0.5, 0.1)),
    );
    let (dc, dr) = (Vec3::new(0.025, top, BOARD_Z + 0.08), 0.055);
    let duct = w.mesh(ring_plate(&mesh::circle(dr, 64), &mesh::circle(0.038, 64), 0.048))?;
    w.put(duct, duct_mat, xf(dc + Vec3::new(0.0, 0.024, 0.0), Quat::from_rotation_x(FRAC_PI_2)), "duct tape");
    let a0 = 0.6f32;
    let start = dc + Vec3::new(dr * a0.cos(), 0.024, dr * a0.sin());
    let tangent = Vec3::new(-a0.sin(), 0.0, a0.cos());
    let outward = Vec3::new(a0.cos(), 0.0, a0.sin());
    let end_path = spline(
        &[
            start,
            start + tangent * 0.02 + outward * 0.002,
            start + tangent * 0.04 + outward * 0.008,
            start + tangent * 0.05 + outward * 0.018,
        ],
        4,
    );
    let flap = w.mesh(sweep(&end_path, &rrect(Vec2::ONE, 0.0), |t| Vec2::new(0.048 * (1.0 - 0.15 * t * t), 0.0005), Vec3::Y, true))?;
    w.put(flap, duct_mat, Affine3A::IDENTITY, "duct tape end");
    Ok(())
}

fn spray_label(paint: Vec3, accent: Vec3, seed: u32, side: (f32, f32), name: &str) -> Pbr {
    let mut rng = Rng::new(seed as u64 + 3);
    let (v0, v1) = side;
    let mut bold: Vec<(Vec2, Vec2, f32)> = Vec::new();
    let size = 0.12;
    for (a, b) in text_strokes(name, Vec2::new(0.05, 0.66), size, size * 0.62) {
        bold.push((a, b, 0.011));
    }
    let mut small: Vec<(Vec2, Vec2, f32)> = Vec::new();
    for row in 0..6 {
        let y = 0.14 + row as f32 * 0.032;
        let mut x = 0.05;
        let end = rng.range(&(0.35..0.6));
        while x < end {
            let (gw, gh) = (0.008, 0.018);
            for _ in 0..rng.below(3) + 1 {
                small.push((Vec2::new(x + gw * rng.f32(), y + gh * rng.f32()), Vec2::new(x + gw * rng.f32(), y + gh * rng.f32()), 0.0016));
            }
            x += gw * 1.35 + if rng.chance(0.15) { gw } else { 0.0 };
        }
    }
    let (bold, small) = (Strokes::new(&bold, 32), Strokes::new(&small, 32));
    let band = if paint.max_element() < 0.1 { Vec3::new(0.85, 0.84, 0.8) } else { Vec3::splat(0.03) };
    let band_ink = if paint.max_element() < 0.1 { Vec3::splat(0.03) } else { Vec3::splat(0.9) };
    let bare = move |v: f32| !(v0..v1).contains(&v);
    pbr(1024, 1024, 0.4, move |u, v| {
        let f = (v - v0) / (v1 - v0);
        let p = Vec2::new(u, f);
        if bare(v) {
            return (Vec3::splat(0.8), 0.22 + 0.05 * noise2(Vec2::new(u, v) * 400.0, seed), 0.0);
        }
        let mut c = paint * (0.95 + 0.05 * noise2(p * 50.0, seed));
        if (0.6..0.84).contains(&f) {
            c = band;
            c = c.lerp(band_ink, bold.ink(p));
        }
        if (0.585..0.595).contains(&f) || (0.845..0.855).contains(&f) {
            c = accent;
        }
        let sw = (f - (0.38 + 0.12 * (u * TAU * 1.3).sin())).abs();
        if sw < 0.035 {
            c = accent;
        }
        if Vec2::new((u - 0.75) * 2.2, f - 0.45).length() < 0.07 {
            c = paint * 1.25 + Vec3::splat(0.05);
        }
        if (0.12..0.34).contains(&f) && u < 0.64 {
            c = c.lerp(Vec3::new(0.85, 0.84, 0.8), 0.9);
            c = c.lerp(Vec3::splat(0.05), small.ink(p));
        }
        if (0.1..0.3).contains(&f) && (0.7..0.92).contains(&u) {
            c = Vec3::new(0.85, 0.84, 0.8);
            let t = Vec2::new((u - 0.72) / 0.06, (f - 0.12) / 0.15);
            if t.y > 0.0 && t.y < 1.0 && (t.x - 0.5).abs() < 0.5 * (1.0 - t.y) {
                c = Vec3::new(0.85, 0.6, 0.02);
            }
            if u > 0.8 && u < 0.9 && ((f - 0.14) / 0.03).fract() < 0.4 && f < 0.27 {
                c = Vec3::splat(0.05);
            }
        }
        (c, 0.32 + 0.06 * noise2(Vec2::new(u, v) * 300.0, seed), 0.0)
    })
    .with_metallic(move |_, v| if bare(v) { 1.0 } else { 0.0 }, 1024, 1024)
}

impl Pbr {
    fn with_metallic(mut self, f: impl Fn(f32, f32) -> f32, w: u32, h: u32) -> Self {
        for y in 0..h {
            for x in 0..w {
                let k = ((y * w + x) * 4 + 2) as usize;
                self.arm.data[k] = (f((x as f32 + 0.5) / w as f32, (y as f32 + 0.5) / h as f32).clamp(0.0, 1.0) * 255.0) as u8;
            }
        }
        self
    }
}

fn pliers_parts(w: &mut W, m: &M, grip: Vec3, long_nose: bool) -> rrender::Result<(Parts, f32)> {
    let mut steel = MeshBuilder::new();
    let mut plastic = MeshBuilder::new();
    let t = 0.0095;
    let jaw_len = if long_nose { 0.07 } else { 0.045 };
    let jaw: Vec<Vec2> = if long_nose {
        vec![
            Vec2::new(0.0, -0.006),
            Vec2::new(0.011, -0.003),
            Vec2::new(0.009, 0.02),
            Vec2::new(0.004, 0.05),
            Vec2::new(0.0012, jaw_len),
            Vec2::new(0.0, jaw_len),
        ]
    } else {
        vec![
            Vec2::new(0.0, -0.006),
            Vec2::new(0.013, -0.002),
            Vec2::new(0.0135, 0.016),
            Vec2::new(0.009, 0.034),
            Vec2::new(0.003, jaw_len),
            Vec2::new(0.0, jaw_len),
        ]
    };
    let handle_path = |side: f32| -> Vec<Vec3> {
        (0..=14)
            .map(|k| {
                let s = k as f32 / 14.0;
                Vec3::new(side * (0.002 + 0.03 * s - 0.008 * s * s), -0.004 - 0.15 * s, 0.0)
            })
            .collect()
    };
    for side in [1.0f32, -1.0] {
        let mirror = Affine3A::from_scale(Vec3::new(side, 1.0, 1.0));
        steel.add(&plate(&jaw, t), mirror);
        let hp = handle_path(-side);
        steel.add(&sweep(&hp, &rrect(Vec2::ONE, 0.3), |s| Vec2::new(0.012 - 0.003 * s, t * 0.85), Vec3::X, true), Affine3A::IDENTITY);
        let gp: Vec<Vec3> = hp[4..].to_vec();
        plastic.add(
            &sweep(&gp, &rrect(Vec2::ONE, 0.45), |s| Vec2::new(0.0145 - 0.002 * s + 0.002 * smooth(0.9, 1.0, s), 0.0125), Vec3::X, true),
            Affine3A::IDENTITY,
        );
    }
    steel.add(&cyl(0.0115, t * 1.08, 24), Affine3A::from_rotation_x(FRAC_PI_2));
    let mut rest_y = -0.03;
    for k in 0..200 {
        let s = k as f32 / 200.0;
        let x = 0.002 + 0.03 * s - 0.008 * s * s - 0.5 * (0.012 - 0.003 * s);
        if x > WIRE * 1.05 {
            rest_y = -0.004 - 0.15 * s;
            break;
        }
    }
    let grip_mat = w.mat(Material::plastic(grip, 0.45).with_finish(dust(0.3)).with_finish(FinishLayer::scratches(0.3)));
    Ok((w.parts(vec![(steel, m.forged), (plastic, grip_mat)])?, rest_y))
}

fn pliers(w: &mut W, m: &M) -> rrender::Result<()> {
    for (&(i, j), (grip, long, sway)) in PLIERS_HOLES.iter().zip([
        (Vec3::new(0.5, 0.04, 0.03), false, 0.08f32),
        (Vec3::new(0.05, 0.15, 0.45), true, -0.12),
        (Vec3::new(0.6, 0.35, 0.02), false, 0.44),
    ]) {
        let (parts, rest_y) = pliers_parts(w, m, grip, long)?;
        add_hook(w, m, i, j, 0.05, 0.012)?;
        let p = hang_point(i, j, 0.025);
        let q = Quat::from_rotation_z(PI + sway);
        let t = p - q * Vec3::new(0.0, rest_y, 0.0) + Vec3::new(0.0, -WIRE * 2.0, 0.0);
        w.put_parts(&parts, xf(t, q), if long { "long-nose pliers" } else { "slip-joint pliers" });
    }
    Ok(())
}

fn screwdriver_parts(w: &mut W, m: &M, color: Vec3, translucent: bool, shaft_len: f32, flat: bool) -> rrender::Result<Parts> {
    let style = w.rng.below(3);
    let hl = w.r(0.085, 0.11) * [1.0, 0.92, 1.12][style];
    let rmax = w.r(0.0125, 0.0155) * [1.0, 1.18, 0.8][style];
    let (flute_amp, flutes) = [(0.1f32, 3.0f32), (0.0, 3.0), (0.05, 6.0)][style];
    let rings = 40u32;
    let seg = 48u32;
    let mut pos = Vec::new();
    let mut uvs = Vec::new();
    let radius = |y: f32| {
        let t = y / hl;
        let bulge = if style == 1 { 0.12 * (1.0 - ((t - 0.55) / 0.45).powi(2)).max(0.0) } else { 0.0 };
        let rings_mod =
            if style == 2 { 0.04 * ((t * 40.0).sin() * 0.5 + 0.5) * smooth(0.15, 0.25, t) * (1.0 - smooth(0.7, 0.8, t)) } else { 0.0 };
        if t < 0.08 {
            rmax * (0.62 + 0.3 * t / 0.08)
        } else {
            rmax * (0.92 + bulge - rings_mod + 0.08 * (1.0 - ((t - 0.6) / 0.5).powi(2)).max(0.0)) * (1.0 - 0.25 * smooth(0.85, 1.0, t))
        }
    };
    for r in 0..=rings {
        let y = hl * r as f32 / rings as f32;
        let flute_w = smooth(0.12, 0.2, y / hl) * (1.0 - smooth(0.82, 0.92, y / hl));
        for s in 0..=seg {
            let a = TAU * s as f32 / seg as f32;
            let fl = (a * flutes).cos().max(0.0).powi(6);
            let rr = radius(y) * (1.0 - flute_amp * fl * flute_w);
            pos.push(Vec3::new(rr * a.cos(), y, -rr * a.sin()));
            uvs.push(Vec2::new(s as f32 / seg as f32, y));
        }
    }
    let wv = seg + 1;
    let mut idx = Vec::new();
    for r in 0..rings {
        for s in 0..seg {
            let (a, b, c, d) = (r * wv + s, r * wv + s + 1, (r + 1) * wv + s, (r + 1) * wv + s + 1);
            idx.extend([a, b, d, a, d, c]);
        }
    }
    for (y, top) in [(0.0, false), (hl, true)] {
        let c = pos.len() as u32;
        pos.push(Vec3::new(0.0, y, 0.0));
        uvs.push(Vec2::ZERO);
        let ring = if top { rings * wv } else { 0 };
        for s in 0..seg {
            if top {
                idx.extend([c, ring + s, ring + s + 1]);
            } else {
                idx.extend([c, ring + s + 1, ring + s]);
            }
        }
    }
    let mut handle = Mesh::new(pos, idx).with_uvs(uvs);
    wind_to_normals(&mut handle);
    let mut hb = MeshBuilder::new();
    hb.add(&handle, Affine3A::IDENTITY);
    let mut bol = MeshBuilder::new();
    bol.lathe_m(
        &[
            Vec2::new(0.0, -0.001),
            Vec2::new(rmax * 0.62, -0.001),
            Vec2::new(rmax * 0.68, 0.006),
            Vec2::new(rmax * 0.66, 0.012),
            Vec2::new(0.0, 0.012),
        ],
        32,
        Affine3A::IDENTITY,
    );
    let r = 0.003 + 0.0012 * (shaft_len - 0.1).max(0.0) * 5.0;
    let path: Vec<Vec3> = (0..=24).map(|k| Vec3::new(0.0, 0.006 - (shaft_len + 0.006) * k as f32 / 24.0, 0.0)).collect();
    let tip_len = 0.014 / (shaft_len + 0.006);
    let shaft = sweep(
        &path,
        &circ(16),
        move |t| {
            let u = smooth(1.0 - tip_len, 1.0, t);
            if flat { Vec2::new(r * (1.0 + 0.7 * u), r * (1.0 - 0.75 * u)) } else { Vec2::splat(r * (1.0 - 0.8 * u)) }
        },
        Vec3::X,
        true,
    );
    let mut sb = MeshBuilder::new();
    sb.add(&shaft, Affine3A::IDENTITY);
    let handle_mat = if translucent {
        w.mat(
            Material::glass(1.49)
                .tint(Vec3::ONE)
                .absorption(color, 0.012)
                .roughness(0.08)
                .with_finish(FinishLayer::scratches(0.4))
                .with_finish(dust(0.3)),
        )
    } else {
        w.mat(Material::plastic(color, 0.3).clearcoat(0.5, 0.15).with_finish(FinishLayer::scratches(0.5)).with_finish(dust(0.3)))
    };
    w.parts(vec![(hb, handle_mat), (bol, m.rubber), (sb, m.chrome)])
}

fn screwdrivers(w: &mut W, m: &M) -> rrender::Result<()> {
    let (i0, j) = RACK_HOLE;
    let y_top = hole(i0, j).y + 0.012;
    let x0 = hole(i0, j).x - 0.03;
    let width = 0.3;
    let slots = RACK_SLOTS;
    let (sz0, sz1) = (BOARD_Z + 0.028, BOARD_Z + 0.04);
    let mut rack = MeshBuilder::new();
    let h = 0.022;
    rack.add(
        &board(Vec3::new(width, h, sz0 - BOARD_Z), 0.002, 1.0),
        at(Vec3::new(x0 + width * 0.5, y_top - h * 0.5, (BOARD_Z + sz0) * 0.5)),
    );
    rack.add(&board(Vec3::new(width, h, 0.016), 0.002, 2.0), at(Vec3::new(x0 + width * 0.5, y_top - h * 0.5, sz1 + 0.008)));
    let mut prev = 0.0;
    for &s in slots.iter().chain([width + 0.005].iter()) {
        let (a, b) = (prev, (s - 0.005f32).min(width));
        if b > a + 0.001 {
            rack.add(
                &board(Vec3::new(b - a, h, sz1 - sz0 + 0.001), 0.001, s),
                at(Vec3::new(x0 + (a + b) * 0.5, y_top - h * 0.5, (sz0 + sz1) * 0.5)),
            );
        }
        prev = s + 0.005;
    }
    let rack = w.mesh(rack.build())?;
    w.put(rack, m.pine_dark, Affine3A::IDENTITY, "screwdriver rack");
    let mut br = MeshBuilder::new();
    for dx in [0.04, width - 0.04] {
        br.cuboid_m(Vec3::new(x0 + dx - 0.01, y_top - h - 0.05, BOARD_Z), Vec3::new(x0 + dx + 0.01, y_top - h, BOARD_Z + 0.0015));
        br.cuboid_m(Vec3::new(x0 + dx - 0.01, y_top - h - 0.0015, BOARD_Z), Vec3::new(x0 + dx + 0.01, y_top - h, BOARD_Z + 0.045));
    }
    let br = w.mesh(br.build())?;
    w.put(br, m.zinc, Affine3A::IDENTITY, "rack brackets");
    let colors = [
        (Vec3::new(0.55, 0.02, 0.02), true),
        (Vec3::new(0.7, 0.45, 0.02), true),
        (Vec3::new(0.03, 0.12, 0.45), false),
        (Vec3::new(0.02, 0.02, 0.02), false),
        (Vec3::new(0.05, 0.3, 0.06), true),
        (Vec3::new(0.6, 0.1, 0.02), false),
    ];
    let mut k = 0;
    for (n, &s) in slots.iter().enumerate() {
        if n == RACK_EMPTY || n == 6 {
            continue;
        }
        let (color, tr) = colors[k % colors.len()];
        let len = [0.2, 0.08, 0.15, 0.11, 0.18][k % 5];
        let parts = screwdriver_parts(w, m, color, tr, len, k % 2 == 0)?;
        let lean = if n == 1 {
            0.3
        } else if n == 4 {
            -0.12
        } else {
            w.j(0.05)
        };
        let q = Quat::from_rotation_z(lean) * Quat::from_rotation_x(w.j(0.04)) * Quat::from_rotation_y(w.r(0.0, TAU));
        w.put_parts(&parts, xf(Vec3::new(x0 + s, y_top, (sz0 + sz1) * 0.5), q), "screwdriver");
        k += 1;
    }
    let parts = screwdriver_parts(w, m, Vec3::new(0.65, 0.4, 0.02), true, 0.12, false)?;
    let q = Quat::from_rotation_y(0.5) * Quat::from_rotation_z(FRAC_PI_2 - 0.09);
    let t = Vec3::new(-0.08, TOP + 0.0142, 0.66);
    w.put_parts(&parts, xf(t, q), "screwdriver");
    Ok(())
}

fn vise(w: &mut W, m: &M) -> rrender::Result<()> {
    let gap = 0.019;
    let mut body = MeshBuilder::new();
    body.rounded_box(Vec3::new(0.16, 0.022, 0.15), 0.01, 3, at(Vec3::new(0.0, 0.011, -0.075)));
    for s in [-1.0f32, 1.0] {
        body.rounded_box(Vec3::new(0.05, 0.014, 0.05), 0.007, 3, at(Vec3::new(s * 0.085, 0.007, -0.03)));
        body.rounded_box(Vec3::new(0.05, 0.014, 0.05), 0.007, 3, at(Vec3::new(s * 0.085, 0.007, -0.125)));
    }
    body.add(&cyl(0.064, 0.014, 48), at(Vec3::new(0.0, 0.029, -0.075)));
    body.add(
        &lathe(&[(0.0, 0.0), (0.062, 0.0), (0.06, 0.012), (0.05, 0.02), (0.0, 0.02)].map(|(a, b)| Vec2::new(a, b)), 48),
        at(Vec3::new(0.0, 0.035, -0.075)),
    );
    body.rounded_box(Vec3::new(0.125, 0.09, 0.125), 0.022, 4, at(Vec3::new(0.0, 0.036 + 0.045, -0.075)));
    body.rounded_box(Vec3::new(0.145, 0.055, 0.042), 0.012, 4, at(Vec3::new(0.0, 0.1425, -0.031)));
    body.rounded_box(Vec3::new(0.05, 0.05, 0.05), 0.012, 3, xf(Vec3::new(0.0, 0.11, -0.06), Quat::from_rotation_x(0.78)));
    body.rounded_box(Vec3::new(0.145, 0.055, 0.04), 0.012, 4, at(Vec3::new(0.0, 0.1425, gap + 0.026)));
    body.rounded_box(Vec3::new(0.1, 0.08, 0.06), 0.016, 4, at(Vec3::new(0.0, 0.085, gap + 0.045)));
    body.rounded_box(Vec3::new(0.058, 0.044, 0.2), 0.006, 3, at(Vec3::new(0.0, 0.085, gap - 0.06)));
    let mut rails = MeshBuilder::new();
    for s in [-1.0f32, 1.0] {
        rails.add(&cyl(0.0055, 0.17, 20), xf(Vec3::new(s * 0.042, 0.062, gap - 0.04), Quat::from_rotation_x(FRAC_PI_2)));
    }
    let mut anvil = MeshBuilder::new();
    anvil.rounded_box(Vec3::new(0.075, 0.024, 0.06), 0.003, 2, at(Vec3::new(0.0, 0.126 + 0.012 + 0.0, -0.105)));
    let mut jaws = MeshBuilder::new();
    for (z, s) in [(-0.0045, 1.0f32), (gap + 0.0045, -1.0)] {
        jaws.rounded_box(Vec3::new(0.128, 0.04, 0.009), 0.0015, 2, at(Vec3::new(0.0, 0.148, z)));
        for k in 0..12 {
            jaws.rounded_box(Vec3::new(0.126, 0.0012, 0.0012), 0.0004, 1, at(Vec3::new(0.0, 0.131 + k as f32 * 0.0032, z + s * 0.0045)));
        }
        for dx in [-0.04, 0.04] {
            jaws.add(&cyl(0.004, 0.003, 16), xf(Vec3::new(dx, 0.148, z + s * 0.0045 + s * 0.0005), Quat::from_rotation_x(FRAC_PI_2)));
        }
    }
    let mut screw = MeshBuilder::new();
    screw.add(&cyl(0.0105, 0.22, 24), xf(Vec3::new(0.0, 0.07, gap - 0.0), Quat::from_rotation_x(FRAC_PI_2)));
    screw.add(&cyl(0.02, 0.022, 32), xf(Vec3::new(0.0, 0.07, gap + 0.085), Quat::from_rotation_x(FRAC_PI_2)));
    let slide = w.r(0.04, 0.07);
    screw.add(&cyl(0.0075, 0.22, 24), xf(Vec3::new(slide, 0.07, gap + 0.086), Quat::from_rotation_z(FRAC_PI_2)));
    for x in [slide - 0.11, slide + 0.11] {
        screw.add(&sphere(0.0125, 24, 12), at(Vec3::new(x + x.signum() * 0.009, 0.07, gap + 0.086)));
    }
    let mut bolts = MeshBuilder::new();
    for (dx, dz) in [(-0.065, -0.14), (0.065, -0.14), (-0.065, -0.01), (0.065, -0.01)] {
        bolts.add(&cyl(0.008, 0.008, 6), at(Vec3::new(dx, 0.026, dz)));
    }
    let chips = w.grime("SurfaceImperfections004", 0.7, 0.2);
    let paint = w.mat(
        Material::plastic(Vec3::new(0.05, 0.13, 0.24), 0.42)
            .clearcoat(0.4, 0.3)
            .with_finish(paint_chips())
            .with_finish(chips)
            .with_finish(dust(0.6))
            .with_finish(FinishLayer::scratches(0.4)),
    );
    let parts =
        w.parts(vec![(body, paint), (anvil, m.forged), (jaws, m.forged), (screw, m.chrome), (rails, m.steel), (bolts, m.black_oxide)])?;
    let origin = Vec3::new(-0.6, TOP, FRONT + 0.012);
    let q = Quat::from_rotation_y(0.02);
    w.put_parts(&parts, xf(origin, q), "bench vise");
    let b = w.mesh(board(Vec3::new(0.32, 0.085, gap), 0.0015, 5.0))?;
    w.put(b, m.pine, xf(origin + q * Vec3::new(0.05, 0.11 + 0.0425 + 0.0015, gap * 0.5), q), "board in vise");
    Ok(())
}

fn clamp_lamp(w: &mut W, m: &M) -> rrender::Result<(Vec3, Vec3)> {
    let (cx, cz) = (-1.0, 0.2);
    let mut clamp = MeshBuilder::new();
    clamp.rounded_box(Vec3::new(0.07, 0.012, 0.05), 0.003, 2, at(Vec3::new(cx + 0.025, TOP + 0.006, cz)));
    clamp.rounded_box(Vec3::new(0.014, 0.12, 0.05), 0.003, 2, at(Vec3::new(cx - 0.007, TOP - 0.048, cz)));
    clamp.rounded_box(Vec3::new(0.06, 0.012, 0.05), 0.003, 2, at(Vec3::new(cx + 0.02, TOP - 0.07 - 0.006 - 0.025, cz)));
    let mut knob = MeshBuilder::new();
    knob.add(&cyl(0.004, 0.035, 12), at(Vec3::new(cx + 0.03, TOP - 0.07 - 0.0125, cz)));
    knob.add(&cyl(0.014, 0.012, 24), at(Vec3::new(cx + 0.03, TOP - 0.12, cz)));
    let p0 = Vec3::new(cx + 0.03, TOP + 0.012, cz);
    let p1 = p0 + Vec3::new(0.0, 0.07, 0.0);
    let p2 = Vec3::new(-0.86, 1.42, 0.3);
    let p3 = Vec3::new(-0.6, 1.5, 0.5);
    let target = Vec3::new(-0.3, TOP, 0.52);
    let d = (target - p3).normalize();
    let mut rods = MeshBuilder::new();
    rods.add(&cyl(0.009, 0.07, 24), at((p0 + p1) * 0.5));
    for (a, b) in [(p1, p2), (p2, p3)] {
        let along = (b - a).normalize();
        let side = along.cross(Vec3::Y).normalize_or(Vec3::X) * 0.012;
        for s in [-1.0, 1.0] {
            rods.tube(&[a + side * s, b + side * s], 0.0035, 12, false);
        }
        let spring_a = a + along * 0.04 + side.cross(along).normalize() * 0.01;
        let len = (b - a).length() * 0.55;
        let (u, v) = (side.normalize(), side.normalize().cross(along));
        let pts: Vec<Vec3> = (0..=400)
            .map(|k| {
                let t = k as f32 / 400.0;
                let a = t * 70.0 * TAU;
                spring_a + along * (len * t) + (u * a.cos() + v * a.sin()) * 0.0035
            })
            .collect();
        rods.tube(&pts, 0.0006, 6, false);
    }
    let mut joints = MeshBuilder::new();
    for (p, axis) in [(p1, (p2 - p1).cross(Vec3::Y)), (p2, (p3 - p2).cross(Vec3::Y)), (p3, d.cross(Vec3::Y))] {
        let q = Quat::from_rotation_arc(Vec3::Y, axis.normalize_or(Vec3::X));
        joints.add(&cyl(0.011, 0.04, 24), xf(p, q));
        for s in [-1.0, 1.0] {
            joints.add(&cyl(0.008, 0.008, 6), xf(p + axis.normalize_or(Vec3::X) * 0.024 * s, q));
        }
    }
    let q = Quat::from_rotation_arc(Vec3::Y, d);
    let throat = p3 + d * 0.025;
    let outer: Vec<Vec2> = [(0.0, 0.0), (0.024, 0.0), (0.03, 0.01), (0.033, 0.03), (0.06, 0.08), (0.08, 0.12), (0.082, 0.124)]
        .iter()
        .map(|&(r, h)| Vec2::new(r, h))
        .collect();
    let inner: Vec<Vec2> =
        [(0.0795, 0.1235), (0.0575, 0.081), (0.0305, 0.031), (0.028, 0.012), (0.0, 0.012)].iter().map(|&(r, h)| Vec2::new(r, h)).collect();
    let mut shade = MeshBuilder::new();
    shade.lathe_m(&outer, 64, xf(throat, q));
    let mut shade_in = MeshBuilder::new();
    shade_in.lathe_m(&inner, 64, xf(throat, q));
    let mut socket = MeshBuilder::new();
    socket.add(&cyl(0.017, 0.03, 24), xf(throat + d * 0.028, q));
    let bulb = throat + d * 0.07;
    let green =
        w.mat(Material::plastic(Vec3::new(0.04, 0.12, 0.07), 0.3).clearcoat(0.7, 0.1).with_finish(paint_chips()).with_finish(dust(0.8)));
    let white = w.mat(Material::plastic(Vec3::splat(0.75), 0.35));
    let bakelite = w.mat(Material::plastic(Vec3::new(0.06, 0.03, 0.02), 0.3));
    let cord: Vec<Vec3> = vec![
        throat - d * 0.01 + Vec3::new(0.0, 0.02, 0.0),
        p3 + Vec3::new(-0.03, 0.03, -0.02),
        (p3 + p2) * 0.5 + Vec3::new(0.0, 0.03, -0.025),
        p2 + Vec3::new(-0.01, 0.0, -0.03),
        (p2 + p1) * 0.5 + Vec3::new(-0.02, -0.0, -0.03),
        p1 + Vec3::new(-0.025, -0.01, -0.02),
        Vec3::new(cx + 0.0, TOP + 0.02, cz - 0.04),
        Vec3::new(cx - 0.03, TOP - 0.05, cz - 0.08),
        Vec3::new(cx - 0.02, 0.4, 0.06),
    ];
    let cord = spline(&cord, 8);
    let mut cb = MeshBuilder::new();
    cb.tube(&cord, 0.0028, 10, false);
    let cord_mat = w.mat(Material::plastic(Vec3::splat(0.03), 0.5));
    let parts = w.parts(vec![
        (clamp, m.black_oxide),
        (knob, m.black_plastic),
        (rods, m.chrome),
        (joints, m.black_plastic),
        (shade, green),
        (shade_in, white),
        (socket, bakelite),
        (cb, cord_mat),
    ])?;
    w.put_parts(&parts, Affine3A::IDENTITY, "clamp lamp");
    Ok((bulb, d))
}

fn f_clamp(w: &mut W, m: &M) -> rrender::Result<()> {
    let bt = 0.022;
    let b = w.mesh(board(Vec3::new(0.46, bt, 0.21), 0.0015, 7.0))?;
    let bq = Quat::from_rotation_y(-0.18);
    let grime = w.grime("SurfaceImperfections002", 0.7, 0.15);
    let used = w.mat(
        w.s.material(m.pine)
            .clone()
            .with_finish(FinishLayer {
                color: Some(Vec3::new(0.55, 0.4, 0.24)),
                threshold: 0.3,
                softness: 0.3,
                strength: 0.9,
                upward: 1.0,
                roughness: Some(0.95),
                ..FinishLayer::new(Mask::Noise, 0.008)
            })
            .with_finish(grime),
    );
    let bc = Vec3::new(0.7, TOP + bt * 0.5, 0.64);
    w.put(b, used, xf(bc, bq), "clamped board");
    let line = w.mesh(cuboid(Vec3::new(0.0006, 0.00005, 0.19)))?;
    let graphite = w.mat(Material::plastic(Vec3::splat(0.06), 0.45));
    for (dx, a) in [(-0.12f32, 0.0f32), (-0.1, 0.02), (0.05, 0.0), (0.15, -0.6)] {
        w.put(line, graphite, xf(bc + bq * Vec3::new(dx, bt * 0.5 + 0.00003, 0.0), bq * Quat::from_rotation_y(a)), "pencil line");
    }
    let (x, bar_z) = (0.86, FRONT + 0.035);
    let mut bar = MeshBuilder::new();
    bar.rounded_box(Vec3::new(0.007, 0.32, 0.022), 0.0015, 2, at(Vec3::new(x, TOP - 0.13 + 0.06, bar_z)));
    let mut jaws = MeshBuilder::new();
    let jaw_top = TOP + bt;
    jaws.rounded_box(Vec3::new(0.022, 0.03, 0.1), 0.005, 3, at(Vec3::new(x, jaw_top + 0.0035 + 0.015 + 0.0, bar_z - 0.04)));
    jaws.rounded_box(Vec3::new(0.022, 0.03, 0.1), 0.005, 3, at(Vec3::new(x, TOP - 0.07 - 0.06, bar_z - 0.04)));
    let mut pads = MeshBuilder::new();
    pads.add(&cyl(0.014, 0.0035, 24), at(Vec3::new(x, jaw_top + 0.00175, bar_z - 0.075)));
    pads.add(&cyl(0.014, 0.0035, 24), at(Vec3::new(x, TOP - 0.07 - 0.00175, bar_z - 0.075)));
    let mut screw = MeshBuilder::new();
    screw.add(&cyl(0.0055, 0.1, 16), at(Vec3::new(x, TOP - 0.07 - 0.05, bar_z - 0.075)));
    let mut handle = MeshBuilder::new();
    handle.add(
        &axial(lathe(
            &[
                Vec2::new(0.0, 0.0),
                Vec2::new(0.012, 0.0),
                Vec2::new(0.0145, 0.03),
                Vec2::new(0.0135, 0.07),
                Vec2::new(0.011, 0.085),
                Vec2::new(0.0, 0.086),
            ],
            32,
        )),
        at(Vec3::new(x, TOP - 0.07 - 0.1 - 0.086, bar_z - 0.075)),
    );
    let parts = w.parts(vec![(bar, m.zinc), (jaws, m.red_paint), (pads, m.black_plastic), (screw, m.steel), (handle, m.hickory)])?;
    w.put_parts(&parts, Affine3A::IDENTITY, "F-clamp");
    Ok(())
}

fn offcuts(w: &mut W, m: &M) -> rrender::Result<()> {
    let mut y = TOP;
    for k in 0..4 {
        let (len, wd, th) = (w.r(0.18, 0.42), w.r(0.07, 0.14), [0.019, 0.022, 0.038, 0.019][k]);
        let b = w.mesh(board(Vec3::new(len, th, wd), 0.0015, k as f32 * 3.3))?;
        let q = Quat::from_rotation_y(w.j(0.5) + 0.6);
        let p = Vec3::new(-0.8 + w.j(0.04), y + th * 0.5, 0.2 + w.j(0.04));
        let mat = if k == 2 { m.pine_dark } else { m.pine };
        w.put(b, mat, xf(p, q), "offcut");
        y += th;
        if k == 3 {
            let parts = chisel_parts(w, m, 0.019, Vec3::new(0.5, 0.05, 0.03))?;
            let dir = q * Vec3::X;
            let tilt = (0.0148f32 / 0.2).asin();
            let tip = p + Vec3::new(0.0, th * 0.5 + 0.0013, 0.0) - dir * 0.11;
            w.put_parts(&parts, xf(tip, q * Quat::from_rotation_z(tilt)), "chisel");
        }
    }
    let cp = Vec3::new(-0.5, TOP, 0.1);
    let (cr, ch) = (0.05, 0.13);
    let can = w.mesh(lathe(
        &[
            (0.0, 0.0),
            (cr - 0.003, 0.0),
            (cr, 0.003),
            (cr, ch - 0.004),
            (cr + 0.002, ch - 0.002),
            (cr, ch),
            (cr - 0.001, ch),
            (cr - 0.001, 0.002),
            (0.0, 0.002),
        ]
        .map(|(a, b)| Vec2::new(a, b)),
        48,
    ))?;
    let grime = w.grime("SurfaceImperfections018", 0.8, 0.1);
    let can_mat = w.mat(Material::metal(Vec3::new(0.65, 0.62, 0.58), 0.3).with_finish(grime).with_finish(dust(0.6)));
    w.put(can, can_mat, at(cp), "coffee can");
    for k in 0..7 {
        let a = TAU * k as f32 / 7.0 + w.j(0.3);
        let foot = Vec2::from_angle(a) * w.r(0.0, cr * 0.6);
        let lean_to = Vec2::from_angle(a + PI + w.j(0.6)) * (cr - 0.008);
        let (len, kind) = (w.r(0.17, 0.24), k % 4);
        let dir = (lean_to - foot).extend(0.0);
        let d3 = Vec3::new(dir.x, ch - 0.004, dir.y).normalize();
        let q = Quat::from_rotation_arc(Vec3::Y, d3) * Quat::from_rotation_y(w.r(0.0, TAU));
        let base = cp + Vec3::new(foot.x, 0.004, foot.y);
        match kind {
            0 | 2 => {
                let color = [Vec3::new(0.7, 0.45, 0.02), Vec3::new(0.05, 0.2, 0.1), Vec3::new(0.5, 0.03, 0.02)][w.rng.below(3)];
                let parts = pencil(w, m, len * 0.9, color)?;
                w.put_parts(&parts, xf(base + d3 * 0.003, q), "pencil");
            }
            1 => {
                let mut handle = MeshBuilder::new();
                handle.lathe_m(
                    &[(0.0, 0.0), (0.005, 0.0), (0.006, 0.1), (0.004, 0.15), (0.0, 0.152)].map(|(a, b)| Vec2::new(a, b)),
                    20,
                    Affine3A::IDENTITY,
                );
                let mut ferrule = MeshBuilder::new();
                ferrule.rounded_box(Vec3::new(0.026, 0.03, 0.009), 0.003, 2, at(Vec3::new(0.0, 0.165, 0.0)));
                let mut bristles = MeshBuilder::new();
                bristles.rounded_box(Vec3::new(0.024, 0.04, 0.007), 0.002, 2, at(Vec3::new(0.0, 0.2, 0.0)));
                let red = w.mat(Material::plastic(Vec3::new(0.4, 0.05, 0.03), 0.4).with_finish(paint_chips()));
                let bristle = w.mat(Material::plastic(Vec3::new(0.05, 0.04, 0.03), 0.8).with_finish(FinishLayer {
                    color: Some(Vec3::new(0.6, 0.6, 0.55)),
                    threshold: 0.4,
                    ..FinishLayer::new(Mask::Noise, 0.01)
                }));
                let parts = w.parts(vec![(handle, red), (ferrule, m.zinc), (bristles, bristle)])?;
                w.put_parts(&parts, xf(base, q), "paint brush");
            }
            _ => {
                let rule = w.mesh(rounded_box(Vec3::new(0.025, 0.3, 0.001), 0.0004, 1))?;
                w.put(rule, m.steel, xf(base + d3 * 0.15, q), "steel rule");
            }
        }
    }
    let dowel = w.mesh(axial(cyl(0.0095, 0.3, 24)))?;
    w.put(dowel, m.pine, xf(Vec3::new(-0.6, TOP + 0.0095, 0.42), Quat::from_rotation_y(0.9) * Quat::from_rotation_z(FRAC_PI_2)), "dowel");
    Ok(())
}

fn shaving_mesh(rng: &mut Rng) -> Mesh {
    let turns = rng.range(&(0.4..1.5));
    let r0 = rng.range(&(0.011..0.026));
    let width = rng.range(&(0.008..0.024));
    let twist = rng.range(&(-0.9..0.9));
    let th = 0.00025;
    let (nu, nv) = (72usize, 6usize);
    let seed = (rng.f32() * 1000.0) as u32;
    let mut pos = Vec::new();
    let mut uvs = Vec::new();
    let mut idx = Vec::new();
    let length = turns * TAU * r0 * 1.7;
    let uoff = rng.f32();
    for side in 0..2 {
        let base = pos.len() as u32;
        for i in 0..=nu {
            let t = i as f32 / nu as f32;
            let a = t * turns * TAU;
            let rad = r0 * (1.0 + 0.8 * t) * (1.0 + 0.25 * (noise2(Vec2::new(t * 7.0, 1.0), seed) - 0.5));
            let radial = Vec3::new(a.cos(), a.sin(), 0.0);
            let drift = t * width * 0.8;
            let ends = smooth(0.0, 0.08, t) * smooth(1.0, 0.9, t);
            let rag = (1.0 - 0.3 * noise2(Vec2::new(t * 14.0, 0.0), seed)) * (0.35 + 0.65 * ends);
            let phi = twist * (t - 0.5);
            let wdir = Vec3::Z * phi.cos() + radial * phi.sin();
            for j in 0..=nv {
                let s = j as f32 / nv as f32 - 0.5;
                let crumple = 0.0015 * (noise2(Vec2::new(t * 30.0, s * 4.0), seed + 1) - 0.5) + 0.0008 * (s * 9.0 + t * 20.0).sin();
                let c = radial * (rad + crumple - side as f32 * th);
                pos.push(c + Vec3::Z * drift + wdir * (s * width * rag));
                uvs.push(Vec2::new(t * length + uoff, s * width + uoff));
            }
        }
        let w = nv as u32 + 1;
        for i in 0..nu as u32 {
            for j in 0..nv as u32 {
                let (a, b, c, d) = (base + i * w + j, base + i * w + j + 1, base + (i + 1) * w + j, base + (i + 1) * w + j + 1);
                if side == 0 {
                    idx.extend([a, c, d, a, d, b]);
                } else {
                    idx.extend([a, d, c, a, b, d]);
                }
            }
        }
    }
    Mesh::new(pos, idx).with_uvs(uvs)
}

fn shavings(w: &mut W, m: &M) -> rrender::Result<()> {
    let meshes: Vec<Mesh> = (0..10).map(|_| shaving_mesh(&mut w.rng)).collect();
    let ids: Vec<MeshId> = meshes.iter().map(|ms| w.s.add_mesh(ms.clone())).collect::<rrender::Result<_>>()?;
    let spots: Vec<(Vec2, f32, f32, usize)> = vec![
        (Vec2::new(-0.42, 0.62), 0.12, TOP, 34),
        (Vec2::new(-0.48, 0.5), 0.06, TOP, 8),
        (Vec2::new(-0.74, 0.58), 0.06, TOP, 7),
        (Vec2::new(-0.2, 0.69), 0.06, TOP, 3),
        (Vec2::new(-0.47, 0.7), 0.08, TOP, 3),
        (Vec2::new(-0.55, 0.95), 0.3, 0.0, 30),
        (Vec2::new(-0.2, 0.85), 0.25, 0.0, 8),
    ];
    for (c, spread, y, count) in spots {
        for _ in 0..count {
            let k = w.rng.below(ids.len());
            let q = Quat::from_rotation_y(w.r(0.0, TAU)) * Quat::from_rotation_x(w.j(0.25)) * Quat::from_rotation_z(w.r(0.0, TAU));
            let s = w.r(0.7, 1.05);
            let lift = -min_y(&meshes[k], xfs(Vec3::ZERO, q, s));
            let p = Vec2::new(c.x + w.rng.normal() * spread * 0.5, c.y + w.rng.normal() * spread * 0.35);
            let near_tools = KEEP_OUT.iter().any(|&(a, b)| sdf::segment(p, a, b) < 0.035);
            let near_notebook = (p - Vec2::new(-0.05, 0.5)).abs().max_element() < 0.15;
            if y > 0.5
                && (p.y > FRONT - 0.02
                    || (p.x > -0.7 && p.x < -0.5 && p.y > 0.57)
                    || p.distance(PLANE_AT) < 0.15
                    || near_tools
                    || near_notebook)
            {
                continue;
            }
            w.put(ids[k], m.shaving, xfs(Vec3::new(p.x, y + lift - 0.0003, p.y), q, s), "wood shaving");
        }
    }
    let speck = w.s.add_texture(images::texture(512, 512, |u, v| {
        let g = hash((u * 512.0) as i32, (v * 512.0) as i32, 17);
        srgb(Vec3::new(0.55, 0.4, 0.24) * (0.75 + 0.45 * g) * (0.9 + 0.2 * noise2(Vec2::new(u, v) * 60.0, 18)))
    }))?;
    let speck_n = w.s.add_texture(images::normal_map(512, 512, 0.0015, |u, v| hash((u * 512.0) as i32, (v * 512.0) as i32, 19)))?;
    let sawdust = w.mat(Material {
        normal_texture: Some(speck_n),
        uv_scale: Vec2::splat(1.0 / 0.03),
        ..Material::diffuse(Vec3::ONE).base_texture(speck)
    });
    for (c, sz, hgt, y) in [
        (Vec2::new(-0.44, 0.66), Vec2::new(0.16, 0.1), 0.006, TOP),
        (Vec2::new(-0.76, 0.64), Vec2::new(0.1, 0.08), 0.004, TOP),
        (Vec2::new(-0.6, 0.86), Vec2::new(0.4, 0.3), 0.008, 0.0),
    ] {
        let seed = (c.x * 100.0).abs() as u32;
        let hf = mesh::heightfield(sz, [64, 48], |x, z| {
            let e = ((x / (sz.x * 0.45)).powi(2) + (z / (sz.y * 0.45)).powi(2)) * (0.6 + 0.8 * fbm2(Vec2::new(x, z) * 30.0, 3, seed + 3));
            let q = Vec2::new(x, z);
            let mound = (-e * (2.0 + 1.5 * fbm2(q * 25.0, 3, seed + 1))).exp();
            hgt * mound * (0.5 + 0.9 * fbm2(q * 60.0, 4, seed)) + 0.0004 * noise2(q * 1500.0, seed + 2) * mound - 0.0007
        });
        let id = w.mesh(hf)?;
        let q = Quat::from_rotation_y(w.r(0.0, TAU));
        w.put(id, sawdust, xf(Vec3::new(c.x, y, c.y), q), "sawdust");
    }
    let chip = w.mesh(rounded_box(Vec3::new(0.006, 0.0012, 0.003), 0.0004, 1))?;
    for _ in 0..240 {
        let p = Vec2::new(-0.45 + w.rng.normal() * 0.22, 0.58 + w.rng.normal() * 0.08);
        if p.y > FRONT - 0.005 || p.y < 0.06 || (p.x > -0.69 && p.x < -0.51 && p.y > 0.57) || p.distance(PLANE_AT) < 0.13 {
            continue;
        }
        let s = w.r(0.6, 2.0);
        let q = Quat::from_rotation_y(w.r(0.0, TAU));
        let sz = s * w.r(0.7, 1.5);
        w.put(
            chip,
            m.shaving,
            Affine3A::from_scale_rotation_translation(Vec3::new(s, 1.0, sz), q, Vec3::new(p.x, TOP + 0.0006, p.y)),
            "wood chip",
        );
    }
    let flake = w.mesh(cuboid(Vec3::new(0.0016, 0.0003, 0.0011)))?;
    let dust_mat = w.mat(Material::diffuse(Vec3::new(0.58, 0.44, 0.28)));
    let grit_mat = w.mat(Material::plastic(Vec3::new(0.05, 0.045, 0.04), 0.6));
    let spark_mat = w.mat(Material::plastic(Vec3::new(0.3, 0.12, 0.04), 0.7));
    for (c, spread, n, mat) in [
        (Vec2::new(-0.08, 0.66), Vec2::new(0.05, 0.025), 260, dust_mat),
        (Vec2::new(0.36, 0.64), Vec2::new(0.04, 0.02), 160, dust_mat),
        (Vec2::new(-0.62, 0.32), Vec2::new(0.06, 0.04), 200, dust_mat),
        (Vec2::new(-0.45, 0.66), Vec2::new(0.1, 0.04), 700, dust_mat),
        (Vec2::new(-0.75, 0.62), Vec2::new(0.05, 0.05), 300, dust_mat),
        (Vec2::new(-0.4, 0.05), Vec2::new(0.35, 0.01), 900, dust_mat),
        (Vec2::new(-0.88, 0.07), Vec2::new(0.05, 0.03), 300, dust_mat),
        (Vec2::new(GRINDER_X, 0.3), Vec2::new(0.05, 0.03), 60, grit_mat),
        (Vec2::new(GRINDER_X, 0.3), Vec2::new(0.06, 0.03), 30, spark_mat),
        (Vec2::new(-0.3, 0.5), Vec2::new(0.25, 0.12), 600, dust_mat),
    ] {
        for _ in 0..n {
            let p = c + Vec2::new(w.rng.normal() * spread.x, w.rng.normal() * spread.y);
            let near_grinder = (p.x - GRINDER_X).abs() < 0.1 && p.y > 0.08 && p.y < 0.25;
            if p.y > FRONT - 0.003
                || p.y < 0.032
                || p.distance(PLANE_AT) < 0.13
                || (p.x > -0.69 && p.x < -0.51 && p.y > 0.57)
                || near_grinder
            {
                continue;
            }
            let q = Quat::from_rotation_y(w.r(0.0, TAU));
            let s = w.r(0.6, 1.8);
            w.put(flake, mat, xfs(Vec3::new(p.x, TOP + 0.00015 * s, p.y), q, s), "sawdust");
        }
    }
    for k in 0..9 {
        let len = w.r(0.15, 0.3);
        let width = w.r(0.008, 0.03);
        let (start, yaw) = (Vec2::new(w.r(-0.5, -0.28), w.r(0.5, 0.66)), w.r(-0.6, 0.6) + FRAC_PI_2);
        let over_edge = k < 4;
        let dir = Vec2::from_angle(yaw);
        let seed = w.rng.below(1000) as u32;
        let mut path = Vec::new();
        let n = 40;
        for i in 0..=n {
            let t = i as f32 / n as f32;
            let s = t * len;
            let wave = 0.004 * (s * 40.0 + seed as f32).sin().abs() + 0.003 * noise2(Vec2::new(s * 20.0, 0.0), seed);
            let mut p = start + dir * s + Vec2::new(-dir.y, dir.x) * 0.02 * (s * 9.0).sin();
            let mut y = TOP + 0.0004 + wave * smooth(0.0, 0.03, s);
            if over_edge && p.y > FRONT {
                let drop = p.y - FRONT;
                p.y = FRONT + 0.004 + 0.01 * (drop * 12.0).sin().abs();
                y = TOP - drop;
            }
            if !over_edge && p.y > FRONT - 0.02 {
                break;
            }
            path.push(Vec3::new(p.x, y, p.y));
        }
        if path.len() < 4
            || path.iter().any(|p| Vec2::new(p.x, p.z).distance(PLANE_AT) < 0.13 || (p.x > -0.69 && p.x < -0.51 && p.z > 0.57))
        {
            continue;
        }
        let mesh = w.mesh(ribbon(&path, width, seed))?;
        w.put(mesh, m.shaving, Affine3A::IDENTITY, "wood shaving ribbon");
    }
    for _ in 0..8 {
        let len = w.r(0.15, 0.35);
        let (start, yaw, seed) = (Vec2::new(w.r(-0.8, -0.3), w.r(0.8, 1.1)), w.r(0.0, TAU), w.rng.below(1000) as u32);
        let dir = Vec2::from_angle(yaw);
        let path: Vec<Vec3> = (0..=30)
            .map(|i| {
                let s = len * i as f32 / 30.0;
                let p = start + dir * s;
                Vec3::new(p.x, 0.0004 + 0.006 * (s * 25.0 + seed as f32).sin().abs(), p.y)
            })
            .collect();
        let width = w.r(0.02, 0.035);
        let mesh = w.mesh(ribbon(&path, width, seed))?;
        w.put(mesh, m.shaving, Affine3A::IDENTITY, "wood shaving ribbon");
    }
    Ok(())
}

fn ribbon(path: &[Vec3], width: f32, seed: u32) -> Mesh {
    let mut mesh = Mesh::default();
    let th = 0.00025;
    let n = path.len();
    let main = (path[n - 1] - path[0]).with_y(0.0).normalize_or(Vec3::X);
    let across = main.cross(Vec3::Y).normalize_or(Vec3::Z);
    for side in [1.0f32, -1.0] {
        let base = mesh.positions.len() as u32;
        let mut along = 0.0;
        for i in 0..n {
            if i > 0 {
                along += path[i].distance(path[i - 1]);
            }
            let t = (path[(i + 1).min(n - 1)] - path[i.saturating_sub(1)]).normalize_or(main);
            let up = across.cross(t).normalize_or(Vec3::Y);
            let up = if up.y < 0.0 && t.y.abs() < 0.5 { -up } else { up };
            let rag = 1.0 - 0.3 * noise2(Vec2::new(along * 40.0, 0.0), seed);
            let taper = smooth(0.0, 0.03, along).max(0.3);
            for s in [-0.5f32, 0.5] {
                mesh.positions.push(path[i] + across * s * width * rag * taper - up * th * (1.0 - side) * 0.5);
                mesh.normals.push(up * side);
                mesh.uvs.push(Vec2::new(along, s * width));
            }
        }
        for i in 0..n as u32 - 1 {
            let (a, b, c, d) = (base + 2 * i, base + 2 * i + 1, base + 2 * i + 2, base + 2 * i + 3);
            mesh.indices.extend([a, c, d, a, d, b]);
        }
    }
    wind_to_normals(&mut mesh);
    mesh
}

fn debris(w: &mut W, m: &M) -> rrender::Result<()> {
    let hw = hardware(w)?;
    let mats = [m.zinc, m.black_oxide, m.zinc];
    let mut grid = HeightGrid::new(Vec2::new(-0.1, 0.45), Vec2::new(0.05, 0.56), 0.002, TOP + 0.0055);
    scatter_hardware(w, &hw, &mats, &mut grid, Vec2::new(-0.03, 0.5), 0.012, 0.0, 3, "screw on notebook");
    let mut grid = HeightGrid::new(Vec2::new(-0.2, 0.55), Vec2::new(-0.1, 0.68), 0.002, TOP);
    scatter_hardware(w, &hw, &mats, &mut grid, Vec2::new(-0.15, 0.62), 0.012, 0.0, 4, "screw");
    let mut grid = HeightGrid::new(Vec2::new(-0.6, 0.8), Vec2::new(0.6, 1.4), 0.002, 0.0);
    scatter_hardware(w, &hw, &mats, &mut grid, Vec2::new(0.0, 1.0), 0.2, 0.0, 12, "screw on floor");
    let path =
        spline(&[Vec3::new(0.0, 0.0, 0.0), Vec3::new(0.022, 0.0, 0.0), Vec3::new(0.034, 0.0, 0.008), Vec3::new(0.05, 0.0, 0.012)], 6);
    let mut nail = MeshBuilder::new();
    nail.add(&sweep(&path, &circ(10), |t| Vec2::splat(0.0014 * (1.0 - 0.6 * smooth(0.9, 1.0, t))), Vec3::Y, true), Affine3A::IDENTITY);
    nail.add(&cyl(0.0036, 0.0008, 16), xf(Vec3::new(-0.0004, 0.0, 0.0), Quat::from_rotation_z(FRAC_PI_2)));
    let nail = w.mesh(nail.build())?;
    w.put(nail, m.zinc, xf(Vec3::new(-0.68, TOP + 0.0036, 0.4), Quat::from_rotation_y(0.7)), "bent nail");
    let frill = |r0: f32, r1: f32| {
        let mut f = lathe(&[Vec2::new(r0, 0.0), Vec2::new(r1, 0.0022), Vec2::new(r1 - 0.0003, 0.0024), Vec2::new(r0 - 0.0003, 0.0002)], 24);
        for p in &mut f.positions {
            let a = p.z.atan2(p.x);
            p.y += 0.0006 * (a * 7.0).sin() * (p.x * p.x + p.z * p.z).sqrt() / r1;
        }
        f.compute_normals();
        f
    };
    let cedar = w.mat(Material::diffuse(Vec3::new(0.55, 0.36, 0.22)));
    let fr = w.mesh(frill(0.002, 0.008))?;
    for (x, z) in [(0.1, 0.42), (0.115, 0.43), (-0.54, 0.35), (-0.52, 0.31), (-0.03, 0.43)] {
        let q = Quat::from_rotation_y(w.r(0.0, TAU)) * Quat::from_rotation_x(w.j(0.2));
        w.put(fr, cedar, xf(Vec3::new(x, TOP + 0.0006, z), q), "pencil shaving");
    }
    Ok(())
}

struct Hardware {
    screws: Vec<(MeshId, f32, f32, f32)>,
    flats: Vec<(MeshId, f32, f32)>,
}

fn screw_mesh(len: f32, r: f32, head_r: f32, pan: bool) -> Mesh {
    let mut prof = vec![Vec2::new(0.0, 0.0), Vec2::new(r * 0.35, 0.0015)];
    let pitch = r * 0.9;
    let mut y = 0.003;
    let thread_end = len - 0.006;
    while y < thread_end {
        prof.push(Vec2::new(r * 0.68, y));
        prof.push(Vec2::new(r, y + pitch * 0.45));
        y += pitch;
    }
    let hh = if pan { head_r * 0.7 } else { head_r * 0.75 };
    prof.push(Vec2::new(r * 0.85, len - hh));
    if pan {
        prof.push(Vec2::new(head_r, len - hh));
        prof.push(Vec2::new(head_r, len - hh * 0.4));
        prof.push(Vec2::new(head_r * 0.7, len));
    } else {
        prof.push(Vec2::new(head_r, len - 0.0004));
        prof.push(Vec2::new(head_r * 0.95, len));
    }
    prof.push(Vec2::new(head_r * 0.3, len));
    prof.push(Vec2::new(0.0, len - 0.0008));
    lathe(&prof, 16)
}

fn hardware(w: &mut W) -> rrender::Result<Hardware> {
    let mut screws = Vec::new();
    for (len, r, head, pan) in
        [(0.038, 0.0021, 0.0042, false), (0.025, 0.0018, 0.0036, false), (0.05, 0.0025, 0.005, false), (0.02, 0.002, 0.0042, true)]
    {
        let id = w.mesh(screw_mesh(len, r, head, pan))?;
        screws.push((id, len, head, if pan { head * 0.7 } else { head * 0.75 }));
    }
    for len in [0.05f32, 0.065] {
        let id = w.mesh(lathe(
            &[
                Vec2::new(0.0, 0.0),
                Vec2::new(0.0014, 0.003),
                Vec2::new(0.0014, len - 0.0008),
                Vec2::new(0.0036, len - 0.0008),
                Vec2::new(0.0036, len),
                Vec2::new(0.0, len),
            ],
            12,
        ))?;
        screws.push((id, len, 0.0036, 0.0008));
    }
    let mut flats = Vec::new();
    for (af, hole, t) in [(0.0065f32, 0.004f32, 0.0065f32), (0.005, 0.003, 0.005)] {
        let hex: Vec<Vec2> = (0..6).map(|k| Vec2::from_angle(TAU * k as f32 / 6.0 + 0.1) * (af / (PI / 6.0).cos())).collect();
        let nut = ring_plate(&hex, &mesh::circle(hole, 24), t);
        let id = w.mesh(transformed(&nut, at(Vec3::new(0.0, t * 0.5, 0.0)) * Affine3A::from_rotation_x(-FRAC_PI_2)))?;
        flats.push((id, af / (PI / 6.0).cos(), t));
    }
    for (ro, ri, t) in [(0.009f32, 0.0043f32, 0.0016f32), (0.0062, 0.0032, 0.0012)] {
        let wa = ring_plate(&mesh::circle(ro, 32), &mesh::circle(ri, 24), t);
        let id = w.mesh(transformed(&wa, at(Vec3::new(0.0, t * 0.5, 0.0)) * Affine3A::from_rotation_x(-FRAC_PI_2)))?;
        flats.push((id, ro, t));
    }
    Ok(Hardware { screws, flats })
}

#[allow(clippy::too_many_arguments)]
fn scatter_hardware(
    w: &mut W,
    hw: &Hardware,
    mats: &[MaterialId],
    grid: &mut HeightGrid,
    center: Vec2,
    spread: f32,
    disk: f32,
    count: usize,
    name: &str,
) {
    for _ in 0..count {
        let p = if disk > 0.0 {
            let (r, a) = (disk * w.rng.f32().sqrt(), w.r(0.0, TAU));
            center + Vec2::from_angle(a) * r
        } else {
            center + Vec2::new(w.rng.normal(), w.rng.normal()) * spread
        };
        let mat = mats[w.rng.below(mats.len())];
        if w.rng.chance(0.55) {
            let k = w.rng.below(hw.screws.len());
            let (mesh, len, head_r, hh) = hw.screws[k];
            if disk > 0.0 && len > disk * 1.6 {
                continue;
            }
            let dir = Vec2::from_angle(w.r(0.0, TAU));
            let (mut a, mut b) = (p - dir * len * 0.5, p + dir * len * 0.5);
            if disk > 0.0 {
                let over = (a.distance(center).max(b.distance(center)) - disk).max(0.0);
                a -= (p - center).normalize_or(Vec2::X) * over;
                b -= (p - center).normalize_or(Vec2::X) * over;
            }
            let base = grid.top(a, b, head_r);
            let tilt = ((head_r - 0.0003) / (len - hh * 0.5)).asin() + w.j(0.04);
            let d3 = Vec3::new(dir.x * tilt.cos(), tilt.sin(), dir.y * tilt.cos());
            let q = Quat::from_rotation_arc(Vec3::Y, d3) * Quat::from_rotation_y(w.r(0.0, TAU));
            w.put(mesh, mat, xf(Vec3::new(a.x, base + 0.0003, a.y), q), name);
            grid.raise(a, b, head_r, base + 2.0 * head_r);
        } else {
            let k = w.rng.below(hw.flats.len());
            let (mesh, r, t) = hw.flats[k];
            let base = grid.top(p, p, r);
            let tilt =
                if base > grid.base + 0.001 { Quat::from_rotation_x(w.j(0.15)) * Quat::from_rotation_z(w.j(0.15)) } else { Quat::IDENTITY };
            let q = tilt * Quat::from_rotation_y(w.r(0.0, TAU));
            w.put(mesh, mat, xf(Vec3::new(p.x, base + 0.0002, p.y), q), name);
            grid.raise(p, p, r, base + t + 0.0015);
        }
    }
}

fn jars_and_hardware(w: &mut W, m: &M) -> rrender::Result<()> {
    let hw = hardware(w)?;
    let yellow_zinc = w.mat(Material::metal(Vec3::new(0.82, 0.68, 0.36), 0.3).with_finish(FinishLayer::scratches(0.3)));
    let rusty = w.mat(Material::metal(Vec3::new(0.5, 0.42, 0.36), 0.5).with_finish(FinishLayer {
        threshold: 0.35,
        softness: 0.3,
        color: Some(Vec3::new(0.22, 0.09, 0.03)),
        metallic: Some(0.0),
        roughness: Some(0.9),
        ..FinishLayer::new(Mask::Noise, 0.004)
    }));
    let mats = [m.zinc, yellow_zinc, m.black_oxide, rusty, m.zinc];
    for (k, (x, z, r, h, lid)) in
        [(0.07, 0.1, 0.042, 0.11, true), (0.155, 0.085, 0.038, 0.13, false), (-0.07, 0.2, 0.045, 0.095, true)].into_iter().enumerate()
    {
        let wall = 0.0028;
        let bottom = 0.007;
        let outer =
            [(0.0, 0.0), (r - 0.004, 0.0), (r, 0.004), (r, h - 0.02), (r - 0.005, h - 0.012), (r - 0.005, h - 0.001), (r - 0.0055, h)];
        let inner = [
            (r - 0.005 - wall, h),
            (r - 0.005 - wall, h - 0.012),
            (r - wall, h - 0.02),
            (r - wall, bottom + 0.004),
            (r - wall - 0.004, bottom),
            (0.0, bottom),
        ];
        let prof: Vec<Vec2> = outer.iter().chain(inner.iter()).map(|&(a, b)| Vec2::new(a, b)).collect();
        let jar = w.mesh(lathe(&prof, 64))?;
        let pos = Vec3::new(x, TOP, z);
        w.put(jar, m.glass, at(pos), "glass jar");
        let lid_mesh = w.mesh(lathe(
            &[
                Vec2::new(0.0, 0.0105),
                Vec2::new(r - 0.002, 0.0105),
                Vec2::new(r - 0.0015, 0.009),
                Vec2::new(r - 0.0015, 0.0),
                Vec2::new(r - 0.0035, 0.0),
                Vec2::new(r - 0.0035, 0.0085),
                Vec2::new(0.0, 0.0085),
            ],
            64,
        ))?;
        let lid_mat = w.mat(
            Material::metal([Vec3::new(0.8, 0.6, 0.25), Vec3::new(0.6, 0.6, 0.62), Vec3::new(0.15, 0.2, 0.4)][k], 0.3)
                .with_finish(FinishLayer::scratches(0.5))
                .with_finish(dust(0.7)),
        );
        if lid {
            w.put(lid_mesh, lid_mat, at(pos + Vec3::new(0.0, h - 0.0098, 0.0)), "jar lid");
        } else {
            w.put(lid_mesh, lid_mat, xf(Vec3::new(x + 0.045, TOP + 0.0105, z + 0.068), Quat::from_rotation_x(PI)), "jar lid");
        }
        let inner_r = r - wall - 0.0015;
        let mut grid = HeightGrid::new(Vec2::new(x - r, z - r), Vec2::new(x + r, z + r), 0.002, TOP + bottom);
        let level = TOP + bottom + (h - bottom - 0.025) * [0.78, 0.45, 0.88][k];
        let jar_mats = [mats[k % mats.len()], mats[(k + 1) % mats.len()], mats[(k + 3) % mats.len()]];
        for _ in 0..700 {
            if grid.mean(Vec2::new(x, z), inner_r - 0.004) >= level {
                break;
            }
            scatter_hardware(w, &hw, &jar_mats, &mut grid, Vec2::new(x, z), 0.0, inner_r - 0.006, 1, "hardware in jar");
        }
        let (a0, a1, y0, bh) = (-FRAC_PI_2 - 0.55, -FRAC_PI_2 + 0.65, h * 0.42, 0.02);
        let tape_band = band(&|_| r + 0.0004, y0, y0 + bh, a0, a1, 1, 16, false);
        let label = ["M6 NUTS", "MIXED", "WOOD 40"][k];
        let tex = w.s.add_texture(tape_label(label, k as u32))?;
        let tape = w.mat(Material::plastic(Vec3::ONE, 0.75).base_texture(tex).with_finish(dust(0.4)));
        let tape_band = w.mesh(tape_band)?;
        w.put(tape_band, tape, at(pos), "jar label");
    }
    let mut grid = HeightGrid::new(Vec2::new(-0.2, 0.15), Vec2::new(0.45, 0.4), 0.002, TOP);
    scatter_hardware(w, &hw, &mats, &mut grid, Vec2::new(0.12, 0.23), 0.035, 0.0, 14, "screw");
    scatter_hardware(w, &hw, &mats, &mut grid, Vec2::new(0.3, 0.2), 0.02, 0.0, 5, "screw");
    scatter_hardware(w, &hw, &mats, &mut grid, Vec2::new(0.0, 0.38), 0.05, 0.0, 6, "screw");
    let mut far = HeightGrid::new(Vec2::new(0.3, 0.55), Vec2::new(0.46, 0.72), 0.002, TOP);
    scatter_hardware(w, &hw, &mats, &mut far, Vec2::new(0.38, 0.66), 0.018, 0.0, 6, "screw");
    let (bx, bz, bw, bd, bh) = (0.4, 0.25, 0.1, 0.065, 0.04);
    let mut bb = MeshBuilder::new();
    let t = 0.0012;
    bb.cuboid_m(Vec3::new(-bw * 0.5, 0.0, -bd * 0.5), Vec3::new(bw * 0.5, t, bd * 0.5));
    bb.cuboid_m(Vec3::new(-bw * 0.5, 0.0, -bd * 0.5), Vec3::new(bw * 0.5, bh, -bd * 0.5 + t));
    bb.cuboid_m(Vec3::new(-bw * 0.5, 0.0, bd * 0.5 - t), Vec3::new(bw * 0.5, bh, bd * 0.5));
    bb.cuboid_m(Vec3::new(-bw * 0.5, 0.0, -bd * 0.5), Vec3::new(-bw * 0.5 + t, bh, bd * 0.5));
    bb.cuboid_m(Vec3::new(bw * 0.5 - t, 0.0, -bd * 0.5), Vec3::new(bw * 0.5, bh, bd * 0.5));
    bb.add(
        &cuboid(Vec3::new(bw, t, bd)),
        xf(Vec3::new(0.0, bh + bd * 0.5 * 0.5, -bd * 0.5 - bd * 0.5 * 0.85), Quat::from_rotation_x(-2.1)),
    );
    let grime = w.grime("SurfaceImperfections013", 0.5, 0.1);
    let carton = w.mat_surf(Material::plastic(Vec3::new(0.45, 0.3, 0.16), 0.9).with_finish(grime), Surf::Cardboard);
    let bm = w.mesh(bb.build())?;
    w.put(bm, carton, at(Vec3::new(bx, TOP, bz)), "screw box");
    let mut lq = quad(
        Vec3::new(bx - bw * 0.42, TOP + 0.006, bz + bd * 0.5 + 0.0004),
        Vec3::new(bw * 0.84, 0.0, 0.0),
        Vec3::new(0.0, bh - 0.012, 0.0),
        Vec3::Z,
    );
    for (k, uv) in lq.uvs.iter_mut().enumerate() {
        *uv = [Vec2::new(0.0, 1.0), Vec2::new(1.0, 1.0), Vec2::new(1.0, 0.0), Vec2::new(0.0, 0.0)][k];
    }
    let lt = label_texture(w, 41)?;
    let lm = w.mat(Material::plastic(Vec3::ONE, 0.55).base_texture(lt).with_finish(dust(0.5)));
    let lq = w.mesh(lq)?;
    w.put(lq, lm, Affine3A::IDENTITY, "screw box label");
    let strip = w.mesh(cuboid(Vec3::new(0.035, 0.0004, bd * 0.9)))?;
    let tape = w.mat(Material::plastic(Vec3::new(0.6, 0.47, 0.25), 0.35));
    let fq = Quat::from_rotation_x(-2.1);
    let flap_c = Vec3::new(bx + 0.02, TOP + bh + bd * 0.25, bz - bd * 0.5 - bd * 0.425);
    w.put(strip, tape, xf(flap_c + fq * Vec3::new(0.0, -(t * 0.5 + 0.0003), 0.0), fq), "packing tape");
    let mut inside = HeightGrid::new(Vec2::new(bx - bw * 0.5, bz - bd * 0.5), Vec2::new(bx + bw * 0.5, bz + bd * 0.5), 0.002, TOP + t);
    for _ in 0..30 {
        let (mesh, len, head_r, hh) = hw.screws[w.rng.below(2)];
        let along_x = w.rng.chance(0.7);
        let half = Vec2::new(
            bw * 0.5 - t - if along_x { len * 0.5 } else { head_r } - 0.001,
            bd * 0.5 - t - if along_x { head_r } else { len * 0.5 } - 0.001,
        );
        let c = Vec2::new(bx + w.j(half.x.max(0.0)), bz + w.j(half.y.max(0.0)));
        let dir = if along_x {
            Vec2::new(if w.rng.chance(0.5) { 1.0 } else { -1.0 }, w.j(0.15)).normalize()
        } else {
            Vec2::new(w.j(0.15), 1.0).normalize()
        };
        let (a, b) = (c - dir * len * 0.5, c + dir * len * 0.5);
        let base = inside.top(a, b, head_r);
        if base > TOP + bh - 0.008 {
            continue;
        }
        let tilt = ((head_r - 0.0003) / (len - hh * 0.5)).asin();
        let d3 = Vec3::new(dir.x * tilt.cos(), tilt.sin(), dir.y * tilt.cos());
        let q = Quat::from_rotation_arc(Vec3::Y, d3) * Quat::from_rotation_y(w.r(0.0, TAU));
        w.put(mesh, m.zinc, xf(Vec3::new(a.x, base + 0.0003, a.y), q), "screw in box");
        inside.raise(a, b, head_r, base + 2.0 * head_r);
    }
    let mut grid = HeightGrid::new(Vec2::new(-0.9, 0.35), Vec2::new(-0.6, 0.6), 0.002, TOP);
    scatter_hardware(w, &hw, &[m.zinc, rusty], &mut grid, Vec2::new(-0.56, 0.42), 0.022, 0.0, 9, "nail");
    Ok(())
}

fn resample(path: &[Vec3], step: f32) -> Vec<Vec3> {
    let mut out = vec![path[0]];
    let mut carry = 0.0;
    for w in path.windows(2) {
        let (a, b) = (w[0], w[1]);
        let len = a.distance(b);
        let mut t = step - carry;
        while t < len {
            out.push(a.lerp(b, t / len));
            t += step;
        }
        carry = len - (t - step);
    }
    out.push(*path.last().unwrap());
    out
}

fn settle_cable(path: &mut [Vec3], fixed: &[bool], r: f32, floor: f32) {
    let n = path.len();
    let mut along = vec![0.0f32; n];
    for i in 1..n {
        along[i] = along[i - 1] + path[i].distance(path[i - 1]);
    }
    let mut need = vec![floor + r; n];
    for i in 0..n {
        if fixed[i] {
            need[i] = path[i].y;
            continue;
        }
        for j in 0..i {
            if along[i] - along[j] < 6.0 * r {
                break;
            }
            let d = Vec2::new(path[i].x - path[j].x, path[i].z - path[j].z).length();
            if d < 2.0 * r {
                need[i] = need[i].max(need[j] + (4.0 * r * r - d * d).sqrt());
            }
        }
    }
    let mut y = need.clone();
    for _ in 0..40 {
        let prev = y.clone();
        for i in 1..n - 1 {
            if !fixed[i] {
                y[i] = need[i].max((prev[i - 1] + prev[i + 1]) * 0.5);
            }
        }
    }
    for (p, h) in path.iter_mut().zip(y) {
        p.y = h;
    }
}

fn cable(w: &mut W, m: &M) -> rrender::Result<()> {
    let r = 0.0045;
    let c = Vec3::new(0.33, TOP, 0.44);
    let mut ctrl: Vec<(Vec3, bool)> = Vec::new();
    let outlet = Vec3::new(1.08, 1.035, 0.046);
    for p in [
        outlet + Vec3::new(0.0, -0.02, 0.016),
        Vec3::new(1.075, 0.98, 0.07),
        Vec3::new(1.03, 0.93, 0.066),
        Vec3::new(0.985, TOP + r + 0.004, 0.058),
    ] {
        ctrl.push((p, true));
    }
    for p in [
        Vec3::new(0.9, 0.0, 0.055),
        Vec3::new(0.7, 0.0, 0.054),
        Vec3::new(0.56, 0.0, 0.07),
        Vec3::new(0.52, 0.0, 0.2),
        Vec3::new(0.48, 0.0, 0.33),
    ] {
        ctrl.push((p.with_y(TOP), false));
    }
    let loops = 5;
    for k in 0..loops {
        let rad = 0.1 * w.r(0.82, 1.2);
        let ecc = w.r(0.82, 1.15);
        let off = if k == 3 { Vec2::new(-0.05, 0.035) } else { Vec2::new(w.j(0.012), w.j(0.012)) };
        let rot = w.r(0.0, PI);
        for s in 0..24 {
            let a = TAU * s as f32 / 24.0;
            let e = Vec2::from_angle(rot).rotate(Vec2::new(rad * a.cos() * ecc, rad * a.sin() / ecc));
            ctrl.push((Vec3::new(c.x + off.x + e.x, TOP, c.z + off.y + e.y), false));
        }
    }
    ctrl.push((Vec3::new(c.x + 0.03, TOP, c.z - 0.02), false));
    ctrl.push((Vec3::new(c.x - 0.005, TOP, c.z), false));
    let pts: Vec<Vec3> = ctrl.iter().map(|p| p.0).collect();
    let smooth = spline(&pts, 4);
    let mut path = resample(&smooth, 0.004);
    let fixed: Vec<bool> = path.iter().map(|p| p.y > TOP + r + 0.002 || p.x > 0.98).collect();
    settle_cable(&mut path, &fixed, r, TOP);
    let orange = w.mat(Material::plastic(Vec3::new(0.7, 0.18, 0.02), 0.45).with_finish(dust(0.5)).with_finish(FinishLayer::scratches(0.2)));
    let mesh = w.mesh(sweep(&path, &circ(12), |_| Vec2::splat(r), Vec3::Y, true))?;
    w.put(mesh, orange, Affine3A::IDENTITY, "extension cable");
    let plug_body = w.mat(Material::plastic(Vec3::new(0.05, 0.05, 0.05), 0.4));
    let mut plug = MeshBuilder::new();
    plug.rounded_box(Vec3::new(0.034, 0.04, 0.028), 0.006, 3, at(outlet + Vec3::new(0.0, -0.004, 0.016)));
    let n = path.len();
    let end = path[n - 1];
    let end_dir = (path[n - 1] - path[n - 6]).with_y(0.0).normalize_or(Vec3::X);
    let sq = Quat::from_rotation_arc(Vec3::X, end_dir);
    let sock_c = end + end_dir * 0.028 + Vec3::new(0.0, 0.017 - r, 0.0);
    let mut sock = MeshBuilder::new();
    sock.rounded_box(Vec3::new(0.055, 0.034, 0.036), 0.008, 3, xf(sock_c, sq));
    let mut face = MeshBuilder::new();
    for dz in [-0.0065, 0.0065] {
        face.add(&cuboid(Vec3::new(0.002, 0.008, 0.0022)), xf(sock_c + sq * Vec3::new(0.0275, 0.003, dz), sq));
    }
    face.add(&cyl(0.0025, 0.002, 12), xf(sock_c + sq * Vec3::new(0.0275, -0.008, 0.0), sq * Quat::from_rotation_z(FRAC_PI_2)));
    let hole_mat = w.mat(Material::plastic(Vec3::splat(0.005), 0.8));
    let parts = w.parts(vec![(plug, plug_body), (sock, plug_body), (face, hole_mat)])?;
    w.put_parts(&parts, Affine3A::IDENTITY, "cable plug and socket");

    let up = Vec3::new(1.08, 1.085, 0.046);
    let cord_ctrl = [
        Vec3::new(GRINDER_X + 0.02, TOP + 0.05, 0.1),
        Vec3::new(GRINDER_X + 0.03, TOP + 0.02, 0.06),
        Vec3::new(GRINDER_X + 0.08, TOP + 0.003, 0.043),
        Vec3::new(0.96, TOP + 0.003, 0.043),
        Vec3::new(1.0, TOP + 0.03, 0.05),
        Vec3::new(1.06, 1.0, 0.068),
        up + Vec3::new(0.0, -0.022, 0.016),
    ];
    let cord = spline(&cord_ctrl, 8);
    let cord_mat = w.mat(Material::plastic(Vec3::splat(0.03), 0.5));
    let cm = w.mesh(sweep(&cord, &circ(10), |_| Vec2::splat(0.003), Vec3::Y, true))?;
    w.put(cm, cord_mat, Affine3A::IDENTITY, "grinder cord");
    let gp = w.mesh(rounded_box(Vec3::new(0.034, 0.04, 0.028), 0.006, 3))?;
    w.put(gp, plug_body, at(up + Vec3::new(0.0, -0.004, 0.016)), "grinder plug");
    let _ = m;
    Ok(())
}

fn desk_items(w: &mut W, m: &M) -> rrender::Result<()> {
    let (r, h) = (0.041, 0.096);
    let mug = lathe(
        &[
            (0.0, 0.0),
            (r - 0.006, 0.0),
            (r - 0.002, 0.003),
            (r, 0.012),
            (r + 0.001, h - 0.004),
            (r - 0.0015, h),
            (r - 0.005, h - 0.002),
            (r - 0.0055, 0.012),
            (r - 0.012, 0.008),
            (0.0, 0.008),
        ]
        .map(|(a, b)| Vec2::new(a, b)),
        64,
    );
    let mut mb = MeshBuilder::new();
    mb.add(&mug, Affine3A::IDENTITY);
    let hp: Vec<Vec3> = (0..=20)
        .map(|k| {
            let a = -FRAC_PI_2 * 0.95 + PI * 0.95 * k as f32 / 20.0;
            Vec3::new(r - 0.002 + 0.03 * a.cos(), 0.052 + 0.03 * a.sin(), 0.0)
        })
        .collect();
    mb.add(&sweep(&hp, &circ(16), |_| Vec2::new(0.0045, 0.007), Vec3::Z, true), Affine3A::IDENTITY);
    let prints = w.prints("Fingerprints005", 0.6);
    let glaze_tex = pbr(512, 512, 0.4, |u, v| {
        let (um, vm) = (u * 0.19, v * 0.25);
        let mut c = Vec3::new(0.08, 0.14, 0.22)
            * (0.85 + 0.3 * noise2(Vec2::new(um * 60.0, vm * 15.0), 1))
            * (1.0 - 0.35 * (1.0 - smooth(0.04, 0.08, vm)));
        let mut r = 0.12 + 0.05 * noise2(Vec2::new(um, vm) * 200.0, 2);
        let e = Vec2::new((um - 0.07) / 0.016, (vm - 0.088) / 0.016);
        if e.length() < 1.0 && (e.length() > 0.8 || (e.y.abs() < 0.35 && (e.x * 4.0).fract() < 0.7)) {
            c = Vec3::new(0.8, 0.78, 0.72);
        }
        let drip_x = 0.145 + 0.002 * (vm * 120.0).sin();
        let drip = (1.0 - smooth(0.0015, 0.0025, (um - drip_x).abs())) * smooth(0.095, 0.1, vm) * (1.0 - smooth(0.128, 0.132, vm));
        let blob = 1.0 - smooth(0.003, 0.004, Vec2::new(um - drip_x, vm - 0.098).length());
        let coffee = drip.max(blob);
        c = c.lerp(Vec3::new(0.09, 0.05, 0.025), coffee * 0.8);
        let chip = 1.0 - smooth(0.004, 0.006, Vec2::new(um - 0.03, (vm - 0.132) * 1.5).length());
        c = c.lerp(Vec3::new(0.62, 0.52, 0.42), chip);
        r = r * (1.0 - chip) + 0.85 * chip;
        (c, r, -chip)
    });
    let (gtc, gta, gtn) = w.add_pbr(glaze_tex)?;
    let glaze = w.mat(
        textured(Material::plastic(Vec3::ONE, 1.0), (gtc, gta, gtn))
            .uv_scale(Vec2::new(1.0 / 0.19, 1.0 / 0.25))
            .clearcoat(0.8, 0.05)
            .with_finish(prints),
    );
    let mug_id = w.mesh(mb.build())?;
    let mug_pos = Vec3::new(-0.36, TOP, 0.2);
    w.put(mug_id, glaze, xf(mug_pos, Quat::from_rotation_y(2.2)), "mug");
    let coffee = w.mesh(cyl(r - 0.0053, 0.001, 48))?;
    let coffee_mat = w.mat(Material::plastic(Vec3::new(0.025, 0.012, 0.006), 0.04));
    w.put(coffee, coffee_mat, at(mug_pos + Vec3::new(0.0, 0.06, 0.0)), "coffee");

    let page = w.s.add_texture(page_texture(5))?;
    let smudge = w.grime("SurfaceImperfections020", 0.4, 0.15);
    let page_mat = w.mat(Material::plastic(Vec3::ONE, 0.85).base_texture(page).with_finish(dust(0.3)).with_finish(smudge));
    let paper_side = w.mat(Material::diffuse(Vec3::new(0.7, 0.68, 0.6)));
    let (pw, pd, pt) = (0.105, 0.148, 0.004);
    let mut pages = Mesh::default();
    for (y, up) in [(pt * 0.5, true), (-pt * 0.5, false)] {
        let mut hf = mesh::heightfield(Vec2::new(pw, pd), [24, 8], |_, _| 0.0);
        for p in &mut hf.positions {
            p.y = y;
        }
        if !up {
            hf = transformed(&hf, Affine3A::from_scale(Vec3::new(1.0, -1.0, 1.0)) * at(Vec3::new(0.0, -2.0 * y, 0.0)));
        }
        let mut b = MeshBuilder::new();
        b.add(&pages, Affine3A::IDENTITY).add(&hf, Affine3A::IDENTITY);
        pages = b.build();
    }
    let mut edge = MeshBuilder::new();
    for (o, eu, ev, n) in [
        (Vec3::new(-pw * 0.5, -pt * 0.5, -pd * 0.5), Vec3::new(pw, 0.0, 0.0), Vec3::new(0.0, pt, 0.0), -Vec3::Z),
        (Vec3::new(-pw * 0.5, -pt * 0.5, pd * 0.5), Vec3::new(pw, 0.0, 0.0), Vec3::new(0.0, pt, 0.0), Vec3::Z),
        (Vec3::new(-pw * 0.5, -pt * 0.5, -pd * 0.5), Vec3::new(0.0, 0.0, pd), Vec3::new(0.0, pt, 0.0), -Vec3::X),
    ] {
        let mut q = quad(o, eu, ev, n);
        let steps = 12;
        let mut strip = Mesh::default();
        for s in 0..=steps {
            let t = s as f32 / steps as f32;
            for k in [0usize, 3] {
                strip.positions.push(q.positions[k] + eu * t);
                strip.normals.push(n);
                strip.uvs.push(Vec2::new(0.98, 0.5));
            }
        }
        for s in 0..steps as u32 {
            strip.indices.extend([2 * s, 2 * s + 2, 2 * s + 3, 2 * s, 2 * s + 3, 2 * s + 1]);
        }
        wind_to_normals(&mut strip);
        q = strip;
        edge.add(&q, Affine3A::IDENTITY);
    }
    let mut b = MeshBuilder::new();
    b.add(&pages, Affine3A::IDENTITY).add(&edge.build(), Affine3A::IDENTITY);
    let mut pages = b.build();
    for k in 0..pages.positions.len() {
        let p = pages.positions[k];
        let curl = 0.006 * smooth(0.2, 1.0, -p.x / (pw * 0.5)).powi(2) + 0.0015 * smooth(0.6, 1.0, p.z.abs() / (pd * 0.5));
        pages.positions[k].y += curl;
        if pages.uvs[k] != Vec2::new(0.98, 0.5) {
            pages.uvs[k] = Vec2::new(p.x / pw + 0.5, p.z / pd + 0.5);
        }
    }
    pages.compute_normals();
    wind_to_normals(&mut pages);
    let pages = w.mesh(pages)?;
    let ear = plate(&[Vec2::new(0.0, 0.0), Vec2::new(0.022, 0.0), Vec2::new(0.0, 0.022)], 0.0002);
    let ear = w.mesh(transformed(&ear, Affine3A::from_rotation_x(-FRAC_PI_2)))?;
    let nb = Vec3::new(-0.05, TOP, 0.5);
    let nq = Quat::from_rotation_y(0.22);
    let cover = w.mesh(rounded_box(Vec3::new(pw * 2.0 + 0.016, 0.0015, pd + 0.004), 0.0006, 1))?;
    let cover_mat = w.mat(Material::plastic(Vec3::new(0.02, 0.02, 0.025), 0.5).with_finish(dust(0.5)));
    w.put(cover, cover_mat, xf(nb + nq * Vec3::new(0.0, 0.00075, 0.0), nq), "notebook cover");
    let notes_tex = w.s.add_texture(page_texture(6))?;
    let smudge = w.grime("SurfaceImperfections020", 0.4, 0.15);
    let notes_mat = w.mat(Material::plastic(Vec3::ONE, 0.85).base_texture(notes_tex).with_finish(dust(0.3)).with_finish(smudge));
    for (dx, rot, mat) in [(-pw * 0.5 - 0.005, 0.0f32, page_mat), (pw * 0.5 + 0.005, PI, notes_mat)] {
        w.put(pages, mat, xf(nb + nq * Vec3::new(dx, 0.0015 + pt * 0.5, 0.0), nq * Quat::from_rotation_y(rot)), "notebook pages");
    }
    let _ = paper_side;
    let corner = nb + nq * Vec3::new(pw + 0.005 - 0.0005, 0.0015 + pt + 0.0062, -pd * 0.5 + 0.0005);
    w.put(ear, page_mat, xf(corner, nq * Quat::from_rotation_y(FRAC_PI_2)), "dog-ear");
    let ring = w.mesh(sweep(
        &(0..=24)
            .map(|k| {
                let a = TAU * k as f32 / 24.0;
                Vec3::new(0.0045 * a.cos(), 0.0045 * a.sin() + 0.003, 0.0)
            })
            .collect::<Vec<_>>(),
        &circ(8),
        |_| Vec2::splat(0.0006),
        Vec3::Z,
        false,
    ))?;
    for k in 0..18 {
        let z = -pd * 0.5 + 0.006 + k as f32 * (pd - 0.012) / 17.0;
        w.put(ring, m.zinc, xf(nb + nq * Vec3::new(0.0, 0.0015, z), nq), "notebook spiral");
    }

    let pencil_y = TOP + 0.0015 + pt;
    for (len, p, yaw, color) in [
        (0.17, Vec3::new(0.0, pencil_y, 0.47), 1.3, Vec3::new(0.7, 0.45, 0.02)),
        (0.055, Vec3::new(0.09, TOP, 0.4), -0.4, Vec3::new(0.6, 0.05, 0.03)),
        (0.04, Vec3::new(-0.55, TOP, 0.33), 2.0, Vec3::new(0.6, 0.45, 0.02)),
        (0.18, Vec3::new(-0.86, TOP + 0.098, 0.27), 0.1, Vec3::new(0.5, 0.03, 0.02)),
    ] {
        let parts = pencil(w, m, len, color)?;
        let q = Quat::from_rotation_y(yaw) * Quat::from_rotation_z(-FRAC_PI_2);
        w.put_parts(&parts, xf(p + Vec3::new(0.0, 0.00365, 0.0), q), "pencil");
    }

    let (parts, tilt, low) = glasses(w, m)?;
    w.put_parts(&parts, xf(Vec3::new(-0.24, TOP - low, 0.36), Quat::from_rotation_y(0.5) * tilt), "safety glasses");

    let tape = tape_measure(w, m)?;
    w.put_parts(&tape, xf(Vec3::new(0.18, TOP, 0.63), Quat::from_rotation_y(-0.7)), "tape measure");
    Ok(())
}

fn pencil(w: &mut W, m: &M, len: f32, color: Vec3) -> rrender::Result<Parts> {
    let r = 0.0042;
    let hex: Vec<Vec2> = (0..6).map(|k| Vec2::from_angle(TAU * k as f32 / 6.0) * r).collect();
    let cone = 0.018f32.min(len * 0.4);
    let mut body = MeshBuilder::new();
    let eraser = len > 0.1;
    let end = if eraser { len - 0.012 } else { len };
    body.add(&transformed(&mesh::extrude(&hex, end - cone), at(Vec3::new(0.0, cone, 0.0))), Affine3A::IDENTITY);
    let mut wood = MeshBuilder::new();
    wood.lathe_m(
        &[Vec2::new(0.0, 0.0), Vec2::new(0.0009, 0.002), Vec2::new(r * 0.86, cone + 0.0002), Vec2::new(0.0, cone + 0.0002)],
        24,
        Affine3A::IDENTITY,
    );
    let mut lead = MeshBuilder::new();
    lead.lathe_m(&[Vec2::new(0.0, 0.0003), Vec2::new(0.0009, 0.0024), Vec2::new(0.0, 0.0024)], 12, Affine3A::IDENTITY);
    let mut ferrule = MeshBuilder::new();
    let mut eraser_b = MeshBuilder::new();
    if eraser {
        ferrule.lathe_m(
            &[Vec2::new(0.0, end - 0.0005), Vec2::new(0.0039, end - 0.0005), Vec2::new(0.0039, end + 0.008), Vec2::new(0.0, end + 0.008)],
            24,
            Affine3A::IDENTITY,
        );
        eraser_b.lathe_m(
            &[
                Vec2::new(0.0, end + 0.008),
                Vec2::new(0.0034, end + 0.008),
                Vec2::new(0.0034, len - 0.001),
                Vec2::new(0.0025, len),
                Vec2::new(0.0, len),
            ],
            24,
            Affine3A::IDENTITY,
        );
    }
    let paint = w.mat(Material::plastic(color, 0.35).clearcoat(0.6, 0.1).with_finish(FinishLayer::scratches(0.3)));
    let cedar = w.mat(Material::diffuse(Vec3::new(0.6, 0.4, 0.25)));
    let graphite = w.mat(Material::metal(Vec3::splat(0.12), 0.45));
    let pink = w.mat(Material::plastic(Vec3::new(0.7, 0.3, 0.3), 0.8));
    w.parts(vec![(body, paint), (wood, cedar), (lead, graphite), (ferrule, m.brass), (eraser_b, pink)])
}

fn glasses(w: &mut W, m: &M) -> rrender::Result<(Parts, Quat, f32)> {
    let rw = 0.085;
    let amax = 0.78;
    let (na, nh) = (40usize, 12usize);
    let top = |a: f32| 0.022 - 0.006 * a * a;
    let bottom = |a: f32| {
        let nose = 1.0 - (a / 0.2).powi(2);
        -0.024 + 0.01 * a * a + if nose > 0.0 { 0.016 * nose.sqrt() } else { 0.0 }
    };
    let surf = |a: f32, h: f32, off: f32| {
        let y = bottom(a) + (top(a) - bottom(a)) * h;
        Vec3::new((rw - off) * a.sin(), y, (rw - off) * a.cos() - rw)
    };
    let mut pos = Vec::new();
    let mut idx = Vec::new();
    for (k, off) in [0.0f32, 0.002].into_iter().enumerate() {
        let base = pos.len() as u32;
        for i in 0..=na {
            let a = -amax + 2.0 * amax * i as f32 / na as f32;
            for j in 0..=nh {
                pos.push(surf(a, j as f32 / nh as f32, off));
            }
        }
        let wv = nh as u32 + 1;
        for i in 0..na as u32 {
            for j in 0..nh as u32 {
                let (a, b, c, d) = (base + i * wv + j, base + i * wv + j + 1, base + (i + 1) * wv + j, base + (i + 1) * wv + j + 1);
                if k == 0 {
                    idx.extend([a, c, d, a, d, b]);
                } else {
                    idx.extend([a, d, c, a, b, d]);
                }
            }
        }
    }
    let wv = nh + 1;
    let per = (na + 1) * wv;
    let boundary: Vec<usize> = (0..=na)
        .map(|i| i * wv)
        .chain((0..=nh).map(|j| na * wv + j))
        .chain((0..=na).rev().map(|i| i * wv + nh))
        .chain((0..=nh).rev())
        .collect();
    let lens_center = Vec3::new(0.0, 0.0, -0.02);
    let mut rim = Mesh::default();
    for e in boundary.windows(2) {
        let (a, b) = (pos[e[0]], pos[e[1]]);
        let (a2, b2) = (pos[e[0] + per], pos[e[1] + per]);
        let base = rim.positions.len() as u32;
        rim.positions.extend([a, b, b2, a2]);
        let out = ((a + b) * 0.5 - lens_center).normalize_or(Vec3::Y);
        rim.normals.extend([out; 4]);
        rim.uvs.extend([Vec2::ZERO; 4]);
        rim.indices.extend([base, base + 1, base + 2, base, base + 2, base + 3]);
    }
    wind_to_normals(&mut rim);
    let mut lens_mesh = Mesh::new(pos, idx);
    wind_to_normals(&mut lens_mesh);
    let mut lens = MeshBuilder::new();
    lens.add(&lens_mesh, Affine3A::IDENTITY).add(&rim, Affine3A::IDENTITY);
    let mut frame = MeshBuilder::new();
    let brow: Vec<Vec3> = (0..=30)
        .map(|k| {
            let a = -amax - 0.02 + (2.0 * amax + 0.04) * k as f32 / 30.0;
            Vec3::new((rw + 0.0005) * a.sin(), top(a) + 0.0005, (rw + 0.0005) * a.cos() - rw)
        })
        .collect();
    frame.add(&sweep(&brow, &rrect(Vec2::ONE, 0.4), |_| Vec2::new(0.0045, 0.006), Vec3::Y, true), Affine3A::IDENTITY);
    for (s, dy) in [(1.0f32, 0.0f32), (-1.0, -0.006)] {
        let a = amax + 0.02;
        let hinge = Vec3::new(s * rw * a.sin(), 0.014 + dy, rw * a.cos() - rw);
        let path = vec![
            hinge,
            hinge + Vec3::new(-s * 0.006, 0.0, -0.01),
            hinge + Vec3::new(-s * 0.05, 0.0, -0.016),
            hinge + Vec3::new(-s * 0.11, 0.0, -0.012),
        ];
        frame.add(
            &sweep(&spline(&path, 6), &rrect(Vec2::ONE, 0.45), |t| Vec2::new(0.007 - 0.002 * t, 0.0028), Vec3::Y, true),
            Affine3A::IDENTITY,
        );
    }
    let lens_mesh = lens.build();
    let frame_mesh = frame.build();
    let temples: Vec<Vec3> = frame_mesh.positions.iter().copied().filter(|p| p.z < -0.03).collect();
    let low_at = |q: Quat| {
        let l = lens_mesh.positions.iter().map(|&p| (q * p).y).fold(f32::INFINITY, f32::min);
        let t = temples.iter().map(|&p| (q * p).y).fold(f32::INFINITY, f32::min);
        (l, t)
    };
    let mut best = (f32::INFINITY, Quat::IDENTITY, 0.0);
    for k in 0..300 {
        let q = Quat::from_rotation_x(-1.5 * k as f32 / 300.0);
        let (l, t) = low_at(q);
        if (l - t).abs() < best.0 {
            best = ((l - t).abs(), q, l.min(t));
        }
    }
    let (_, tilt, low) = best;
    let lens_m = w.mesh(lens_mesh)?;
    let prints = w.prints("Fingerprints007", 0.7);
    let clear = w.mat(
        Material::glass(1.58)
            .tint(Vec3::new(0.96, 0.98, 0.97))
            .absorption(Vec3::new(0.9, 0.8, 0.5), 0.006)
            .with_finish(prints)
            .with_finish(dust(0.7))
            .with_finish(FinishLayer::smudges(0.5))
            .with_finish(FinishLayer::scratches(0.3)),
    );
    let frame_mat = w.mat(
        Material::glass(1.5)
            .tint(Vec3::new(0.85, 0.9, 0.95))
            .roughness(0.12)
            .with_finish(dust(0.5))
            .with_finish(FinishLayer::scratches(0.3)),
    );
    let frame_m = w.mesh(frame_mesh)?;
    let _ = m;
    Ok((vec![(lens_m, clear), (frame_m, frame_mat)], tilt, low))
}

fn tape_measure(w: &mut W, m: &M) -> rrender::Result<Parts> {
    let mut body = MeshBuilder::new();
    body.rounded_box(Vec3::new(0.072, 0.068, 0.036), 0.014, 4, at(Vec3::new(0.0, 0.034, 0.0)));
    let mut rubber = MeshBuilder::new();
    for s in [-1.0f32, 1.0] {
        rubber.add(&cyl(0.025, 0.004, 40), xf(Vec3::new(-0.004, 0.036, s * 0.018), Quat::from_rotation_x(FRAC_PI_2)));
    }
    rubber.rounded_box(Vec3::new(0.012, 0.01, 0.02), 0.003, 2, at(Vec3::new(0.02, 0.07, 0.0)));
    rubber.rounded_box(Vec3::new(0.0755, 0.0715, 0.022), 0.016, 4, at(Vec3::new(0.0, 0.034, 0.0)));
    let mut blade = MeshBuilder::new();
    blade.add(&rounded_box(Vec3::new(0.022, 0.0006, 0.019), 0.0002, 1), at(Vec3::new(0.046, 0.0055, 0.0)));
    let mut hook = MeshBuilder::new();
    hook.cuboid_m(Vec3::new(0.056, 0.0035, -0.011), Vec3::new(0.0575, 0.022, 0.011));
    hook.cuboid_m(Vec3::new(0.048, 0.0056, -0.011), Vec3::new(0.0575, 0.0068, 0.011));
    let mut lb = MeshBuilder::new();
    let mut lq = quad(Vec3::new(-0.018, 0.022, 0.0222), Vec3::new(0.03, 0.0, 0.0), Vec3::new(0.0, 0.028, 0.0), Vec3::Z);
    for (k, uv) in lq.uvs.iter_mut().enumerate() {
        *uv = [Vec2::new(0.0, 1.0), Vec2::new(1.0, 1.0), Vec2::new(1.0, 0.0), Vec2::new(0.0, 0.0)][k];
    }
    lb.add(&lq, Affine3A::IDENTITY);
    let lt = label_texture(w, 9)?;
    let label_mat =
        w.mat(Material::plastic(Vec3::ONE, 0.4).base_texture(lt).with_finish(FinishLayer::scratches(0.6)).with_finish(dust(0.6)));
    let mut clip = MeshBuilder::new();
    clip.rounded_box(Vec3::new(0.002, 0.045, 0.016), 0.0008, 1, at(Vec3::new(-0.038, 0.04, 0.0)));
    let grime = w.grime("SurfaceImperfections001", 0.6, 0.1);
    let yellow = w.mat(
        Material::plastic(Vec3::new(0.75, 0.5, 0.02), 0.35)
            .with_finish(FinishLayer::scratches(0.5))
            .with_finish(dust(0.6))
            .with_finish(grime),
    );
    let blade_mat = w.mat(Material::plastic(Vec3::new(0.75, 0.62, 0.05), 0.3));
    w.parts(vec![(body, yellow), (rubber, m.rubber), (blade, blade_mat), (hook, m.brass), (clip, m.chrome), (lb, label_mat)])
}

fn small_clutter(w: &mut W, m: &M) -> rrender::Result<()> {
    let (rc, rn) = rag_texture();
    let (rc, rn) = (w.s.add_texture(rc)?, w.s.add_texture(rn)?);
    let rag_mat = w.mat(Material {
        base_color_texture: Some(rc),
        normal_texture: Some(rn),
        uv_scale: Vec2::splat(1.0 / 0.2),
        ..Material::plastic(Vec3::ONE, 0.95)
    });
    let folds = [
        (Vec2::new(-0.03, 0.01), 0.3f32, 0.022f32, 0.03f32),
        (Vec2::new(0.04, -0.03), 1.4, 0.016, 0.022),
        (Vec2::new(0.0, 0.04), 2.3, 0.012, 0.018),
        (Vec2::new(-0.06, -0.04), 0.9, 0.009, 0.015),
        (Vec2::new(0.07, 0.03), 2.9, 0.01, 0.016),
    ];
    let rag = mesh::heightfield(Vec2::new(0.28, 0.22), [96, 80], move |x, z| {
        let p = Vec2::new(x, z);
        let e = ((x / 0.12).powi(2) + (z / 0.085).powi(2)).sqrt() * (0.8 + 0.45 * fbm2(p * 14.0, 3, 34));
        let fade = 1.0 - smooth(0.55, 1.0, e);
        let mut h = 0.0025 + 0.0015 * fbm2(p * 80.0, 3, 35);
        for (c, ang, height, wdt) in folds {
            let n = Vec2::from_angle(ang);
            let d = (p - c).dot(Vec2::new(-n.y, n.x)) + 0.012 * (fbm2(p * 18.0, 2, 36) - 0.5);
            let along = 1.0 - smooth(0.03, 0.09, (p - c).dot(n).abs());
            let t = (d / wdt).abs();
            h = h.max(height * (1.0 - t * t).max(0.0).powf(0.7) * along + 0.002);
        }
        h * fade - 0.004 * smooth(0.85, 1.0, e)
    });
    let rag = w.mesh(rag)?;
    w.put(rag, rag_mat, xf(Vec3::new(0.08, 0.193 + 0.0005, 0.45), Quat::from_rotation_y(0.7)), "shop rag");

    let tape = w.mesh(ring_plate(&mesh::circle(0.048, 64), &mesh::circle(0.036, 64), 0.024))?;
    let core = w.mesh(ring_plate(&mesh::circle(0.036, 64), &mesh::circle(0.033, 64), 0.0242))?;
    let paper = w.mat(Material::plastic(Vec3::new(0.72, 0.64, 0.45), 0.8).with_finish(dust(0.6)));
    let card = w.mat(Material::diffuse(Vec3::new(0.42, 0.3, 0.18)));
    let tq = Quat::from_rotation_x(FRAC_PI_2);
    w.put(tape, paper, xf(Vec3::new(-0.2, TOP + 0.012, 0.13), tq), "masking tape");
    w.put(core, card, xf(Vec3::new(-0.2, TOP + 0.0121, 0.13), tq), "tape core");

    let tie_mat = [w.mat(Material::plastic(Vec3::splat(0.03), 0.45)), w.mat(Material::plastic(Vec3::new(0.75, 0.73, 0.68), 0.4))];
    for k in 0..6 {
        let closed = k < 3;
        let path: Vec<Vec3> = if closed {
            let rr = w.r(0.012, 0.025);
            (0..=32)
                .map(|i| {
                    let a = TAU * i as f32 / 32.0;
                    Vec3::new(rr * a.cos(), 0.0023, rr * a.sin() * 0.9)
                })
                .collect()
        } else {
            let l = w.r(0.1, 0.2);
            (0..=12).map(|i| Vec3::new(l * i as f32 / 12.0, 0.0006, 0.004 * (i as f32 * 0.5).sin())).collect()
        };
        let up = if closed { Vec3::Y } else { Vec3::Z };
        let mesh = w.mesh(sweep(&path, &rrect(Vec2::ONE, 0.3), |_| Vec2::new(0.0046, 0.0012), up, true))?;
        let p = Vec3::new(-0.2 + w.j(0.04), TOP, 0.27 + w.j(0.02));
        let q = Quat::from_rotation_y(w.r(0.0, TAU));
        let mat = tie_mat[k % 2];
        let lift = -min_y(w.s.mesh(mesh), xf(Vec3::ZERO, q));
        w.put(mesh, mat, xf(p + Vec3::Y * lift, q), "cable tie");
    }

    for (k, (d, len)) in [(0.003f32, 0.06f32), (0.005, 0.085), (0.008, 0.11), (0.004, 0.075)].into_iter().enumerate() {
        let mesh = w.mesh(drill_bit(d * 0.5, len))?;
        let mat = if k % 2 == 0 {
            m.black_oxide
        } else {
            w.mat(Material::metal(Vec3::new(0.85, 0.65, 0.3), 0.25).with_finish(FinishLayer::scratches(0.4)))
        };
        let q = Quat::from_rotation_y(w.r(-0.6, 0.6) + 0.3) * Quat::from_rotation_z(FRAC_PI_2) * Quat::from_rotation_y(w.r(0.0, TAU));
        let p = Vec3::new(0.12 + k as f32 * 0.018 + w.j(0.01), TOP + d * 0.5, 0.7 + w.j(0.01));
        w.put(mesh, mat, xf(p, q), "drill bit");
    }

    let grit = pbr(1024, 1024, 6.0, |u, v| {
        let g = hash((u * 1024.0) as i32, (v * 1024.0) as i32, 3);
        let g2 = hash((u * 512.0) as i32, (v * 512.0) as i32, 5);
        let worn = smooth(0.55, 0.75, fbm2(Vec2::new(u, v) * 4.0, 3, 4));
        let sparkle = (g2 > 0.93) as u8 as f32;
        let c = Vec3::new(0.16, 0.05, 0.035) * (0.5 + 0.9 * g) * (1.0 - 0.25 * worn) + Vec3::new(0.25, 0.12, 0.08) * sparkle;
        (c, 0.95 - 0.55 * sparkle, (g * 0.7 + g2 * 0.6) * (1.0 - 0.6 * worn))
    });
    let grit = w.add_pbr(grit)?;
    let sand = w.mat(textured(Material::plastic(Vec3::ONE, 0.95), grit).uv_scale(Vec2::splat(1.0 / 0.02)));
    let back = w.mat(Material::plastic(Vec3::new(0.78, 0.76, 0.7), 0.85));
    let lift = |x: f32, z: f32| 0.0006 + 0.008 * (x / 0.0575).powi(4) + 0.028 * (smooth(0.0, 0.06, x) * smooth(0.02, 0.07, -z)).powi(2);
    let top = mesh::heightfield(Vec2::new(0.115, 0.14), [32, 32], move |x, z| lift(x, z) + 0.0004);
    let under = mesh::heightfield(Vec2::new(0.115, 0.14), [32, 32], lift);
    let mut ub = Mesh { indices: under.indices.as_chunks::<3>().0.iter().flat_map(|t| [t[0], t[2], t[1]]).collect(), ..under };
    for n in &mut ub.normals {
        *n = -*n;
    }
    let (top, ub) = (w.mesh(top)?, w.mesh(ub)?);
    let sq = xf(Vec3::new(-0.38, TOP, 0.44), Quat::from_rotation_y(-0.3));
    w.put(top, sand, sq, "sandpaper");
    w.put(ub, back, sq, "sandpaper backing");

    let outline = vec![
        Vec2::new(0.0, -0.011),
        Vec2::new(0.12, -0.009),
        Vec2::new(0.135, -0.004),
        Vec2::new(0.135, 0.008),
        Vec2::new(0.11, 0.012),
        Vec2::new(0.02, 0.013),
        Vec2::new(0.0, 0.006),
    ];
    let mut kb = MeshBuilder::new();
    kb.add(&plate(&outline, 0.017), Affine3A::IDENTITY);
    let mut kblade = MeshBuilder::new();
    kblade.add(
        &plate(&[Vec2::new(0.13, -0.004), Vec2::new(0.155, -0.004), Vec2::new(0.148, 0.006), Vec2::new(0.13, 0.006)], 0.0006),
        Affine3A::IDENTITY,
    );
    let mut kgrip = MeshBuilder::new();
    kgrip.add(
        &plate(&[Vec2::new(0.015, -0.0105), Vec2::new(0.09, -0.0095), Vec2::new(0.09, 0.0125), Vec2::new(0.015, 0.0125)], 0.0176),
        Affine3A::IDENTITY,
    );
    let grime = w.grime("SurfaceImperfections002", 0.7, 0.1);
    let knife_yellow =
        w.mat(Material::plastic(Vec3::new(0.7, 0.45, 0.02), 0.4).with_finish(FinishLayer::scratches(0.5)).with_finish(grime));
    let parts = w.parts(vec![(kb, knife_yellow), (kblade, m.steel), (kgrip, m.rubber)])?;
    w.put_parts(
        &parts,
        xf(Vec3::new(0.02, TOP + 0.0088, 0.64), Quat::from_rotation_y(2.8) * Quat::from_rotation_x(-FRAC_PI_2)),
        "utility knife",
    );
    Ok(())
}

fn hand_plane(w: &mut W, m: &M) -> rrender::Result<()> {
    let (l, wd) = (0.24, 0.06);
    let mut body = MeshBuilder::new();
    for s in [-1.0f32, 1.0] {
        let cheek = vec![
            Vec2::new(-l * 0.5, 0.0),
            Vec2::new(l * 0.5, 0.0),
            Vec2::new(l * 0.5, 0.02),
            Vec2::new(l * 0.3, 0.032),
            Vec2::new(0.0, 0.045),
            Vec2::new(-l * 0.3, 0.032),
            Vec2::new(-l * 0.5, 0.02),
        ];
        body.add(&plate(&cheek, 0.005), at(Vec3::new(0.0, 0.0, s * (wd * 0.5 - 0.0025))));
    }
    let mut sole = MeshBuilder::new();
    sole.rounded_box(Vec3::new(l, 0.006, wd), 0.0015, 2, at(Vec3::new(0.0, 0.003, 0.0)));
    let tilt = Quat::from_rotation_z(-0.78);
    let flat_on_iron = tilt * Quat::from_rotation_x(-FRAC_PI_2);
    let d = tilt * Vec3::X;
    let nrm = tilt * Vec3::Y;
    let mouth = Vec3::new(0.0, 0.004, 0.0);
    let iron_c = mouth - d * 0.0425;
    let mut cap = MeshBuilder::new();
    let cap_outline: Vec<Vec2> = (0..48)
        .map(|k| {
            let a = TAU * k as f32 / 48.0;
            let (c, s) = (a.cos(), a.sin());
            Vec2::new(
                0.036 * c.signum() * c.abs().powf(0.6),
                0.024 * s.signum() * s.abs().powf(0.6) * (1.0 - 0.15 * (c > 0.0) as u8 as f32 * c),
            )
        })
        .collect();
    let kidney: Vec<Vec2> = (0..24).map(|k| Vec2::from_angle(TAU * k as f32 / 24.0) * Vec2::new(0.009, 0.006)).collect();
    let cap_outline: Vec<Vec2> = cap_outline.iter().map(|p| *p - Vec2::new(0.016, 0.0)).collect();
    let cap_c = mouth - d * (0.014 + 0.036) + nrm * 0.0058;
    cap.add(&ring_plate(&cap_outline, &kidney, 0.005), xf(cap_c, flat_on_iron) * at(Vec3::new(0.016, 0.0, 0.0)));
    let mut iron = MeshBuilder::new();
    iron.rounded_box(Vec3::new(0.085, 0.0025, 0.05), 0.0008, 1, xf(iron_c, tilt));
    iron.rounded_box(Vec3::new(0.07, 0.002, 0.048), 0.0008, 1, xf(iron_c - d * 0.006 + nrm * 0.0023, tilt));
    let mut frog = MeshBuilder::new();
    frog.rounded_box(Vec3::new(0.058, 0.02, 0.046), 0.003, 2, xf(iron_c - nrm * 0.0115 + d * 0.004, tilt));
    let mut wood = MeshBuilder::new();
    let outline: Vec<Vec2> = [
        (0.028, 0.0),
        (0.034, 0.04),
        (0.036, 0.075),
        (0.028, 0.1),
        (0.008, 0.116),
        (-0.022, 0.113),
        (-0.038, 0.1),
        (-0.03, 0.087),
        (-0.024, 0.06),
        (-0.034, 0.02),
        (-0.022, 0.0),
    ]
    .map(|(x, y)| Vec2::new(x, y))
    .to_vec();
    let tote_sdf = move |p: Vec2| sd_polygon(p, &outline).max(-sdf::capsule(p, Vec2::new(0.002, 0.026), Vec2::new(0.007, 0.074), 0.0105));
    let tote = puffy(tote_sdf, Vec2::new(-0.045, -0.005), Vec2::new(0.045, 0.125), [90, 130], |t| 0.011 * (t / 0.005).min(1.0).sqrt());
    wood.add(&axial(tote), xf(Vec3::new(-0.105, 0.008, 0.0), Quat::from_rotation_z(0.42)));
    wood.add(
        &axial(lathe(
            &[
                (0.0, 0.0),
                (0.012, 0.0),
                (0.011, 0.01),
                (0.015, 0.028),
                (0.019, 0.044),
                (0.0185, 0.052),
                (0.014, 0.059),
                (0.006, 0.0625),
                (0.0, 0.063),
            ]
            .map(|(a, b)| Vec2::new(a, b)),
            32,
        )),
        at(Vec3::new(0.085, 0.006, 0.0)),
    );
    let mut liner = MeshBuilder::new();
    liner.rounded_box(Vec3::new(l * 0.92, 0.024, wd - 0.0095), 0.004, 2, at(Vec3::new(0.0, 0.018, 0.0)));
    let mut knob = MeshBuilder::new();
    let wheel: Vec<Vec2> = (0..60).map(|k| Vec2::from_angle(TAU * k as f32 / 60.0) * if k % 2 == 0 { 0.0125 } else { 0.0118 }).collect();
    knob.add(&plate(&wheel, 0.008), xf(iron_c - d * 0.022 - nrm * 0.024, Quat::from_rotation_arc(Vec3::Z, -d)));
    let japan = w.mat_surf(
        Material::plastic(Vec3::splat(0.012), 0.35)
            .clearcoat(0.3, 0.25)
            .with_finish(FinishLayer { threshold: 0.86, ..paint_chips() })
            .with_finish(FinishLayer::scratches(0.4))
            .with_finish(dust(0.3)),
        Surf::Cast,
    );
    let frog_mat =
        w.mat_surf(Material::plastic(Vec3::splat(0.015), 0.4).with_finish(FinishLayer { threshold: 0.8, ..paint_chips() }), Surf::Cast);
    let rosewood = w.mat(
        Material { clearcoat: 0.12, clearcoat_roughness: 0.4, roughness: 0.75, finish: Vec::new(), ..w.s.material(m.hickory).clone() }
            .tint(Vec3::new(0.11, 0.045, 0.028))
            .with_finish(w.grime("SurfaceImperfections020", 0.6, 0.08)),
    );
    let grime = w.grime("SurfaceImperfections004", 0.6, 0.12);
    let ground = w.mat(
        Material::metal(Vec3::new(0.48, 0.48, 0.5), 0.42)
            .with_finish(FinishLayer::scratches(0.7).scale(0.004))
            .with_finish(FinishLayer {
                color: Some(Vec3::new(0.25, 0.11, 0.04)),
                metallic: Some(0.0),
                roughness: Some(0.85),
                threshold: 0.68,
                softness: 0.15,
                ..FinishLayer::new(Mask::Noise, 0.006)
            })
            .with_finish(grime)
            .with_finish(w.prints("Smear003", 0.6)),
    );
    let parts = w.parts(vec![
        (body, ground),
        (liner, japan),
        (frog, frog_mat),
        (sole, ground),
        (cap, m.chrome),
        (iron, m.forged),
        (wood, rosewood),
        (knob, m.brass),
    ])?;
    w.put_parts(&parts, xf(Vec3::new(PLANE_AT.x, TOP, PLANE_AT.y), Quat::from_rotation_y(0.5)), "hand plane");

    let bottle = lathe(
        &[(0.0, 0.0), (0.024, 0.0), (0.027, 0.004), (0.027, 0.09), (0.022, 0.105), (0.009, 0.112), (0.009, 0.118), (0.0, 0.118)]
            .map(|(a, b)| Vec2::new(a, b)),
        40,
    );
    let nozzle =
        lathe(&[(0.0, 0.0), (0.011, 0.0), (0.011, 0.012), (0.004, 0.03), (0.0015, 0.04), (0.0, 0.04)].map(|(a, b)| Vec2::new(a, b)), 24);
    let bottle = Mesh {
        uvs: mesh::lathe(
            &[(0.0, 0.0), (0.024, 0.0), (0.027, 0.004), (0.027, 0.09), (0.022, 0.105), (0.009, 0.112), (0.009, 0.118), (0.0, 0.118)]
                .map(|(a, b)| Vec2::new(a, b)),
            40,
        )
        .uvs,
        ..bottle
    };
    let label = w.s.add_texture(images::texture(256, 256, |u, v| {
        let mut c = Vec3::new(0.7, 0.5, 0.06);
        if (0.27..0.62).contains(&v) && u < 0.7 {
            c = Vec3::new(0.85, 0.84, 0.8);
            if (0.29..0.36).contains(&v) {
                c = Vec3::new(0.6, 0.2, 0.02);
            }
            let row = ((v - 0.4) / 0.045).floor() as i32;
            if (0..4).contains(&row) && ((v - 0.4) / 0.045).fract() > 0.35 && u > 0.06 && u < 0.45 && hash((u * 60.0) as i32, row, 3) > 0.25
            {
                c = Vec3::splat(0.07);
            }
            if (Vec2::new(u * 2.0, v) - Vec2::new(1.1, 0.48)).length() < 0.07 {
                c = Vec3::new(0.15, 0.3, 0.1);
            }
        }
        srgb(c * (0.95 + 0.05 * noise2(Vec2::new(u, v) * 40.0, 1)))
    }))?;
    let yellow =
        w.mat(Material { uv_scale: Vec2::new(1.0, 1.0 / 0.16), ..Material::plastic(Vec3::ONE, 0.35).base_texture(label) }.with_finish(
            FinishLayer {
                color: Some(Vec3::new(0.6, 0.45, 0.15)),
                roughness: Some(0.15),
                threshold: 0.62,
                ..FinishLayer::new(Mask::Noise, 0.015)
            },
        ));
    let orange = w.mat(Material::plastic(Vec3::new(0.65, 0.2, 0.02), 0.4));
    let (b, n) = (w.mesh(bottle)?, w.mesh(nozzle)?);
    let gp = Vec3::new(0.3, TOP, 0.1);
    w.put(b, yellow, xf(gp, Quat::from_rotation_y(1.0)), "wood glue");
    w.put(n, orange, at(gp + Vec3::new(0.0, 0.116, 0.0)), "glue cap");

    let strip = w.mesh(rounded_box(Vec3::new(0.07, 0.0003, 0.024), 0.0001, 1))?;
    let tape = w.mat(Material::plastic(Vec3::new(0.7, 0.62, 0.42), 0.8));
    for (x, z, yaw) in [(-0.02, 0.69, 0.1), (0.26, 0.52, -0.6), (-0.6, 0.48, 1.3)] {
        w.put(strip, tape, xf(Vec3::new(x, TOP + 0.00015, z), Quat::from_rotation_y(yaw)), "masking tape strip");
    }
    Ok(())
}

fn grinder(w: &mut W, m: &M) -> rrender::Result<()> {
    let mut cast = MeshBuilder::new();
    cast.rounded_box(Vec3::new(0.17, 0.022, 0.13), 0.006, 2, at(Vec3::new(0.0, 0.011, 0.0)));
    cast.rounded_box(Vec3::new(0.09, 0.07, 0.085), 0.01, 2, at(Vec3::new(0.0, 0.055, 0.0)));
    cast.lathe_m(
        &[(0.0, -0.085), (0.045, -0.085), (0.056, -0.07), (0.058, 0.0), (0.056, 0.07), (0.045, 0.085), (0.0, 0.085)]
            .map(|(a, b)| Vec2::new(a, b)),
        48,
        xf(Vec3::new(0.0, 0.135, 0.0), Quat::from_rotation_z(FRAC_PI_2)),
    );
    let (wr, hub) = (0.075, 0.135);
    let mut guards = MeshBuilder::new();
    let mut rests = MeshBuilder::new();
    let mut wheels = [MeshBuilder::new(), MeshBuilder::new()];
    let mut shaft = MeshBuilder::new();
    shaft.add(&cyl(0.007, 0.3, 16), xf(Vec3::new(0.0, hub, 0.0), Quat::from_rotation_z(FRAC_PI_2)));
    for (k, s) in [-1.0f32, 1.0].into_iter().enumerate() {
        let x = s * 0.125;
        wheels[k].add(&cyl(wr, 0.022, 64), xf(Vec3::new(x, hub, 0.0), Quat::from_rotation_z(FRAC_PI_2)));
        let arc: Vec<Vec3> = (0..=30)
            .map(|i| {
                let a = -0.5 + (PI + 0.9) * i as f32 / 30.0;
                Vec3::new(x, hub + (wr + 0.008) * a.sin(), -(wr + 0.008) * a.cos())
            })
            .collect();
        guards.add(&sweep(&arc, &rrect(Vec2::ONE, 0.2), |_| Vec2::new(0.034, 0.004), Vec3::X, true), Affine3A::IDENTITY);
        let side: Vec<Vec2> = (0..=24)
            .map(|i| {
                let a = -0.5 + (PI + 0.9) * i as f32 / 24.0;
                Vec2::new(-(wr + 0.01) * a.cos(), (wr + 0.01) * a.sin())
            })
            .chain([Vec2::new(0.0, 0.0)])
            .collect();
        guards.add(&transformed(&plate(&side, 0.004), Affine3A::from_rotation_y(FRAC_PI_2)), at(Vec3::new(x + s * 0.018, hub, 0.0)));
        rests.rounded_box(Vec3::new(0.03, 0.005, 0.035), 0.001, 1, at(Vec3::new(x, hub - 0.018, wr + 0.022)));
        rests.rounded_box(Vec3::new(0.008, 0.05, 0.008), 0.001, 1, at(Vec3::new(x + s * 0.01, hub - 0.04, wr + 0.01)));
    }
    let mut switch = MeshBuilder::new();
    switch.rounded_box(Vec3::new(0.03, 0.012, 0.004), 0.001, 1, at(Vec3::new(0.0, 0.07, 0.044)));
    let mut vents = MeshBuilder::new();
    for s in [-1.0f32, 1.0] {
        for k in 0..8 {
            let a = TAU * k as f32 / 8.0;
            let p = Vec3::new(s * 0.0852, 0.135 + 0.03 * a.sin(), 0.03 * a.cos());
            vents.add(&cuboid(Vec3::new(0.002, 0.012, 0.0035)), xf(p, Quat::from_rotation_x(-a)));
        }
    }
    let mut shields = MeshBuilder::new();
    let mut shield_brackets = MeshBuilder::new();
    for s in [-1.0f32, 1.0] {
        let x = s * 0.125;
        shields.rounded_box(Vec3::new(0.055, 0.002, 0.04), 0.004, 2, xf(Vec3::new(x, hub + 0.085, wr * 0.55), Quat::from_rotation_x(0.5)));
        shield_brackets.add(&cyl(0.003, 0.05, 10), xf(Vec3::new(x + s * 0.03, hub + 0.07, 0.02), Quat::from_rotation_x(0.9)));
    }
    let mut plate_b = MeshBuilder::new();
    let mut pl = quad(Vec3::new(-0.032, 0.122, 0.0585), Vec3::new(0.064, 0.0, 0.0), Vec3::new(0.0, 0.026, 0.0), Vec3::Z);
    for (k, uv) in pl.uvs.iter_mut().enumerate() {
        *uv = [Vec2::new(0.0, 1.0), Vec2::new(1.0, 1.0), Vec2::new(1.0, 0.0), Vec2::new(0.0, 0.0)][k];
    }
    plate_b.add(&pl, Affine3A::IDENTITY);
    let plate_tex = label_texture(w, 77)?;
    let plate_mat = w.mat(Material::metal(Vec3::splat(0.8), 0.4).base_texture(plate_tex).with_finish(dust(0.6)));
    let shield_mat = w.mat(
        Material { thin_walled: true, ..Material::glass(1.5).roughness(0.08) }
            .with_finish(dust(0.8))
            .with_finish(FinishLayer::scratches(0.6)),
    );
    let vent_mat = w.mat(Material::plastic(Vec3::splat(0.01), 0.8));
    let grime = w.grime("SurfaceImperfections004", 0.8, 0.12);
    let paint = w.mat(
        Material::plastic(Vec3::new(0.12, 0.16, 0.14), 0.4)
            .clearcoat(0.3, 0.3)
            .with_finish(paint_chips())
            .with_finish(grime)
            .with_finish(dust(0.8)),
    );
    let stone = w.mat(Material::diffuse(Vec3::new(0.25, 0.25, 0.26)).with_finish(FinishLayer {
        color: Some(Vec3::new(0.45, 0.32, 0.2)),
        threshold: 0.5,
        roughness: Some(1.0),
        ..FinishLayer::new(Mask::Noise, 0.01)
    }));
    let white = w.mat(Material::diffuse(Vec3::new(0.62, 0.6, 0.56)).with_finish(FinishLayer {
        color: Some(Vec3::new(0.2, 0.2, 0.2)),
        threshold: 0.45,
        ..FinishLayer::new(Mask::Noise, 0.008)
    }));
    let [w0, w1] = wheels;
    let guard_mat = w.mat_surf(
        Material::plastic(Vec3::new(0.12, 0.16, 0.14), 0.4)
            .clearcoat(0.3, 0.3)
            .with_finish(paint_chips())
            .with_finish(FinishLayer {
                color: Some(Vec3::new(0.28, 0.12, 0.04)),
                threshold: 0.45,
                softness: 0.25,
                roughness: Some(0.9),
                ..FinishLayer::new(Mask::Noise, 0.006)
            })
            .with_finish(dust(0.8)),
        Surf::Cast,
    );
    let extra = w.parts(vec![(vents, vent_mat), (shields, shield_mat), (shield_brackets, m.zinc), (plate_b, plate_mat)])?;
    let parts = w.parts(vec![
        (cast, paint),
        (guards, guard_mat),
        (rests, m.forged),
        (w0, stone),
        (w1, white),
        (shaft, m.steel),
        (switch, m.black_plastic),
    ])?;
    w.put_parts(&parts, xf(Vec3::new(GRINDER_X, TOP, 0.16), Quat::from_rotation_y(-0.08)), "bench grinder");
    w.put_parts(&extra, xf(Vec3::new(GRINDER_X, TOP, 0.16), Quat::from_rotation_y(-0.08)), "bench grinder");
    Ok(())
}

fn chisel_parts(w: &mut W, m: &M, width: f32, cap: Vec3) -> rrender::Result<Parts> {
    let mut blade = MeshBuilder::new();
    let path: Vec<Vec3> = (0..=12).map(|k| Vec3::new(0.12 * k as f32 / 12.0, 0.0, 0.0)).collect();
    blade.add(
        &sweep(
            &path,
            &rrect(Vec2::ONE, 0.2),
            move |t| Vec2::new(0.0012 + 0.0038 * smooth(0.0, 0.12, t), width * (1.0 - 0.15 * t)),
            Vec3::Y,
            true,
        ),
        Affine3A::IDENTITY,
    );
    blade.add(&cyl(0.0042, 0.025, 12), xf(Vec3::new(0.13, 0.0, 0.0), Quat::from_rotation_z(FRAC_PI_2)));
    let mut ferrule = MeshBuilder::new();
    ferrule.add(&cyl(0.0115, 0.014, 24), xf(Vec3::new(0.149, 0.0, 0.0), Quat::from_rotation_z(FRAC_PI_2)));
    let mut handle = MeshBuilder::new();
    handle.add(
        &axial(lathe(
            &[(0.0, 0.0), (0.011, 0.0), (0.0135, 0.03), (0.0155, 0.08), (0.014, 0.105), (0.0, 0.106)].map(|(a, b)| Vec2::new(a, b)),
            28,
        )),
        xf(Vec3::new(0.156, 0.0, 0.0), Quat::from_rotation_z(-FRAC_PI_2)),
    );
    let mut end = MeshBuilder::new();
    end.add(&cyl(0.0138, 0.008, 24), xf(Vec3::new(0.262, 0.0, 0.0), Quat::from_rotation_z(FRAC_PI_2)));
    let cap_mat = w.mat(Material::plastic(cap, 0.4).with_finish(FinishLayer::scratches(0.5)));
    w.parts(vec![(blade, m.steel), (ferrule, m.brass), (handle, m.hickory), (end, cap_mat)])
}

fn extras(w: &mut W, m: &M) -> rrender::Result<()> {
    for (k, (p, yaw, width)) in [(Vec3::new(-0.8, TOP, 0.58), 0.25, 0.012f32)].into_iter().enumerate() {
        let parts = chisel_parts(w, m, width, [Vec3::new(0.5, 0.05, 0.03), Vec3::new(0.05, 0.1, 0.35)][k])?;
        let tilt = (0.0148f32 / 0.2).asin();
        w.put_parts(&parts, xf(p + Vec3::new(0.0, 0.0013, 0.0), Quat::from_rotation_y(yaw) * Quat::from_rotation_z(tilt)), "chisel");
    }
    let mut head = MeshBuilder::new();
    head.add(&board(Vec3::new(0.12, 0.06, 0.07), 0.006, 3.0), Affine3A::IDENTITY);
    let mut handle = MeshBuilder::new();
    handle.add(
        &axial(lathe(&[(0.0, 0.0), (0.014, 0.0), (0.0125, 0.18), (0.0145, 0.25), (0.0, 0.252)].map(|(a, b)| Vec2::new(a, b)), 24)),
        xf(Vec3::new(0.0, 0.0, 0.03), Quat::from_rotation_x(FRAC_PI_2)),
    );
    let beech = w.mat(Material { clearcoat: 0.2, ..w.s.material(m.pine).clone() }.tint(Vec3::new(0.85, 0.6, 0.45)));
    let parts = w.parts(vec![(head, beech), (handle, m.hickory)])?;
    let tilt = ((0.03f32 - 0.014) / 0.26).asin();
    w.put_parts(&parts, xf(Vec3::new(-0.9, TOP + 0.03, 0.47), Quat::from_rotation_y(FRAC_PI_2) * Quat::from_rotation_x(-tilt)), "mallet");
    let mut can = MeshBuilder::new();
    can.add(
        &lathe(
            &[(0.0, 0.0), (0.044, 0.0), (0.046, 0.004), (0.046, 0.03), (0.03, 0.07), (0.012, 0.09), (0.011, 0.1), (0.0, 0.1)]
                .map(|(a, b)| Vec2::new(a, b)),
            40,
        ),
        Affine3A::IDENTITY,
    );
    let mut spout = MeshBuilder::new();
    let sp = spline(&[Vec3::new(0.0, 0.098, 0.0), Vec3::new(0.0, 0.13, 0.01), Vec3::new(0.0, 0.2, 0.06), Vec3::new(0.0, 0.25, 0.1)], 6);
    spout.add(&sweep(&sp, &circ(10), |t| Vec2::splat(0.0045 - 0.003 * t), Vec3::X, true), Affine3A::IDENTITY);
    spout.rounded_box(Vec3::new(0.012, 0.004, 0.04), 0.0015, 1, xf(Vec3::new(0.0, 0.105, -0.025), Quat::from_rotation_x(-0.4)));
    let red = w.mat(
        Material::plastic(Vec3::new(0.4, 0.04, 0.02), 0.35)
            .clearcoat(0.5, 0.2)
            .with_finish(paint_chips())
            .with_finish(w.prints("Smear003", 0.8)),
    );
    let parts = w.parts(vec![(can, red), (spout, m.brass)])?;
    w.put_parts(&parts, xf(Vec3::new(-0.4, TOP, 0.07), Quat::from_rotation_y(FRAC_PI_2)), "oil can");
    let mut ch = MeshBuilder::new();
    ch.rounded_box(Vec3::new(0.12, 0.045, 0.085), 0.014, 4, at(Vec3::new(0.0, 0.0225, 0.0)));
    ch.rounded_box(Vec3::new(0.1, 0.006, 0.07), 0.003, 2, at(Vec3::new(0.0, 0.046, 0.0)));
    let mut bat = MeshBuilder::new();
    bat.rounded_box(Vec3::new(0.075, 0.06, 0.06), 0.008, 3, at(Vec3::new(0.005, 0.075, 0.0)));
    let mut band = MeshBuilder::new();
    band.rounded_box(Vec3::new(0.077, 0.012, 0.062), 0.004, 2, at(Vec3::new(0.005, 0.05, 0.0)));
    let mut led = MeshBuilder::new();
    led.add(&cyl(0.0025, 0.001, 12), xf(Vec3::new(0.045, 0.03, 0.0426), Quat::from_rotation_x(FRAC_PI_2)));
    let led_mat = w.mat(Material::emissive(Vec3::new(0.2, 1.0, 0.3), 3.0));
    let bat_red = w.mat(Material::plastic(Vec3::new(0.5, 0.05, 0.03), 0.4).with_finish(FinishLayer::scratches(0.5)).with_finish(dust(0.5)));
    let mut vents = MeshBuilder::new();
    for k in 0..6 {
        vents.add(&rounded_box(Vec3::new(0.005, 0.022, 0.003), 0.0015, 1), at(Vec3::new(-0.05 + k as f32 * 0.009, 0.024, 0.0426)));
    }
    let mut lb = MeshBuilder::new();
    let mut lq = quad(Vec3::new(0.003, 0.008, 0.0428), Vec3::new(0.05, 0.0, 0.0), Vec3::new(0.0, 0.03, 0.0), Vec3::Z);
    for (k, uv) in lq.uvs.iter_mut().enumerate() {
        *uv = [Vec2::new(0.0, 1.0), Vec2::new(1.0, 1.0), Vec2::new(1.0, 0.0), Vec2::new(0.0, 0.0)][k];
    }
    lb.add(&lq, Affine3A::IDENTITY);
    let lt = label_texture(w, 23)?;
    let label_mat = w.mat(Material::plastic(Vec3::ONE, 0.5).base_texture(lt).with_finish(dust(0.6)));
    let vent_mat = w.mat(Material::plastic(Vec3::splat(0.005), 0.8));
    let charcoal = w.mat(Material::plastic(Vec3::splat(0.075), 0.45).with_finish(FinishLayer::scratches(0.4)).with_finish(dust(0.6)));
    let parts =
        w.parts(vec![(ch, charcoal), (bat, m.black_plastic), (band, bat_red), (led, led_mat), (vents, vent_mat), (lb, label_mat)])?;
    let cp = Vec3::new(0.43, TOP, 0.1);
    w.put_parts(&parts, xf(cp, Quat::from_rotation_y(0.08)), "battery charger");
    let cord = spline(
        &[
            cp + Vec3::new(-0.02, 0.02, -0.043),
            cp + Vec3::new(-0.03, 0.004, -0.058),
            Vec3::new(cp.x - 0.04, TOP - 0.01, 0.014),
            Vec3::new(cp.x - 0.04, 0.5, 0.012),
        ],
        8,
    );
    let cm = w.mesh(sweep(&cord, &circ(8), |_| Vec2::splat(0.0025), Vec3::Y, true))?;
    w.put(cm, m.black_plastic, Affine3A::IDENTITY, "charger cord");

    let bin = lathe(
        &[(0.0, 0.0), (0.15, 0.0), (0.18, 0.44), (0.186, 0.45), (0.176, 0.45), (0.146, 0.006), (0.0, 0.006)].map(|(a, b)| Vec2::new(a, b)),
        64,
    );
    let bin_mat = w.mat(Material::plastic(Vec3::new(0.06, 0.12, 0.22), 0.5).with_finish(FinishLayer::scratches(0.5)).with_finish(w.grime(
        "SurfaceImperfections018",
        0.8,
        0.3,
    )));
    let bin_m = w.mesh(bin)?;
    let bp = Vec3::new(1.32, 0.0, 0.42);
    w.put(bin_m, bin_mat, at(bp), "bin");
    for k in 0..5 {
        let (len, wd, th) = (w.r(0.35, 0.6), w.r(0.04, 0.1), w.r(0.018, 0.04));
        let b = w.mesh(board(Vec3::new(len, th, wd), 0.002, 20.0 + k as f32))?;
        let a = TAU * k as f32 / 5.0 + w.j(0.3);
        let foot = bp + Vec3::new(0.06 * a.cos(), 0.006 + th, 0.06 * a.sin());
        let dir = Vec3::new(-a.cos() * 0.1, 0.42, -a.sin() * 0.1).normalize();
        let q = Quat::from_rotation_arc(Vec3::X, dir) * Quat::from_rotation_x(w.r(0.0, TAU));
        w.put(b, m.pine, xf(foot + dir * len * 0.5, q), "offcut in bin");
    }
    for k in 0..4 {
        let (len, wd, th) = (w.r(0.12, 0.4), w.r(0.05, 0.12), [0.019, 0.022, 0.038, 0.019][k]);
        let b = w.mesh(board(Vec3::new(len, th, wd), 0.0015, 30.0 + k as f32))?;
        let p = Vec3::new(w.r(-0.7, 0.6), th * 0.5 + if k == 3 { 0.019 } else { 0.0 }, w.r(0.75, 1.05));
        let p = if k == 3 { Vec3::new(-0.3, 0.019 + th * 0.5, 0.9) } else { p };
        let p = if k == 0 { Vec3::new(-0.3, th * 0.5, 0.9) } else { p };
        let q = Quat::from_rotation_y(w.r(0.0, TAU));
        w.put(b, m.pine, xf(p, q), "offcut on floor");
    }
    let parts = carton(w, Vec3::new(0.18, 0.16, 0.26), w.grime("SurfaceImperfections013", 0.6, 0.2))?;
    w.put_parts(&parts, xf(Vec3::new(0.76, 0.193, 0.38), Quat::from_rotation_y(0.1)), "cardboard box");
    let bucket = lathe(
        &[(0.0, 0.0), (0.1, 0.0), (0.125, 0.2), (0.13, 0.205), (0.122, 0.205), (0.096, 0.005), (0.0, 0.005)].map(|(a, b)| Vec2::new(a, b)),
        48,
    );
    let bucket_mat = w.mat(
        Material::plastic(Vec3::new(0.7, 0.68, 0.62), 0.5)
            .with_finish(FinishLayer { color: Some(Vec3::new(0.5, 0.48, 0.44)), threshold: 0.35, ..FinishLayer::new(Mask::Noise, 0.05) })
            .with_finish(dust(0.8)),
    );
    let bm = w.mesh(bucket)?;
    w.put(bm, bucket_mat, at(Vec3::new(-0.05, 0.193, 0.22)), "bucket");
    Ok(())
}

fn floor_right(w: &mut W, m: &M) -> rrender::Result<()> {
    let c = Vec3::new(1.45, 0.0, 0.95);
    let mut drum = MeshBuilder::new();
    drum.add(
        &lathe(&[(0.0, 0.05), (0.17, 0.05), (0.19, 0.08), (0.2, 0.36), (0.205, 0.38), (0.0, 0.38)].map(|(a, b)| Vec2::new(a, b)), 64),
        Affine3A::IDENTITY,
    );
    let mut lid = MeshBuilder::new();
    lid.add(
        &lathe(&[(0.0, 0.38), (0.21, 0.38), (0.212, 0.42), (0.17, 0.47), (0.08, 0.5), (0.0, 0.505)].map(|(a, b)| Vec2::new(a, b)), 64),
        Affine3A::IDENTITY,
    );
    lid.add(
        &sweep(
            &spline(&[Vec3::new(-0.08, 0.49, 0.0), Vec3::new(-0.06, 0.56, 0.0), Vec3::new(0.06, 0.56, 0.0), Vec3::new(0.08, 0.49, 0.0)], 6),
            &circ(12),
            |_| Vec2::splat(0.012),
            Vec3::Z,
            true,
        ),
        Affine3A::IDENTITY,
    );
    lid.add(&cyl(0.03, 0.05, 24), xf(Vec3::new(0.0, 0.3, 0.205), Quat::from_rotation_x(FRAC_PI_2)));
    let mut wheels = MeshBuilder::new();
    for k in 0..4 {
        let a = TAU * k as f32 / 4.0 + 0.4;
        wheels.add(&cyl(0.025, 0.02, 20), xf(Vec3::new(0.16 * a.cos(), 0.025, 0.16 * a.sin()), Quat::from_rotation_z(FRAC_PI_2)));
        wheels.rounded_box(Vec3::new(0.03, 0.03, 0.03), 0.005, 1, at(Vec3::new(0.16 * a.cos(), 0.055, 0.16 * a.sin())));
    }
    let inlet = Vec3::new(0.0, 0.3, 0.23);
    let hose_pts = spline(
        &[
            inlet,
            inlet + Vec3::new(0.0, -0.02, 0.08),
            Vec3::new(-0.1, 0.04, 0.42),
            Vec3::new(-0.35, 0.035, 0.45),
            Vec3::new(-0.42, 0.035, 0.25),
            Vec3::new(-0.3, 0.035, 0.12),
            Vec3::new(-0.25, 0.035, 0.3),
        ],
        10,
    );
    let mut hose = MeshBuilder::new();
    hose.add(&sweep(&hose_pts, &circ(16), |_| Vec2::splat(0.019), Vec3::Y, true), Affine3A::IDENTITY);
    let yellow = w.mat(Material::plastic(Vec3::new(0.65, 0.42, 0.03), 0.45).with_finish(dust(0.9)).with_finish(w.grime(
        "SurfaceImperfections017",
        0.8,
        0.3,
    )));
    let gray = w.mat(Material::plastic(Vec3::new(0.08, 0.08, 0.085), 0.5).with_finish(dust(0.9)));
    let hose_mat = w.mat(Material::plastic(Vec3::new(0.05, 0.05, 0.055), 0.6).with_finish(dust(0.7)));
    let parts = w.parts(vec![(drum, yellow), (lid, gray), (wheels, m.black_plastic), (hose, hose_mat)])?;
    w.put_parts(&parts, xf(c, Quat::from_rotation_y(-0.6)), "shop vac");
    let s = Vec3::new(1.2, 0.0, 1.55);
    let mut seat = MeshBuilder::new();
    seat.add(
        &axial(lathe(
            &[(0.0, 0.6), (0.165, 0.6), (0.172, 0.61), (0.17, 0.628), (0.16, 0.635), (0.0, 0.635)].map(|(a, b)| Vec2::new(a, b)),
            48,
        )),
        Affine3A::IDENTITY,
    );
    let mut legs = MeshBuilder::new();
    for k in 0..3 {
        let a = TAU * k as f32 / 3.0 + 0.3;
        let (top, foot) = (Vec3::new(0.11 * a.cos(), 0.6, 0.11 * a.sin()), Vec3::new(0.2 * a.cos(), 0.0, 0.2 * a.sin()));
        legs.add(&axial(sweep(&[foot, top], &circ(16), |t| Vec2::splat(0.016 - 0.003 * t), Vec3::X, true)), Affine3A::IDENTITY);
    }
    let ring: Vec<Vec3> = (0..=40)
        .map(|k| {
            let a = TAU * k as f32 / 40.0;
            Vec3::new(0.175 * a.cos(), 0.22, 0.175 * a.sin())
        })
        .collect();
    legs.add(&sweep(&ring, &circ(10), |_| Vec2::splat(0.009), Vec3::Y, false), Affine3A::IDENTITY);
    let parts = w.parts(vec![(seat, m.pine), (legs, m.pine_dark)])?;
    w.put_parts(&parts, at(s), "stool");
    Ok(())
}

fn drill_bit(r: f32, len: f32) -> Mesh {
    let (rings, seg) = (60u32, 24u32);
    let flute_len = len * 0.6;
    let mut pos = Vec::new();
    for i in 0..=rings {
        let y = len * i as f32 / rings as f32;
        for s in 0..=seg {
            let a = TAU * s as f32 / seg as f32;
            let tip = smooth(0.0, r * 1.2, y);
            let flute = if y < flute_len {
                (2.0 * (a - y / (r * 3.0))).cos().max(0.0).powi(3) * 0.4 * (1.0 - smooth(flute_len - r, flute_len, y))
            } else {
                0.0
            };
            let rr = r * (1.0 - flute) * (0.15 + 0.85 * tip);
            pos.push(Vec3::new(rr * a.cos(), y, -rr * a.sin()));
        }
    }
    let wv = seg + 1;
    let mut idx = Vec::new();
    for i in 0..rings {
        for s in 0..seg {
            let (a, b, c, d) = (i * wv + s, i * wv + s + 1, (i + 1) * wv + s, (i + 1) * wv + s + 1);
            idx.extend([a, b, d, a, d, c]);
        }
    }
    let c = pos.len() as u32;
    pos.push(Vec3::new(0.0, len, 0.0));
    for s in 0..seg {
        idx.extend([c, rings * wv + s, rings * wv + s + 1]);
    }
    let mut m = Mesh::new(pos, idx);
    wind_to_normals(&mut m);
    m
}

fn ycb(w: &mut W) -> rrender::Result<()> {
    let z_up = Affine3A::from_rotation_x(-FRAC_PI_2);
    let placements: [(&str, f32, f32, f32, bool); 4] = [
        ("035_power_drill", 0.61, 0.37, 2.2, false),
        ("052_extra_large_clamp", -0.6, 0.38, 1.0, false),
        ("037_scissors", 0.06, 0.33, 0.8, false),
        ("040_large_marker", -0.13, 0.4, 2.1, false),
    ];
    let present: Vec<_> = placements.iter().filter(|p| w.assets.join("ycb").join(p.0).join("google_16k/textured.obj").exists()).collect();
    let paths: Vec<_> = present.iter().map(|p| w.assets.join("ycb").join(p.0).join("google_16k/textured.obj")).collect();
    let cache = w.assets.join("texture_cache");
    let Ok(models) = rrender_model::obj::load_many_with(&paths, z_up, Some(1024), Some(&cache)) else { return Ok(()) };
    let Ok(models) = models.iter().map(|m| w.s.add_model(m)).collect::<rrender::Result<Vec<_>>>() else { return Ok(()) };
    for (&model, &&(name, x, z, yaw, _)) in models.iter().zip(&present) {
        let q = Quat::from_rotation_y(yaw);
        let bounds = w.s.model_bounds(model);
        let c = bounds.center();
        let pose = xf(Vec3::new(x, TOP - bounds.min.y, z), q) * at(Vec3::new(-c.x, 0.0, -c.z));
        w.s.instantiate(model, pose, 0, name);
    }
    Ok(())
}

fn lights(w: &mut W, (bulb, dir): (Vec3, Vec3)) -> rrender::Result<()> {
    w.s.add_light(Light::Spot {
        position: bulb,
        direction: dir,
        color: Vec3::new(1.0, 0.72, 0.45),
        intensity: 14.0,
        inner_angle: 0.45,
        outer_angle: 0.85,
        radius: 0.022,
    });
    let housing = w.mat(Material::plastic(Vec3::splat(0.7), 0.4).with_finish(dust(0.9)));
    let mut hb = MeshBuilder::new();
    hb.rounded_box(Vec3::new(1.3, 0.05, 0.16), 0.01, 2, at(Vec3::new(0.0, 2.575, 1.05)));
    let hid = w.mesh(hb.build())?;
    w.put(hid, housing, Affine3A::IDENTITY, "light fixture");
    let tube_mat = w.mat(Material::emissive(Vec3::new(0.74, 0.88, 1.0), 11.0));
    let tube = w.mesh(cyl(0.013, 1.2, 24))?;
    for dz in [-0.04, 0.04] {
        w.put(tube, tube_mat, xf(Vec3::new(0.0, 2.53, 1.05 + dz), Quat::from_rotation_z(FRAC_PI_2)), "fluorescent tube");
    }
    w.s.add_light(Light::Spot {
        position: Vec3::new(1.55, 2.0, 1.3),
        direction: (Vec3::new(0.35, 1.45, 0.05) - Vec3::new(1.55, 2.0, 1.3)).normalize(),
        color: Vec3::new(0.72, 0.84, 1.0),
        intensity: 2.6,
        inner_angle: 0.4,
        outer_angle: 0.85,
        radius: 0.25,
    });
    w.s.add_light(Light::Spot {
        position: Vec3::new(-1.2, 2.2, 1.6),
        direction: (Vec3::new(-0.7, 1.2, 0.0) - Vec3::new(-1.2, 2.2, 1.6)).normalize(),
        color: Vec3::new(0.75, 0.85, 1.0),
        intensity: 1.0,
        inner_angle: 0.4,
        outer_angle: 0.9,
        radius: 0.3,
    });
    let sky = rrender::demo::sky(512, Vec3::new(1.0, 0.3, 0.2), 0.0);
    w.s.set_environment(Environment::Hdri { image: std::sync::Arc::new(sky), intensity: 4.5, rotation: 0.0 });
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn builds_without_assets_within_budget() {
        let (scene, _) = build(Path::new("/nonexistent"), 64, 36).unwrap();
        assert!(scene.instances().len() > 100);
        let triangles: usize = scene.meshes().map(|m| m.triangle_count()).sum();
        assert!(triangles < 3_000_000, "{triangles} triangles");
        assert!(scene.lights().len() <= 30);
    }
}
