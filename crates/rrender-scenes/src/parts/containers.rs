use std::f32::consts::{FRAC_PI_2, PI};
use std::sync::{Arc, Mutex};

use crate::random::WearRandomizer;
use crate::stage::{Fill, Fit, FitKind, Mount, Packing, Role, StageAssets};
use glam::{Affine3A, Mat3, Quat, Vec2, Vec3};
use rrender::Result;
use rrender::scene::{InstanceId, MaterialId, MeshId, Scene};
use rrender_model::{Material, Mesh, Rng, TextureId};

use super::images;
use super::materials::industrial;
use super::mesh::wind_to_normals;
use super::mesh::{MeshBuilder, rounded_box, rounded_rect, tube, world_box};
use super::place::{at, obstacle};
use super::print::{self, Mark};
use super::shapes::wire_panel;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Kind {
    Tote,
    Carton,
    Basket,
    Crate,
    Klt,
    MeshBox,
    SteelBin,
    Tray,
    PartsBox,
}

impl Kind {
    pub fn stacks(self) -> bool {
        matches!(self, Kind::Crate | Kind::MeshBox | Kind::SteelBin | Kind::Klt)
    }
}

pub fn size(kind: Kind, rng: &mut Rng) -> Vec3 {
    match kind {
        Kind::Klt => {
            let (l, w) = *rng.choose(&[(0.3, 0.2), (0.3, 0.2), (0.4, 0.3), (0.4, 0.3), (0.6, 0.4)]);
            let h: f32 = if rng.chance(0.7) { 0.147 } else { 0.28 };
            return Vec3::new(l - 0.003, h.min(0.75 * w + 0.05), w - 0.003);
        }
        Kind::MeshBox => return Vec3::new(1.24, 0.97, 0.835),
        Kind::SteelBin => {
            let (l, w, h) = *rng.choose(&[(0.4, 0.3, 0.2), (0.5, 0.3, 0.2), (0.6, 0.4, 0.2), (0.6, 0.4, 0.27), (0.8, 0.6, 0.32)]);
            return Vec3::new(l, h, w);
        }
        Kind::Tray => {
            let (l, w) = *rng.choose(&[(0.3, 0.2), (0.4, 0.3), (0.4, 0.3), (0.6, 0.4), (0.53, 0.33)]);
            return Vec3::new(l, rng.range(&(0.04..0.09)), w);
        }
        Kind::PartsBox => {
            let b = rng.choose(crate::stages::fits::BINS);
            let mm = crate::stages::fits::mm;
            return Vec3::new(mm(b[2]), mm(b[1]), mm(b[0]));
        }
        _ => {}
    }
    let (l, w) = if kind == Kind::Tote && rng.chance(0.6) {
        let (l, w) = *rng.choose(&[(0.6, 0.4), (0.4, 0.3), (0.3, 0.2), (0.6, 0.4), (0.8, 0.6), (0.5, 0.3), (0.4, 0.3)]);
        (l - rng.range(&(0.0..0.01)), w - rng.range(&(0.0..0.01)))
    } else {
        let l = rng.range(&(0.3..0.8));
        (l, rng.range(&(0.2..(l * 0.9).min(0.6))))
    };
    let h = match kind {
        Kind::Carton => rng.range(&(0.15..0.4)),
        Kind::Basket => rng.range(&(0.1..0.3)),
        Kind::Crate => rng.range(&(0.15..0.35)),
        _ => *rng.choose(&[0.12, 0.17, 0.22, 0.27, 0.32, 0.42]) * rng.range(&(0.92..1.0)),
    };
    Vec3::new(l, h.clamp(0.1, 0.4).min(1.3 * w), w)
}

pub fn make(scene: &mut Scene, kit: &mut Supplies, kind: Kind, size: Vec3, rng: &mut Rng) -> Result<Container> {
    match kind {
        Kind::Tote => {
            let color = tote_color(rng);
            tote(scene, kit, size, color, rng)
        }
        Kind::Carton => carton(scene, kit, size, rng),
        Kind::Basket => basket(scene, kit, size, rng),
        Kind::Crate => wood_crate(scene, kit, size, rng),
        Kind::Klt => klt(scene, kit, size, rng),
        Kind::MeshBox => mesh_box(scene, kit, rng),
        Kind::SteelBin => steel_bin(scene, kit, size, rng),
        Kind::Tray => tray(scene, kit, size, rng),
        Kind::PartsBox => parts_box(scene, kit, size, rng),
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Shape {
    pub kind: Kind,
    pub half: Vec2,
    pub height: f32,
    pub taper: f32,
    pub wall: f32,
    pub floor: f32,
    pub reach: Vec2,
    pub solid: bool,
    pub nest: Option<f32>,
}

impl Shape {
    pub fn outer_at(&self, y: f32) -> Vec2 {
        self.half - Vec2::splat(self.taper * (1.0 - (y / self.height).clamp(0.0, 1.0)))
    }

    pub fn inner_at(&self, y: f32) -> Vec2 {
        self.outer_at(y) - Vec2::splat(self.wall)
    }

    pub fn floor_half(&self) -> Vec2 {
        self.inner_at(self.floor)
    }

    pub fn fill(&self, pose: Affine3A, amount: f32) -> Fill {
        let half = self.floor_half();
        let (turn, half, depth) = match self.kind {
            Kind::PartsBox => (FRAC_PI_2, Vec2::new(half.y, half.x), 0.6 * self.height - self.floor),
            _ => (0.0, half, self.height - self.floor),
        };
        Fill {
            pose: pose * at(Vec3::Y * self.floor) * Affine3A::from_rotation_y(turn),
            half,
            height: depth * amount,
            clearance: f32::INFINITY,
            support: None,
            packing: if self.kind == Kind::Tray { Packing::Sorted } else { Packing::Poured },
        }
    }

    pub fn obstacles(&self, pose: Affine3A) -> Vec<(Affine3A, Vec3)> {
        let (y0, y1) = (self.floor, self.height);
        let lean = (self.taper / self.height).atan();
        let (a, b) = (self.inner_at(y0), self.inner_at(y1));
        let len = (y1 - y0) / lean.cos();
        let t = 0.01;
        let mut out = Vec::new();
        for (x_axis, sign) in [(true, 1.0f32), (true, -1.0), (false, 1.0), (false, -1.0)] {
            let (d0, d1, along) = if x_axis { (a.x, b.x, b.y) } else { (a.y, b.y, b.x) };
            let mid = Vec2::new((d0 + d1) * 0.5, (y0 + y1) * 0.5) + Vec2::new(lean.cos(), -lean.sin()) * t;
            let (rotation, center) = if x_axis {
                (Quat::from_rotation_z(-sign * lean), Vec3::new(sign * mid.x, mid.y, 0.0))
            } else {
                (Quat::from_rotation_x(sign * lean), Vec3::new(0.0, mid.y, sign * mid.x))
            };
            let half = if x_axis { Vec3::new(t, len * 0.5, along + 2.0 * t) } else { Vec3::new(along + 2.0 * t, len * 0.5, t) };
            out.push((pose * Affine3A::from_rotation_translation(rotation, center), half));
        }
        out
    }
}

pub struct Container {
    pub shape: Shape,
    pub parts: Vec<(MeshId, MaterialId)>,
    pub inner_obstacles: Vec<(Affine3A, Vec3)>,
    pub lid: Option<Lid>,
    pub mount: Option<Placed>,
}

impl Container {
    pub fn place(&self, scene: &mut Scene, pose: Affine3A) -> Vec<InstanceId> {
        if let Some(placed) = &self.mount {
            placed.put(pose, self.shape.reach + Vec2::splat(0.002), self.shape.height + 0.002);
            return Vec::new();
        }
        self.parts.iter().map(|&(mesh, material)| scene.add_instance(mesh, material, pose)).collect()
    }

    pub fn obstacles(&self, pose: Affine3A) -> Vec<(Affine3A, Vec3)> {
        let mut out = self.shape.obstacles(pose);
        out.extend(self.inner_obstacles.iter().map(|&(p, h)| (pose * p, h)));
        out
    }
}

#[derive(Clone, Debug)]
pub struct Placed {
    role: Role,
    yaw: f32,
    list: Arc<Mutex<Vec<Mount>>>,
}

impl Placed {
    pub fn put(&self, pose: Affine3A, half: Vec2, height: f32) {
        self.list.lock().expect("never poisoned").push(Mount::new(pose, self.role, half, height, Some(self.yaw)));
    }
}

pub struct Lid {
    pub parts: Vec<(MeshId, MaterialId)>,
    pub half: Vec2,
    pub height: f32,
    pub plate: f32,
}

impl Lid {
    pub fn place(&self, scene: &mut Scene, pose: Affine3A) {
        for &(mesh, material) in &self.parts {
            scene.add_instance(mesh, material, pose);
        }
    }
}

#[derive(Default)]
pub struct Supplies {
    plastic: Option<(TextureId, TextureId)>,
    labels: Option<TextureId>,
    wood: Vec<(usize, TextureId)>,
    wear: Option<crate::assets::FinishLibrary>,
    trays: Vec<[u16; 3]>,
    fits: Vec<Fit>,
    placed: Arc<Mutex<Vec<Mount>>>,
}

impl Supplies {
    pub fn new(assets: &StageAssets) -> Self {
        let trays = assets
            .mounts
            .iter()
            .filter_map(|r| match *r {
                Role::Tray { size } => Some(size),
                _ => None,
            })
            .collect();
        let fits = assets
            .mounts
            .iter()
            .filter_map(|r| match *r {
                Role::Fitted(f) => Some(f),
                _ => None,
            })
            .collect();
        Self { wear: assets.finishes.clone(), trays, fits, ..Default::default() }
    }

    pub fn take_mounts(&self) -> Vec<Mount> {
        std::mem::take(&mut *self.placed.lock().expect("never poisoned"))
    }

    pub fn fits(&self, kind: FitKind) -> Vec<[u16; 4]> {
        self.fits.iter().filter(|f| f.kind == kind).map(|f| f.spec).collect()
    }

    pub fn place(&self, kind: FitKind, spec: [u16; 4], pose: Affine3A, half: Vec2, height: f32, yaw: Option<f32>) {
        let mount = Mount::new(pose, Role::Fitted(Fit { kind, spec }), half, height, yaw);
        self.placed.lock().expect("never poisoned").push(mount);
    }

    fn catalog_tray(&self, size: Vec3) -> Option<Container> {
        let mm = |v: u16| f32::from(v) * 0.001;
        let fits = |t: &[u16; 3]| {
            let (l, w, h) = (mm(t[0]), mm(t[1]), mm(t[2]));
            l <= size.x + 0.005 && w <= size.z + 0.005 && l * w >= 0.6 * size.x * size.z && (0.5..=2.0).contains(&(h / size.y))
        };
        let area = |t: &[u16; 3]| u32::from(t[0]) * u32::from(t[1]);
        let best = self.trays.iter().filter(|t| fits(t)).map(area).max()?;
        let &size_mm = self
            .trays
            .iter()
            .filter(|t| fits(t) && area(t) == best)
            .min_by(|a, b| (mm(a[2]) - size.y).abs().total_cmp(&(mm(b[2]) - size.y).abs()))?;
        let tray = crate::stages::industrial::kitting_tray(size_mm, &mut Rng::new(0));
        let (h, slope) = (tray.height, tray.draft.tan());
        let shape = Shape {
            kind: Kind::Tray,
            half: tray.size * 0.5 - Vec2::splat(KITTING_RIM - tray.wall * slope),
            height: h,
            taper: h * slope,
            wall: tray.wall,
            floor: tray.floor(),
            reach: tray.size * 0.5,
            solid: true,
            nest: None,
        };
        Some(Container {
            shape,
            parts: Vec::new(),
            inner_obstacles: Vec::new(),
            lid: None,
            mount: Some(self.placing(Role::Tray { size: size_mm }, 0.0)),
        })
    }

    pub fn placing(&self, role: Role, yaw: f32) -> Placed {
        Placed { role, yaw, list: self.placed.clone() }
    }

    pub fn catalog_bin(&self, spec: [u16; 4]) -> Container {
        let bin = crate::stages::fits::parts_bin(spec, &mut Rng::new(0));
        let (w, h, l, t) = (crate::stages::fits::mm(spec[0]), bin.height, crate::stages::fits::mm(spec[2]), bin.wall);
        let taper = h * bin.draft.tan();
        let tray = bin.tray;
        let (half, yaw, kind) =
            if tray { (Vec2::new(w, l) * 0.5, 0.0, Kind::Tray) } else { (Vec2::new(l, w) * 0.5, FRAC_PI_2, Kind::PartsBox) };
        let reach = half + if tray { Vec2::splat(0.005) } else { Vec2::new(0.008, 0.005) };
        let shape = Shape { kind, half, height: h, taper, wall: t, floor: t, reach, solid: true, nest: None };
        let inner = shape.inner_at(h * 0.5);
        let mut inner_obstacles = Vec::new();
        let top = 0.85 * h;
        for k in 0..bin.dividers {
            let z = (k as f32 + 1.0) / (bin.dividers + 1) as f32 * l - 0.5 * l;
            inner_obstacles.push(obstacle(Vec3::new(-inner.x, t, z - 0.5 * t), Vec3::new(inner.x, top, z + 0.5 * t)));
        }
        if bin.lengthwise {
            inner_obstacles.push(obstacle(Vec3::new(-0.5 * t, t, -inner.y), Vec3::new(0.5 * t, top, inner.y)));
        }
        Container {
            shape,
            parts: Vec::new(),
            inner_obstacles,
            lid: None,
            mount: Some(self.placing(Role::Fitted(Fit { kind: FitKind::PartsBin, spec }), yaw)),
        }
    }

    fn plastic(&mut self, scene: &mut Scene) -> Result<(TextureId, TextureId)> {
        if self.plastic.is_none() {
            let (c, n) = images::molded_plastic(7);
            self.plastic = Some((scene.add_texture(c)?, scene.add_texture(n)?));
        }
        Ok(self.plastic.expect("set above"))
    }

    fn labels(&mut self, scene: &mut Scene, rng: &mut Rng) -> Result<TextureId> {
        if self.labels.is_none() {
            self.labels = Some(scene.add_texture(print::bin_labels(rng.below(1000) as u32))?);
        }
        Ok(self.labels.expect("set above"))
    }

    pub fn wood(&mut self, scene: &mut Scene, tone: usize) -> Result<TextureId> {
        if let Some(&(_, t)) = self.wood.iter().find(|w| w.0 == tone) {
            return Ok(t);
        }
        let t = scene.add_texture(images::planks(tone, 31 + tone as u32))?;
        self.wood.push((tone, t));
        Ok(t)
    }

    pub fn plastic_material(&mut self, scene: &mut Scene, color: Vec3, rng: &mut Rng) -> Result<MaterialId> {
        let (tex, normal) = self.plastic(scene)?;
        let m = Material {
            base_color_texture: Some(tex),
            normal_texture: Some(normal),
            normal_scale: rng.range(&(0.3..1.0)),
            uv_scale: Vec2::splat(2.0),
            ..Material::plastic(color, rng.range(&(0.35..0.75)))
        };
        let id = scene.add_material(m);
        self.worn(scene, id, rng)?;
        Ok(id)
    }

    pub fn worn_material(&mut self, scene: &mut Scene, material: Material, rng: &mut Rng) -> Result<MaterialId> {
        let id = scene.add_material(material);
        self.worn(scene, id, rng)?;
        Ok(id)
    }

    pub fn worn(&mut self, scene: &mut Scene, material: MaterialId, rng: &mut Rng) -> Result<()> {
        let mut wear = WearRandomizer {
            clearcoat_probability: 0.0,
            scratch_probability: 0.6,
            smudge_probability: 0.3,
            fingerprint_probability: 0.2,
            dust_probability: 0.35,
            grime_probability: 0.35,
            library: self.wear.clone(),
            ..Default::default()
        };
        wear.apply(scene, material, rng)
    }

    pub fn wood_material(&mut self, scene: &mut Scene, rng: &mut Rng) -> Result<MaterialId> {
        let tone = *rng.choose(&[0, 0, 1, 2, 3]);
        let tex = self.wood(scene, tone)?;
        let m = Material {
            base_color_texture: Some(tex),
            uv_scale: Vec2::new(1.0, 2.0),
            ..Material::plastic(Vec3::splat(rng.range(&(0.8..1.0))), rng.range(&(0.7..0.9)))
        };
        let id = scene.add_material(m);
        self.worn(scene, id, rng)?;
        Ok(id)
    }
}

const TOTE_COLORS: &[Vec3] = &[
    Vec3::new(0.03, 0.12, 0.42),
    Vec3::new(0.02, 0.07, 0.25),
    Vec3::new(0.12, 0.3, 0.6),
    Vec3::new(0.22, 0.22, 0.23),
    Vec3::new(0.45, 0.46, 0.46),
    Vec3::new(0.025, 0.025, 0.028),
    Vec3::new(0.5, 0.03, 0.03),
    Vec3::new(0.05, 0.25, 0.08),
    Vec3::new(0.75, 0.5, 0.02),
    Vec3::new(0.8, 0.25, 0.02),
    Vec3::new(0.66, 0.66, 0.62),
];

pub fn tote_color(rng: &mut Rng) -> Vec3 {
    *rng.choose(TOTE_COLORS) * rng.range(&(0.8..1.15))
}

pub fn lean_in(mesh: &mut Mesh, half: Vec2, height: f32, taper: f32) {
    let k = Vec2::new(taper / half.x, taper / half.y);
    for (p, n) in mesh.positions.iter_mut().zip(mesh.normals.iter_mut()) {
        let below = p.y < height;
        let f = if below { 1.0 - p.y / height } else { 0.0 };
        let (sx, sz) = (1.0 - k.x * f, 1.0 - k.y * f);
        let (dsx, dsz) = if below { (k.x / height, k.y / height) } else { (0.0, 0.0) };
        let jacobian = Mat3::from_cols(Vec3::new(sx, 0.0, 0.0), Vec3::new(p.x * dsx, 1.0, p.z * dsz), Vec3::new(0.0, 0.0, sz));
        *n = (jacobian.inverse().transpose() * *n).normalize_or(*n);
        *p = Vec3::new(p.x * sx, p.y, p.z * sz);
    }
}

fn pieces(lo: Vec2, hi: Vec2, holes: &[(Vec2, Vec2)]) -> Vec<(Vec2, Vec2)> {
    let mut us = vec![lo.x, hi.x];
    let mut ys = vec![lo.y, hi.y];
    for (a, b) in holes {
        us.extend([a.x.clamp(lo.x, hi.x), b.x.clamp(lo.x, hi.x)]);
        ys.extend([a.y.clamp(lo.y, hi.y), b.y.clamp(lo.y, hi.y)]);
    }
    for v in [&mut us, &mut ys] {
        v.sort_by(f32::total_cmp);
        v.dedup_by(|a, b| (*a - *b).abs() < 1e-5);
    }
    let solid = |u: f32, y: f32| !holes.iter().any(|(a, b)| u > a.x && u < b.x && y > a.y && y < b.y);
    let mut out: Vec<(Vec2, Vec2)> = Vec::new();
    let mut open: Vec<(Vec2, Vec2)> = Vec::new();
    for j in 0..ys.len() - 1 {
        let ym = (ys[j] + ys[j + 1]) * 0.5;
        let mut runs = Vec::new();
        let mut start: Option<f32> = None;
        for i in 0..us.len() - 1 {
            match (solid((us[i] + us[i + 1]) * 0.5, ym), start) {
                (true, None) => start = Some(us[i]),
                (false, Some(u0)) => {
                    runs.push((u0, us[i]));
                    start = None;
                }
                _ => {}
            }
        }
        if let Some(u0) = start {
            runs.push((u0, hi.x));
        }
        let mut next = Vec::new();
        for (u0, u1) in runs {
            match open.iter().position(|(a, b)| (a.x - u0).abs() < 1e-6 && (b.x - u1).abs() < 1e-6) {
                Some(k) => {
                    let (a, mut b) = open.swap_remove(k);
                    b.y = ys[j + 1];
                    next.push((a, b));
                }
                None => next.push((Vec2::new(u0, ys[j]), Vec2::new(u1, ys[j + 1]))),
            }
        }
        out.append(&mut open);
        open = next;
    }
    out.append(&mut open);
    out
}

struct Band {
    half: Vec2,
    rc: f32,
    d: (f32, f32),
    y: (f32, f32),
}

impl Band {
    fn build(&self, b: &mut MeshBuilder, end_holes: &[(Vec2, Vec2)], side_holes: &[(Vec2, Vec2)]) {
        let (hx, hz, rc) = (self.half.x, self.half.y, self.rc);
        let (d0, d1) = self.d;
        let (y0, y1) = self.y;
        for (x_axis, sign) in [(true, 1.0f32), (true, -1.0), (false, 1.0), (false, -1.0)] {
            let (len, holes) = if x_axis { (hz - rc, end_holes) } else { (hx - rc, side_holes) };
            for (lo, hi) in pieces(Vec2::new(-len, y0), Vec2::new(len, y1), holes) {
                let (a, c) = (sign * (if x_axis { hx } else { hz } + d0), sign * (if x_axis { hx } else { hz } + d1));
                let (n0, n1) = (a.min(c), a.max(c));
                let (min, max) = if x_axis {
                    (Vec3::new(n0, lo.y, lo.x), Vec3::new(n1, hi.y, hi.x))
                } else {
                    (Vec3::new(lo.x, lo.y, n0), Vec3::new(hi.x, hi.y, n1))
                };
                b.add(&world_box(min, max), Affine3A::IDENTITY);
            }
        }
        for (k, (sx, sz)) in [(1.0f32, 1.0f32), (-1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)].into_iter().enumerate() {
            let center = Vec2::new(sx * (hx - rc), sz * (hz - rc));
            b.add(&arc(center, (rc + d0).max(0.0005), rc + d1, k as f32 * FRAC_PI_2, self.y, 4), Affine3A::IDENTITY);
        }
    }
}

fn arc(center: Vec2, r0: f32, r1: f32, a0: f32, y: (f32, f32), segments: u32) -> Mesh {
    let mut m = Mesh::default();
    let dir = |k: u32| Vec2::from_angle(a0 + FRAC_PI_2 * k as f32 / segments as f32);
    let p3 = |p: Vec2, h: f32| Vec3::new(p.x, h, p.y);
    for (r, out) in [(r1, 1.0f32), (r0, -1.0)] {
        let base = m.positions.len() as u32;
        for k in 0..=segments {
            let d = dir(k);
            for h in [y.0, y.1] {
                m.positions.push(p3(center + d * r, h));
                m.normals.push(p3(d * out, 0.0));
                m.uvs.push(Vec2::new(r * FRAC_PI_2 * k as f32 / segments as f32, -h));
            }
        }
        for k in 0..segments {
            let i = base + 2 * k;
            m.indices.extend([i, i + 2, i + 3, i, i + 3, i + 1]);
        }
    }
    for (h, up) in [(y.1, 1.0f32), (y.0, -1.0)] {
        let base = m.positions.len() as u32;
        for k in 0..=segments {
            let d = dir(k);
            for r in [r0, r1] {
                let p = center + d * r;
                m.positions.push(p3(p, h));
                m.normals.push(Vec3::Y * up);
                m.uvs.push(p);
            }
        }
        for k in 0..segments {
            let i = base + 2 * k;
            m.indices.extend([i, i + 2, i + 3, i, i + 3, i + 1]);
        }
    }
    wind_to_normals(&mut m);
    m
}

#[derive(Clone, Copy, PartialEq)]
enum Walls {
    Smooth,
    Ribbed,
    Vented,
}

#[derive(Clone, Copy, PartialEq)]
enum Handle {
    Slot,
    Open,
    None,
}

pub fn tote(scene: &mut Scene, kit: &mut Supplies, size: Vec3, color: Vec3, rng: &mut Rng) -> Result<Container> {
    let (half, h) = (Vec2::new(size.x, size.z) * 0.5, size.y);
    let t = rng.range(&(0.003..0.005));
    let rc = rng.range(&(0.012..0.035));
    let lip = rng.range(&(0.007..0.014));
    let rb = rng.range(&(0.005..0.01));
    let sk = rng.range(&(0.015..0.035)).min(h * 0.25);
    let ts = t * 0.8;
    let taper = if rng.chance(0.15) { rng.range(&(0.0..0.006)) } else { rng.range(&(0.008..0.03)) }.min(h * 0.12);
    let floor_t = rng.range(&(0.003..0.005));
    let fb = rng.range(&(0.006..0.02)) + floor_t;
    let walls = match rng.f32() {
        u if u < 0.35 => Walls::Smooth,
        u if u < 0.75 => Walls::Ribbed,
        _ => Walls::Vented,
    };
    let handle = match rng.f32() {
        u if u < 0.5 => Handle::Slot,
        u if u < 0.8 => Handle::Open,
        _ => Handle::None,
    };
    let band = |d0: f32, d1: f32, y0: f32, y1: f32| Band { half, rc, d: (d0, d1), y: (y0, y1) };
    let mut body = MeshBuilder::new();

    let hw = rng.range(&(0.045..0.07)).min(half.y - rc - 0.02);
    let hh = rng.range(&(0.022..0.035));
    let (mut end_holes, mut skirt_holes) = (Vec::new(), Vec::new());
    let slot_top = h - sk - rng.range(&(0.008..0.02));
    match handle {
        Handle::Slot if slot_top - hh > fb + 0.03 => end_holes.push((Vec2::new(-hw, slot_top - hh), Vec2::new(hw, slot_top))),
        Handle::Open if h - rb - hh > fb + 0.03 => {
            end_holes.push((Vec2::new(-hw, h - rb - hh), Vec2::new(hw, h - rb + 0.001)));
            skirt_holes.push((Vec2::new(-hw, h - sk - 0.01), Vec2::new(hw, h)));
        }
        _ => {}
    }
    let mut vents_end = end_holes.clone();
    let mut vents_side = Vec::new();
    if walls == Walls::Vented {
        let (w, hgt) = if rng.chance(0.5) {
            (rng.range(&(0.012..0.03)), rng.range(&(0.012..0.03)))
        } else {
            (rng.range(&(0.006..0.012)), rng.range(&(0.04..0.09)))
        };
        let bar = rng.range(&(0.006..0.012));
        let (y_lo, y_hi) = (fb + rng.range(&(0.01..0.04)), h - sk - 0.012);
        let rows = ((y_hi - y_lo + bar) / (hgt + bar)).floor().max(0.0) as usize;
        let y_start = y_lo + (y_hi - y_lo - rows as f32 * (hgt + bar) + bar) * 0.5;
        for (len, holes, avoid) in [(half.y - rc - 0.01, &mut vents_end, true), (half.x - rc - 0.01, &mut vents_side, false)] {
            let cols = ((2.0 * len + bar) / (w + bar)).floor().max(0.0) as usize;
            let u_start = -(cols as f32 * (w + bar) - bar) * 0.5;
            for r in 0..rows {
                for c in 0..cols {
                    let lo = Vec2::new(u_start + c as f32 * (w + bar), y_start + r as f32 * (hgt + bar));
                    let hi = lo + Vec2::new(w, hgt);
                    let clear = !avoid || end_holes.iter().all(|(a, b)| hi.x < a.x - 0.012 || lo.x > b.x + 0.012 || hi.y < a.y - 0.012);
                    if clear {
                        holes.push((lo, hi));
                    }
                }
            }
        }
    }
    band(-t, 0.0, 0.0, h - rb).build(&mut body, &vents_end, &vents_side);
    band(-t, lip, h - rb, h).build(&mut body, &[], &[]);
    band(lip - ts, lip, h - sk, h - rb).build(&mut body, &skirt_holes, &[]);
    let inner = half - Vec2::splat(t - 0.001);
    body.extrude(&rounded_rect(inner * 2.0, (rc - t).max(0.002), 4), floor_t, at(Vec3::new(0.0, fb - floor_t, 0.0)));
    let mut floor_top = fb;
    if rng.chance(0.3) {
        let (pitch, rib) = (rng.range(&(0.025..0.05)), 0.0015);
        floor_top += rib;
        let n = (inner / pitch).floor();
        for i in -(n.x as i32) + 1..n.x as i32 {
            let x = i as f32 * pitch;
            body.cuboid(Vec3::new(x - 0.001, fb, -inner.y + 0.004), Vec3::new(x + 0.001, fb + rib, inner.y - 0.004));
        }
        for k in -(n.y as i32) + 1..n.y as i32 {
            let z = k as f32 * pitch;
            body.cuboid(Vec3::new(-inner.x + 0.004, fb, z - 0.001), Vec3::new(inner.x - 0.004, fb + rib, z + 0.001));
        }
    }
    let rd = (lip - ts - 0.001).min(rng.range(&(0.004..0.008)));
    let pitch = rng.range(&(0.03..0.08));
    for (x_axis, sign) in [(true, 1.0f32), (true, -1.0), (false, 1.0), (false, -1.0)] {
        let len = if x_axis { half.y - rc } else { half.x - rc } - 0.01;
        let n = (len / pitch).floor() as i32;
        for k in -n..=n {
            let u = k as f32 * len / n.max(1) as f32;
            let blocked = x_axis
                && (end_holes.iter().any(|(a, b)| u > a.x - 0.012 && u < b.x + 0.012) || !skirt_holes.is_empty() && u.abs() < hw + 0.012);
            if blocked {
                continue;
            }
            let (y0, y1, depth, w) = match walls {
                Walls::Ribbed => (0.012, h - rb, rd, 0.003),
                _ => (h - sk, h - rb, lip - ts, 0.0025),
            };
            let d = if x_axis { half.x } else { half.y };
            let (n0, n1) = (sign * (d - 0.0005), sign * (d + depth));
            let (n0, n1) = (n0.min(n1), n0.max(n1));
            let (min, max) = if x_axis {
                (Vec3::new(n0, y0, u - w * 0.5), Vec3::new(n1, y1, u + w * 0.5))
            } else {
                (Vec3::new(u - w * 0.5, y0, n0), Vec3::new(u + w * 0.5, y1, n1))
            };
            body.add(&world_box(min, max), Affine3A::IDENTITY);
        }
    }
    if walls == Walls::Ribbed && rng.chance(0.5) {
        let y = h * rng.range(&(0.3..0.5));
        if end_holes.iter().all(|(a, _)| y + 0.004 < a.y - 0.005) {
            band(-0.0005, rd, y, y + 0.004).build(&mut body, &[], &[]);
        }
    }
    band(-0.0005, 0.002, 0.0, 0.012).build(&mut body, &[], &[]);

    let mut labels = MeshBuilder::new();
    let mut labels_low = false;
    let off = if walls == Walls::Ribbed { rd } else { 0.0 } + 0.0004;
    let size_l = Vec2::new(rng.range(&(0.08..0.14)), 0.0);
    let size_l = Vec2::new(size_l.x, size_l.x * 0.5);
    let label_y = h - sk - 0.008;
    if label_y - size_l.y > fb + 0.01 && rng.chance(0.75) {
        let mut spots = vec![(false, 1.0f32)];
        if rng.chance(0.4) {
            spots.push((false, -1.0));
        }
        if rng.chance(0.3) && end_holes.is_empty() {
            spots.push((true, 1.0));
        }
        for (x_axis, sign) in spots {
            let along = if x_axis { half.y - rc } else { half.x - rc } - size_l.x * 0.5 - 0.01;
            let u = rng.range(&(-along..along.max(-along + 1e-3))) * 0.6;
            let cell = Vec2::new(rng.below(2) as f32, rng.below(2) as f32) * 0.5;
            let yaw = if x_axis {
                sign * FRAC_PI_2
            } else if sign > 0.0 {
                0.0
            } else {
                PI
            };
            let d = if x_axis { half.x } else { half.y } + off;
            let pose = Affine3A::from_rotation_y(yaw) * at(Vec3::new(u, label_y - size_l.y * 0.5, d));
            labels.add(&label_quad(size_l, cell), pose);
            labels_low = true;
        }
    }

    let mut parts = Vec::new();
    let body_mat = kit.plastic_material(scene, color, rng)?;
    let mut body_mesh = body.build();
    lean_in(&mut body_mesh, half, h, taper);
    parts.push((scene.add_mesh(body_mesh)?, body_mat));
    if !labels.is_empty() {
        let mut mesh = labels.build();
        lean_in(&mut mesh, half, h, taper);
        let tex = kit.labels(scene, rng)?;
        let m = scene.add_material(Material { base_color_texture: Some(tex), ..Material::plastic(Vec3::ONE, 0.5) });
        kit.worn(scene, m, rng)?;
        parts.push((scene.add_mesh(mesh)?, m));
    }

    let lid_color = if rng.chance(0.7) { color } else { tote_color(rng) };
    let attached = rng.chance(0.2);
    let mut reach = half + Vec2::splat(lip + 0.002);
    let mut lid = None;
    if attached {
        let mat = if lid_color == color { body_mat } else { kit.plastic_material(scene, lid_color, rng)? };
        let (len, pt) = (half.y + lip, rng.range(&(0.004..0.006)));
        let mut halves = MeshBuilder::new();
        for side in [1.0f32, -1.0] {
            let fall = ((h - 0.01) / len).min(1.0).asin();
            let open = PI + fall.min(rng.range(&(1.15..1.5)));
            let out = half.y + lip + pt + 0.002;
            let hinge = Affine3A::from_rotation_y(if side > 0.0 { 0.0 } else { PI }) * at(Vec3::new(0.0, h, out));
            let plate = rounded_box(Vec3::new(2.0 * (half.x + lip), pt, len), 0.002, 1);
            let pose = hinge * Affine3A::from_rotation_x(open) * at(Vec3::new(0.0, pt * 0.5, -len * 0.5 - 0.002));
            halves.add(&plate, pose);
            halves
                .add(&Mesh::cuboid(Vec3::new(2.0 * (half.x + lip), 0.012, 0.003)), pose * at(Vec3::new(0.0, -0.006, -len * 0.5 + 0.0015)));
            for x in [-1.0f32, 1.0] {
                halves.add(&Mesh::cuboid(Vec3::new(0.003, 0.012, len)), pose * at(Vec3::new(x * (half.x + lip - 0.0015), -0.006, 0.0)));
            }
            for x in [-0.6f32, 0.6] {
                let (a, c) = (Vec3::new(x * half.x - 0.03, -0.008, half.y + lip - 0.001 - out), Vec3::new(x * half.x + 0.03, 0.0, 0.002));
                halves.add(&world_box(a, c), hinge);
            }
            reach.y = reach.y.max(out + len * (open - PI).cos() + 0.015);
        }
        parts.push((scene.add_mesh(halves.build())?, mat));
    } else if rng.chance(0.35) {
        let mat = if lid_color == color { body_mat } else { kit.plastic_material(scene, lid_color, rng)? };
        lid = Some(loose_lid(scene, half + Vec2::splat(lip + 0.003), rc + lip, mat, rng)?);
    }

    let bulge = if walls == Walls::Ribbed { rd } else { 0.002 }.max(if labels_low { off } else { 0.0 });
    let nest =
        (taper > 0.006 && !attached).then(|| ((t + bulge + 0.001) * h / taper).max(sk + 0.004).max(fb + 0.01)).filter(|&y| y < 0.8 * h);
    let shape = Shape { kind: Kind::Tote, half, height: h, taper, wall: t, floor: floor_top, reach, solid: walls != Walls::Vented, nest };
    Ok(Container { shape, parts, inner_obstacles: Vec::new(), lid, mount: None })
}

pub fn label_quad(size: Vec2, cell: Vec2) -> Mesh {
    let (w, h) = (size.x * 0.5, size.y * 0.5);
    Mesh {
        positions: vec![Vec3::new(-w, -h, 0.0), Vec3::new(w, -h, 0.0), Vec3::new(w, h, 0.0), Vec3::new(-w, h, 0.0)],
        normals: vec![Vec3::Z; 4],
        uvs: vec![cell + Vec2::new(0.0, 0.5), cell + Vec2::new(0.5, 0.5), cell + Vec2::new(0.5, 0.0), cell],
        indices: vec![0, 1, 2, 0, 2, 3],
        ..Default::default()
    }
}

fn loose_lid(scene: &mut Scene, half: Vec2, rc: f32, material: MaterialId, rng: &mut Rng) -> Result<Lid> {
    let (pt, skirt, ts) = (rng.range(&(0.004..0.007)), rng.range(&(0.012..0.025)), 0.003);
    let height = skirt + pt;
    let mut b = MeshBuilder::new();
    b.extrude(&rounded_rect(half * 2.0, rc, 4), pt, at(Vec3::new(0.0, skirt, 0.0)));
    Band { half, rc, d: (-ts, 0.0), y: (0.0, skirt) }.build(&mut b, &[], &[]);
    if rng.chance(0.5) {
        let inset = half - Vec2::splat(rng.range(&(0.02..0.05)));
        if rng.chance(0.5) {
            b.extrude(&rounded_rect(inset * 2.0, 0.01, 3), 0.003, at(Vec3::new(0.0, height, 0.0)));
        } else {
            let n = 2 + rng.below(4);
            for k in 1..=n {
                let x = -inset.x + 2.0 * inset.x * k as f32 / (n + 1) as f32;
                b.cuboid(Vec3::new(x - 0.004, height, -inset.y), Vec3::new(x + 0.004, height + 0.003, inset.y));
            }
        }
    }
    Ok(Lid { parts: vec![(scene.add_mesh(b.build())?, material)], half, height, plate: pt })
}

fn board(w: f32, h: f32, t: f32, outer: Vec2, plain: Vec2) -> Mesh {
    let mut m = Mesh::cuboid(Vec3::new(w, h, t));
    for (p, (n, uv)) in m.positions.iter_mut().zip(m.normals.iter().zip(m.uvs.iter_mut())) {
        *p += Vec3::new(0.0, h * 0.5, -t * 0.5);
        *uv = if n.z > 0.5 {
            outer + Vec2::new(p.x + w * 0.5, h - p.y)
        } else if n.z < -0.5 {
            plain + Vec2::new(w * 0.5 - p.x, h - p.y)
        } else {
            plain + Vec2::new(p.x.abs() + p.z.abs(), (h - p.y) * 0.5)
        };
    }
    m
}

pub fn carton(scene: &mut Scene, kit: &mut Supplies, size: Vec3, rng: &mut Rng) -> Result<Container> {
    let (l, h, w) = (size.x, size.y, size.z);
    let bt = rng.range(&(0.003..0.0065));
    let white = rng.chance(0.15);
    let brand = *rng.choose(print::BRANDS);
    let flaps = match rng.f32() {
        u if u < 0.65 => [true; 4],
        u if u < 0.85 => [rng.chance(0.6), rng.chance(0.6), rng.chance(0.6), rng.chance(0.6)],
        _ => [false; 4],
    };
    let sides = [(0.0, w * 0.5, l), (PI, w * 0.5, l), (FRAC_PI_2, l * 0.5, w - 2.0 * bt), (-FRAC_PI_2, l * 0.5, w - 2.0 * bt)];
    let plain = print::board_cell(print::PRINTED_CELLS);
    let mut marks: Vec<Vec<Mark>> = (0..print::PRINTED_CELLS).map(|_| Vec::new()).collect();
    let mut b = MeshBuilder::new();
    let mut tape = MeshBuilder::new();
    let mut inner_obstacles = Vec::new();
    let mut reach = Vec2::new(l, w) * 0.5;
    let tape_w = rng.range(&(0.045..0.05));
    let taped = rng.chance(0.75);
    for (k, &(yaw, d, bw)) in sides.iter().enumerate() {
        let side = Affine3A::from_rotation_y(yaw) * at(Vec3::new(0.0, 0.0, d));
        marks[k] = print::carton_marks(Vec2::new(bw, h), true, brand, rng);
        b.add(&board(bw, h, bt, print::board_cell(k), plain), side);
        if k >= 2 && taped {
            let tab = rng.range(&(0.04..0.08)).min(h * 0.6);
            let x = rng.range(&(-0.01..0.01));
            tape.add(&Mesh::cuboid(Vec3::new(tape_w, tab, 0.0003)), side * at(Vec3::new(x, h - tab * 0.5, 0.0004)));
        }
        if !flaps[k] {
            continue;
        }
        let depth = w * 0.5 - rng.range(&(0.0..0.006));
        let fw = if k < 2 { l - 0.003 } else { bw - 0.006 };
        let mut angle = match rng.f32() {
            u if u < 0.15 => rng.range(&(0.15..0.7)),
            u if u < 0.8 => rng.range(&(1.2..2.4)),
            _ => rng.range(&(2.6..3.0)),
        };
        angle = angle.min((-(h - 0.01) / depth).clamp(-1.0, 1.0).acos());
        let pose = side * at(Vec3::new(0.0, h, 0.0)) * Affine3A::from_rotation_x(angle);
        marks[4 + k] = print::carton_marks(Vec2::new(fw, depth), false, brand, rng);
        b.add(&board(fw, depth, bt, print::board_cell(4 + k), plain), pose);
        if k < 2 && taped && rng.chance(0.85) {
            tape.add(&Mesh::cuboid(Vec3::new(fw - 0.01, tape_w * 0.5, 0.0003)), pose * at(Vec3::new(0.0, depth - tape_w * 0.25, 0.0004)));
        }
        inner_obstacles.push((pose * at(Vec3::new(0.0, depth * 0.5, -bt * 0.5)), Vec3::new(fw * 0.5, depth * 0.5, (bt * 0.5).max(0.004))));
        let out = d + depth * angle.sin().max(0.0) + bt;
        if k < 2 {
            reach.y = reach.y.max(out);
        } else {
            reach.x = reach.x.max(out);
        }
    }
    let floor = Affine3A::from_translation(Vec3::new(0.0, 0.0, -(w * 0.5 - bt))) * Affine3A::from_rotation_x(FRAC_PI_2);
    b.add(&board(l - 2.0 * bt, w - 2.0 * bt, 2.0 * bt, plain, plain), floor);

    let (color, rough) = print::board_textures(&marks, white, rng.range(&(0.85..1.1)), rng.below(1000) as u32);
    let (color, rough) = (scene.add_texture(color)?, scene.add_texture(rough)?);
    let m = scene.add_material(Material {
        base_color_texture: Some(color),
        metallic_roughness_texture: Some(rough),
        uv_scale: Vec2::ONE / print::BOARD,
        ..Material::plastic(Vec3::ONE, 1.0)
    });
    kit.worn(scene, m, rng)?;
    let mut parts = vec![(scene.add_mesh(b.build())?, m)];
    if !tape.is_empty() {
        let c = match rng.f32() {
            u if u < 0.6 => Vec3::new(0.45, 0.28, 0.1),
            u if u < 0.85 => Vec3::new(0.5, 0.36, 0.2),
            _ => Vec3::splat(0.75),
        };
        let tm = scene.add_material(Material::plastic(c, rng.range(&(0.15..0.35))));
        parts.push((scene.add_mesh(tape.build())?, tm));
    }
    let shape = Shape {
        kind: Kind::Carton,
        half: Vec2::new(l, w) * 0.5,
        height: h,
        taper: 0.0,
        wall: bt,
        floor: 2.0 * bt,
        reach: reach + Vec2::splat(0.005),
        solid: true,
        nest: None,
    };
    Ok(Container { shape, parts, inner_obstacles, lid: None, mount: None })
}

pub fn basket(scene: &mut Scene, kit: &mut Supplies, size: Vec3, rng: &mut Rng) -> Result<Container> {
    let (half, h) = (Vec2::new(size.x, size.z) * 0.5, size.y);
    let r = rng.range(&(0.0015..0.0025));
    let rim = rng.range(&(0.003..0.0045));
    let rc = rng.range(&(0.01..0.03));
    let taper = rng.range(&(0.0..0.025)).min(h * 0.1);
    let pitch = rng.range(&(0.02..0.045));
    let ring_pitch = rng.range(&(0.025..0.07));
    let mut b = MeshBuilder::new();
    let loop_at = |b: &mut MeshBuilder, off: f32, y: f32, radius: f32| {
        let pts: Vec<Vec3> = rounded_rect((half + Vec2::splat(off)) * 2.0, rc + off, 4).iter().map(|p| Vec3::new(p.x, y, p.y)).collect();
        b.add(&tube(&pts, radius, 8, true), Affine3A::IDENTITY);
    };
    let floor_top = 4.0 * r;
    let inner = half - Vec2::splat(2.0 * r);
    let fp = pitch * rng.range(&(0.8..1.5));
    let n = (inner / fp).floor();
    for k in -(n.y as i32)..=n.y as i32 {
        let z = k as f32 * inner.y / n.y.max(1.0);
        b.tube(&[Vec3::new(-inner.x, r, z), Vec3::new(inner.x, r, z)], r, 6, false);
    }
    for i in -(n.x as i32)..=n.x as i32 {
        let x = i as f32 * inner.x / n.x.max(1.0);
        b.tube(&[Vec3::new(x, 3.0 * r, -inner.y), Vec3::new(x, 3.0 * r, inner.y)], r, 6, false);
    }
    loop_at(&mut b, 0.0, 2.0 * r, rim * 0.8);
    for (x_axis, sign) in [(true, 1.0f32), (true, -1.0), (false, 1.0), (false, -1.0)] {
        let len = if x_axis { half.y - rc } else { half.x - rc };
        let n = (2.0 * len / pitch).round().max(1.0) as i32;
        for k in 0..=n {
            let u = -len + 2.0 * len * k as f32 / n as f32;
            let p = if x_axis { Vec3::new(sign * half.x, 0.0, u) } else { Vec3::new(u, 0.0, sign * half.y) };
            b.tube(&[p + Vec3::Y * 2.0 * r, p + Vec3::Y * (h - rim)], r, 6, false);
        }
    }
    for (sx, sz) in [(1.0f32, 1.0f32), (-1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)] {
        let p = Vec3::new(sx * (half.x - rc), 0.0, sz * (half.y - rc)) + Vec3::new(sx, 0.0, sz) * (rc * std::f32::consts::FRAC_1_SQRT_2);
        b.tube(&[p + Vec3::Y * 2.0 * r, p + Vec3::Y * (h - rim)], r, 6, false);
    }
    let rings = ((h - 0.03) / ring_pitch).floor().max(1.0) as usize;
    for k in 1..=rings {
        loop_at(&mut b, 1.8 * r, h * k as f32 / (rings + 1) as f32, r);
    }
    loop_at(&mut b, r, h - rim, rim);
    if rng.chance(0.3) {
        loop_at(&mut b, r, h - 3.0 * rim - 0.006, rim * 0.8);
    }
    let mut reach = half + Vec2::splat(rim * 2.0);
    if rng.chance(0.5) {
        let (hw, out) = (rng.range(&(0.04..0.07)).min(half.y - rc), rng.range(&(0.02..0.035)));
        for sign in [1.0f32, -1.0] {
            let x = sign * (half.x + r);
            let y = h - rim;
            let pts = [
                Vec3::new(x, y, -hw - 0.01),
                Vec3::new(x + sign * out, y, -hw),
                Vec3::new(x + sign * out, y, hw),
                Vec3::new(x, y, hw + 0.01),
            ];
            b.tube(&pts, rim * 0.9, 8, false);
        }
        reach.x += out;
    }
    let mut mesh = b.build();
    lean_in(&mut mesh, half, h, taper);
    let m = match rng.below(5) {
        0 | 1 => Material::metal(Vec3::splat(rng.range(&(0.75..0.92))), rng.range(&(0.08..0.25))),
        2 => Material::metal(Vec3::new(0.62, 0.63, 0.65), rng.range(&(0.3..0.5))),
        3 => Material::plastic(Vec3::splat(rng.range(&(0.02..0.05))), rng.range(&(0.3..0.6))),
        _ => Material::plastic(Vec3::splat(rng.range(&(0.6..0.8))), rng.range(&(0.3..0.6))),
    };
    let m = scene.add_material(m);
    kit.worn(scene, m, rng)?;
    let shape = Shape {
        kind: Kind::Basket,
        half,
        height: h,
        taper,
        wall: r * 2.0,
        floor: floor_top,
        reach,
        solid: false,
        nest: (taper > 0.008).then(|| (5.0 * r * h / taper).max(0.02)).filter(|&y| y < 0.8 * h),
    };
    Ok(Container { shape, parts: vec![(scene.add_mesh(mesh)?, m)], inner_obstacles: Vec::new(), lid: None, mount: None })
}

fn plank(b: &mut MeshBuilder, center: Vec3, size: Vec3, along: usize, rng: &mut Rng) {
    let size = size - Vec3::new(rng.range(&(0.0..0.003)), rng.range(&(0.0..0.001)), rng.range(&(0.0..0.002)));
    let mut m = rounded_box(size, 0.0015, 1);
    let offset = Vec2::new(rng.f32(), rng.f32() * 0.5);
    let (o1, o2) = ((along + 1) % 3, (along + 2) % 3);
    for i in 0..m.positions.len() {
        let p = m.positions[i];
        m.uvs[i] = Vec2::new(p[along], p[o1] + p[o2]) + offset;
    }
    let turn = Quat::from_rotation_y(rng.range(&(-0.004..0.004)));
    b.add(&m, Affine3A::from_rotation_translation(turn, center + Vec3::new(rng.range(&(-0.001..0.001)), 0.0, rng.range(&(-0.001..0.001)))));
}

pub fn wood_crate(scene: &mut Scene, kit: &mut Supplies, size: Vec3, rng: &mut Rng) -> Result<Container> {
    let (half, h) = (Vec2::new(size.x, size.z) * 0.5, size.y);
    let st = rng.range(&(0.008..0.014));
    let ps = rng.range(&(0.018..0.03));
    let ch = rng.range(&(0.012..0.025));
    let bt = rng.range(&(0.008..0.012));
    let floor_top = ch + bt;
    let mut b = MeshBuilder::new();
    let mut nails = MeshBuilder::new();
    let cleats = if size.x > 0.5 { 3 } else { 2 };
    for k in 0..cleats {
        let x = -half.x + 0.03 + (2.0 * half.x - 0.06) * k as f32 / (cleats - 1) as f32;
        plank(&mut b, Vec3::new(x, ch * 0.5, 0.0), Vec3::new(0.045, ch, 2.0 * half.y), 2, rng);
    }
    let n_floor = 3 + rng.below(3);
    let gap = rng.range(&(0.003..0.012));
    let fw = (2.0 * (half.y - st) - gap * (n_floor - 1) as f32) / n_floor as f32;
    for k in 0..n_floor {
        let z = -(half.y - st) + fw * 0.5 + k as f32 * (fw + gap);
        plank(&mut b, Vec3::new(0.0, ch + bt * 0.5, z), Vec3::new(2.0 * (half.x - st), bt, fw), 0, rng);
    }
    let post_h = h - floor_top;
    let mut inner_obstacles = Vec::new();
    for (sx, sz) in [(1.0f32, 1.0f32), (-1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)] {
        let c = Vec3::new(sx * (half.x - st - ps * 0.5), floor_top + post_h * 0.5, sz * (half.y - st - ps * 0.5));
        plank(&mut b, c, Vec3::new(ps, post_h, ps), 1, rng);
        inner_obstacles.push((at(c), Vec3::new(ps * 0.5, post_h * 0.5, ps * 0.5)));
    }
    let n_slats = 2 + rng.below(3);
    let slat_gap = rng.range(&(0.008..0.04));
    let sh = (h - ch - slat_gap * (n_slats - 1) as f32) / n_slats as f32;
    let hand_hold = rng.chance(0.45) && half.y > 0.14;
    let nail = Mesh::cylinder(0.0022, 0.001, 8);
    for k in 0..n_slats {
        let y = ch + sh * 0.5 + k as f32 * (sh + slat_gap);
        for sign in [1.0f32, -1.0] {
            plank(&mut b, Vec3::new(0.0, y, sign * (half.y - st * 0.5)), Vec3::new(2.0 * half.x, sh, st), 0, rng);
            let ends = if hand_hold && k == n_slats - 1 {
                let hw = rng.range(&(0.05..0.07));
                let len = half.y - st - hw;
                vec![(-(hw + len * 0.5), len), (hw + len * 0.5, len)]
            } else {
                vec![(0.0, 2.0 * (half.y - st))]
            };
            for (z, len) in ends {
                plank(&mut b, Vec3::new(sign * (half.x - st * 0.5), y, z), Vec3::new(st, sh, len), 2, rng);
            }
            for s2 in [1.0f32, -1.0] {
                let px = s2 * (half.x - st - ps * 0.5);
                for dy in [-sh * 0.25, sh * 0.25] {
                    nails.add(&nail, at(Vec3::new(px, y + dy, sign * (half.y + 0.0004))) * Affine3A::from_rotation_x(FRAC_PI_2));
                    let pz = s2 * (half.y - st - ps * 0.5);
                    nails.add(&nail, at(Vec3::new(sign * (half.x + 0.0004), y + dy, pz)) * Affine3A::from_rotation_z(FRAC_PI_2));
                }
            }
        }
    }
    let wood = kit.wood_material(scene, rng)?;
    let iron = scene.add_material(Material::metal(Vec3::new(0.25, 0.24, 0.22), 0.6));
    let shape = Shape {
        kind: Kind::Crate,
        half,
        height: h,
        taper: 0.0,
        wall: st,
        floor: floor_top,
        reach: half + Vec2::splat(0.003),
        solid: slat_gap < 0.02,
        nest: None,
    };
    let parts = vec![(scene.add_mesh(b.build())?, wood), (scene.add_mesh(nails.build())?, iron)];
    Ok(Container { shape, parts, inner_obstacles, lid: None, mount: None })
}

const KLT_COLORS: &[Vec3] = &[
    Vec3::new(0.04, 0.13, 0.36),
    Vec3::new(0.04, 0.13, 0.36),
    Vec3::new(0.1, 0.26, 0.52),
    Vec3::new(0.4, 0.42, 0.43),
    Vec3::new(0.4, 0.42, 0.43),
    Vec3::new(0.16, 0.17, 0.18),
    Vec3::new(0.025, 0.025, 0.028),
];

pub fn klt(scene: &mut Scene, kit: &mut Supplies, size: Vec3, rng: &mut Rng) -> Result<Container> {
    let (half, h) = (Vec2::new(size.x, size.z) * 0.5, size.y);
    let color = *rng.choose(KLT_COLORS) * rng.range(&(0.9..1.1));
    let (t, rc, rd) = (0.0035, rng.range(&(0.008..0.016)), 0.007);
    let (lip, rb, foot) = (rd + 0.002, 0.014, 0.016);
    let taper = rng.range(&(0.001..0.004));
    let (floor_t, fb) = (0.004, 0.012);
    let band = |d0: f32, d1: f32, y0: f32, y1: f32| Band { half, rc, d: (d0, d1), y: (y0, y1) };
    let mut body = MeshBuilder::new();
    let hw = 0.055f32.min(half.y - rc - 0.03);
    let handle = (Vec2::new(-hw, h - rb - 0.034), Vec2::new(hw, h - rb - 0.008));
    let pocket_w = (half.x * 0.6).clamp(0.1, 0.2);
    let pocket =
        (Vec2::new(-pocket_w * 0.5, foot + 0.01), Vec2::new(pocket_w * 0.5, (foot + 0.01 + pocket_w * 0.42).min(handle.0.y - 0.01)));
    let grown = |(a, b): (Vec2, Vec2), by: f32| (a - Vec2::splat(by), b + Vec2::splat(by));
    band(-t, 0.0, foot, h - rb).build(&mut body, &[handle], &[]);
    band(-t, lip, h - rb, h).build(&mut body, &[], &[]);
    band(-0.012, -0.005, 0.0, foot + 0.001).build(&mut body, &[], &[]);
    let levels = if h > 0.2 { 2 } else { 1 };
    for k in 1..=levels {
        let y = foot + (handle.0.y - foot) * k as f32 / (levels + 1) as f32;
        band(-0.0005, rd, y - 0.002, y + 0.002).build(&mut body, &[grown(handle, 0.008)], &[grown(pocket, 0.004)]);
    }
    let pitch = rng.range(&(0.04..0.06));
    for (x_axis, sign) in [(true, 1.0f32), (true, -1.0), (false, 1.0), (false, -1.0)] {
        let len = if x_axis { half.y - rc } else { half.x - rc } - 0.008;
        let n = (len / pitch).floor() as i32;
        for k in -n..=n {
            let u = k as f32 * len / n.max(1) as f32;
            let (hole_lo, hole_hi) = if x_axis { handle } else { pocket };
            let blocked = u > hole_lo.x - 0.008 && u < hole_hi.x + 0.008;
            let (y0, y1) = match (blocked, x_axis) {
                (false, _) => (foot, h - rb),
                (true, true) => (foot, hole_lo.y - 0.008),
                (true, false) => continue,
            };
            let d = if x_axis { half.x } else { half.y };
            let (n0, n1) = (sign * (d - 0.0005), sign * (d + rd));
            let (n0, n1) = (n0.min(n1), n0.max(n1));
            let w = 0.003;
            let (min, max) = if x_axis {
                (Vec3::new(n0, y0, u - w * 0.5), Vec3::new(n1, y1, u + w * 0.5))
            } else {
                (Vec3::new(u - w * 0.5, y0, n0), Vec3::new(u + w * 0.5, y1, n1))
            };
            body.add(&world_box(min, max), Affine3A::IDENTITY);
        }
    }
    let inner = half - Vec2::splat(t - 0.001);
    body.extrude(&rounded_rect(inner * 2.0, (rc - t).max(0.002), 4), floor_t, at(Vec3::new(0.0, fb - floor_t, 0.0)));

    let mut parts = Vec::new();
    let body_mat = kit.plastic_material(scene, color, rng)?;
    let mut mesh = body.build();
    lean_in(&mut mesh, half, h, taper);
    parts.push((scene.add_mesh(mesh)?, body_mat));
    if rng.chance(0.8) {
        let mut labels = MeshBuilder::new();
        let size_l = (pocket.1 - pocket.0) - Vec2::splat(0.008);
        let sides = if rng.chance(0.4) { vec![0.0, PI] } else { vec![if rng.chance(0.5) { 0.0 } else { PI }] };
        for yaw in sides {
            let cell = Vec2::new(rng.below(2) as f32, rng.below(2) as f32) * 0.5;
            let pose = Affine3A::from_rotation_y(yaw) * at(Vec3::new(0.0, (pocket.0.y + pocket.1.y) * 0.5, half.y + 0.0004));
            labels.add(&label_quad(size_l, cell), pose);
        }
        let mut mesh = labels.build();
        lean_in(&mut mesh, half, h, taper);
        let tex = kit.labels(scene, rng)?;
        let m = scene.add_material(Material { base_color_texture: Some(tex), ..Material::plastic(Vec3::ONE, 0.5) });
        kit.worn(scene, m, rng)?;
        parts.push((scene.add_mesh(mesh)?, m));
    }
    let shape = Shape {
        kind: Kind::Klt,
        half,
        height: h,
        taper,
        wall: t,
        floor: fb,
        reach: half + Vec2::splat(lip + 0.002),
        solid: true,
        nest: None,
    };
    Ok(Container { shape, parts, inner_obstacles: Vec::new(), lid: None, mount: None })
}

pub fn mesh_box(scene: &mut Scene, kit: &mut Supplies, rng: &mut Rng) -> Result<Container> {
    let (half, h) = (Vec2::new(0.62, 0.4175), 0.97);
    let (feet, floor) = (0.1, 0.17);
    let frame_mat = match rng.below(5) {
        0..=2 => Material::metal(Vec3::new(0.6, 0.62, 0.63) * rng.range(&(0.85..1.05)), rng.range(&(0.3..0.55))),
        3 => Material::plastic(Vec3::new(0.2, 0.06, 0.035) * rng.range(&(0.8..1.2)), rng.range(&(0.4..0.7))),
        _ => industrial(rng),
    };
    let frame_mat = scene.add_material(frame_mat);
    kit.worn(scene, frame_mat, rng)?;
    let mut b = MeshBuilder::new();
    for (sx, sz) in [(1.0f32, 1.0f32), (-1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)] {
        let c = Vec2::new(sx * (half.x - 0.055), sz * (half.y - 0.055));
        b.cuboid(Vec3::new(c.x - 0.055, 0.0, c.y - 0.055), Vec3::new(c.x + 0.055, feet, c.y + 0.055));
        let (x0, x1) = (sx * half.x, sx * (half.x - 0.05));
        let (z0, z1) = (sz * half.y, sz * (half.y - 0.05));
        b.cuboid(Vec3::new(x0.min(x1), feet, z0.min(z0 - sz * 0.005)), Vec3::new(x0.max(x1), h, z0.max(z0 - sz * 0.005)))
            .cuboid(Vec3::new(x0.min(x0 - sx * 0.005), feet, z0.min(z1)), Vec3::new(x0.max(x0 - sx * 0.005), h, z0.max(z1)));
    }
    let span = |b: &mut MeshBuilder, y0: f32, y1: f32, out: f32| {
        for s in [1.0f32, -1.0] {
            let (z0, z1) = (s * (half.y - 0.004), s * (half.y + out));
            b.cuboid(Vec3::new(-half.x, y0, z0.min(z1)), Vec3::new(half.x, y1, z0.max(z1)));
            let (x0, x1) = (s * (half.x - 0.004), s * (half.x + out));
            b.cuboid(Vec3::new(x0.min(x1), y0, -half.y), Vec3::new(x0.max(x1), y1, half.y));
        }
    };
    span(&mut b, feet, floor, 0.002);
    b.cuboid(Vec3::new(-half.x + 0.004, floor - 0.005, -half.y + 0.004), Vec3::new(half.x - 0.004, floor, half.y - 0.004));
    span(&mut b, h - 0.04, h, 0.003);
    b.cuboid(Vec3::new(-half.x, h - 0.004, half.y - 0.04), Vec3::new(half.x, h, half.y))
        .cuboid(Vec3::new(-half.x, h - 0.004, -half.y), Vec3::new(half.x, h, -half.y + 0.04));
    let mid = (floor + h) * 0.5;
    b.cuboid(Vec3::new(-half.x, mid - 0.03, half.y), Vec3::new(half.x, mid, half.y + 0.006));
    for x in [-half.x + 0.06, 0.0, half.x - 0.06] {
        b.cuboid(Vec3::new(x - 0.015, mid, half.y), Vec3::new(x + 0.015, h - 0.04, half.y + 0.006));
    }
    for x in [-half.x * 0.5, half.x * 0.5] {
        b.add(&Mesh::cylinder(0.012, 0.08, 10), at(Vec3::new(x, mid - 0.03, half.y + 0.012)) * Affine3A::from_rotation_z(FRAC_PI_2));
    }
    let y = (floor + h - 0.03) * 0.5;
    let (long, short) = (
        wire_panel(Vec2::new(2.0 * half.x - 0.06, h - 0.03 - floor), Vec2::splat(0.05), 0.0045),
        wire_panel(Vec2::new(2.0 * half.y - 0.06, h - 0.03 - floor), Vec2::splat(0.05), 0.0045),
    );
    for s in [1.0f32, -1.0] {
        let turn = if s > 0.0 { 0.0 } else { PI };
        b.add(&long, Affine3A::from_rotation_y(turn) * at(Vec3::new(0.0, y, half.y - 0.006)));
        b.add(&short, Affine3A::from_rotation_y(turn + FRAC_PI_2) * at(Vec3::new(0.0, y, half.x - 0.006)));
    }
    let shape = Shape {
        kind: Kind::MeshBox,
        half,
        height: h,
        taper: 0.0,
        wall: 0.008,
        floor,
        reach: half + Vec2::splat(0.02),
        solid: false,
        nest: None,
    };
    let parts = vec![(scene.add_mesh(b.build())?, frame_mat)];
    Ok(Container { shape, parts, inner_obstacles: Vec::new(), lid: None, mount: None })
}

pub fn steel_bin(scene: &mut Scene, kit: &mut Supplies, size: Vec3, rng: &mut Rng) -> Result<Container> {
    let (half, h) = (Vec2::new(size.x, size.z) * 0.5, size.y);
    let (t, rc, flange) = (0.0015, 0.006, 0.012);
    let m = if rng.chance(0.3) {
        Material::metal(Vec3::new(0.62, 0.64, 0.65), rng.range(&(0.25..0.45)))
    } else {
        Material { roughness: rng.range(&(0.25..0.5)), ..industrial(rng) }
    };
    let m = scene.add_material(m);
    kit.worn(scene, m, rng)?;
    let band = |d0: f32, d1: f32, y0: f32, y1: f32| Band { half, rc, d: (d0, d1), y: (y0, y1) };
    let mut b = MeshBuilder::new();
    let hw = 0.05f32.min(half.y - 0.05);
    let handle = (Vec2::new(-hw, h - 0.06), Vec2::new(hw, h - 0.035));
    band(-t, 0.0, 0.0, h - 0.015).build(&mut b, &[handle], &[]);
    band(-t, flange, h - 0.015, h).build(&mut b, &[], &[]);
    let bead = h * rng.range(&(0.3..0.45));
    band(-0.0005, 0.003, bead, bead + 0.008).build(&mut b, &[], &[]);
    for (sx, sz) in [(1.0f32, 1.0f32), (-1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)] {
        let c = Vec2::new(sx * half.x, sz * half.y);
        let (x0, x1) = (c.x - sx * 0.035, c.x + sx * 0.003);
        let (z0, z1) = (c.y - sz * 0.035, c.y + sz * 0.003);
        b.cuboid(Vec3::new(x0.min(x1), 0.0, z0.min(z1)), Vec3::new(x0.max(x1), h - 0.015, z0.max(z1)));
    }
    let inner = half - Vec2::splat(t - 0.0005);
    b.extrude(&rounded_rect(inner * 2.0, rc - t, 2), 0.003, Affine3A::IDENTITY);
    let shape = Shape {
        kind: Kind::SteelBin,
        half,
        height: h,
        taper: 0.0,
        wall: t,
        floor: 0.003,
        reach: half + Vec2::splat(flange + 0.004),
        solid: true,
        nest: None,
    };
    Ok(Container { shape, parts: vec![(scene.add_mesh(b.build())?, m)], inner_obstacles: Vec::new(), lid: None, mount: None })
}

const KITTING_RIM: f32 = 0.005;

pub fn tray(scene: &mut Scene, kit: &mut Supplies, size: Vec3, rng: &mut Rng) -> Result<Container> {
    if let Some(tray) = kit.catalog_tray(size) {
        return Ok(tray);
    }
    let (half, h) = (Vec2::new(size.x, size.z) * 0.5, size.y);
    let steel = rng.chance(0.35);
    let (t, rc) = if steel { (0.0012, rng.range(&(0.006..0.015))) } else { (0.003, rng.range(&(0.01..0.03))) };
    let taper = rng.range(&(0.004..0.012)).min(h * 0.2);
    let lip = rng.range(&(0.005..0.012));
    let m = if steel {
        let m = scene.add_material(Material::metal(Vec3::new(0.62, 0.63, 0.64) * rng.range(&(0.9..1.2)), rng.range(&(0.15..0.4))));
        kit.worn(scene, m, rng)?;
        m
    } else {
        let colors =
            [Vec3::splat(0.03), Vec3::splat(0.25), Vec3::new(0.05, 0.14, 0.38), Vec3::new(0.05, 0.25, 0.1), Vec3::new(0.6, 0.6, 0.57)];
        kit.plastic_material(scene, *rng.choose(&colors) * rng.range(&(0.85..1.15)), rng)?
    };
    let band = |d0: f32, d1: f32, y0: f32, y1: f32| Band { half, rc, d: (d0, d1), y: (y0, y1) };
    let mut b = MeshBuilder::new();
    band(-t, 0.0, 0.0, h - 0.006).build(&mut b, &[], &[]);
    band(-t, lip, h - 0.006, h).build(&mut b, &[], &[]);
    let fb = 0.004;
    let inner = half - Vec2::splat(t - 0.0005);
    b.extrude(&rounded_rect(inner * 2.0, (rc - t).max(0.002), 4), fb, Affine3A::IDENTITY);
    let mut mesh = b.build();
    lean_in(&mut mesh, half, h, taper);
    let shape = Shape {
        kind: Kind::Tray,
        half,
        height: h,
        taper,
        wall: t,
        floor: fb,
        reach: half + Vec2::splat(lip + 0.002),
        solid: true,
        nest: (taper > 0.004).then(|| ((t + 0.002) * h / taper).max(0.01)).filter(|&y| y < 0.8 * h),
    };
    Ok(Container { shape, parts: vec![(scene.add_mesh(mesh)?, m)], inner_obstacles: Vec::new(), lid: None, mount: None })
}

const PARTS_BOX_COLORS: &[Vec3] = &[
    Vec3::new(0.03, 0.1, 0.4),
    Vec3::new(0.03, 0.1, 0.4),
    Vec3::new(0.5, 0.03, 0.03),
    Vec3::new(0.75, 0.5, 0.02),
    Vec3::new(0.04, 0.22, 0.07),
    Vec3::new(0.3, 0.31, 0.32),
    Vec3::new(0.025, 0.025, 0.028),
];

fn slab_z(xy: &[Vec2], z0: f32, t: f32) -> Mesh {
    let flipped: Vec<Vec2> = xy.iter().map(|p| Vec2::new(p.x, -p.y)).collect();
    let mut b = MeshBuilder::new();
    b.extrude(&flipped, t, at(Vec3::Z * z0) * Affine3A::from_rotation_x(FRAC_PI_2));
    b.build()
}

pub fn parts_box(scene: &mut Scene, kit: &mut Supplies, size: Vec3, rng: &mut Rng) -> Result<Container> {
    let bins = kit.fits(FitKind::PartsBin);
    if let Some(spec) = crate::stages::fits::bin_like(&bins, Vec3::new(size.z, size.y, size.x)) {
        return Ok(kit.catalog_bin(spec));
    }
    let (half, h) = (Vec2::new(size.x, size.z) * 0.5, size.y);
    let t = 0.0025;
    let front = h * rng.range(&(0.4..0.5));
    let knee = -half.x + size.x * rng.range(&(0.35..0.5));
    let mut b = MeshBuilder::new();
    b.cuboid(Vec3::new(-half.x, 0.0, -half.y), Vec3::new(-half.x + t, h, half.y));
    let side = [Vec2::new(-half.x, 0.0), Vec2::new(half.x, 0.0), Vec2::new(half.x, front), Vec2::new(knee, h), Vec2::new(-half.x, h)];
    b.add(&slab_z(&side, -half.y, t), Affine3A::IDENTITY).add(&slab_z(&side, half.y - t, t), Affine3A::IDENTITY);
    b.cuboid(Vec3::new(half.x - t, 0.0, -half.y + t), Vec3::new(half.x, front, half.y - t));
    b.cuboid(Vec3::new(half.x - t, front - 0.008, -half.y), Vec3::new(half.x + 0.008, front, half.y));
    let label = Vec2::new((size.z - 0.03).min(0.1), (front - 0.025).clamp(0.01, 0.04));
    let ly = front - 0.012 - label.y * 0.5;
    for dy in [-1.0f32, 1.0] {
        let y = ly + dy * (label.y * 0.5 + 0.001);
        b.cuboid(Vec3::new(half.x, y - 0.001, -label.x * 0.5 - 0.004), Vec3::new(half.x + 0.003, y + 0.001, label.x * 0.5 + 0.004));
    }
    b.cuboid(Vec3::new(-half.x, 0.0, -half.y), Vec3::new(half.x, 0.004, half.y));
    let m = kit.plastic_material(scene, *rng.choose(PARTS_BOX_COLORS) * rng.range(&(0.85..1.1)), rng)?;
    let mut parts = vec![(scene.add_mesh(b.build())?, m)];
    if label.y > 0.012 && rng.chance(0.75) {
        let cell = Vec2::new(rng.below(2) as f32, rng.below(2) as f32) * 0.5;
        let mut l = MeshBuilder::new();
        l.add(&label_quad(label, cell), at(Vec3::new(half.x + 0.0005, ly, 0.0)) * Affine3A::from_rotation_y(FRAC_PI_2));
        let tex = kit.labels(scene, rng)?;
        let lm = scene.add_material(Material { base_color_texture: Some(tex), ..Material::plastic(Vec3::ONE, 0.5) });
        parts.push((scene.add_mesh(l.build())?, lm));
    }
    let shape = Shape {
        kind: Kind::PartsBox,
        half,
        height: h,
        taper: 0.0,
        wall: t,
        floor: 0.004,
        reach: half + Vec2::new(0.008, 0.001),
        solid: true,
        nest: None,
    };
    Ok(Container { shape, parts, inner_obstacles: Vec::new(), lid: None, mount: None })
}
