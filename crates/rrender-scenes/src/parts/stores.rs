use std::f32::consts::FRAC_PI_2;

use crate::stage::{Fill, Fit, FitKind, Packing, Role};
use glam::{Affine3A, Vec2, Vec3};
use rrender::Result;
use rrender::scene::{MaterialId, MeshId, Scene};
use rrender_model::{Aabb, Material, Mesh, Rng};

use super::containers::{self, Container, Placed, Supplies, label_quad};
use super::factory::{self, Shop};
use super::feet::Castors;
use super::fixtures;
use super::materials::Palette;
use super::mesh::MeshBuilder;
use super::place::{at, obstacle};
use super::props;
use super::shapes::Kit;
use crate::stages::fits;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Place {
    SightBox,
    Board,
    Klt,
    Drawer,
    Cart,
    Ledge,
    Gitterbox,
}

#[derive(Clone, Debug)]
pub struct Bed {
    pub pose: Affine3A,
    pub half: Vec2,
    pub depth: f32,
    pub rim: f32,
    pub clearance: f32,
    pub cover: f32,
    pub obstacles: Vec<(Affine3A, Vec3)>,
    pub body: Option<Aabb>,
    pub front: Option<Aabb>,
    pub level: bool,
    pub place: Place,
    pub packing: Packing,
}

impl Bed {
    pub fn y(&self) -> f32 {
        self.pose.translation.y
    }

    pub fn fill(&self, amount: f32) -> Fill {
        Fill {
            pose: self.pose,
            half: self.half,
            height: self.depth * amount,
            clearance: self.clearance,
            support: None,
            packing: self.packing,
        }
    }
}

pub struct Unit {
    pub extent: Aabb,
    pub front: Option<f32>,
    pub solids: Vec<Aabb>,
    pub beds: Vec<Bed>,
}

pub struct Ctx<'a> {
    pub scene: &'a mut Scene,
    pub supplies: &'a mut Supplies,
    pub shop: &'a Shop,
    pub pal: &'a Palette,
    pub kit: Kit,
    pub labels: MaterialId,
    box_plastics: Vec<Option<MaterialId>>,
}

impl<'a> Ctx<'a> {
    pub fn new(scene: &'a mut Scene, supplies: &'a mut Supplies, shop: &'a Shop, pal: &'a Palette, labels: MaterialId) -> Self {
        Self { scene, supplies, shop, pal, kit: Kit::new(), labels, box_plastics: vec![None; BOX_COLORS.len()] }
    }
}

fn world(pose: Affine3A, p: Vec3, q: Vec3) -> Aabb {
    Aabb { min: p.min(q), max: p.max(q) }.transform(&pose)
}

fn walls(pose: Affine3A, boxes: &[(Vec3, Vec3)]) -> Vec<(Affine3A, Vec3)> {
    boxes
        .iter()
        .map(|&(p, q)| {
            let (o, half) = obstacle(p.min(q), p.max(q));
            (pose * o, half)
        })
        .collect()
}

fn label(size: Vec2, rng: &mut Rng) -> Mesh {
    let cell = Vec2::new(rng.below(2) as f32, rng.below(2) as f32) * 0.5;
    label_quad(size, cell)
}

fn cuts(a: f32, b: f32, n: usize, rng: &mut Rng) -> Vec<f32> {
    let w: Vec<f32> = (0..n).map(|_| rng.range(&(0.6..1.4))).collect();
    let total: f32 = w.iter().sum();
    let mut out = vec![a];
    let mut x = a;
    for wi in &w {
        x += (b - a) * wi / total;
        out.push(x);
    }
    out[n] = b;
    out
}

const BOX_COLORS: &[Vec3] = &[
    Vec3::new(0.03, 0.1, 0.4),
    Vec3::new(0.03, 0.1, 0.4),
    Vec3::new(0.03, 0.1, 0.4),
    Vec3::new(0.5, 0.03, 0.03),
    Vec3::new(0.75, 0.5, 0.02),
    Vec3::new(0.04, 0.22, 0.07),
    Vec3::new(0.3, 0.31, 0.32),
    Vec3::new(0.025, 0.025, 0.028),
];

fn box_plastic(ctx: &mut Ctx, rng: &mut Rng) -> Result<MaterialId> {
    let i = rng.below(BOX_COLORS.len());
    if let Some(m) = ctx.box_plastics[i] {
        return Ok(m);
    }
    let m = ctx.supplies.plastic_material(ctx.scene, BOX_COLORS[i] * rng.range(&(0.85..1.1)), rng)?;
    ctx.box_plastics[i] = Some(m);
    Ok(m)
}

pub const SIGHT_BOXES: &[Vec3] = &[
    Vec3::new(0.103, 0.075, 0.165),
    Vec3::new(0.15, 0.125, 0.235),
    Vec3::new(0.15, 0.13, 0.3),
    Vec3::new(0.21, 0.2, 0.35),
    Vec3::new(0.21, 0.2, 0.5),
    Vec3::new(0.3, 0.2, 0.5),
];

const WALL: f32 = 0.0025;
const BASE: f32 = 0.004;

pub struct SightBox {
    parts: Vec<(MeshId, MaterialId)>,
    mount: Option<Placed>,
    pub size: Vec3,
    pub front: f32,
    knee: f32,
    wall: f32,
    base: f32,
    taper: f32,
}

pub fn sight_box(ctx: &mut Ctx, size: Vec3, rng: &mut Rng) -> Result<SightBox> {
    if let Some(spec) = fits::bin_like(&ctx.supplies.fits(FitKind::PartsBin), size) {
        let bin = fits::parts_bin(spec, &mut Rng::new(0));
        let size = Vec3::new(fits::mm(spec[0]), bin.height, fits::mm(spec[2]));
        return Ok(SightBox {
            parts: Vec::new(),
            mount: Some(ctx.supplies.placing(Role::Fitted(Fit { kind: FitKind::PartsBin, spec }), 0.0)),
            size,
            front: 0.5 * size.y,
            knee: size.z * (0.5 - fits::BIN_FRONT),
            wall: bin.wall,
            base: bin.wall,
            taper: size.y * bin.draft.tan(),
        });
    }
    let (hw, h, hl) = (size.x * 0.5, size.y, size.z * 0.5);
    let front = h * rng.range(&(0.4..0.5));
    let knee = -hl + size.z * rng.range(&(0.3..0.45));
    let mut b = MeshBuilder::new();
    b.cuboid(Vec3::new(-hw, 0.0, -hl), Vec3::new(hw, h, -hl + WALL))
        .cuboid(Vec3::new(-hw + 0.01, h - 0.02, -hl - 0.012), Vec3::new(hw - 0.01, h, -hl))
        .cuboid(Vec3::new(-hw + 0.01, h - 0.04, -hl - 0.012), Vec3::new(hw - 0.01, h - 0.02, -hl - 0.009));
    let side: Vec<Vec2> = [(-hl, 0.0), (hl, 0.0), (hl, front), (knee, h), (-hl, h)].iter().map(|&(z, y)| Vec2::new(-y, z)).collect();
    for x in [-hw, hw - WALL] {
        b.extrude(&side, WALL, at(Vec3::X * x) * Affine3A::from_rotation_z(-FRAC_PI_2));
    }
    b.cuboid(Vec3::new(-hw + WALL, 0.0, hl - WALL), Vec3::new(hw - WALL, front, hl))
        .cuboid(Vec3::new(-hw, front - 0.008, hl - WALL), Vec3::new(hw, front, hl + 0.007))
        .cuboid(Vec3::new(-hw, 0.0, -hl), Vec3::new(hw, BASE, hl));
    let tag = Vec2::new((size.x - 0.03).min(0.1), (front - 0.022).clamp(0.01, 0.05));
    let ty = front - 0.011 - tag.y * 0.5;
    for dy in [-1.0f32, 1.0] {
        let y = ty + dy * (tag.y * 0.5 + 0.001);
        b.cuboid(Vec3::new(-tag.x * 0.5 - 0.004, y - 0.001, hl), Vec3::new(tag.x * 0.5 + 0.004, y + 0.001, hl + 0.003));
    }
    let m = box_plastic(ctx, rng)?;
    let mut parts = vec![(ctx.scene.add_mesh(b.build())?, m)];
    if tag.y > 0.012 && rng.chance(0.8) {
        let mut l = MeshBuilder::new();
        l.add(&label(tag, rng), at(Vec3::new(0.0, ty, hl + 0.0008)));
        parts.push((ctx.scene.add_mesh(l.build())?, ctx.labels));
    }
    Ok(SightBox { parts, mount: None, size, front, knee, wall: WALL, base: BASE, taper: 0.0 })
}

impl SightBox {
    pub fn place(&self, scene: &mut Scene, pose: Affine3A) {
        if let Some(placed) = &self.mount {
            let (hw, hl) = (self.size.x * 0.5, self.size.z * 0.5);
            placed.put(pose, Vec2::new(hw + 0.006, hl + 0.01), self.size.y + 0.002);
            return;
        }
        for &(mesh, material) in &self.parts {
            scene.add_instance(mesh, material, pose);
        }
    }

    pub fn base(&self) -> f32 {
        self.base
    }

    fn top_at(&self, z: f32) -> f32 {
        let (h, hl) = (self.size.y, self.size.z * 0.5);
        if z <= self.knee { h } else { h + (self.front - h) * (z - self.knee) / (hl - self.knee) }
    }

    pub fn bed(&self, pose: Affine3A, place: Place) -> Bed {
        let (hw, h, hl) = (self.size.x * 0.5, self.size.y, self.size.z * 0.5);
        let (t, i) = (0.01, Vec2::new(hw, hl) - Vec2::splat(self.wall + self.taper));
        let base = self.base;
        let mut boxes =
            vec![(Vec3::new(-hw, base, -i.y - t), Vec3::new(hw, h, -i.y)), (Vec3::new(-hw, base, i.y), Vec3::new(hw, self.front, i.y + t))];
        let steps = 5;
        for k in 0..steps {
            let (z0, z1) = (-hl + self.size.z * k as f32 / steps as f32, -hl + self.size.z * (k + 1) as f32 / steps as f32);
            let top = self.top_at(z1);
            boxes.push((Vec3::new(-i.x - t, base, z0), Vec3::new(-i.x, top, z1)));
            boxes.push((Vec3::new(i.x, base, z0), Vec3::new(i.x + t, top, z1)));
        }
        Bed {
            pose: pose * at(Vec3::Y * base),
            half: i,
            depth: self.front + 0.3 * (h - self.front),
            rim: self.front,
            clearance: f32::INFINITY,
            cover: 0.0,
            obstacles: walls(pose, &boxes),
            body: Some(world(pose, Vec3::new(-hw, 0.0, -hl - 0.012), Vec3::new(hw, h, hl + 0.007))),
            front: Some(world(pose, Vec3::new(-hw, 0.0, hl - self.wall), Vec3::new(hw, self.front, hl + 0.007))),
            level: true,
            place,
            packing: Packing::Poured,
        }
    }
}

pub fn container_bed(c: &Container, base: Affine3A, turned: bool, place: Place) -> (Affine3A, Bed) {
    let s = &c.shape;
    let pose = if turned { base * Affine3A::from_rotation_y(FRAC_PI_2) } else { base };
    let swap = |v: Vec2| if turned { Vec2::new(v.y, v.x) } else { v };
    let reach = swap(s.reach);
    let bed = Bed {
        pose: base * at(Vec3::Y * s.floor),
        half: swap(s.floor_half()),
        depth: s.height - s.floor,
        rim: if s.solid { s.height - s.floor } else { 0.0 },
        clearance: f32::INFINITY,
        cover: 0.0,
        obstacles: c.obstacles(pose),
        body: s.solid.then(|| world(base, Vec3::new(-reach.x, 0.0, -reach.y), Vec3::new(reach.x, s.height, reach.y))),
        front: None,
        level: true,
        place,
        packing: if s.kind == containers::Kind::Tray { Packing::Sorted } else { Packing::Poured },
    };
    (pose, bed)
}

fn klt(ctx: &mut Ctx, size: Vec2, height: f32, rng: &mut Rng) -> Result<Container> {
    containers::klt(ctx.scene, ctx.supplies, Vec3::new(size.x - 0.003, height, size.y - 0.003), rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Level {
    Boxes,
    Dividers,
    Klts,
    Cartons,
}

fn board(a: &mut super::shapes::At, m: MaterialId, hx: f32, d: f32, y: f32) {
    a.block(m, Vec3::new(-hx, y - 0.002, 0.0), Vec3::new(hx, y, d));
    a.block(m, Vec3::new(-hx, y - 0.03, d - 0.002), Vec3::new(hx, y, d));
    a.block(m, Vec3::new(-hx, y - 0.03, 0.0), Vec3::new(hx, y, 0.002));
}

pub fn shelving(ctx: &mut Ctx, pose: Affine3A, size: Vec3, mix: &[(Level, f32)], rng: &mut Rng) -> Result<Unit> {
    let (hx, top, d) = (size.x * 0.5, size.y, size.z);
    let frame = *rng.choose(&[ctx.shop.galvanized, ctx.shop.galvanized, ctx.shop.upright, ctx.shop.cabinet, ctx.shop.dark]);
    let sheet = if rng.chance(0.6) { frame } else { ctx.shop.galvanized };
    let back = rng.chance(0.35);
    let mut solids = Vec::new();
    let mut beds = Vec::new();

    let mut ys = vec![rng.range(&(0.1..0.18))];
    let mut levels = Vec::new();
    loop {
        let y = *ys.last().expect("one board");
        let level = rng.weighted(mix);
        let need = match level {
            Level::Boxes => rng.range(&(0.12..0.3)),
            Level::Dividers => rng.range(&(0.18..0.35)),
            Level::Klts => 0.15 + rng.range(&(0.04..0.1)),
            Level::Cartons => rng.range(&(0.25..0.4)),
        };
        if y + need + 0.03 > top {
            break;
        }
        levels.push(level);
        ys.push(y + need + 0.03);
    }

    {
        let mut a = ctx.kit.at(pose);
        for (sx, z, zi) in [(-1.0f32, 0.0f32, 1.0f32), (1.0, 0.0, 1.0), (-1.0, d, -1.0), (1.0, d, -1.0)] {
            let x = sx * hx;
            a.block(frame, Vec3::new(x, 0.0, z), Vec3::new(x - sx * 0.035, top, z + zi * 0.002));
            a.block(frame, Vec3::new(x, 0.0, z), Vec3::new(x - sx * 0.002, top, z + zi * 0.035));
            a.block(ctx.shop.black, Vec3::new(x - sx * 0.003, 0.0, z + zi * 0.003), Vec3::new(x - sx * 0.035, 0.012, z + zi * 0.035));
            solids.push(world(pose, Vec3::new(x, 0.0, z), Vec3::new(x - sx * 0.035, top, z + zi * 0.035)));
        }
        if back {
            a.block(sheet, Vec3::new(-hx + 0.002, 0.05, 0.002), Vec3::new(hx - 0.002, top, 0.004));
            solids.push(world(pose, Vec3::new(-hx, 0.0, 0.0), Vec3::new(hx, top, 0.004)));
        } else {
            for (y0, y1) in [(0.1, top - 0.1), (top - 0.1, 0.1)] {
                a.tube(frame, &[Vec3::new(-hx + 0.03, y0, 0.006), Vec3::new(hx - 0.03, y1, 0.006)], 0.004, 6);
            }
        }
        for &y in &ys {
            board(&mut a, sheet, hx, d, y);
            solids.push(world(pose, Vec3::new(-hx, y - 0.03, 0.0), Vec3::new(hx, y - 0.001, d)));
        }
    }

    for (k, &level) in levels.iter().enumerate() {
        let (y, above) = (ys[k], ys[k + 1] - 0.03);
        let clear = above - y;
        let lid = walls(pose, &[(Vec3::new(-hx, above, 0.0), Vec3::new(hx, ys[k + 1], d))]);
        match level {
            Level::Boxes => {
                let fits: Vec<Vec3> = SIGHT_BOXES.iter().copied().filter(|s| s.z <= d + 0.02 && s.y <= clear - 0.02).collect();
                let Some(&sz) = (!fits.is_empty()).then(|| rng.choose(&fits)) else { continue };
                let main = sight_box(ctx, sz, rng)?;
                let other = if rng.chance(0.3) { Some(sight_box(ctx, sz, rng)?) } else { None };
                let gap = rng.range(&(0.002..0.012));
                let n = ((2.0 * hx - 0.01 + gap) / (sz.x + gap)).floor().max(0.0) as usize;
                let x0 = -(n as f32 * (sz.x + gap) - gap) * 0.5 + sz.x * 0.5;
                for i in 0..n {
                    if rng.chance(0.05) {
                        continue;
                    }
                    let design = match &other {
                        Some(o) if i % 2 == 1 => o,
                        _ => &main,
                    };
                    let z = d - sz.z * 0.5 + rng.range(&(0.0..0.02));
                    let base = pose * at(Vec3::new(x0 + i as f32 * (sz.x + gap), y, z));
                    design.place(ctx.scene, base);
                    let mut bed = design.bed(base, Place::SightBox);
                    bed.clearance = clear - design.base();
                    bed.cover = d - z;
                    bed.obstacles.extend(lid.iter().copied());
                    beds.push(bed);
                }
            }
            Level::Dividers => {
                let dh = (clear * rng.range(&(0.5..0.85))).min(0.3);
                let mut xs = vec![-hx + 0.035];
                while *xs.last().expect("a start") < hx - 0.035 {
                    let x = xs.last().expect("a start") + rng.range(&(0.12..0.35));
                    xs.push(if x > hx - 0.035 - 0.1 { hx - 0.035 } else { x });
                }
                let mut a = ctx.kit.at(pose);
                for &x in &xs[1..xs.len() - 1] {
                    a.block(sheet, Vec3::new(x - 0.001, y, 0.0), Vec3::new(x + 0.001, y + dh, d));
                    a.block(sheet, Vec3::new(x - 0.008, y, d - 0.002), Vec3::new(x + 0.008, y + dh, d));
                    solids.push(world(pose, Vec3::new(x - 0.008, y, 0.0), Vec3::new(x + 0.008, y + dh, d)));
                }
                for w in xs.windows(2) {
                    let (xa, xb) = (w[0], w[1]);
                    let cx = (xa + xb) * 0.5;
                    if rng.chance(0.7) {
                        a.mesh(
                            ctx.labels,
                            &label(Vec2::new((xb - xa - 0.03).min(0.1), 0.024), rng),
                            at(Vec3::new(cx, y - 0.015, d + 0.0008)),
                        );
                    }
                    if rng.chance(0.15) {
                        let h = (clear * rng.range(&(0.5..0.85))).min(0.3);
                        props::carton(&mut a.then(at(Vec3::new(cx, y, d * 0.5))), ctx.pal, rng, Vec3::new(xb - xa - 0.02, h, d - 0.04));
                        solids.push(world(pose, Vec3::new(xa, y, 0.02), Vec3::new(xb, y + h, d - 0.02)));
                        continue;
                    }
                    let mut boxes = Vec::new();
                    for (x, outer) in [(xa, -1.0f32), (xb, 1.0)] {
                        if x.abs() < hx - 0.04 {
                            boxes.push((Vec3::new(x + outer * 0.001, y, 0.0), Vec3::new(x + outer * 0.011, y + dh, d)));
                        }
                    }
                    if back {
                        boxes.push((Vec3::new(xa, y, -0.006), Vec3::new(xb, above, 0.004)));
                    }
                    let mut obstacles = walls(pose, &boxes);
                    obstacles.extend(lid.iter().copied());
                    beds.push(Bed {
                        pose: pose * at(Vec3::new(cx, y, d * 0.5)),
                        half: Vec2::new((xb - xa) * 0.5 - 0.002, d * 0.5 - 0.005),
                        depth: (dh * 0.6).min(0.12),
                        rim: 0.0,
                        clearance: clear,
                        cover: d * 0.5,
                        obstacles,
                        body: None,
                        front: None,
                        level: true,
                        place: Place::Board,
                        packing: Packing::Shelf,
                    });
                }
            }
            Level::Klts => {
                let options: Vec<Vec2> = [Vec2::new(0.3, 0.2), Vec2::new(0.4, 0.3), Vec2::new(0.6, 0.4)]
                    .into_iter()
                    .filter(|s| s.x <= d + 0.02 || s.y <= d + 0.02)
                    .filter(|s| s.y < 2.0 * hx - 0.02)
                    .collect();
                let Some(&size) = (!options.is_empty()).then(|| rng.choose(&options)) else { continue };
                let turned = size.x <= d + 0.02;
                let (across, deep) = if turned { (size.y, size.x) } else { (size.x, size.y) };
                let design = klt(ctx, size, 0.147, rng)?;
                let gap = rng.range(&(0.005..0.03));
                let n = ((2.0 * hx - 0.01 + gap) / (across + gap)).floor() as usize;
                let x0 = -(n as f32 * (across + gap) - gap) * 0.5 + across * 0.5;
                for i in 0..n {
                    if rng.chance(0.08) {
                        continue;
                    }
                    let z = d - deep * 0.5 + rng.range(&(0.0..0.015));
                    let base = pose * at(Vec3::new(x0 + i as f32 * (across + gap), y, z));
                    let (cpose, mut bed) = container_bed(&design, base, turned, Place::Klt);
                    design.place(ctx.scene, cpose);
                    bed.clearance = clear - design.shape.floor;
                    bed.cover = d - z;
                    bed.obstacles.extend(lid.iter().copied());
                    beds.push(bed);
                }
            }
            Level::Cartons => {
                let mut a = ctx.kit.at(pose);
                let mut x = -hx + 0.04;
                while x < hx - 0.2 {
                    let w = rng.range(&(0.2..0.45)).min(hx - 0.04 - x);
                    if rng.chance(0.85) {
                        let h = clear * rng.range(&(0.5..0.9));
                        let deep = d * rng.range(&(0.6..0.95));
                        props::carton(
                            &mut a.then(at(Vec3::new(x + w * 0.5, y, d - deep * 0.5 - 0.01))),
                            ctx.pal,
                            rng,
                            Vec3::new(w - 0.01, h, deep),
                        );
                        solids.push(world(pose, Vec3::new(x, y, d - deep), Vec3::new(x + w, y + h, d)));
                    }
                    x += w + 0.01;
                }
            }
        }
    }
    Ok(Unit { extent: Aabb { min: Vec3::new(-hx, 0.0, 0.0), max: Vec3::new(hx, top, d + 0.02) }, front: Some(d + 0.02), solids, beds })
}

pub fn louvre_rack(ctx: &mut Ctx, pose: Affine3A, width: f32, depth: f32, rng: &mut Rng) -> Result<Unit> {
    let hx = width * 0.5;
    let zp = 0.08;
    let (y0, y1) = (rng.range(&(0.3..0.7)), rng.range(&(1.7..2.0)));
    let frame = *rng.choose(&[ctx.shop.galvanized, ctx.shop.upright, ctx.shop.dark, ctx.shop.cabinet]);
    let panel = *rng.choose(&[ctx.shop.cabinet, ctx.shop.galvanized, ctx.shop.accent, ctx.shop.cabinet]);
    let pitch = 0.127;
    let mut solids = Vec::new();
    let mut rows = Vec::new();
    {
        let mut a = ctx.kit.at(pose);
        for sx in [-1.0f32, 1.0] {
            let x = sx * (hx - 0.02);
            a.block(frame, Vec3::new(x - 0.02, 0.0, zp - 0.045), Vec3::new(x + 0.02, y1 + 0.03, zp - 0.005));
            a.block(frame, Vec3::new(x - 0.02, 0.0, 0.0), Vec3::new(x + 0.02, 0.04, depth));
            for z in [0.03, depth - 0.03] {
                a.block(ctx.shop.black, Vec3::new(x - 0.025, 0.0, z - 0.025), Vec3::new(x + 0.025, 0.008, z + 0.025));
            }
            solids.push(world(pose, Vec3::new(x - 0.02, 0.0, 0.0), Vec3::new(x + 0.02, 0.04, depth)));
        }
        a.block(frame, Vec3::new(-hx, y0 - 0.06, zp - 0.04), Vec3::new(hx, y0 - 0.02, zp - 0.005));
        a.block(panel, Vec3::new(-hx + 0.04, y0, zp - 0.005), Vec3::new(hx - 0.04, y1, zp - 0.002));
        solids.push(world(pose, Vec3::new(-hx, 0.0, zp - 0.045), Vec3::new(hx, y1 + 0.03, zp)));
        let slots = ((2.0 * hx - 0.12) / 0.105).floor() as i32;
        let mut y = y0 + 0.07;
        while y < y1 - 0.03 {
            for s in 0..slots {
                let cx = -(slots as f32 - 1.0) * 0.105 * 0.5 + s as f32 * 0.105;
                a.block(panel, Vec3::new(cx - 0.042, y - 0.012, zp - 0.002), Vec3::new(cx + 0.042, y, zp + 0.006));
                a.block(ctx.shop.black, Vec3::new(cx - 0.04, y - 0.022, zp - 0.0021), Vec3::new(cx + 0.04, y - 0.012, zp - 0.0019));
            }
            rows.push(y);
            y += pitch;
        }
    }
    let mut beds = Vec::new();
    let mut limit = y1 + 0.03;
    let mut above: Option<(f32, f32)> = None;
    let mut reach = zp + 0.05;
    loop {
        let fits: Vec<Vec3> = SIGHT_BOXES.iter().copied().filter(|s| s.z <= depth - zp - 0.03 && s.x < width - 0.15).collect();
        let Some(&sz) = (!fits.is_empty()).then(|| rng.choose(&fits)) else { break };
        let Some(&row) = rows.iter().rev().find(|&&r| r + 0.004 <= limit) else { break };
        let bottom = row + 0.004 - sz.y;
        if bottom < (y0 - 0.15).max(0.25) {
            break;
        }
        let design = sight_box(ctx, sz, rng)?;
        let gap = rng.range(&(0.003..0.01));
        let n = ((2.0 * hx - 0.1 + gap) / (sz.x + gap)).floor() as usize;
        let x0 = -(n as f32 * (sz.x + gap) - gap) * 0.5 + sz.x * 0.5;
        let z = zp + 0.012 + sz.z * 0.5;
        for i in 0..n {
            if rng.chance(0.06) {
                continue;
            }
            let x = x0 + i as f32 * (sz.x + gap);
            let base = pose * at(Vec3::new(x, bottom, z));
            design.place(ctx.scene, base);
            let mut bed = design.bed(base, Place::SightBox);
            if let Some((b, front)) = above {
                bed.clearance = b - bottom - design.base();
                bed.cover = (front - z).max(0.02);
                bed.obstacles.extend(walls(pose, &[(Vec3::new(x - sz.x * 0.5, b, zp), Vec3::new(x + sz.x * 0.5, b + 0.004, front))]));
            }
            beds.push(bed);
        }
        reach = reach.max(z + sz.z * 0.5 + 0.01);
        above = Some((bottom, z + sz.z * 0.5));
        limit = bottom - rng.range(&(0.01..0.06));
    }
    Ok(Unit { extent: Aabb { min: Vec3::new(-hx, 0.0, 0.0), max: Vec3::new(hx, y1 + 0.03, depth) }, front: Some(reach), solids, beds })
}

pub fn flow_rack(ctx: &mut Ctx, pose: Affine3A, lanes: usize, klt_size: Vec2, lane: f32, pick: f32, rng: &mut Rng) -> Result<Unit> {
    let pitch = klt_size.y + 0.035;
    let width = lanes as f32 * pitch + 0.09;
    let (hx, d) = (width * 0.5, lane);
    let slope = rng.range(&(0.06..0.1));
    let rise = d * slope.tan();
    let kh = if rng.chance(0.8) { 0.147 } else { 0.28 };
    let frame = *rng.choose(&[ctx.shop.galvanized, ctx.shop.upright, ctx.shop.dark, ctx.shop.cabinet]);
    let rail = if rng.chance(0.6) { ctx.shop.galvanized } else { ctx.shop.yellow };
    let mut levels = Vec::new();
    let mut y = rng.range(&(0.25..0.45));
    while y + kh < 1.75 {
        levels.push(y);
        y += kh + rise + rng.range(&(0.08..0.2));
    }
    let top = levels.last().copied().unwrap_or(0.4) + rise + kh + rng.range(&(0.12..0.3));
    let kinds: Vec<Container> = (0..1 + rng.below(2)).map(|_| klt(ctx, klt_size, kh, rng)).collect::<Result<_>>()?;
    let designs: Vec<&Container> = levels.iter().map(|_| rng.choose(&kinds)).collect();
    let lights = rng.chance(0.3);
    let mut solids = Vec::new();
    let mut beds = Vec::new();
    {
        let mut a = ctx.kit.at(pose);
        for (x, z) in [(-hx, 0.0f32), (hx, 0.0), (-hx, d), (hx, d)] {
            let (x0, z0) = (x - x.signum() * 0.045, z + if z == 0.0 { 0.045 } else { -0.045 });
            a.block(frame, Vec3::new(x, 0.0, z), Vec3::new(x0, top, z0));
            solids.push(world(pose, Vec3::new(x, 0.0, z), Vec3::new(x0, top, z0)));
        }
        for sx in [-1.0f32, 1.0] {
            let x = sx * (hx - 0.0225);
            a.block(frame, Vec3::new(x - 0.02, 0.1, 0.0), Vec3::new(x + 0.02, 0.14, d));
            a.block(frame, Vec3::new(x - 0.02, top - 0.04, 0.0), Vec3::new(x + 0.02, top, d));
            a.tube(frame, &[Vec3::new(x, 0.14, 0.05), Vec3::new(x, top - 0.04, d - 0.05)], 0.012, 6);
        }
        board(&mut a, frame, hx, d, top);
        let wheel = Mesh::cylinder(0.011, 0.014, 8);
        for (k, &yf) in levels.iter().enumerate() {
            a.block(frame, Vec3::new(-hx, yf - 0.07, d - 0.05), Vec3::new(hx, yf - 0.02, d));
            a.block(frame, Vec3::new(-hx, yf + rise - 0.07, 0.0), Vec3::new(hx, yf + rise - 0.02, 0.05));
            solids.push(world(pose, Vec3::new(-hx, yf - 0.07, 0.0), Vec3::new(hx, yf + rise + kh, d)));
            let lane_frame = at(Vec3::new(0.0, yf, d)) * Affine3A::from_rotation_x(slope);
            for i in 0..lanes {
                let cx = -hx + 0.045 + pitch * (i as f32 + 0.5);
                let mut l = a.then(lane_frame);
                for tx in [cx - klt_size.y * 0.5 + 0.035, cx + klt_size.y * 0.5 - 0.035] {
                    l.block(rail, Vec3::new(tx - 0.012, -0.035, -d), Vec3::new(tx + 0.012, -0.014, 0.0));
                    let mut z = -d + 0.03;
                    while z < -0.02 {
                        l.mesh(ctx.shop.galvanized, &wheel, at(Vec3::new(tx, -0.011, z)) * Affine3A::from_rotation_z(FRAC_PI_2));
                        z += 0.06;
                    }
                }
                l.block(rail, Vec3::new(cx + pitch * 0.5 - 0.003, -0.035, -d), Vec3::new(cx + pitch * 0.5 + 0.003, 0.03, 0.0));
                l.block(frame, Vec3::new(cx - pitch * 0.5 + 0.005, -0.02, 0.0), Vec3::new(cx + pitch * 0.5 - 0.005, 0.03, 0.012));
                let mut f = a.then(at(Vec3::new(cx, yf - 0.045, d + 0.0008)));
                f.mesh(ctx.labels, &label(Vec2::new(0.08f32.min(pitch - 0.03), 0.04), rng), Affine3A::IDENTITY);
                if lights {
                    let mut f = a.then(at(Vec3::new(cx, yf - 0.07, d)));
                    f.block(ctx.shop.dark, Vec3::new(-0.035, -0.045, -0.01), Vec3::new(0.035, 0.0, 0.025));
                    f.block(ctx.shop.signals[(i + k) % 3], Vec3::new(-0.012, -0.034, 0.025), Vec3::new(0.012, -0.01, 0.032));
                }
            }
        }
    }
    for (k, &yf) in levels.iter().enumerate() {
        let lane_frame = pose * at(Vec3::new(0.0, yf, d)) * Affine3A::from_rotation_x(slope);
        let count = ((d - 0.02) / (klt_size.x + 0.004)).floor() as usize;
        for i in 0..lanes {
            if rng.chance(0.08) {
                continue;
            }
            let cx = -hx + 0.045 + pitch * (i as f32 + 0.5);
            let filled = count - rng.below(count.div_ceil(2));
            for j in 0..filled {
                let z = -(0.014 + klt_size.x * 0.5 + j as f32 * (klt_size.x + 0.004));
                let base = lane_frame * at(Vec3::new(cx, 0.0, z));
                let (cpose, mut bed) = container_bed(designs[k], base, true, Place::Klt);
                designs[k].place(ctx.scene, cpose);
                if j == 0 {
                    bed.level = false;
                    beds.push(bed);
                }
            }
        }
    }
    if rng.chance(0.5) {
        let design = klt(ctx, klt_size, kh, rng)?;
        let n = ((2.0 * hx - 0.1) / (klt_size.y + 0.01)).floor() as usize;
        for i in 0..n.min(lanes) {
            let x = -hx + 0.05 + (klt_size.y + 0.01) * (i as f32 + 0.5);
            for s in 0..1 + rng.below(3) {
                let base = pose
                    * at(Vec3::new(x, top + s as f32 * kh, d * 0.5))
                    * Affine3A::from_rotation_y(FRAC_PI_2 + rng.range(&(-0.03..0.03)));
                design.place(ctx.scene, base);
            }
        }
    }

    let mut reach = d + 0.03;
    if pick > 0.0 {
        let yp = rng.range(&(0.85..1.0));
        let (z0, z1) = (d + 0.015, d + 0.015 + pick);
        {
            let mut a = ctx.kit.at(pose);
            a.block(frame, Vec3::new(-hx + 0.02, yp - 0.003, z0), Vec3::new(hx - 0.02, yp, z1));
            a.block(frame, Vec3::new(-hx + 0.02, yp - 0.03, z1 - 0.002), Vec3::new(hx - 0.02, yp + 0.02, z1));
            for sx in [-1.0f32, 1.0] {
                let x = sx * (hx - 0.03);
                a.block(frame, Vec3::new(x - 0.004, yp - 0.03, z0), Vec3::new(x + 0.004, yp + 0.02, z1));
                a.tube(frame, &[Vec3::new(x, yp - 0.3, d), Vec3::new(x, yp - 0.01, z1 - 0.03)], 0.01, 6);
            }
        }
        solids.push(world(pose, Vec3::new(-hx, yp - 0.03, z0), Vec3::new(hx, yp - 0.001, z1)));
        let lip = (Vec3::new(-hx, yp, z1 - 0.012), Vec3::new(hx, yp + 0.02, z1 - 0.002));
        let zc = (z0 + z1) * 0.5;
        match rng.below(4) {
            0 if klt_size.y <= pick + 0.02 => {
                let design = klt(ctx, klt_size, kh, rng)?;
                let x = rng.range(&(-0.3..0.3)) * (hx - klt_size.x * 0.5 - 0.05).max(0.0);
                let (cpose, bed) = container_bed(&design, pose * at(Vec3::new(x, yp, zc)), false, Place::Ledge);
                design.place(ctx.scene, cpose);
                beds.push(bed);
            }
            1 => {
                let size = *rng.choose(&[Vec3::new(0.4, 0.06, 0.3), Vec3::new(0.53, 0.07, 0.33), Vec3::new(0.3, 0.05, 0.2)]);
                let size = Vec3::new(size.x.min(width - 0.1), size.y, size.z.min(pick - 0.01));
                let design = containers::tray(ctx.scene, ctx.supplies, size, rng)?;
                let x = rng.range(&(-0.3..0.3)) * (hx - size.x * 0.5 - 0.05).max(0.0);
                let (cpose, bed) = container_bed(&design, pose * at(Vec3::new(x, yp, zc)), false, Place::Ledge);
                design.place(ctx.scene, cpose);
                beds.push(bed);
            }
            2 => {
                let sizes: Vec<Vec3> = SIGHT_BOXES.iter().copied().filter(|s| s.z <= pick - 0.01).collect();
                if let Some(&sz) = (!sizes.is_empty()).then(|| rng.choose(&sizes)) {
                    let design = sight_box(ctx, sz, rng)?;
                    let n = (1 + rng.below(3)).min(((width - 0.1) / (sz.x + 0.01)) as usize);
                    let x0 = rng.range(&(-0.5..0.5)) * (width - 0.1 - n as f32 * (sz.x + 0.01)).max(0.0)
                        - (n as f32 - 1.0) * (sz.x + 0.01) * 0.5;
                    for i in 0..n {
                        let base = pose * at(Vec3::new(x0 + i as f32 * (sz.x + 0.01), yp, zc));
                        design.place(ctx.scene, base);
                        beds.push(design.bed(base, Place::Ledge));
                    }
                }
            }
            _ => {
                let half = Vec2::new(rng.range(&(0.15..0.3)).min(hx - 0.05), (pick - 0.03) * 0.5);
                let x = rng.range(&(-1.0..1.0)) * (hx - 0.05 - half.x).max(0.0);
                beds.push(Bed {
                    pose: pose * at(Vec3::new(x, yp, z0 + half.y + 0.002)),
                    half,
                    depth: 0.05,
                    rim: 0.02,
                    clearance: f32::INFINITY,
                    cover: 0.0,
                    obstacles: walls(pose, &[lip]),
                    body: None,
                    front: None,
                    level: true,
                    place: Place::Ledge,
                    packing: Packing::Shelf,
                });
            }
        }
        reach = z1;
    }
    Ok(Unit { extent: Aabb { min: Vec3::new(-hx, 0.0, 0.0), max: Vec3::new(hx, top + 0.3, reach) }, front: Some(d + 0.03), solids, beds })
}

const FRONTS: &[Vec3] = &[
    Vec3::new(0.03, 0.12, 0.4),
    Vec3::new(0.08, 0.25, 0.55),
    Vec3::new(0.6, 0.6, 0.57),
    Vec3::new(0.05, 0.05, 0.055),
    Vec3::new(0.45, 0.03, 0.02),
    Vec3::new(0.05, 0.25, 0.1),
];

pub fn drawer_cabinet(ctx: &mut Ctx, pose: Affine3A, size: Vec3, pull: f32, rng: &mut Rng) -> Result<Unit> {
    let (hx, h, d) = (size.x * 0.5, size.y, size.z);
    let body = *rng.choose(&[ctx.shop.cabinet, ctx.shop.cabinet, ctx.shop.dark, ctx.shop.accent]);
    let fronts = ctx.supplies.worn_material(ctx.scene, Material::plastic(*rng.choose(FRONTS), rng.range(&(0.3..0.5))), rng)?;
    let grip = if rng.chance(0.6) { ctx.shop.galvanized } else { ctx.shop.dark };
    let inner = if rng.chance(0.5) { ctx.shop.galvanized } else { body };
    let divider = *rng.choose(&[ctx.shop.galvanized, ctx.shop.galvanized, ctx.shop.cabinet, ctx.shop.dark]);
    let plinth = if rng.chance(0.7) { rng.range(&(0.06..0.1)) } else { 0.0 };
    let bottom = plinth + 0.02;

    let room = h - 0.02 - bottom;
    let mut heights = Vec::new();
    let mut used = 0.0;
    while used < room - 0.04 {
        let hh = (*rng.choose(&[0.05f32, 0.075, 0.1, 0.1, 0.125, 0.15, 0.15, 0.2, 0.25])).min(room - used);
        heights.push(hh);
        used += hh;
    }
    if rng.chance(0.7) {
        heights.sort_by(f32::total_cmp);
    }
    let mut slots = Vec::new();
    let mut y1 = h - 0.02;
    for hh in heights {
        slots.push((y1 - hh, y1));
        y1 -= hh;
    }
    let reachable: Vec<usize> =
        (0..slots.len()).filter(|&i| (0.4..1.2).contains(&slots[i].1) && (0.05..0.21).contains(&(slots[i].1 - slots[i].0))).collect();
    let open = if reachable.is_empty() {
        (0..slots.len()).min_by(|&a, &b| (slots[a].1 - 0.9).abs().total_cmp(&(slots[b].1 - 0.9).abs())).unwrap_or(0)
    } else {
        *rng.choose(&reachable)
    };

    let mut solids = vec![world(pose, Vec3::new(-hx, 0.0, 0.0), Vec3::new(hx, h, d + 0.035))];
    let mut beds = Vec::new();
    let worktop = h <= 1.05 && rng.chance(0.7);
    {
        let mut a = ctx.kit.at(pose);
        if plinth > 0.0 {
            a.block(ctx.shop.dark, Vec3::new(-hx + 0.03, 0.0, 0.03), Vec3::new(hx - 0.03, plinth, d - 0.03));
        }
        for sx in [-1.0f32, 1.0] {
            a.block(body, Vec3::new(sx * hx, plinth, 0.0), Vec3::new(sx * (hx - 0.02), h, d));
        }
        a.block(body, Vec3::new(-hx, h - 0.02, 0.0), Vec3::new(hx, h, d));
        a.block(body, Vec3::new(-hx, plinth, 0.0), Vec3::new(hx, bottom, d));
        a.block(body, Vec3::new(-hx, plinth, 0.0), Vec3::new(hx, h, 0.01));
        if worktop {
            a.block(ctx.shop.top, Vec3::new(-hx - 0.01, h, -0.01), Vec3::new(hx + 0.01, h + 0.03, d + 0.03));
        }
        for (i, &(y0, y1)) in slots.iter().enumerate() {
            let z = if i == open { d + pull } else { d };
            a.block(fronts, Vec3::new(-hx + 0.022, y0 + 0.002, z), Vec3::new(hx - 0.022, y1 - 0.002, z + 0.02));
            a.block(grip, Vec3::new(-hx + 0.03, y1 - 0.024, z + 0.02), Vec3::new(hx - 0.03, y1 - 0.006, z + 0.034));
            if y1 - y0 >= 0.07 && rng.chance(0.7) {
                a.mesh(ctx.labels, &label(Vec2::new(0.08f32.min(hx * 0.5), 0.025), rng), at(Vec3::new(0.0, y1 - 0.045, z + 0.0205)));
            }
        }
    }
    let (y0, y1) = slots[open];
    let ih = y1 - y0 - 0.025;
    let yf = y0 + 0.012;
    let ix = hx - 0.035;
    let (zb, zf) = (pull + 0.03, d + pull);
    solids.push(world(pose, Vec3::new(-hx + 0.022, y0, zf), Vec3::new(hx - 0.022, y1, zf + 0.035)));
    {
        let mut a = ctx.kit.at(pose);
        a.block(inner, Vec3::new(-ix, y0 + 0.008, zb), Vec3::new(ix, yf, zf));
        for sx in [-1.0f32, 1.0] {
            a.block(inner, Vec3::new(sx * ix, yf, zb), Vec3::new(sx * (ix + 0.0015), yf + ih, zf));
            a.block(ctx.shop.dark, Vec3::new(sx * (ix + 0.002), y0 + 0.02, zb), Vec3::new(sx * (ix + 0.014), y0 + 0.045, zf));
        }
        a.block(inner, Vec3::new(-ix, yf, zb - 0.0015), Vec3::new(ix, yf + ih, zb));
    }
    let dh = ih - 0.005;
    let xs = cuts(-ix, ix, 1 + rng.below(4), rng);
    let mut a = ctx.kit.at(pose);
    for &x in &xs[1..xs.len() - 1] {
        a.block(divider, Vec3::new(x - 0.001, yf, zb), Vec3::new(x + 0.001, yf + dh, zf));
    }
    for w in xs.windows(2) {
        let (xa, xb) = (w[0], w[1]);
        let zs = cuts(zb, zf, 2 + rng.below(4), rng);
        for &z in &zs[1..zs.len() - 1] {
            a.block(divider, Vec3::new(xa, yf, z - 0.001), Vec3::new(xb, yf + dh, z + 0.001));
        }
        for v in zs.windows(2) {
            let (za, zc) = (v[0], v[1]);
            let (cx, cz) = ((xa + xb) * 0.5, (za + zc) * 0.5);
            let half = Vec2::new((xb - xa) * 0.5 - 0.0015, (zc - za) * 0.5 - 0.0015);
            let t = 0.01;
            let boxes = [
                (Vec3::new(xa - t, yf, za), Vec3::new(xa + 0.001, yf + dh, zc)),
                (Vec3::new(xb - 0.001, yf, za), Vec3::new(xb + t, yf + dh, zc)),
                (Vec3::new(xa, yf, za - t), Vec3::new(xb, yf + dh, za + 0.001)),
                (Vec3::new(xa, yf, zc - 0.001), Vec3::new(xb, yf + dh, zc + t)),
            ];
            let clearance = if za >= d + 0.04 { f32::INFINITY } else { y1 - yf - 0.005 };
            beds.push(Bed {
                pose: pose * at(Vec3::new(cx, yf, cz)),
                half,
                depth: dh,
                rim: dh,
                clearance,
                cover: 0.0,
                obstacles: walls(pose, &boxes),
                body: None,
                front: None,
                level: true,
                place: Place::Drawer,
                packing: Packing::Poured,
            });
        }
    }
    let mut top = h;
    if worktop && rng.chance(0.55) {
        let yt = h + 0.03;
        top = yt + 0.25;
        if rng.chance(0.5) {
            let size = Vec3::new((size.x - 0.12).min(*rng.choose(&[0.3f32, 0.4, 0.53, 0.6])), rng.range(&(0.04..0.08)), (d - 0.1).min(0.4));
            let design = containers::tray(ctx.scene, ctx.supplies, size, rng)?;
            let x = rng.range(&(-1.0..1.0)) * (hx - size.x * 0.5 - 0.04).max(0.0);
            let (cpose, bed) = container_bed(&design, pose * at(Vec3::new(x, yt, d * 0.5)), false, Place::Ledge);
            design.place(ctx.scene, cpose);
            beds.push(bed);
        } else {
            let sizes: Vec<Vec3> = SIGHT_BOXES.iter().copied().filter(|s| s.z <= d - 0.05 && s.y <= 0.13).collect();
            let sz = *rng.choose(&sizes);
            let design = sight_box(ctx, sz, rng)?;
            let n = ((size.x - 0.06) / (sz.x + 0.005)).floor() as usize;
            let x0 = -(n as f32 - 1.0) * (sz.x + 0.005) * 0.5;
            for i in 0..n {
                let base = pose * at(Vec3::new(x0 + i as f32 * (sz.x + 0.005), yt, d - sz.z * 0.5));
                design.place(ctx.scene, base);
                beds.push(design.bed(base, Place::Ledge));
            }
        }
    }
    Ok(Unit {
        extent: Aabb { min: Vec3::new(-hx - 0.01, 0.0, 0.0), max: Vec3::new(hx + 0.01, top, zf + 0.035) },
        front: Some(d + 0.04),
        solids,
        beds,
    })
}

pub fn picking_cart(ctx: &mut Ctx, pose: Affine3A, rng: &mut Rng) -> Result<Unit> {
    let (l, w) = (rng.range(&(0.8..1.0)), rng.range(&(0.5..0.6)));
    let (hx, hz) = (l * 0.5, w * 0.5);
    let frame = *rng.choose(&[ctx.shop.galvanized, ctx.shop.accent, ctx.shop.dark, ctx.shop.cabinet]);
    let castors = Castors::pick(ctx.supplies, rng);
    let wheel_r = rng.range(&(0.05..0.0625));
    let low = castors.map_or(2.0 * wheel_r + 0.05, |c| c.height + 0.002);
    let top = rng.range(&(0.8..0.95));
    let n = 2 + rng.below(2);
    let ys: Vec<f32> = (0..n).map(|k| low + (top - low) * k as f32 / (n - 1) as f32).collect();
    let handle = rng.range(&(1.0..1.1));
    let rim = 0.03;
    let mut solids = Vec::new();
    {
        let mut a = ctx.kit.at(pose);
        let tyre = Mesh::cylinder(wheel_r, 0.035, 14);
        for (sx, sz) in [(-1.0f32, -1.0f32), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
            let (x, z) = (sx * (hx - 0.07), sz * (hz - 0.07));
            if let Some(c) = castors {
                c.place(ctx.supplies, a.pose * at(Vec3::new(x, 0.0, z)));
            } else {
                a.mesh(ctx.shop.black, &tyre, at(Vec3::new(x, wheel_r, z)) * Affine3A::from_rotation_z(FRAC_PI_2));
                a.block(ctx.shop.galvanized, Vec3::new(x - 0.025, wheel_r, z - 0.02), Vec3::new(x + 0.025, low - 0.01, z + 0.02));
            }
            let (px, pz) = (sx * (hx - 0.015), sz * (hz - 0.015));
            a.tube(frame, &[Vec3::new(px, low - 0.01, pz), Vec3::new(px, top + 0.01, pz)], 0.0125, 10);
        }
        for &y in &ys {
            a.block(frame, Vec3::new(-hx, y - 0.002, -hz), Vec3::new(hx, y, hz));
            a.block(frame, Vec3::new(-hx, y, -hz), Vec3::new(hx, y + rim, -hz + 0.0015));
            a.block(frame, Vec3::new(-hx, y, hz - 0.0015), Vec3::new(hx, y + rim, hz));
            a.block(frame, Vec3::new(-hx, y, -hz), Vec3::new(-hx + 0.0015, y + rim, hz));
            a.block(frame, Vec3::new(hx - 0.0015, y, -hz), Vec3::new(hx, y + rim, hz));
        }
        let bar = [
            Vec3::new(hx - 0.015, top, -hz + 0.03),
            Vec3::new(hx + 0.04, handle, -hz + 0.03),
            Vec3::new(hx + 0.04, handle, hz - 0.03),
            Vec3::new(hx - 0.015, top, hz - 0.03),
        ];
        a.tube(frame, &bar, 0.012, 8);
        a.tube(ctx.shop.black, &[Vec3::new(hx + 0.04, handle, -hz + 0.08), Vec3::new(hx + 0.04, handle, hz - 0.08)], 0.016, 10);
    }
    solids.push(world(pose, Vec3::new(-hx, 0.0, -hz), Vec3::new(hx, ys[0] - 0.001, hz)));
    solids.push(world(pose, Vec3::new(hx - 0.02, top, -hz), Vec3::new(hx + 0.06, handle + 0.02, hz)));
    for &y in &ys[1..] {
        solids.push(world(pose, Vec3::new(-hx, y - 0.003, -hz), Vec3::new(hx, y - 0.001, hz)));
    }
    for (sx, sz) in [(-1.0f32, -1.0f32), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
        let (px, pz) = (sx * (hx - 0.015), sz * (hz - 0.015));
        solids.push(world(pose, Vec3::new(px - 0.013, 0.0, pz - 0.013), Vec3::new(px + 0.013, top + 0.01, pz + 0.013)));
    }
    let mut beds = Vec::new();
    for (k, &y) in ys.iter().enumerate() {
        let clear = if k + 1 < n { ys[k + 1] - 0.002 - y } else { f32::INFINITY };
        let lid = if k + 1 < n { walls(pose, &[(Vec3::new(-hx, y + clear, -hz), Vec3::new(hx, ys[k + 1], hz))]) } else { Vec::new() };
        let start = beds.len();
        match rng.below(4) {
            0 if clear > 0.17 => {
                let design = klt(ctx, Vec2::new(0.4, 0.3), 0.147, rng)?;
                let count = ((l - 0.02) / 0.4).floor() as usize;
                for i in 0..count {
                    let x = -(count as f32 - 1.0) * 0.2 + i as f32 * 0.4;
                    let (cpose, mut bed) = container_bed(&design, pose * at(Vec3::new(x, y, 0.0)), false, Place::Cart);
                    design.place(ctx.scene, cpose);
                    bed.clearance = clear - design.shape.floor;
                    beds.push(bed);
                }
            }
            1 if clear > 0.1 => {
                let size = Vec3::new((l - 0.04).min(0.6), rng.range(&(0.04..0.08)), (w - 0.04).min(0.4));
                let design = containers::tray(ctx.scene, ctx.supplies, size, rng)?;
                let (cpose, mut bed) = container_bed(&design, pose * at(Vec3::Y * y), false, Place::Cart);
                design.place(ctx.scene, cpose);
                bed.clearance = clear - design.shape.floor;
                beds.push(bed);
            }
            2 => {
                let sizes: Vec<Vec3> = SIGHT_BOXES.iter().copied().filter(|s| s.z <= w - 0.01 && s.y < clear - 0.03).collect();
                if let Some(&sz) = (!sizes.is_empty()).then(|| rng.choose(&sizes)) {
                    let design = sight_box(ctx, sz, rng)?;
                    let count = ((l - 0.02) / (sz.x + 0.005)).floor() as usize;
                    for i in 0..count {
                        let x = -(count as f32 - 1.0) * (sz.x + 0.005) * 0.5 + i as f32 * (sz.x + 0.005);
                        let base = pose * at(Vec3::new(x, y, hz - 0.003 - sz.z * 0.5));
                        design.place(ctx.scene, base);
                        let mut bed = design.bed(base, Place::Cart);
                        bed.clearance = clear - design.base();
                        bed.cover = hz - (hz - 0.003 - sz.z * 0.5);
                        beds.push(bed);
                    }
                }
            }
            _ => {
                let t = 0.01;
                let boxes = [
                    (Vec3::new(-hx - t, y, -hz), Vec3::new(-hx + 0.0015, y + rim, hz)),
                    (Vec3::new(hx - 0.0015, y, -hz), Vec3::new(hx + t, y + rim, hz)),
                    (Vec3::new(-hx, y, -hz - t), Vec3::new(hx, y + rim, -hz + 0.0015)),
                    (Vec3::new(-hx, y, hz - 0.0015), Vec3::new(hx, y + rim, hz + t)),
                ];
                beds.push(Bed {
                    pose: pose * at(Vec3::Y * y),
                    half: Vec2::new(hx - 0.004, hz - 0.004),
                    depth: 0.06,
                    rim,
                    clearance: clear,
                    cover: hz,
                    obstacles: walls(pose, &boxes),
                    body: None,
                    front: None,
                    level: true,
                    place: Place::Cart,
                    packing: Packing::Shelf,
                });
            }
        }
        for bed in &mut beds[start..] {
            bed.obstacles.extend(lid.iter().copied());
            if k + 1 < n && bed.cover == 0.0 {
                bed.cover = hz;
            }
        }
    }
    Ok(Unit { extent: Aabb { min: Vec3::new(-hx, 0.0, -hz), max: Vec3::new(hx + 0.06, handle + 0.02, hz) }, front: None, solids, beds })
}

pub fn rack_bay(ctx: &mut Ctx, pose: Affine3A, depth: f32, max_height: f32, rng: &mut Rng) -> Result<Unit> {
    let (bay, post) = (2.7f32, Vec2::new(0.09, 0.075));
    let hx = bay * 0.5 + post.x;
    let mut levels = vec![rng.range(&(1.25..1.5))];
    loop {
        let next = levels.last().expect("one level") + rng.range(&(1.1..1.4));
        if next + 0.6 > max_height {
            break;
        }
        levels.push(next);
    }
    let height = (levels.last().expect("one level") + rng.range(&(0.6..1.0))).min(max_height);
    let gitterbox = containers::mesh_box(ctx.scene, ctx.supplies, rng)?;
    let kh = if rng.chance(0.7) { 0.147 } else { 0.28 };
    let klts = klt(ctx, Vec2::new(0.6, 0.4), kh, rng)?;
    let mut solids = Vec::new();
    {
        let mut a = ctx.kit.at(pose);
        for sx in [-1.0f32, 1.0] {
            let x = sx * (hx - post.x * 0.5);
            for z in [post.y * 0.5, depth - post.y * 0.5] {
                a.block(
                    ctx.shop.upright,
                    Vec3::new(x - post.x * 0.5, 0.0, z - post.y * 0.5),
                    Vec3::new(x + post.x * 0.5, height, z + post.y * 0.5),
                );
                a.block(ctx.shop.galvanized, Vec3::new(x - 0.08, 0.0, z - 0.07), Vec3::new(x + 0.08, 0.008, z + 0.07));
                solids.push(world(
                    pose,
                    Vec3::new(x - post.x * 0.5, 0.0, z - post.y * 0.5),
                    Vec3::new(x + post.x * 0.5, height, z + post.y * 0.5),
                ));
            }
            let mut y = 0.1;
            while y < height - 0.05 {
                a.block(ctx.shop.black, Vec3::new(x - 0.008, y, depth + 0.0002), Vec3::new(x + 0.008, y + 0.03, depth + 0.0006));
                y += 0.05;
            }
            let mut y = 0.15;
            let mut front = true;
            while y + 0.6 < height {
                let (za, zb) = if front { (depth - post.y, post.y) } else { (post.y, depth - post.y) };
                a.tube(ctx.shop.upright, &[Vec3::new(x, y, za), Vec3::new(x, y + 0.6, zb)], 0.015, 6);
                y += 0.6;
                front = !front;
            }
        }
        for &y in &levels {
            for z in [0.0, depth - 0.05] {
                a.block(ctx.shop.beam, Vec3::new(-hx + post.x, y - 0.11, z), Vec3::new(hx - post.x, y, z + 0.05));
            }
            solids.push(world(pose, Vec3::new(-hx, y - 0.11, 0.0), Vec3::new(hx, y, depth)));
        }
    }
    for (k, &y) in levels.iter().enumerate() {
        let next = levels.get(k + 1).map_or(height + 0.5, |n| n - 0.11);
        let mut load: f32 = 0.0;
        for x in [-0.68f32, 0.68] {
            match rng.below(6) {
                0 => {}
                1 | 2 if next - y > 1.05 => {
                    gitterbox
                        .place(ctx.scene, pose * at(Vec3::new(x, y, depth * 0.5)) * Affine3A::from_rotation_y(rng.range(&(-0.02..0.02))));
                    load = load.max(0.97);
                }
                _ => {
                    let mut a = ctx
                        .kit
                        .at(pose * at(Vec3::new(x, y, depth * 0.5)) * Affine3A::from_rotation_y(FRAC_PI_2 + rng.range(&(-0.02..0.02))));
                    let top = factory::loaded_pallet(&mut a, ctx.shop, ctx.pal, rng, (next - y - 0.12).min(1.6));
                    load = load.max(top);
                }
            }
        }
        if load > 0.0 {
            solids.push(world(pose, Vec3::new(-hx + post.x, y, 0.0), Vec3::new(hx - post.x, y + load, depth)));
        }
    }
    let mut beds = Vec::new();
    let under = levels[0] - 0.11;
    for x in [-0.68f32, 0.68] {
        match rng.below(10) {
            0..=5 => {
                let base = pose * at(Vec3::new(x, 0.0, depth * 0.5)) * Affine3A::from_rotation_y(rng.range(&(-0.02..0.02)));
                gitterbox.place(ctx.scene, base);
                let (_, mut bed) = container_bed(&gitterbox, base, false, Place::Gitterbox);
                bed.clearance = under - gitterbox.shape.floor;
                bed.cover = depth * 0.5;
                beds.push(bed);
            }
            6..=8 => {
                let base = pose * at(Vec3::new(x, 0.0, depth * 0.5)) * Affine3A::from_rotation_y(FRAC_PI_2);
                fixtures::pallet(ctx.scene, ctx.supplies, base, 0.8, rng)?;
                let layers = (((under - 0.144 - 0.12) / kh).floor() as usize).clamp(1, 3);
                let layers = 1 + rng.below(layers);
                for layer in 0..layers {
                    for (dx, dz) in [(-0.2f32, -0.3f32), (0.2, -0.3), (-0.2, 0.3), (0.2, 0.3)] {
                        if layer + 1 == layers && rng.chance(0.2) {
                            continue;
                        }
                        let y = 0.144 + layer as f32 * kh;
                        let base = pose * at(Vec3::new(x + dx, y, depth * 0.5 + dz));
                        let (cpose, mut bed) = container_bed(&klts, base, true, Place::Klt);
                        klts.place(ctx.scene, cpose);
                        if layer + 1 == layers && dz > 0.0 {
                            bed.clearance = under - y - klts.shape.floor;
                            bed.cover = depth - (depth * 0.5 + dz);
                            beds.push(bed);
                        }
                    }
                }
                if layers > 1 {
                    let y = 0.144 + (layers - 1) as f32 * kh;
                    solids.push(world(pose, Vec3::new(x - 0.4, 0.0, depth * 0.5 - 0.6), Vec3::new(x + 0.4, y, depth * 0.5 + 0.6)));
                }
            }
            _ => {
                let mut a = ctx.kit.at(pose * at(Vec3::new(x, 0.0, depth * 0.5)) * Affine3A::from_rotation_y(FRAC_PI_2));
                let top = factory::loaded_pallet(&mut a, ctx.shop, ctx.pal, rng, under - 0.12);
                solids.push(world(pose, Vec3::new(x - 0.4, 0.0, depth * 0.5 - 0.6), Vec3::new(x + 0.4, top, depth * 0.5 + 0.6)));
            }
        }
    }
    Ok(Unit {
        extent: Aabb { min: Vec3::new(-hx, 0.0, 0.0), max: Vec3::new(hx, height, depth + 0.05) },
        front: Some(depth + 0.02),
        solids,
        beds,
    })
}
