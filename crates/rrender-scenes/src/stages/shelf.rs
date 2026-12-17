use std::f32::consts::{FRAC_PI_2, PI};

use crate::random::{WearRandomizer, color_temperature};
use crate::stage::{CameraSpace, Lighting, Mount, Stage, StageAssets, Support, Views};
use glam::{Affine3A, Mat3, Quat, Vec2, Vec3};
use rrender::Result;
use rrender::scene::{InstanceId, MaterialId, Scene};
use rrender_model::{Aabb, Material, Mesh, Rng, Texture};

use super::room::Room;
use crate::parts::images;
use crate::parts::materials::{Grain, Palette, brushed, linear};
use crate::parts::mesh::{self, MeshBuilder, extrude, lathe, tube};
use crate::parts::noise::hash;
use crate::parts::place::{at, obstacle, overlaps};
use crate::parts::print::{LABEL, atlas_box};
use crate::parts::props;
use crate::parts::shapes::Kit;

const WOODS: &[(&str, bool)] = &[
    ("black_walnut_veneer_02", true),
    ("cherry_veneer", true),
    ("flamed_black_veneer", true),
    ("silver_oak_veneer_01", true),
    ("walnut_veneer", false),
    ("white_oak_veneer", false),
    ("wood_table_001", false),
];
const COUNTERS: &[&str] = &["brushed_concrete", "wood_table_001", "black_walnut_veneer_02", "white_oak_veneer", "painted_concrete_02"];

#[derive(Clone, Copy, Debug, PartialEq)]
enum Kind {
    Bookcase,
    Wire,
    Utility,
    Pantry,
    WallShelves,
}

const KINDS: &[(Kind, f32)] =
    &[(Kind::Bookcase, 0.3), (Kind::Wire, 0.2), (Kind::Utility, 0.17), (Kind::Pantry, 0.18), (Kind::WallShelves, 0.15)];

#[derive(Clone, Copy, Debug, PartialEq)]
enum Role {
    Board,
    Upright,
    Back,
    Other,
}

#[derive(Clone, Copy, Debug)]
struct Solid {
    role: Role,
    min: Vec3,
    max: Vec3,
}

#[derive(Clone, Debug)]
struct Bay {
    x0: f32,
    x1: f32,
    z0: f32,
    z1: f32,
    y: f32,
    thickness: f32,
    sag: f32,
    clearance: f32,
    open_top: bool,
    board: Option<usize>,
    sides: bool,
    support: bool,
    theme: &'static [(Item, f32)],
}

struct Group {
    triangles: usize,
    bay: usize,
    min: Vec3,
    max: Vec3,
    instances: Vec<InstanceId>,
    mounts: Vec<Mount>,
}

pub struct Shelf {
    room: Room,
    place: Affine3A,
    yaw: f32,
    two_sided: bool,
    from_back: bool,
    solids: Vec<Solid>,
    extent: Aabb,
    bays: Vec<Bay>,
    doors: Vec<Door>,
    groups: Vec<Group>,
    led: Option<MaterialId>,
    worn: Vec<MaterialId>,
    wear: WearRandomizer,
    furniture: Vec<Aabb>,
    space: CameraSpace,
    supports: Vec<Support>,
    mounts: Vec<Mount>,
}

pub fn build(scene: &mut Scene, assets: &mut StageAssets, rng: &mut Rng) -> Result<Box<dyn Stage>> {
    let kind = rng.weighted(KINDS);
    Ok(Box::new(Shelf::build(scene, assets, kind, rng)?))
}

struct Planned {
    place: Affine3A,
    yaw: f32,
    two_sided: bool,
    solids: Vec<Solid>,
    extent: Aabb,
    bays: Vec<Bay>,
    doors: Vec<Door>,
    groups: Vec<Group>,
    led: Option<MaterialId>,
    worn: Vec<MaterialId>,
}

struct Door {
    kit: Kit,
    hinge: Vec3,
    leaf: (Vec3, Vec3),
    left: bool,
    instances: Vec<InstanceId>,
    angle: f32,
}

impl Door {
    const MAX_ANGLE: f32 = 2.5;
    fn draw_angle(rng: &mut Rng) -> f32 {
        if rng.chance(0.45) { rng.range(&(1.3..Self::MAX_ANGLE)) } else { rng.range(&(0.35..1.2)) }
    }

    fn pose_at(&self, angle: f32) -> Affine3A {
        let dir = if self.left { 1.0 } else { -1.0 };
        Affine3A::from_translation(self.hinge) * Affine3A::from_rotation_y(-dir * angle)
    }

    fn strips_at(&self, angle: f32) -> Vec<Aabb> {
        let ((a, b), pose) = (self.leaf, self.pose_at(angle));
        (0..6)
            .map(|k| {
                let (t0, t1) = (k as f32 / 6.0, (k + 1) as f32 / 6.0);
                let min = Vec3::new(a.x + (b.x - a.x) * t0, a.y, a.z);
                let max = Vec3::new(a.x + (b.x - a.x) * t1, b.y, b.z);
                Aabb { min, max }.transform(&pose)
            })
            .collect()
    }
}

impl Shelf {
    fn build(scene: &mut Scene, assets: &mut StageAssets, kind: Kind, rng: &mut Rng) -> Result<Self> {
        let mut planned = None;
        let room = Room::build_with(scene, assets, rng, |room, scene, assets, rng| {
            planned = Some(Self::plan(room, scene, assets, kind, rng)?);
            Ok(())
        })?;
        let p = planned.expect("planned in the shell");
        let mut space = room.space.clone();
        space.bounds.min.z = -room.size.z * 0.5 + 0.02;
        space.bounds.min.y = 0.05;
        let dusty = kind == Kind::Utility;
        let wear = WearRandomizer {
            clearcoat_probability: if kind == Kind::Bookcase { 0.25 } else { 0.05 },
            dust_probability: if dusty { 0.5 } else { 0.25 },
            amount: 0.15..0.7,
            grime_probability: if dusty { 0.5 } else { 0.15 },
            scratch_probability: 0.45,
            library: assets.finishes.clone(),
            ..Default::default()
        };
        let mut shelf = Self {
            room,
            place: p.place,
            yaw: p.yaw,
            two_sided: p.two_sided,
            from_back: false,
            solids: p.solids,
            extent: p.extent,
            bays: p.bays,
            doors: p.doors,
            groups: p.groups,
            led: p.led,
            worn: p.worn,
            wear,
            furniture: space.blockers.clone(),
            space,
            supports: Vec::new(),
            mounts: Vec::new(),
        };
        let first = shelf.bays.iter().position(|b| b.support).unwrap_or(0);
        shelf.supports = vec![shelf.support_on(first, (shelf.bays[first].x0, shelf.bays[first].x1), &[])];
        shelf.space.blockers = shelf.blockers(first);
        Ok(shelf)
    }

    fn plan(room: &mut Room, scene: &mut Scene, assets: &mut StageAssets, kind: Kind, rng: &mut Rng) -> Result<Planned> {
        let pal = room.palette.clone();
        let mut unit = Unit::default();
        let worn = match kind {
            Kind::Bookcase => bookcase(&mut unit, scene, assets, room, rng)?,
            Kind::Wire => wire_shelving(&mut unit, scene, room, rng),
            Kind::Utility => utility_shelving(&mut unit, scene, room, pal.print, rng)?,
            Kind::Pantry => pantry(&mut unit, scene, assets, room, rng)?,
            Kind::WallShelves => wall_shelves(&mut unit, scene, assets, room, rng)?,
        };
        for b in &mut unit.bays {
            b.support &= b.y > 0.22;
        }
        let extent = unit.solids.iter().fold(Aabb::EMPTY, |b, s| b.union(Aabb { min: s.min, max: s.max }));

        let open = !unit.solids.iter().any(|s| s.role == Role::Back);
        let free = matches!(kind, Kind::Bookcase | Kind::Wire | Kind::Utility) && rng.chance(0.25);
        let free = free.then(|| free_place(room, extent, open, rng)).flatten();
        let (place, yaw) = match free {
            Some((place, yaw, _)) => (place, yaw),
            None => {
                let margin = if kind == Kind::Pantry { 0.75 } else { 0.2 };
                let along = ((room.wall_length(0) - (extent.max.x - extent.min.x)) * 0.5 - margin).max(0.0);
                let origin = room.wall_frame(0).transform_point3(Vec3::new(rng.range(&(-along..along)), 0.0, unit.gap));
                (Affine3A::from_translation(origin), 0.0)
            }
        };
        let led = unit.add_leds(scene, place)?;
        room.triangles += std::mem::take(&mut unit.parts).instantiate(scene, place, "shelf")?.1;
        for door in &mut unit.doors {
            door.angle = Door::draw_angle(rng);
            let (instances, triangles) =
                std::mem::take(&mut door.kit).instantiate(scene, place * door.pose_at(door.angle), "shelf door")?;
            (door.instances, room.triangles) = (instances, room.triangles + triangles);
        }

        let mut groups = Vec::new();
        let scans = props::Scans::new(assets);
        for (k, bay) in unit.bays.iter().enumerate() {
            groups.extend(fill(scene, &pal, &scans, bay, k, place, rng)?);
        }
        room.triangles += groups.iter().map(|g| g.triangles).sum::<usize>();

        let world = |min: Vec3, max: Vec3| Aabb { min, max }.transform(&place);
        let mut boxes: Vec<Aabb> = unit.solids.iter().map(|s| world(s.min, s.max)).collect();
        for door in &unit.doors {
            let swing = (0..=8).map(|k| Door::MAX_ANGLE * k as f32 / 8.0).flat_map(|a| door.strips_at(a));
            boxes.extend(swing.map(|b| b.transform(&place)));
        }
        boxes.extend(groups.iter().map(|g| world(g.min, g.max)));
        let taken = boxes.iter().fold(Aabb::EMPTY, |a, &b| a.union(b));
        room.reserve("shelf", boxes, false);
        let h = room.size * 0.5;
        room.stage_zone = Some(match free {
            Some((_, _, zone)) => Aabb { min: zone.min, max: Vec3::new(zone.max.x, taken.max.y.max(2.2).min(room.size.y), zone.max.z) },
            None => Aabb {
                min: Vec3::new((taken.min.x - 0.6).max(-h.x), 0.0, -h.z),
                max: Vec3::new((taken.max.x + 0.6).min(h.x), taken.max.y.max(2.2).min(room.size.y), (taken.max.z + 1.0).min(h.z)),
            },
        });
        let focus = unit.bays.iter().filter(|b| b.support).min_by(|a, b| (a.y - 1.1).abs().total_cmp(&(b.y - 1.1).abs()));
        if let Some(b) = focus {
            room.focus = place.transform_point3(Vec3::new((b.x0 + b.x1) * 0.5, b.y, (b.z0 + b.z1) * 0.5));
        }
        let two_sided = free.is_some() && open;
        Ok(Planned { place, yaw, two_sided, solids: unit.solids, extent, bays: unit.bays, doors: unit.doors, groups, led, worn })
    }

    fn support_on(&self, k: usize, free: (f32, f32), kept: &[(Vec3, Vec3)]) -> Support {
        let b = &self.bays[k];
        let p = self.place;
        let obstacle = |min: Vec3, max: Vec3| {
            let (pose, half) = obstacle(min, max);
            (p * pose, half)
        };
        let center = p.transform_point3(Vec3::new((free.0 + free.1) * 0.5, b.y - b.sag * 0.85, (b.z0 + b.z1) * 0.5));
        let surface = Vec2::new((free.1 - free.0) * 0.5, (b.z1 - b.z0) * 0.5);
        let half = Vec2::new((surface.x - 0.03).max(0.02), surface.y * 0.85);
        let (lo, hi) =
            (Vec3::new(free.0 - 0.03, b.y + 0.002, b.z0 - 0.03), Vec3::new(free.1 + 0.03, b.y + b.clearance + 0.06, b.z1 + 0.03));
        let mut obstacles = vec![self.room.wall_box(0)];
        for (i, s) in self.solids.iter().enumerate() {
            if Some(i) != b.board && overlaps(&Aabb { min: s.min, max: s.max }, &Aabb { min: lo, max: hi }, 0.0) {
                obstacles.push(obstacle(s.min, s.max));
            }
        }
        obstacles.extend(kept.iter().map(|&(a, c)| obstacle(a, c)));
        Support {
            center,
            yaw: self.yaw + if self.from_back { PI } else { 0.0 },
            half,
            surface,
            clearance: b.clearance,
            obstacles,
            views: views(center.y, b.z1 - b.z0, b.clearance, surface.x, b.sides),
        }
    }

    fn swing_doors(&mut self, scene: &mut Scene, free: &mut (f32, f32), rng: &mut Rng) {
        let shut = (self.doors.len() == 2 && rng.chance(0.2)).then(|| rng.below(2));
        for (i, d) in self.doors.iter_mut().enumerate() {
            d.angle = if Some(i) == shut { rng.range(&(0.05..0.25)) } else { Door::draw_angle(rng) };
        }
        if let Some(i) = shut {
            let open = if self.doors[i].left { (free.0.max(0.03), free.1) } else { (free.0, free.1.min(-0.03)) };
            if open.1 - open.0 >= 0.2 {
                *free = open;
            } else {
                self.doors[i].angle = Door::draw_angle(rng);
            }
        }
        for d in &self.doors {
            let pose = self.place * d.pose_at(d.angle);
            for &i in &d.instances {
                scene.instance_mut(i).transform = pose;
            }
        }
    }

    fn blockers(&self, k: usize) -> Vec<Aabb> {
        let (b, place, e) = (&self.bays[k], self.place, self.extent);
        let world = |min: Vec3, max: Vec3| Aabb { min, max }.transform(&place);
        let mut out = self.furniture.clone();
        out.extend(
            self.solids.iter().enumerate().filter(|&(i, s)| Some(i) != b.board && s.role != Role::Back).map(|(_, s)| world(s.min, s.max)),
        );
        out.extend(self.doors.iter().flat_map(|d| d.strips_at(d.angle)).map(|b| b.transform(&place)));
        let bottom = b.y - b.thickness - b.sag - 0.002;
        if bottom > e.min.y {
            out.push(world(e.min, Vec3::new(e.max.x, bottom, e.max.z)));
        }
        let top = b.y - b.sag + b.clearance + 0.002;
        if !b.open_top && top < e.max.y {
            out.push(world(Vec3::new(e.min.x, top, e.min.z), e.max));
        }
        let cx = (b.x0 + b.x1) * 0.5;
        if b.x1 - b.x0 > 0.8 && b.z1 - b.z0 > 0.15 {
            let (y0, y1) = (b.y, b.y + b.clearance);
            let (z0, z1) = if self.from_back { (b.z0 + 0.12, b.z1) } else { (b.z0, b.z1 - 0.12) };
            out.push(world(Vec3::new(b.x0, y0, z0), Vec3::new(cx - 0.35, y1, z1)));
            out.push(world(Vec3::new(cx + 0.35, y0, z0), Vec3::new(b.x1, y1, z1)));
        }
        out
    }
}

impl Stage for Shelf {
    fn name(&self) -> &str {
        "shelf"
    }

    fn supports(&self) -> &[Support] {
        &self.supports
    }

    fn camera_space(&self) -> &CameraSpace {
        &self.space
    }

    fn bright_spots(&self) -> &[Vec3] {
        &self.room.bright
    }

    fn mounts(&self) -> &[Mount] {
        &self.mounts
    }

    fn randomize(&mut self, scene: &mut Scene, assets: &mut StageAssets, rng: &mut Rng) -> Result<Lighting> {
        self.room.randomize_light(scene, assets, rng)?;
        if let Some(led) = self.led {
            let on = rng.chance(0.7);
            let m = scene.material_mut(led);
            m.emission = color_temperature(rng.range(&(2700.0..5000.0)));
            m.emission_strength = if on { rng.log_range(&(8.0..80.0)) } else { 0.0 };
        }
        for &m in &self.worn {
            self.wear.apply(scene, m, rng)?;
        }

        let weights: Vec<f32> = self
            .bays
            .iter()
            .map(|b| {
                let reach = if (0.45..1.7).contains(&b.y) { 1.0 } else { 0.35 };
                if b.support { (b.x1 - b.x0) * (b.z1 - b.z0) * reach } else { 0.0 }
            })
            .collect();
        let k = rng.weighted_index(&weights);
        let b = self.bays[k].clone();
        self.from_back = self.two_sided && rng.chance(0.5);

        let keep = rng.chance(0.4);
        let left = rng.chance(0.5);
        let limit = if left { b.x0 + 0.35 * (b.x1 - b.x0) } else { b.x1 - 0.35 * (b.x1 - b.x0) };
        let mut free = (b.x0, b.x1);
        let mut kept = Vec::new();
        let mut shown = Vec::with_capacity(self.groups.len());
        for g in &self.groups {
            let show = if g.bay == k { keep && if left { g.max.x <= limit } else { g.min.x >= limit } } else { rng.chance(0.93) };
            if g.bay == k && show {
                kept.push((g.min, g.max));
                if left {
                    free.0 = free.0.max(g.max.x + 0.01);
                } else {
                    free.1 = free.1.min(g.min.x - 0.01);
                }
            }
            shown.push(show);
        }
        if free.1 - free.0 < 0.3 {
            free = (b.x0, b.x1);
            kept.clear();
            for (g, s) in self.groups.iter().zip(&mut shown) {
                *s &= g.bay != k;
            }
        }
        self.swing_doors(scene, &mut free, rng);
        for (g, &s) in self.groups.iter().zip(&shown) {
            for &i in &g.instances {
                scene.instance_mut(i).visible = s;
            }
        }
        let shown_mounts = self.groups.iter().zip(&shown).filter(|(_, s)| **s).flat_map(|(g, _)| g.mounts.iter().copied());
        self.mounts = shown_mounts.chain(self.room.mounts.iter().copied()).collect();
        self.supports = vec![self.support_on(k, free, &kept)];
        self.space.blockers = self.blockers(k);
        Ok(Lighting { exposure: None })
    }
}

fn free_place(room: &Room, extent: Aabb, open: bool, rng: &mut Rng) -> Option<(Affine3A, f32, Aabb)> {
    let behind = if open { 1.1 } else { 0.3 };
    let clear = Aabb {
        min: Vec3::new(extent.min.x - 0.3, 0.0, extent.min.z - behind),
        max: Vec3::new(extent.max.x + 0.3, extent.max.y, extent.max.z + 1.3),
    };
    let h = room.size * 0.5;
    (0..30).find_map(|_| {
        let yaw = rng.range(&(-0.4..0.4)) + if !open && rng.chance(0.3) { PI } else { 0.0 };
        let p = Vec3::new(rng.range(&(-h.x..h.x)), 0.0, rng.range(&(-h.z..h.z)));
        let place = Affine3A::from_rotation_translation(Quat::from_rotation_y(yaw), p);
        let zone = clear.transform(&place);
        let inside = zone.min.x >= -h.x && zone.max.x <= h.x && zone.min.z >= -h.z && zone.max.z <= h.z;
        inside.then_some((place, yaw, zone))
    })
}

fn views(y: f32, depth: f32, clearance: f32, half_width: f32, sides: bool) -> Views {
    let under = (clearance / (depth * 0.5 + 0.05)).atan();
    let hi = 0.8f32.min(under).min((1.95 - y).clamp(-1.0, 1.0).asin());
    let lo = (-0.2f32).max((0.35 - y).clamp(-1.0, 1.0).asin());
    let (lo, hi) = if hi - lo < 0.15 { ((lo + hi) * 0.5 - 0.075, (lo + hi) * 0.5 + 0.075) } else { (lo, hi) };
    let side = if sides { (half_width / (depth * 0.5)).atan().clamp(0.5, 1.05) } else { 1.05 };
    Views { azimuth: -side..side, elevation: lo..hi, distance: 0.5..1.5, target_jitter: 0.08 }
}

#[derive(Clone, Copy)]
struct Finish {
    mat: MaterialId,
    grain_u: bool,
    sags: bool,
}

fn wood(scene: &mut Scene, assets: &mut StageAssets, rng: &mut Rng) -> Result<Finish> {
    let &(name, grain_u) = rng.choose(WOODS);
    let mat = match assets.named_material(scene, &[name], rng)? {
        Some(m) => m,
        None => scene.add_material(Material::plastic(Vec3::new(0.45, 0.3, 0.18) * rng.range(&(0.3..1.3)), 0.5)),
    };
    Ok(Finish { mat, grain_u, sags: rng.chance(0.5) })
}

fn melamine(scene: &mut Scene, rng: &mut Rng) -> Finish {
    let c = *rng.choose(&[
        [0.88, 0.88, 0.86],
        [0.92, 0.9, 0.84],
        [0.86, 0.86, 0.86],
        [0.62, 0.62, 0.6],
        [0.12, 0.12, 0.12],
        [0.28, 0.28, 0.3],
        [0.78, 0.64, 0.46],
        [0.62, 0.45, 0.3],
    ]);
    let mat = scene.add_material(Material::plastic(linear(c), rng.range(&(0.3..0.6))));
    Finish { mat, grain_u: true, sags: true }
}

fn painted(scene: &mut Scene, rng: &mut Rng) -> Finish {
    let c = *rng.choose(&[
        [0.9, 0.89, 0.85],
        [0.75, 0.8, 0.82],
        [0.25, 0.32, 0.42],
        [0.45, 0.55, 0.45],
        [0.85, 0.8, 0.68],
        [0.35, 0.35, 0.35],
        [0.65, 0.3, 0.25],
    ]);
    let mat = scene.add_material(Material::plastic(linear(c), rng.range(&(0.45..0.8))));
    Finish { mat, grain_u: true, sags: rng.chance(0.5) }
}

fn longest(v: Vec3) -> usize {
    if v.x >= v.y && v.x >= v.z {
        0
    } else if v.y >= v.z {
        1
    } else {
        2
    }
}

fn uv_offset(rng: &mut Rng) -> Vec2 {
    Vec2::new(rng.f32(), rng.f32()) * 3.0
}

fn panel_box(min: Vec3, max: Vec3, along: usize, grain_u: bool, offset: Vec2) -> Mesh {
    let size = max - min;
    let mut m = Mesh::cuboid(size);
    for (p, (n, uv)) in m.positions.iter_mut().zip(m.normals.iter().zip(m.uvs.iter_mut())) {
        *p += (min + max) * 0.5;
        let face = longest(n.abs());
        let (a, b) = match face {
            0 => (2, 1),
            1 => (0, 2),
            _ => (0, 1),
        };
        let s = if along != face {
            along
        } else if size[a] >= size[b] {
            a
        } else {
            b
        };
        let t = if s == a { b } else { a };
        *uv = offset + if grain_u { Vec2::new(p[s], p[t]) } else { Vec2::new(p[t], p[s]) };
    }
    m
}

fn sagging_board(min: Vec3, max: Vec3, sag: f32, grain_u: bool, offset: Vec2) -> Mesh {
    if sag <= 0.0 {
        return panel_box(min, max, 0, grain_u, offset);
    }
    let mut b = MeshBuilder::new();
    let (cx, half) = ((min.x + max.x) * 0.5, (max.x - min.x) * 0.5);
    for k in 0..8 {
        let x0 = min.x + (max.x - min.x) * k as f32 / 8.0;
        let x1 = min.x + (max.x - min.x) * (k + 1) as f32 / 8.0;
        let mut piece = panel_box(Vec3::new(x0, min.y, min.z), Vec3::new(x1, max.y, max.z), 0, grain_u, offset);
        for p in &mut piece.positions {
            let t = (p.x - cx) / half;
            p.y -= sag * (1.0 - t * t);
        }
        b.add(&piece, Affine3A::IDENTITY);
    }
    b.build()
}

#[derive(Default)]
struct Unit {
    parts: Kit,
    solids: Vec<Solid>,
    bays: Vec<Bay>,
    doors: Vec<Door>,
    leds: Vec<(Vec3, f32)>,
    gap: f32,
}

impl Unit {
    fn solid(&mut self, role: Role, min: Vec3, max: Vec3, m: MaterialId, mesh: &Mesh) -> usize {
        self.parts.of(m).add(mesh, Affine3A::IDENTITY);
        self.solids.push(Solid { role, min, max });
        self.solids.len() - 1
    }

    fn panel(&mut self, role: Role, min: Vec3, max: Vec3, f: Finish, rng: &mut Rng) -> usize {
        let mesh = panel_box(min, max, longest(max - min), f.grain_u, uv_offset(rng));
        self.solid(role, min, max, f.mat, &mesh)
    }

    fn board(&mut self, min: Vec3, max: Vec3, sag: f32, f: Finish, rng: &mut Rng) -> usize {
        let mesh = sagging_board(min, max, sag, f.grain_u, uv_offset(rng));
        self.solid(Role::Board, min, max, f.mat, &mesh)
    }

    fn block(&mut self, role: Role, min: Vec3, max: Vec3, m: MaterialId) -> usize {
        self.solid(role, min, max, m, &mesh::world_box(min, max))
    }

    fn led(&mut self, x0: f32, x1: f32, y: f32, z: f32, housing: MaterialId) {
        self.block(Role::Other, Vec3::new(x0 + 0.02, y - 0.008, z - 0.008), Vec3::new(x1 - 0.02, y, z + 0.008), housing);
        self.leds.push((Vec3::new((x0 + x1) * 0.5, y - 0.0085, z), x1 - x0 - 0.05));
    }

    fn add_leds(&self, scene: &mut Scene, place: Affine3A) -> Result<Option<MaterialId>> {
        if self.leds.is_empty() {
            return Ok(None);
        }
        let mut lit = MeshBuilder::new();
        for &(c, len) in &self.leds {
            let pose = Affine3A::from_translation(c) * Affine3A::from_scale(Vec3::new(len, 1.0, 0.01)) * Affine3A::from_rotation_x(PI);
            lit.add(&Mesh::plane(1.0, 1.0), pose);
        }
        let glow = scene.add_material(Material::emissive(Vec3::ONE, 0.0));
        let id = scene.add_mesh(lit.build())?;
        let i = scene.add_instance(id, glow, place);
        scene.instance_mut(i).name = "led strips".into();
        Ok(Some(glow))
    }

    fn pin_holes(&mut self, x: f32, y: (f32, f32), zs: [f32; 2], dark: MaterialId) {
        let hole = Mesh::cylinder(0.0025, 0.0012, 8);
        let turn = Affine3A::from_rotation_z(FRAC_PI_2);
        let mut y0 = y.0;
        while y0 < y.1 {
            for z in zs {
                self.parts.of(dark).add(&hole, at(Vec3::new(x, y0, z)) * turn);
            }
            y0 += 0.032;
        }
    }

    fn pins(&mut self, x: f32, dir: f32, y: f32, zs: [f32; 2], metal: MaterialId) {
        let pin = Mesh::cylinder(0.0025, 0.012, 8);
        let turn = Affine3A::from_rotation_z(FRAC_PI_2);
        for z in zs {
            self.parts.of(metal).add(&pin, at(Vec3::new(x + dir * 0.006, y - 0.0026, z)) * turn);
        }
    }
}

struct Carcass {
    width: f32,
    depth: f32,
    t: f32,
    top_t: f32,
    base: f32,
    kick: f32,
    spacing: Vec<f32>,
    back: Option<(f32, Finish)>,
    adjustable: bool,
    divided: bool,
    closed: usize,
    leds: bool,
    chips: Option<MaterialId>,
    theme: &'static [(Item, f32)],
}

impl Carcass {
    fn height(&self) -> f32 {
        self.base + self.kick + self.t + self.spacing.iter().sum::<f32>() + self.t * (self.spacing.len() as f32 - 1.0) + self.top_t
    }
}

fn carcass(u: &mut Unit, c: &Carcass, f: Finish, dark: MaterialId, metal: MaterialId, rng: &mut Rng) -> f32 {
    let (w, d, t) = (c.width, c.depth, c.t);
    let h = c.height();
    let (xl, xr) = (-w * 0.5, w * 0.5);
    let below_top = h - c.top_t;
    u.panel(Role::Upright, Vec3::new(xl, c.base, 0.0), Vec3::new(xl + t, below_top, d), f, rng);
    u.panel(Role::Upright, Vec3::new(xr - t, c.base, 0.0), Vec3::new(xr, below_top, d), f, rng);
    let over = if rng.chance(0.35) { rng.range(&(0.005..0.02)) } else { 0.0 };
    u.panel(Role::Other, Vec3::new(xl - over, below_top, 0.0), Vec3::new(xr + over, h, d + over), f, rng);
    let bt = c.back.map_or(0.0, |b| b.0);
    let zb = if bt > 0.0 { bt + 0.001 } else { 0.0 };
    if let Some((bt, bf)) = c.back {
        u.panel(Role::Back, Vec3::new(xl + t, c.base, 0.0), Vec3::new(xr - t, below_top, bt), bf, rng);
    }
    let yb = c.base + c.kick;
    let bottom = u.panel(Role::Board, Vec3::new(xl + t, yb, zb), Vec3::new(xr - t, yb + t, d), f, rng);
    if c.kick > 0.0 {
        u.panel(Role::Other, Vec3::new(xl + t, c.base, d - 0.02 - t), Vec3::new(xr - t, yb, d - 0.02), f, rng);
    }
    let bays: Vec<(f32, f32)> = if c.divided {
        u.panel(Role::Upright, Vec3::new(-t * 0.5, yb + t, zb), Vec3::new(t * 0.5, below_top, d), f, rng);
        vec![(xl + t, -t * 0.5), (t * 0.5, xr - t)]
    } else {
        vec![(xl + t, xr - t)]
    };
    let gap = if c.adjustable { 0.001 } else { 0.0 };
    let setback = if c.adjustable { rng.range(&(0.0..0.015)) } else { 0.0 };
    let holes = [zb + 0.035, d - 0.035];
    if c.adjustable {
        let ys = (yb + t + 0.07, below_top - 0.07);
        u.pin_holes(xl + t, ys, holes, dark);
        u.pin_holes(xr - t, ys, holes, dark);
        if c.divided {
            u.pin_holes(-t * 0.5, ys, holes, dark);
            u.pin_holes(t * 0.5, ys, holes, dark);
        }
    }
    let housing = metal;
    let mut below: Vec<(usize, f32, f32)> = vec![(bottom, 0.0, d); bays.len()];
    let mut floor = yb + t;
    for (j, &s) in c.spacing.iter().enumerate() {
        let ceiling = floor + s;
        let last = j + 1 == c.spacing.len();
        let behind_doors = j < c.closed;
        let mut next = Vec::new();
        for (bi, &(x0, x1)) in bays.iter().enumerate() {
            let (board, sag_below, front) = below[bi];
            let (sag_above, above, above_front) = if last {
                (0.0, usize::MAX, d)
            } else {
                let span = x1 - x0;
                let sag = if c.adjustable && f.sags && span > 0.7 && rng.chance(0.6) {
                    rng.range(&(0.002..0.007)) * (span / 1.0).powi(2).min(1.0)
                } else {
                    0.0
                };
                let z1 = d - setback;
                let idx = u.board(Vec3::new(x0 + gap, ceiling, zb + 0.002), Vec3::new(x1 - gap, ceiling + t, z1), sag, f, rng);
                if c.adjustable {
                    u.pins(x0, 1.0, ceiling, holes, metal);
                    u.pins(x1, -1.0, ceiling, holes, metal);
                }
                if let Some(chip) = c.chips.filter(|_| rng.chance(0.3)) {
                    for _ in 0..rng.count(&(1..3)) {
                        let x = rng.range(&(x0 + 0.05..x1 - 0.05));
                        let k = (x - (x0 + x1) * 0.5) / ((x1 - x0) * 0.5);
                        let size = Vec3::new(rng.range(&(0.008..0.05)), t * rng.range(&(0.3..0.7)), 0.0008);
                        let y = ceiling + t * rng.range(&(0.3..0.7)) - sag * (1.0 - k * k);
                        u.parts.of(chip).add(&Mesh::cuboid(size), at(Vec3::new(x, y, z1 + 0.0003)));
                    }
                }
                (sag, idx, z1)
            };
            let mut clearance = s + sag_below - sag_above;
            if c.leds && !behind_doors && sag_above == 0.0 {
                u.led(x0, x1, ceiling, above_front - 0.03, housing);
                clearance -= 0.009;
            }
            u.bays.push(Bay {
                x0: x0 + gap,
                x1: x1 - gap,
                z0: zb + 0.002,
                z1: front,
                y: floor,
                thickness: t,
                sag: sag_below,
                clearance,
                open_top: false,
                board: Some(board),
                sides: true,
                support: !behind_doors,
                theme: c.theme,
            });
            next.push((above, sag_above, above_front));
        }
        below = next;
        floor = ceiling + t;
    }
    h
}

fn closed_doors(u: &mut Unit, x: (f32, f32), y: (f32, f32), z: f32, f: Finish, knob: MaterialId, rng: &mut Rng) {
    let leaves = ((x.1 - x.0) / 0.6).ceil().max(1.0) as usize;
    let lw = (x.1 - x.0) / leaves as f32;
    let knob_mesh = Mesh::uv_sphere(0.014, 12, 8);
    for i in 0..leaves {
        let (a, b) = (x.0 + lw * i as f32 + 0.0015, x.0 + lw * (i + 1) as f32 - 0.0015);
        u.panel(Role::Other, Vec3::new(a, y.0, z), Vec3::new(b, y.1, z + 0.018), f, rng);
        let kx = if i % 2 == 0 && i + 1 < leaves || leaves == 1 { b - 0.04 } else { a + 0.04 };
        let ky = if y.1 < 1.2 { y.1 - 0.06 } else { y.0 + 0.06 };
        u.parts.of(knob).add(&knob_mesh, at(Vec3::new(kx, ky, z + 0.03)));
    }
}

#[allow(clippy::too_many_arguments)]
fn door(u: &mut Unit, hinge: Vec3, width: f32, y: (f32, f32), left: bool, f: Finish, pull: MaterialId, rng: &mut Rng) {
    let th = 0.018;
    let dir = if left { 1.0 } else { -1.0 };
    let mut kit = Kit::new();
    let (a, b) =
        if left { (Vec3::new(0.0, y.0, 0.0), Vec3::new(width, y.1, th)) } else { (Vec3::new(-width, y.0, 0.0), Vec3::new(0.0, y.1, th)) };
    let mut door = MeshBuilder::new();
    door.add(&panel_box(a, b, 1, f.grain_u, uv_offset(rng)), Affine3A::IDENTITY);
    if rng.chance(0.5) {
        let r = rng.range(&(0.05..0.08));
        let (x0, x1) = (a.x, b.x);
        for (min, max) in [
            (Vec3::new(x0, y.0, th), Vec3::new(x0 + r, y.1, th + 0.006)),
            (Vec3::new(x1 - r, y.0, th), Vec3::new(x1, y.1, th + 0.006)),
            (Vec3::new(x0 + r, y.0, th), Vec3::new(x1 - r, y.0 + r, th + 0.006)),
            (Vec3::new(x0 + r, y.1 - r, th), Vec3::new(x1 - r, y.1, th + 0.006)),
        ] {
            door.add(&panel_box(min, max, longest(max - min), f.grain_u, uv_offset(rng)), Affine3A::IDENTITY);
        }
    }
    kit.of(f.mat).add(&door.build(), Affine3A::IDENTITY);
    let hx = dir * (width - 0.045);
    let len = rng.range(&(0.1..0.3)).min((y.1 - y.0) * 0.4);
    let ym = if y.0 > 1.0 { y.0 + 0.1 + len * 0.5 } else { y.0 + (y.1 - y.0) * rng.range(&(0.4..0.55)) };
    let z = th + 0.006;
    let bar = tube(
        &[
            Vec3::new(hx, ym - len * 0.5, z - 0.004),
            Vec3::new(hx, ym - len * 0.5, z + 0.03),
            Vec3::new(hx, ym + len * 0.5, z + 0.03),
            Vec3::new(hx, ym + len * 0.5, z - 0.004),
        ],
        0.0055,
        10,
        false,
    );
    kit.of(pull).add(&bar, Affine3A::IDENTITY);
    let leaf = (a, b + Vec3::new(0.0, 0.0, 0.04));
    u.doors.push(Door { kit, hinge, leaf, left, instances: Vec::new(), angle: 0.0 });
}

fn chipped(scene: &mut Scene, f: Finish, rng: &mut Rng) -> Option<MaterialId> {
    (f.sags && rng.chance(0.5)).then(|| scene.add_material(Material::plastic(linear([0.62, 0.48, 0.32]), 0.9)))
}

fn dark_material(scene: &mut Scene) -> MaterialId {
    scene.add_material(Material::plastic(Vec3::splat(0.02), 0.8))
}

fn hardware_metal(scene: &mut Scene, rng: &mut Rng) -> MaterialId {
    let c = *rng.choose(&[[0.75, 0.75, 0.75], [0.8, 0.65, 0.4], [0.3, 0.3, 0.3], [0.6, 0.6, 0.62]]);
    scene.add_material(Material::metal(linear(c), rng.range(&(0.2..0.45))))
}

fn bookcase(u: &mut Unit, scene: &mut Scene, assets: &mut StageAssets, room: &Room, rng: &mut Rng) -> Result<Vec<MaterialId>> {
    let f = match rng.f32() {
        x if x < 0.5 => wood(scene, assets, rng)?,
        x if x < 0.85 => melamine(scene, rng),
        _ => painted(scene, rng),
    };
    let width = rng.range(&(0.6..1.8));
    let t = rng.range(&(0.016..0.026));
    let legs = rng.chance(0.2);
    let back = match rng.f32() {
        x if x < 0.15 => None,
        x if x < 0.6 => {
            let c = *rng.choose(&[[0.45, 0.32, 0.2], [0.88, 0.87, 0.84], [0.3, 0.22, 0.15]]);
            let mat = scene.add_material(Material::plastic(linear(c), 0.8));
            Some((0.004, Finish { mat, grain_u: true, sags: false }))
        }
        _ => Some((rng.range(&(0.008..0.012)), f)),
    };
    let even = rng.chance(0.5);
    let s0 = rng.range(&(0.25..0.42));
    let mut spacing: Vec<f32> = (0..rng.count(&(2..7))).map(|_| if even { s0 } else { rng.range(&(0.25..0.45)) }).collect();
    if !even && rng.chance(0.6) {
        spacing.sort_by(|a, b| b.total_cmp(a));
    }
    let mut c = Carcass {
        width,
        depth: rng.range(&(0.25..0.4)),
        t,
        top_t: t * rng.range(&(1.0..1.6)),
        base: if legs { rng.range(&(0.08..0.15)) } else { 0.0 },
        kick: if !legs && rng.chance(0.7) { rng.range(&(0.05..0.1)) } else { 0.0 },
        spacing,
        back,
        adjustable: rng.chance(0.6),
        divided: width > 1.1 && rng.chance(0.45),
        closed: 0,
        leds: rng.chance(0.2),
        chips: chipped(scene, f, rng),
        theme: BOOKCASE,
    };
    let max_h = (room.size.y - 0.25).min(2.2);
    while c.spacing.len() > 2 && c.height() > max_h {
        c.spacing.pop();
    }
    if c.spacing.len() >= 4 && rng.chance(0.25) {
        c.closed = 1 + rng.below(2);
    }
    let dark = dark_material(scene);
    let metal = hardware_metal(scene, rng);
    let h = carcass(u, &c, f, dark, metal, rng);
    if c.closed > 0 {
        let top: f32 = c.base + c.kick + c.t * (c.closed as f32 + 0.5) + c.spacing[..c.closed].iter().sum::<f32>();
        closed_doors(u, (-width * 0.5 + 0.002, width * 0.5 - 0.002), (c.base + c.kick * 0.3, top), c.depth, f, metal, rng);
    }
    if legs {
        let foot = lathe(&[Vec2::new(0.0, 0.0), Vec2::new(0.013, 0.0), Vec2::new(0.02, c.base), Vec2::new(0.0, c.base)], 16);
        for (x, z) in [(-1.0, 0.0), (1.0, 0.0), (-1.0, 1.0), (1.0, 1.0)] {
            let p = Vec3::new(x * (width * 0.5 - 0.04), 0.0, 0.04 + z * (c.depth - 0.08));
            u.parts.of(f.mat).add(&foot, Affine3A::from_translation(p));
            u.solids.push(Solid { role: Role::Other, min: p - Vec3::new(0.02, 0.0, 0.02), max: p + Vec3::new(0.02, c.base, 0.02) });
        }
    }
    top_bay(u, room, -width * 0.5 + 0.01, width * 0.5 - 0.01, (0.01, c.depth - 0.01), h);
    u.gap = rng.range(&(0.014..0.03));
    Ok(vec![f.mat])
}

fn top_bay(u: &mut Unit, room: &Room, x0: f32, x1: f32, z: (f32, f32), h: f32) {
    if h < 1.9 && room.size.y - h > 0.6 {
        u.bays.push(Bay {
            x0,
            x1,
            z0: z.0,
            z1: z.1,
            y: h,
            thickness: 0.02,
            sag: 0.0,
            clearance: (room.size.y - h - 0.35).min(0.45),
            open_top: true,
            board: None,
            sides: false,
            support: false,
            theme: ON_TOP,
        });
    }
}

fn wire_shelving(u: &mut Unit, scene: &mut Scene, room: &Room, rng: &mut Rng) -> Vec<MaterialId> {
    let (w, d) = (rng.range(&(0.6..1.5)), *rng.choose(&[0.35, 0.36, 0.45, 0.46, 0.5]));
    let finish = rng.f32();
    let wire = if finish < 0.5 {
        Material::metal(Vec3::splat(0.85), rng.range(&(0.08..0.22)))
    } else if finish < 0.75 {
        Material::plastic(Vec3::splat(0.025), rng.range(&(0.3..0.5)))
    } else if finish < 0.85 {
        Material::plastic(Vec3::splat(0.8), rng.range(&(0.3..0.5)))
    } else {
        brushed(Vec3::new(0.62, 0.62, 0.64), rng.range(&(0.3..0.45)), Grain::U)
    };
    let wire = scene.add_material(wire);
    let rubber = scene.add_material(Material::plastic(Vec3::splat(0.03), 0.6));
    let rp = 0.0127;
    let n = rng.count(&(3..6)) as usize;
    let mut ys = vec![rng.range(&(0.13..0.25))];
    let ceiling = (room.size.y - 0.4).min(1.9);
    while ys.len() < n {
        let y = ys[ys.len() - 1] + rng.range(&(0.28..0.45));
        if y > ceiling - 0.05 {
            break;
        }
        ys.push(y);
    }
    let h = (ys[ys.len() - 1] + rng.range(&(0.02..0.25))).min(ceiling + 0.1);
    let liner = rng.chance(0.25).then(|| {
        let c = *rng.choose(&[[0.9, 0.9, 0.88], [0.1, 0.1, 0.1], [0.7, 0.72, 0.75]]);
        scene.add_material(Material::plastic(linear(c), rng.range(&(0.3..0.6))))
    });
    let posts = [(-1.0, 0.0), (1.0, 0.0), (-1.0, 1.0), (1.0, 1.0)].map(|(sx, sz)| Vec2::new(sx * (w * 0.5 - rp), rp + sz * (d - 2.0 * rp)));
    let mut geo = MeshBuilder::new();
    for p in posts {
        geo.tube(&[Vec3::new(p.x, 0.012, p.y), Vec3::new(p.x, h, p.y)], rp, 16, false);
        geo.add(&Mesh::cylinder(rp * 0.6, 0.006, 12), at(Vec3::new(p.x, h + 0.003, p.y)));
        u.parts.of(rubber).add(&Mesh::cylinder(rp * 0.9, 0.012, 12), at(Vec3::new(p.x, 0.006, p.y)));
        u.solids.push(Solid { role: Role::Upright, min: Vec3::new(p.x - rp, 0.0, p.y - rp), max: Vec3::new(p.x + rp, h, p.y + rp) });
    }
    let (x0, x1) = (-w * 0.5 + 2.0 * rp, w * 0.5 - 2.0 * rp);
    let pitch = rng.range(&(0.022..0.03));
    let rw = 0.0018;
    let mut decks = Vec::new();
    for &y in &ys {
        let count = ((x1 - x0) / pitch).floor() as usize;
        for k in 0..=count {
            let x = x0 + (x1 - x0) * k as f32 / count as f32;
            geo.tube(&[Vec3::new(x, y - rw, 0.005), Vec3::new(x, y - rw, d - 0.005)], rw, 6, false);
        }
        for k in 1..4 {
            let z = d * k as f32 / 4.0;
            geo.tube(&[Vec3::new(x0, y - 2.0 * rw - 0.0015, z), Vec3::new(x1, y - 2.0 * rw - 0.0015, z)], 0.0015, 6, false);
        }
        for z in [0.005, d - 0.005] {
            geo.tube(&[Vec3::new(x0, y - 0.003, z), Vec3::new(x1, y - 0.003, z)], 0.003, 8, false);
            geo.tube(&[Vec3::new(x0, y - 0.028, z), Vec3::new(x1, y - 0.028, z)], 0.0025, 8, false);
            let zig: Vec<Vec3> = (0..=((x1 - x0) / 0.05) as usize)
                .map(|k| Vec3::new((x0 + k as f32 * 0.05).min(x1), if k % 2 == 0 { y - 0.005 } else { y - 0.026 }, z))
                .collect();
            geo.tube(&zig, 0.002, 6, false);
        }
        for x in [x0, x1] {
            geo.tube(&[Vec3::new(x, y - 0.003, 0.005), Vec3::new(x, y - 0.003, d - 0.005)], 0.003, 8, false);
        }
        let collar = lathe(
            &[
                Vec2::new(rp + 0.0005, y - 0.04),
                Vec2::new(rp + 0.006, y - 0.04),
                Vec2::new(rp + 0.004, y),
                Vec2::new(rp + 0.0005, y),
                Vec2::new(rp + 0.0005, y - 0.04),
            ],
            16,
        );
        for p in posts {
            geo.add(&collar, at(Vec3::new(p.x, 0.0, p.y)));
        }
        let top = match liner {
            Some(m) => {
                u.block(Role::Other, Vec3::new(x0, y, 0.004), Vec3::new(x1, y + 0.002, d - 0.004), m);
                y + 0.002
            }
            None => y,
        };
        let board = u.solids.len();
        u.solids.push(Solid { role: Role::Board, min: Vec3::new(x0 + 0.001, y - 0.03, 0.0), max: Vec3::new(x1 - 0.001, y, d) });
        decks.push((board, top));
    }
    u.parts.of(wire).add(&geo.build(), Affine3A::IDENTITY);
    for (k, &(board, top)) in decks.iter().enumerate() {
        let above = decks.get(k + 1).map(|&(_, t)| t);
        let clearance = match above {
            Some(t) => t - 0.032 - top,
            None => (room.size.y - top - 0.35).min(0.5),
        };
        u.bays.push(Bay {
            x0: x0 + 0.004,
            x1: x1 - 0.004,
            z0: 0.004,
            z1: d - 0.004,
            y: top,
            thickness: 0.03,
            sag: 0.0,
            clearance,
            open_top: above.is_none(),
            board: Some(board),
            sides: false,
            support: above.is_some() || top < 1.6,
            theme: WIRE,
        });
    }
    u.gap = rng.range(&(0.02..0.08));
    vec![wire]
}

fn utility_shelving(u: &mut Unit, scene: &mut Scene, room: &Room, print: MaterialId, rng: &mut Rng) -> Result<Vec<MaterialId>> {
    let (w, d) = (rng.range(&(0.9..1.8)), rng.range(&(0.3..0.5)));
    let paint = rng.f32();
    let steel = if paint < 0.08 {
        brushed(Vec3::splat(0.66), rng.range(&(0.25..0.4)), Grain::U)
    } else if paint < 0.2 {
        let tex = scene.add_texture(spangle_texture(rng.next_u64() as u32))?;
        let mut m = Material::metal(Vec3::splat(0.75), rng.range(&(0.3..0.45)));
        (m.base_color_texture, m.uv_scale) = (Some(tex), Vec2::splat(1.0 / 0.3));
        m
    } else {
        let c = *rng.choose(&[
            [0.45, 0.46, 0.47],
            [0.3, 0.31, 0.33],
            [0.15, 0.3, 0.6],
            [0.85, 0.4, 0.1],
            [0.08, 0.08, 0.08],
            [0.2, 0.38, 0.22],
            [0.82, 0.82, 0.8],
        ]);
        Material::plastic(linear(c), rng.range(&(0.35..0.6))).clearcoat(0.3, 0.3)
    };
    let steel = scene.add_material(steel);
    let deck_kind = rng.f32();
    let (deck, dt) = if deck_kind < 0.55 {
        let tex = scene.add_texture(chipboard_texture(rng.next_u64() as u32))?;
        let m = Material { base_color_texture: Some(tex), uv_scale: Vec2::splat(1.0 / 0.25), ..Material::plastic(Vec3::ONE, 0.85) };
        (Finish { mat: scene.add_material(m), grain_u: true, sags: true }, 0.016)
    } else if deck_kind < 0.7 {
        (painted(scene, rng), 0.018)
    } else {
        (Finish { mat: steel, grain_u: true, sags: false }, 0.012)
    };
    let dark = dark_material(scene);
    let (a, th) = (rng.range(&(0.032..0.042)), 0.002);
    let n = rng.count(&(4..6)) as usize;
    let mut ys = vec![rng.range(&(0.06..0.15))];
    let ceiling = (room.size.y - 0.35).min(1.95);
    while ys.len() < n {
        let y = ys[ys.len() - 1] + rng.range(&(0.3..0.45));
        if y > ceiling - 0.02 {
            break;
        }
        ys.push(y);
    }
    let h = ys[ys.len() - 1] + rng.range(&(0.0..0.04));
    let (xl, xr) = (-w * 0.5, w * 0.5);
    let slot = Mesh::cuboid(Vec3::new(0.006, 0.014, 0.001));
    let slot_side = Mesh::cuboid(Vec3::new(0.001, 0.014, 0.006));
    for (sx, back) in [(-1.0f32, false), (1.0, false), (-1.0, true), (1.0, true)] {
        let x = if sx < 0.0 { xl } else { xr - a };
        let (z0, z1) = if back { (0.0, a) } else { (d - a, d) };
        let fz = if back { (0.0, th) } else { (d - th, d) };
        let fx = if sx < 0.0 { (xl, xl + th) } else { (xr - th, xr) };
        u.block(Role::Upright, Vec3::new(x, 0.0, fz.0), Vec3::new(x + a, h, fz.1), steel);
        u.block(Role::Upright, Vec3::new(fx.0, 0.0, z0), Vec3::new(fx.1, h, z1), steel);
        let mut y = 0.05;
        while y < h - 0.03 {
            let face_z = if back { -0.0004 } else { d + 0.0004 };
            u.parts.of(dark).add(&slot, at(Vec3::new(x + a * 0.5, y, face_z)));
            let face_x = if sx < 0.0 { xl - 0.0004 } else { xr + 0.0004 };
            u.parts.of(dark).add(&slot_side, at(Vec3::new(face_x, y, (z0 + z1) * 0.5)));
            y += 0.04;
        }
        u.parts.of(dark).add(&Mesh::cuboid(Vec3::new(a + 0.006, 0.004, a + 0.006)), at(Vec3::new(x + a * 0.5, 0.002, (z0 + z1) * 0.5)));
    }
    let bh = rng.range(&(0.035..0.05));
    let mut levels = Vec::new();
    let mut tags = Vec::new();
    for &y in &ys {
        u.block(Role::Other, Vec3::new(xl + th, y - bh, d - th - 0.004), Vec3::new(xr - th, y, d - th), steel);
        tags.push(y - bh * 0.5);
        u.block(Role::Other, Vec3::new(xl + th, y - bh, th), Vec3::new(xr - th, y, th + 0.004), steel);
        if rng.chance(0.5) {
            u.block(Role::Other, Vec3::new(xl + th, y - 0.03, th + 0.004), Vec3::new(xl + th + 0.004, y, d - th - 0.004), steel);
            u.block(Role::Other, Vec3::new(xr - th - 0.004, y - 0.03, th + 0.004), Vec3::new(xr - th, y, d - th - 0.004), steel);
        }
        let (min, max) = (Vec3::new(xl + th + 0.005, y - dt, th + 0.0045), Vec3::new(xr - th - 0.005, y, d - th - 0.0045));
        let sag = if deck.sags && w > 1.2 && rng.chance(0.5) { rng.range(&(0.002..0.006)) } else { 0.0 };
        levels.push((u.board(min, max, sag, deck, rng), min, max, sag));
    }
    for (k, &(board, min, max, sag)) in levels.iter().enumerate() {
        let above = levels.get(k + 1);
        let clearance = match above {
            Some(&(_, _, amax, asag)) => amax.y - bh - asag - max.y + sag,
            None => (room.size.y - max.y - 0.35).min(0.5),
        };
        u.bays.push(Bay {
            x0: min.x + 0.002,
            x1: max.x - 0.002,
            z0: min.z,
            z1: max.z,
            y: max.y,
            thickness: dt,
            sag,
            clearance,
            open_top: above.is_none(),
            board: Some(board),
            sides: false,
            support: above.is_some() || max.y < 1.6,
            theme: UTILITY,
        });
    }
    for y in tags {
        for _ in 0..rng.count(&(0..3)) {
            let x = rng.range(&(xl + 0.1..xr - 0.1));
            u.parts.of(print).add(&atlas_box(Vec3::new(0.07, bh * 0.6, 0.0006), LABEL.front()), at(Vec3::new(x, y, d + 0.0003)));
        }
    }
    u.gap = rng.range(&(0.02..0.07));
    Ok(vec![steel, deck.mat])
}

fn pantry(u: &mut Unit, scene: &mut Scene, assets: &mut StageAssets, room: &Room, rng: &mut Rng) -> Result<Vec<MaterialId>> {
    let f = match rng.f32() {
        x if x < 0.55 => {
            let mat = scene.add_material(Material::plastic(linear([0.9, 0.9, 0.88]), rng.range(&(0.3..0.5))));
            Finish { mat, grain_u: true, sags: true }
        }
        x if x < 0.8 => wood(scene, assets, rng)?,
        _ => painted(scene, rng),
    };
    let inside = if rng.chance(0.7) {
        let mat = scene.add_material(Material::plastic(linear([0.88, 0.88, 0.86]), 0.45));
        Finish { mat, grain_u: true, sags: true }
    } else {
        f
    };
    let dark = dark_material(scene);
    let metal = hardware_metal(scene, rng);
    let back = Some((0.008, inside));
    let wall_cabinet = rng.chance(0.35);
    let mut worn = vec![f.mat];
    let (width, depth, base, h) = if wall_cabinet {
        let width = rng.range(&(0.5..1.0));
        let depth = rng.range(&(0.3..0.36));
        let base = 0.9 + rng.range(&(0.48..0.6));
        let n = if rng.chance(0.6) { 2 } else { 1 };
        let total = rng.range(&(0.6..0.8)).min(room.size.y - 0.2 - base);
        let s = (total - 0.036 - 0.018 * (n as f32 - 1.0)) / n as f32;
        let c = Carcass {
            width,
            depth,
            t: 0.018,
            top_t: 0.018,
            base,
            kick: 0.0,
            spacing: vec![s; n],
            back,
            adjustable: true,
            divided: false,
            closed: 0,
            leds: false,
            chips: chipped(scene, inside, rng),
            theme: KITCHEN,
        };
        let h = carcass(u, &c, inside, dark, metal, rng);
        let wb = width + rng.range(&(0.0..0.9));
        let shift = rng.range(&(-0.5..0.5)) * (wb - width);
        let (b0, b1) = (shift - wb * 0.5, shift + wb * 0.5);
        u.block(Role::Other, Vec3::new(b0, 0.0, 0.0), Vec3::new(b1, 0.1, 0.52), dark);
        u.panel(Role::Other, Vec3::new(b0, 0.1, 0.0), Vec3::new(b1, 0.87, 0.565), f, rng);
        closed_doors(u, (b0 + 0.002, b1 - 0.002), (0.105, 0.865), 0.565, f, metal, rng);
        let counter = match assets.named_material(scene, COUNTERS, rng)? {
            Some(m) => m,
            None => scene.add_material(Material::plastic(linear([0.5, 0.48, 0.45]) * rng.range(&(0.3..1.5)), 0.4)),
        };
        worn.push(counter);
        let top = u.block(Role::Other, Vec3::new(b0, 0.87, 0.0), Vec3::new(b1, 0.9, 0.62), counter);
        u.bays.push(Bay {
            x0: b0 + 0.02,
            x1: b1 - 0.02,
            z0: 0.02,
            z1: 0.58,
            y: 0.9,
            thickness: 0.03,
            sag: 0.0,
            clearance: base - 0.95,
            open_top: false,
            board: Some(top),
            sides: false,
            support: false,
            theme: COUNTER,
        });
        u.gap = 0.0;
        (width, depth, base, h)
    } else {
        let width = rng.range(&(0.5..1.2));
        let depth = rng.range(&(0.35..0.55));
        let kick = rng.range(&(0.08..0.12));
        let target = rng.range(&(1.95..2.3)).min(room.size.y - 0.15);
        let s0 = rng.range(&(0.25..0.4));
        let mut c = Carcass {
            width,
            depth,
            t: 0.018,
            top_t: 0.018,
            base: 0.0,
            kick,
            spacing: Vec::new(),
            back,
            adjustable: true,
            divided: false,
            closed: 0,
            leds: rng.chance(0.3),
            chips: chipped(scene, inside, rng),
            theme: PANTRY,
        };
        while c.height() + s0 + 0.018 < target || c.spacing.len() < 2 {
            c.spacing.push(s0 * rng.range(&(0.9..1.1)));
        }
        let rest = target - c.height();
        if let Some(s) = c.spacing.last_mut() {
            *s = (*s + rest).max(0.2);
        }
        let h = carcass(u, &c, inside, dark, metal, rng);
        u.gap = 0.015;
        (width, depth, kick, h)
    };
    let leaves = if width > 0.62 { 2 } else { 1 };
    let lw = width / leaves as f32 - 0.002;
    let y = (base + 0.002, h - 0.002);
    let left_only = rng.chance(0.5);
    for i in 0..leaves {
        let left = if leaves == 2 { i == 0 } else { left_only };
        let hinge = Vec3::new(if left { -width * 0.5 } else { width * 0.5 }, 0.0, depth);
        door(u, hinge, lw, y, left, f, metal, rng);
    }
    Ok(worn)
}

fn wall_shelves(u: &mut Unit, scene: &mut Scene, assets: &mut StageAssets, room: &Room, rng: &mut Rng) -> Result<Vec<MaterialId>> {
    #[derive(Clone, Copy, PartialEq)]
    enum Mount {
        Brackets,
        Rails,
        Corbels,
        Floating,
    }
    let mount = rng.weighted(&[(Mount::Brackets, 0.4), (Mount::Rails, 0.3), (Mount::Corbels, 0.15), (Mount::Floating, 0.15)]);
    let f = if rng.chance(0.65) {
        wood(scene, assets, rng)?
    } else if rng.chance(0.5) {
        melamine(scene, rng)
    } else {
        painted(scene, rng)
    };
    let w = rng.range(&(0.6..1.6));
    let d = rng.range(&(0.25..0.35));
    let t = if mount == Mount::Floating { rng.range(&(0.035..0.05)) } else { rng.range(&(0.018..0.035)) };
    let metal = {
        let c = *rng.choose(&[[0.05, 0.05, 0.05], [0.85, 0.85, 0.83], [0.55, 0.55, 0.56], [0.75, 0.6, 0.35]]);
        scene.add_material(Material::plastic(linear(c), 0.4).clearcoat(0.2, 0.3))
    };
    let dark = dark_material(scene);
    let n = rng.weighted(&[(1usize, 0.15), (2, 0.35), (3, 0.35), (4, 0.15)]);
    let top_limit = (room.size.y - 0.45).min(2.05);
    let spacing = rng.range(&(0.28..0.45));
    let mut ys = vec![rng.range(&(0.75..1.3))];
    while ys.len() < n && ys[ys.len() - 1] + spacing + t <= top_limit {
        ys.push(ys[ys.len() - 1] + spacing + t);
    }
    let rail_d = 0.014;
    let z0 = if mount == Mount::Rails { rail_d + 0.002 } else { 0.0 };
    let xs: Vec<f32> = {
        let k = if w > 1.0 { 3 } else { 2 };
        let inset = rng.range(&(0.08..0.2)).min(w * 0.2);
        (0..k).map(|i| -w * 0.5 + inset + (w - 2.0 * inset) * i as f32 / (k - 1) as f32).collect()
    };
    let arm = match mount {
        Mount::Rails => rng.range(&(0.03..0.05)),
        Mount::Brackets => 0.004,
        Mount::Corbels => rng.range(&(0.12..0.2)),
        Mount::Floating => 0.0,
    };
    if mount == Mount::Rails {
        let (lo, hi) = (ys[0] - t - 0.25, ys[ys.len() - 1] + 0.12);
        let slot = Mesh::cuboid(Vec3::new(0.0025, 0.012, 0.001));
        for &x in &xs {
            u.block(Role::Upright, Vec3::new(x - 0.008, lo, 0.0), Vec3::new(x + 0.008, hi, rail_d), metal);
            let mut y = lo + 0.03;
            while y < hi - 0.02 {
                u.parts.of(dark).add(&slot, at(Vec3::new(x - 0.003, y, rail_d + 0.0004)));
                u.parts.of(dark).add(&slot, at(Vec3::new(x + 0.003, y, rail_d + 0.0004)));
                y += 0.032;
            }
        }
    }
    let mut boards = Vec::new();
    for &y in &ys {
        let bottom = y - t;
        let sag = if f.sags && w > 1.1 && mount != Mount::Floating && rng.chance(0.4) { rng.range(&(0.001..0.004)) } else { 0.0 };
        let idx = u.board(Vec3::new(-w * 0.5, bottom, z0), Vec3::new(w * 0.5, y, z0 + d), sag, f, rng);
        let reach = d * rng.range(&(0.65..0.9));
        for &x in &xs {
            match mount {
                Mount::Brackets => {
                    let vertical = reach * rng.range(&(0.8..1.1));
                    u.block(Role::Other, Vec3::new(x - 0.0125, bottom - 0.004, 0.0), Vec3::new(x + 0.0125, bottom, reach), metal);
                    u.block(
                        Role::Other,
                        Vec3::new(x - 0.0125, bottom - vertical, 0.0),
                        Vec3::new(x + 0.0125, bottom - 0.004, 0.004),
                        metal,
                    );
                    let brace =
                        tube(&[Vec3::new(x, bottom - vertical * 0.75, 0.004), Vec3::new(x, bottom - 0.004, reach * 0.75)], 0.004, 8, false);
                    u.parts.of(metal).add(&brace, Affine3A::IDENTITY);
                    for k in [0.3, 0.7] {
                        u.parts.of(dark).add(
                            &Mesh::cylinder(0.004, 0.002, 8),
                            at(Vec3::new(x, bottom - vertical * k, 0.004)) * Affine3A::from_rotation_x(FRAC_PI_2),
                        );
                    }
                }
                Mount::Rails => {
                    u.block(Role::Other, Vec3::new(x - 0.0015, bottom - arm, rail_d), Vec3::new(x + 0.0015, bottom, z0 + reach), metal);
                }
                Mount::Corbels => {
                    let profile: Vec<Vec2> = (0..=8)
                        .map(|k| {
                            let a = k as f32 / 8.0 * FRAC_PI_2;
                            Vec2::new(reach * (1.0 - a.sin()), -arm * (1.0 - a.cos()))
                        })
                        .chain([Vec2::new(0.0, -arm), Vec2::new(0.0, 0.0)])
                        .collect();
                    let mut outline = profile;
                    outline.dedup();
                    let block = extrude(&outline, 0.04);
                    let turn = Affine3A::from_mat3(Mat3::from_cols(Vec3::Z, Vec3::X, Vec3::NEG_Y));
                    u.parts.of(f.mat).add(&block, at(Vec3::new(x - 0.02, bottom, 0.0)) * turn);
                    u.solids.push(Solid {
                        role: Role::Other,
                        min: Vec3::new(x - 0.02, bottom - arm, 0.0),
                        max: Vec3::new(x + 0.02, bottom, reach),
                    });
                }
                Mount::Floating => {}
            }
        }
        boards.push((idx, y, sag));
    }
    for (k, &(idx, y, sag)) in boards.iter().enumerate() {
        let above = boards.get(k + 1);
        let clearance = match above {
            Some(&(_, ya, sa)) => ya - t - arm - sa - y + sag,
            None => (room.size.y - y - 0.3).min(0.5),
        };
        u.bays.push(Bay {
            x0: -w * 0.5,
            x1: w * 0.5,
            z0,
            z1: z0 + d,
            y,
            thickness: t,
            sag,
            clearance,
            open_top: above.is_none(),
            board: Some(idx),
            sides: false,
            support: above.is_some() || y < 1.6,
            theme: WALL_SHELF,
        });
    }
    u.gap = 0.0;
    Ok(vec![f.mat])
}

fn spangle_texture(seed: u32) -> Texture {
    const N: i32 = 20;
    images::texture(512, 512, |u, v| {
        let p = Vec2::new(u, v) * N as f32;
        let (cell, f) = (p.floor(), p.fract());
        let mut best = (f32::MAX, 0.0f32);
        for j in -1..=1 {
            for i in -1..=1 {
                let (ci, cj) = ((cell.x as i32 + i).rem_euclid(N), (cell.y as i32 + j).rem_euclid(N));
                let q = Vec2::new(i as f32 + hash(ci, cj, seed), j as f32 + hash(ci, cj, seed ^ 0x55));
                let dist = (q - f).length_squared();
                if dist < best.0 {
                    best = (dist, hash(ci, cj, seed ^ 0xaa));
                }
            }
        }
        let c = 0.62 + 0.25 * best.1;
        [c, c, c * 1.02, 1.0]
    })
}

fn chipboard_texture(seed: u32) -> Texture {
    images::texture(512, 512, |u, v| {
        let (a, b) = ((u * 96.0) as i32, (v * 64.0) as i32);
        let (c, e) = (((u * 48.0) + 0.5) as i32 % 48, ((v * 128.0) + 0.5) as i32 % 128);
        let tone = 0.5 * (hash(a, b, seed) + hash(c, e, seed ^ 3));
        let base = Vec3::new(0.74, 0.62, 0.47) * (0.86 + 0.2 * tone);
        let c = if hash(a, b, seed ^ 9) < 0.03 { base * 0.7 } else { base };
        [c.x, c.y, c.z, 1.0]
    })
}

#[derive(Clone, Copy, Debug)]
enum Item {
    Books,
    BookStack,
    Binders,
    Carton,
    Tub,
    Bin,
    Cans,
    Jars,
    Bottles,
    Jugs,
    Packages,
    PaintCans,
    Spray,
    Toolbox,
    Vase,
    Plant,
    Papers,
    Plates,
    Mugs,
}

const BOOKCASE: &[(Item, f32)] = &[
    (Item::Books, 5.0),
    (Item::BookStack, 1.2),
    (Item::Binders, 0.8),
    (Item::Tub, 0.4),
    (Item::Carton, 0.3),
    (Item::Vase, 0.6),
    (Item::Plant, 0.5),
    (Item::Papers, 0.5),
    (Item::Mugs, 0.15),
];
const WALL_SHELF: &[(Item, f32)] = &[
    (Item::Books, 2.5),
    (Item::BookStack, 1.0),
    (Item::Vase, 1.0),
    (Item::Plant, 1.0),
    (Item::Jars, 1.0),
    (Item::Bottles, 0.6),
    (Item::Tub, 0.3),
    (Item::Mugs, 0.5),
    (Item::Cans, 0.3),
];
const WIRE: &[(Item, f32)] = &[
    (Item::Bin, 2.0),
    (Item::Tub, 1.5),
    (Item::Carton, 1.5),
    (Item::Cans, 1.2),
    (Item::Jugs, 1.0),
    (Item::Packages, 1.2),
    (Item::Jars, 0.6),
    (Item::Papers, 0.3),
    (Item::Toolbox, 0.3),
    (Item::Bottles, 0.4),
];
const UTILITY: &[(Item, f32)] = &[
    (Item::PaintCans, 2.0),
    (Item::Bin, 2.0),
    (Item::Carton, 1.6),
    (Item::Toolbox, 1.0),
    (Item::Jugs, 1.2),
    (Item::Spray, 1.0),
    (Item::Tub, 1.0),
    (Item::Cans, 0.4),
];
const PANTRY: &[(Item, f32)] = &[
    (Item::Cans, 2.5),
    (Item::Packages, 2.5),
    (Item::Jars, 2.0),
    (Item::Bottles, 1.2),
    (Item::Plates, 0.4),
    (Item::Mugs, 0.3),
    (Item::Tub, 0.4),
    (Item::Jugs, 0.3),
];
const KITCHEN: &[(Item, f32)] = &[(Item::Plates, 2.0), (Item::Mugs, 1.5), (Item::Jars, 1.0), (Item::Cans, 0.5), (Item::Packages, 0.8)];
const COUNTER: &[(Item, f32)] = &[(Item::Jars, 1.5), (Item::Bottles, 1.0), (Item::Mugs, 0.6), (Item::Plant, 0.4), (Item::Packages, 0.4)];
const ON_TOP: &[(Item, f32)] =
    &[(Item::Carton, 2.0), (Item::Tub, 1.0), (Item::Vase, 0.6), (Item::BookStack, 0.5), (Item::Plant, 0.5), (Item::Bin, 0.5)];

struct Piece {
    kit: Kit,
    yaw: f32,
    size: Vec3,
    mounts: Vec<Mount>,
}

impl Piece {
    fn turned(mut self, item: Item, room: Vec3, rng: &mut Rng) -> Self {
        if matches!(item, Item::Books | Item::Binders) {
            return self;
        }
        let yaw = if rng.chance(0.2) { rng.range(&(-0.25..0.25)) } else { rng.range(&(-0.05..0.05)) };
        let (s, c) = yaw.abs().sin_cos();
        let size = Vec3::new(self.size.x * c + self.size.z * s, self.size.y, self.size.x * s + self.size.z * c);
        if size.x <= room.x && size.z <= room.z {
            (self.yaw, self.size) = (yaw, size);
        }
        self
    }
}

fn piece(pal: &Palette, scans: &props::Scans, item: Item, fit: Vec3, rng: &mut Rng) -> Option<Piece> {
    let mut kit = Kit::new();
    let size = {
        let a = &mut kit.at(Affine3A::IDENTITY);
        match item {
            Item::Books => props::books(a, pal, rng, fit),
            Item::BookStack => props::book_stack(a, pal, rng, fit),
            Item::Binders => props::binders(a, pal, rng, fit),
            Item::Carton => props::cartons(a, pal, rng, fit),
            Item::Tub => props::tub(a, pal, rng, fit),
            Item::Bin => props::open_bin(a, pal, rng, fit),
            Item::Cans => props::cans(a, pal, scans, rng, fit),
            Item::Jars => props::jars(a, pal, scans, rng, fit),
            Item::Bottles => props::bottles(a, pal, scans, rng, fit),
            Item::Jugs => props::jugs(a, pal, rng, fit),
            Item::Packages => props::packages(a, pal, rng, fit),
            Item::PaintCans => props::paint_cans(a, pal, rng, fit),
            Item::Spray => props::spray_cans(a, pal, rng, fit),
            Item::Toolbox => props::toolbox_in(a, pal, rng, fit),
            Item::Vase => props::vase_in(a, pal, scans, rng, fit),
            Item::Plant => props::plant_in(a, pal, rng, fit),
            Item::Papers => props::paper_pile(a, pal, rng, fit),
            Item::Plates => props::plates(a, pal, scans, rng, fit),
            Item::Mugs => props::mugs(a, pal, scans, rng, fit),
        }
    };
    let mounts = scans.take();
    Some(Piece { kit, yaw: 0.0, size: size?, mounts })
}

fn fill(scene: &mut Scene, pal: &Palette, scans: &props::Scans, bay: &Bay, k: usize, place: Affine3A, rng: &mut Rng) -> Result<Vec<Group>> {
    let span = bay.x1 - bay.x0;
    let depth = bay.z1 - bay.z0 - 0.004;
    let height = bay.clearance - 0.015;
    if span < 0.1 || depth < 0.08 || height < 0.06 || rng.chance(0.05) {
        return Ok(Vec::new());
    }
    let fill = rng.range(&(0.5..1.0)) * span;
    let mut pieces = Vec::new();
    let mut used = 0.0;
    for _ in 0..40 {
        let room = Vec3::new((span - used - 0.01).min(0.7), height, depth);
        if used >= fill || room.x < 0.05 {
            break;
        }
        let item = rng.weighted(bay.theme);
        if let Some(p) = piece(pal, scans, item, room, rng).map(|p| p.turned(item, room, rng)) {
            used += p.size.x + 0.01;
            pieces.push(p);
        }
    }
    rng.shuffle(&mut pieces);
    let free = (span - pieces.iter().map(|p| p.size.x).sum::<f32>()).max(0.0);
    let gaps: Vec<f32> = (0..=pieces.len()).map(|_| rng.f32().powi(4) + 0.01).collect();
    let total: f32 = gaps.iter().sum();
    let (cx, half) = ((bay.x0 + bay.x1) * 0.5, span * 0.5);
    let mut x = bay.x0;
    let mut groups = Vec::new();
    for (p, g) in pieces.into_iter().zip(&gaps) {
        x += free * g / total;
        let room_z = (depth - p.size.z).max(0.0);
        let z = bay.z0 + 0.002 + if rng.chance(0.75) { rng.range(&(0.0..room_z.min(0.02))) } else { rng.range(&(0.0..room_z)) };
        let t = (x + p.size.x * 0.5 - cx) / half;
        let min = Vec3::new(x, bay.y - bay.sag * (1.0 - t * t).max(0.0), z);
        let center = min + Vec3::new(p.size.x * 0.5, 0.0, p.size.z * 0.5);
        let pose = place * at(center) * Affine3A::from_rotation_y(p.yaw);
        let (instances, triangles) = p.kit.instantiate(scene, pose, "clutter")?;
        let mounts = p.mounts.iter().map(|m| Mount { pose: pose * m.pose, ..*m }).collect();
        groups.push(Group { triangles, bay: k, min, max: min + p.size, instances, mounts });
        x += p.size.x;
    }
    Ok(groups)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::stage::sample_view;
    use crate::stages::room::tests::{check_room, no_assets};
    use rrender::scene::Camera;

    fn build_kind(kind: Kind, seed: u64) -> (Scene, StageAssets, Shelf, Rng) {
        let mut scene = Scene::new();
        let mut assets = no_assets();
        let mut rng = Rng::new(seed);
        let shelf = Shelf::build(&mut scene, &mut assets, kind, &mut rng).expect("build");
        (scene, assets, shelf, rng)
    }

    const ALL: [Kind; 5] = [Kind::Bookcase, Kind::Wire, Kind::Utility, Kind::Pantry, Kind::WallShelves];

    #[test]
    fn builds_with_reachable_supports_and_boards_clear_of_each_other() {
        let intrinsics = Camera::look_at(Vec3::Z, Vec3::ZERO, Vec3::Y, 0.75, 64, 48);
        for seed in 0..20u64 {
            let kind = ALL[seed as usize % ALL.len()];
            let (mut scene, mut assets, mut shelf, mut rng) = build_kind(kind, seed);
            check_room(&shelf.room, seed);
            let inside = |a: &Solid, b: &Solid| overlaps(&Aabb { min: a.min, max: a.max }, &Aabb { min: b.min, max: b.max }, 1e-4);
            let boards: Vec<&Solid> = shelf.solids.iter().filter(|s| s.role == Role::Board).collect();
            let uprights: Vec<&Solid> = shelf.solids.iter().filter(|s| s.role == Role::Upright).collect();
            assert!(!boards.is_empty(), "{kind:?} {seed}: {} boards", boards.len());
            for (i, a) in boards.iter().enumerate() {
                for b in &boards[i + 1..] {
                    assert!(!inside(a, b), "{kind:?} {seed}: boards {a:?} and {b:?} intersect");
                }
                for u in &uprights {
                    assert!(!inside(a, u), "{kind:?} {seed}: board {a:?} intersects upright {u:?}");
                }
            }
            for _ in 0..4 {
                shelf.randomize(&mut scene, &mut assets, &mut rng).unwrap();
                let space = shelf.camera_space().clone();
                for s in shelf.supports() {
                    assert!(s.area() > 0.0 && s.half.cmple(s.surface).all(), "{kind:?} {seed}: {s:?}");
                    assert!(s.clearance > 0.1, "{kind:?} {seed}: clearance {}", s.clearance);
                    let b = &space.bounds;
                    assert!(s.center.cmpge(b.min).all() && s.center.cmple(b.max).all(), "{kind:?} {seed}: {} outside {b:?}", s.center);
                    let view = sample_view(s, &space, &intrinsics, &mut rng);
                    assert!(view.is_some(), "{kind:?} {seed}: no view of {s:?}");
                }
            }
        }
    }

    #[test]
    fn free_standing_units_stand_clear_and_open_ones_are_seen_from_behind() {
        let intrinsics = Camera::look_at(Vec3::Z, Vec3::ZERO, Vec3::Y, 0.75, 64, 48);
        let (mut free, mut behind) = (0, 0);
        for seed in 0..60u64 {
            let kind = [Kind::Wire, Kind::Utility, Kind::Bookcase][seed as usize % 3];
            let (mut scene, mut assets, mut shelf, mut rng) = build_kind(kind, seed);
            if shelf.yaw == 0.0 {
                continue;
            }
            free += 1;
            check_room(&shelf.room, seed);
            for _ in 0..4 {
                shelf.randomize(&mut scene, &mut assets, &mut rng).unwrap();
                let space = shelf.camera_space().clone();
                let view = sample_view(&shelf.supports()[0], &space, &intrinsics, &mut rng);
                let camera = view.unwrap_or_else(|| panic!("{kind:?} {seed}: no view (from behind: {})", shelf.from_back));
                let z = shelf.place.inverse().transform_point3(camera.position()).z;
                assert_eq!(z < 0.0, shelf.from_back, "{kind:?} {seed}: camera at z = {z}");
                behind += usize::from(shelf.from_back);
            }
        }
        assert!(free >= 5 && behind >= 5, "{free} free-standing units, {behind} views from behind");
    }

    #[cfg(feature = "physics")]
    #[test]
    fn boxes_dropped_on_a_board_rest_between_the_boards() {
        use crate::physics::Physics;
        for (n, kind) in ALL.into_iter().enumerate() {
            let (mut scene, mut assets, mut shelf, mut rng) = build_kind(kind, 100 + n as u64);
            shelf.randomize(&mut scene, &mut assets, &mut rng).unwrap();
            let support = shelf.supports()[0].clone();
            let cube = scene.add_mesh(Mesh::cuboid(Vec3::splat(0.06))).unwrap();
            let mat = scene.add_material(Material::default());
            let objects: Vec<Vec<InstanceId>> = (0..6).map(|_| vec![scene.add_instance(cube, mat, Affine3A::IDENTITY)]).collect();
            let mut physics = Physics::new(None);
            let kept = physics.drop_objects(&mut scene, &objects, &support, &mut rng).unwrap();
            assert!(kept >= 3, "{kind:?}: {kept} of 6 kept");
            for o in objects.iter().filter(|o| scene.instance(o[0]).visible) {
                let b = scene.mesh_bounds(cube).transform(&scene.instance(o[0]).transform);
                let floor = support.center.y;
                assert!(b.min.y > floor - 0.006 && b.max.y < floor + support.clearance, "{kind:?}: {b:?} not between the boards ({floor})");
                let local = support.frame().inverse().transform_point3(b.center());
                assert!(
                    local.x.abs() < support.surface.x + 0.01 && local.z.abs() < support.surface.y + 0.01,
                    "{kind:?}: off the board {local}"
                );
            }
        }
    }
}
