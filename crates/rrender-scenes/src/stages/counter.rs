use std::cell::RefCell;
use std::f32::consts::{FRAC_PI_2, PI, TAU};

use crate::random::{WearRandomizer, color_temperature};
use crate::stage::{CameraSpace, Lighting, Mount, Stage, StageAssets, Support, Views};
use glam::{Affine3A, Quat, Vec2, Vec3};
use rrender::Result;
use rrender::scene::{MaterialId, Scene};
use rrender_model::{Aabb, FinishLayer, MAX_FINISH_LAYERS, Material, Mesh, Rng, Texture};

use super::room::Room;
use crate::parts::images::{Tiles, speckled, texture};
use crate::parts::materials::{self, Grain, brushed, fiber_sheen, srgb};
use crate::parts::mesh::{MeshBuilder, world_box};
use crate::parts::noise::{hash, pfbm};
use crate::parts::place::{at, obstacle};
use crate::parts::shapes::{Kit, edge_profile, prism_x, shell, spline, sweep_x};
use crate::parts::{desk, furniture, print, props};

const VENEERS: &[&str] =
    &["black_walnut_veneer_02", "cherry_veneer", "flamed_black_veneer", "silver_oak_veneer_01", "walnut_veneer", "white_oak_veneer"];
const WOODS: &[&str] = &["wood_table_001", "stained_pine", "white_oak_veneer", "walnut_veneer", "japanese_sycamore"];
const CONCRETES: &[&str] = &["brushed_concrete", "concrete"];

#[derive(Clone, Copy, Debug, PartialEq)]
enum Kind {
    Kitchen,
    Workshop,
    Lab,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Role {
    Doors,
    Drawers(u32),
    DrawerDoor,
    Sink,
    Cooktop,
    Oven,
    Dishwasher,
    Open,
    Filler,
}

#[derive(Clone, Copy, Debug)]
struct Module {
    x0: f32,
    x1: f32,
    role: Role,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Handle {
    Bar,
    Square,
    DPull,
    Knob,
    Edge,
    None,
}

#[derive(Clone, Copy, Debug)]
struct Style {
    front: MaterialId,
    frame: f32,
    radius: f32,
    thick: f32,
    gap: f32,
    handle: Handle,
    bar: f32,
    metal: MaterialId,
    upright: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum TopKind {
    Stone,
    Laminate,
    Butcher,
    Steel,
    Concrete,
    Epoxy,
    Plywood,
}

#[derive(Clone, Copy, Debug)]
struct Run {
    x0: f32,
    x1: f32,
    walls: [bool; 2],
    top: f32,
    thick: f32,
    depth: f32,
    face: f32,
    kick: f32,
    splash: f32,
    over: [f32; 2],
    back_over: f32,
}

impl Run {
    fn under(&self) -> f32 {
        self.top - self.thick
    }

    fn top_x(&self) -> (f32, f32) {
        (self.x0 - self.over[0], self.x1 + self.over[1])
    }
}

pub struct Counter {
    room: Room,
    stretches: Vec<Stretch>,
    supports: Vec<Support>,
    space: CameraSpace,
    strips: Option<(MaterialId, f32)>,
    tops: Vec<Top>,
    mounts: Vec<Mount>,
}

struct Top {
    material: MaterialId,
    layers: Vec<FinishLayer>,
    wear: WearRandomizer,
}

pub fn build(scene: &mut Scene, assets: &mut StageAssets, rng: &mut Rng) -> Result<Box<dyn Stage>> {
    Ok(Box::new(build_counter(scene, assets, rng)?))
}

struct Planned {
    stretches: Vec<Stretch>,
    supports: Vec<Support>,
    blockers: Vec<Aabb>,
    mounts: Vec<Mount>,
    strips: Option<(MaterialId, f32)>,
    tops: Vec<Top>,
}

fn build_counter(scene: &mut Scene, assets: &mut StageAssets, rng: &mut Rng) -> Result<Counter> {
    let mut planned = None;
    let room = Room::build_with(scene, assets, rng, |room, scene, assets, rng| {
        planned = Some(plan(room, scene, assets, rng)?);
        Ok(())
    })?;
    let Planned { stretches, supports, blockers, mounts, strips, tops } = planned.expect("planned in the room");
    let mut space = room.space.clone();
    space.blockers.extend(blockers);
    let mounts = mounts.into_iter().chain(room.mounts.iter().copied()).collect();
    Ok(Counter { room, stretches, supports, space, strips, tops, mounts })
}

fn plan(room: &mut Room, scene: &mut Scene, assets: &mut StageAssets, rng: &mut Rng) -> Result<Planned> {
    let kind = match rng.f32() {
        u if u < 0.6 => Kind::Kitchen,
        u if u < 0.8 => Kind::Workshop,
        _ => Kind::Lab,
    };
    let half = room.wall_length(0) * 0.5;
    let depth = rng.range(&(0.55..0.65));
    let top = rng.range(&(0.86..0.95));
    let (a, b) = (-half, half);
    let length = if rng.chance(0.4) { b - a } else { rng.range(&(1.8..(b - a).min(4.2))).min(b - a) };
    let x0 = match rng.f32() {
        u if u < 0.4 => a,
        u if u < 0.8 => b - length,
        _ => rng.range(&(a..b - length)),
    };
    let walls = [x0 <= -half + 1e-3, x0 + length >= half - 1e-3];
    let mut over = [0.0; 2];
    for k in 0..2 {
        if !walls[k] {
            over[k] = rng.range(&(0.0..0.03));
        }
    }
    let thick = rng.range(&(0.02..0.04));
    let run = Run {
        x0: x0 + over[0],
        x1: x0 + length - over[1],
        walls,
        top,
        thick,
        depth,
        face: depth - rng.range(&(0.015..0.04)),
        kick: rng.range(&(0.08..0.15)),
        splash: 0.0,
        over,
        back_over: 0.0,
    };
    let frame = room.wall_frame(0);
    let wall = build_run(room, scene, assets, rng, kind, run, frame, false)?;
    if let Some(s) = wall.stretches.iter().max_by(|p, q| (p.b - p.a).total_cmp(&(q.b - q.a))) {
        room.focus = frame.transform_point3(Vec3::new((s.a + s.b) * 0.5, s.top, (s.back + s.front) * 0.5));
    }
    let mut planned = Planned {
        stretches: wall.stretches,
        supports: wall.supports,
        blockers: wall.blockers,
        mounts: wall.mounts,
        strips: wall.strips,
        tops: vec![wall.top],
    };
    if rng.chance(0.4)
        && let Some((run, frame, zone)) = island(room, &run, rng)
    {
        let island = build_run(room, scene, assets, rng, kind, run, frame, true)?;
        planned.stretches.extend(island.stretches);
        planned.supports.extend(island.supports);
        planned.blockers.extend(island.blockers);
        planned.mounts.extend(island.mounts);
        planned.tops.push(island.top);
        let zone = room.stage_zone.map_or(zone, |z| z.union(zone));
        let h = room.size * 0.5 - Vec3::new(0.15, 0.0, 0.15);
        room.stage_zone =
            Some(Aabb { min: zone.min.max(Vec3::new(-h.x, 0.0, -room.size.z * 0.5)), max: zone.max.min(Vec3::new(h.x, room.size.y, h.z)) });
    }
    Ok(planned)
}

fn island(room: &Room, wall: &Run, rng: &mut Rng) -> Option<(Run, Affine3A, Aabb)> {
    let half = room.wall_length(0) * 0.5;
    let length = rng.range(&(1.2..2.6)).min(2.0 * half - 1.6);
    let depth = rng.range(&(0.6..0.95));
    let back_over = if rng.chance(0.4) { rng.range(&(0.2..0.32)) } else { rng.range(&(0.0..0.04)) };
    let aisle = rng.range(&(1.0..1.3));
    let z = wall.depth + aisle + depth;
    if length < 1.0 || z + back_over + 0.02 + 1.3 > room.size.z {
        return None;
    }
    let reach = half - length * 0.5 - 0.8;
    let cx = rng.range(&(-reach..reach.max(-reach + 0.01)));
    let frame = room.wall_frame(0) * Affine3A::from_rotation_translation(Quat::from_rotation_y(PI), Vec3::new(cx, 0.0, z));
    let over = [rng.range(&(0.0..0.03)), rng.range(&(0.0..0.03))];
    let run = Run {
        x0: -length * 0.5 + over[0],
        x1: length * 0.5 - over[1],
        walls: [false, false],
        top: wall.top,
        thick: rng.range(&(0.02..0.04)),
        depth,
        face: depth - rng.range(&(0.015..0.04)),
        kick: rng.range(&(0.08..0.15)),
        splash: 0.0,
        over,
        back_over,
    };
    let local = Aabb {
        min: Vec3::new(-length * 0.5 - 0.6, 0.0, -back_over - 0.02 - 1.3),
        max: Vec3::new(length * 0.5 + 0.6, room.size.y, depth + aisle),
    };
    Some((run, frame, local.transform(&frame)))
}

struct Built {
    stretches: Vec<Stretch>,
    supports: Vec<Support>,
    blockers: Vec<Aabb>,
    mounts: Vec<Mount>,
    strips: Option<(MaterialId, f32)>,
    top: Top,
}

#[allow(clippy::too_many_arguments)]
fn build_run(
    room: &mut Room,
    scene: &mut Scene,
    assets: &mut StageAssets,
    rng: &mut Rng,
    kind: Kind,
    run: Run,
    frame: Affine3A,
    island: bool,
) -> Result<Built> {
    let wear = WearRandomizer { clearcoat_probability: 0.0, library: assets.finishes.clone(), ..Default::default() };
    let wood = WOODS[rng.below(WOODS.len())];
    let scans = props::Scans::new(assets);
    let mut b = Build {
        scene,
        assets,
        scans,
        mounts: Vec::new(),
        rng: RefCell::new(rng),
        room,
        kind,
        run,
        island,
        kit: Kit::new(),
        taken: Vec::new(),
        back: Vec::new(),
        obstacles: Vec::new(),
        blockers: Vec::new(),
        above: Vec::new(),
        outlets: Vec::new(),
        strips: None,
        sink: None,
        deck: run.top,
        bars: Vec::new(),
        fronts: Vec::new(),
        wood,
        plain: WearRandomizer { clearcoat_probability: 0.0, library: None, ..Default::default() },
        wear,
    };
    let (top_mat, top_layers, coat) = b.make()?;
    let stretches = b.stretches(frame);
    let supports: Vec<Support> = stretches.iter().map(|s| s.support(&mut b.rng.borrow_mut())).collect();
    let blockers = b.blockers.iter().map(|a| a.transform(&frame)).collect();
    let mounts = b.mounts.iter().map(|m| Mount { pose: frame * m.pose, ..*m }).collect();
    let (mut below, mut over_top) = (Aabb::EMPTY, Aabb::EMPTY);
    for (m, mesh) in std::mem::take(&mut b.kit).meshes() {
        for &p in &mesh.positions {
            let one = Aabb { min: p, max: p };
            if p.y < run.top - 1e-3 { below = below.union(one) } else { over_top = over_top.union(one) }
        }
        let id = b.scene.add_mesh(mesh)?;
        let i = b.scene.add_instance(id, m, frame);
        b.scene.instance_mut(i).name = if island { "island" } else { "counter" }.into();
    }
    let (strips, wear) = (b.strips, WearRandomizer { clearcoat_probability: coat, ..b.wear.clone() });
    drop(b);
    let h = room.size * 0.5;
    let (lo, hi) = (Vec3::new(-h.x, 0.0, -h.z), Vec3::new(h.x, room.size.y, h.z));
    let clamp = |a: Aabb| {
        let a = a.transform(&frame);
        Aabb { min: a.min.clamp(lo, hi), max: a.max.clamp(lo, hi) }
    };
    let names = if island { ("island", "island top") } else { ("counter", "counter top") };
    if !below.is_empty() {
        room.reserve(names.0, vec![clamp(Aabb { min: below.min.with_y(0.0), max: below.max.with_y(run.top) })], false);
    }
    if !over_top.is_empty() {
        room.reserve(names.1, vec![clamp(Aabb { min: over_top.min.with_y(run.top), max: over_top.max })], false);
    }
    Ok(Built { stretches, supports, blockers, mounts, strips, top: Top { material: top_mat, layers: top_layers, wear } })
}

impl Stage for Counter {
    fn name(&self) -> &str {
        "counter"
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
        self.supports = self.stretches.iter().map(|s| s.support(rng)).collect();
        if let Some((m, unit)) = self.strips {
            let e = if rng.chance(0.65) { rng.log_range(&(0.3..6.0)) } else { 0.0 };
            let color = color_temperature(rng.range(&(2700.0..5500.0)));
            let mat = scene.material_mut(m);
            (mat.emission, mat.emission_strength) = (color, e * unit);
        }
        for top in &mut self.tops {
            top.wear.apply(scene, top.material, rng)?;
            let mat = scene.material_mut(top.material);
            let mut layers = top.layers.clone();
            layers.append(&mut mat.finish);
            layers.truncate(MAX_FINISH_LAYERS);
            mat.finish = layers;
        }
        Ok(Lighting { exposure: None })
    }
}

struct Build<'a> {
    scene: &'a mut Scene,
    assets: &'a mut StageAssets,
    scans: props::Scans,
    mounts: Vec<Mount>,
    rng: RefCell<&'a mut Rng>,
    room: &'a Room,
    kind: Kind,
    run: Run,
    island: bool,
    kit: Kit,
    taken: Vec<(f32, f32)>,
    back: Vec<(f32, f32, f32)>,
    obstacles: Vec<(Affine3A, Vec3)>,
    blockers: Vec<Aabb>,
    above: Vec<(f32, f32, f32)>,
    outlets: Vec<Vec3>,
    strips: Option<(MaterialId, f32)>,
    wood: &'static str,
    plain: WearRandomizer,
    sink: Option<(f32, f32, f32, f32)>,
    deck: f32,
    fronts: Vec<(Vec3, Vec3)>,
    bars: Vec<(Vec3, Vec3)>,
    wear: WearRandomizer,
}

impl Build<'_> {
    fn mesh(&mut self, m: MaterialId) -> &mut MeshBuilder {
        self.kit.of(m)
    }

    fn mat(&mut self, m: Material) -> MaterialId {
        self.scene.add_material(m)
    }

    fn worn(&mut self, m: Material) -> Result<MaterialId> {
        let id = self.scene.add_material(m);
        self.plain.apply(self.scene, id, &mut self.rng.borrow_mut())?;
        Ok(id)
    }

    fn r(&self, a: f32, b: f32) -> f32 {
        self.rng.borrow_mut().range(&(a..b))
    }

    fn chance(&self, p: f32) -> bool {
        self.rng.borrow_mut().chance(p)
    }

    fn f32(&self) -> f32 {
        self.rng.borrow_mut().f32()
    }

    fn below(&self, n: usize) -> usize {
        self.rng.borrow_mut().below(n)
    }

    fn normal(&self) -> f32 {
        self.rng.borrow_mut().normal()
    }

    fn pick<T: Copy>(&self, items: &[T]) -> T {
        *self.rng.borrow_mut().choose(items)
    }

    fn seed(&self) -> u32 {
        self.rng.borrow_mut().next_u64() as u32
    }

    fn wood(&mut self) -> Result<Option<MaterialId>> {
        let set = self.wood;
        self.named(&[set])
    }

    fn named(&mut self, names: &[&str]) -> Result<Option<MaterialId>> {
        self.assets.named_material(self.scene, names, &mut self.rng.borrow_mut())
    }

    fn cuboid(&mut self, m: MaterialId, min: Vec3, max: Vec3) {
        self.mesh(m).cuboid(min, max);
    }

    fn slab(&mut self, m: MaterialId, min: Vec3, max: Vec3) {
        self.mesh(m).add(&world_box(min, max), Affine3A::IDENTITY);
    }

    fn rounded(&mut self, m: MaterialId, min: Vec3, max: Vec3, radius: f32) {
        self.mesh(m).rounded_box(max - min, radius, 2, at((min + max) * 0.5));
    }

    fn obstacle(&mut self, min: Vec3, max: Vec3) {
        self.obstacles.push(obstacle(min, max));
    }

    fn block(&mut self, min: Vec3, max: Vec3) {
        self.blockers.push(Aabb { min, max });
    }

    fn make(&mut self) -> Result<(MaterialId, Vec<FinishLayer>, f32)> {
        self.wear.grime_probability = match self.kind {
            Kind::Kitchen => 0.25,
            Kind::Workshop => 0.6,
            Kind::Lab => 0.3,
        };
        self.wear.dust_probability = if self.kind == Kind::Workshop { 0.5 } else { 0.15 };
        self.plain.dust_probability = self.wear.dust_probability;
        let style = self.style()?;
        let (top_mat, top_kind, layers, coat) = self.top_material()?;
        let mut modules = self.modules();
        self.roles(&mut modules);

        let above = match (self.kind, self.f32()) {
            _ if self.island => Above::Nothing,
            (Kind::Kitchen, u) if u < 0.55 => Above::Cabinets,
            (Kind::Kitchen, u) if u < 0.8 => Above::Shelf,
            (Kind::Workshop, u) if u < 0.2 => Above::Cabinets,
            (Kind::Workshop, u) if u < 0.65 => Above::Shelf,
            (Kind::Lab, u) if u < 0.35 => Above::Cabinets,
            (Kind::Lab, u) if u < 0.8 => Above::Shelf,
            _ => Above::Nothing,
        };
        let gap = self.r(0.45, 0.6);
        let ceiling = self.room.size.y;
        let up = (self.run.top + gap).min(ceiling - 0.75);
        let cooktop = modules.iter().find(|m| matches!(m.role, Role::Cooktop | Role::Oven)).map(|m| (m.x0, m.x1));
        let hood = if self.kind == Kind::Lab && !self.island && self.chance(0.5) { self.fume_hood_span(&modules) } else { None };

        if !self.island {
            self.backsplash(above, up, top_mat, top_kind)?;
        }
        let mut holes = Vec::new();
        for m in modules.clone() {
            match m.role {
                Role::Sink => holes.push(self.sink(&m)?),
                Role::Cooktop | Role::Oven => self.cooktop(&m)?,
                _ => {}
            }
        }
        let (rt, rb) = self.edge(top_kind);
        self.countertop(top_mat, &holes, rt, rb);
        self.base_cabinets(&modules, &style)?;
        match above {
            Above::Cabinets => self.wall_cabinets(&style, up, cooktop, hood)?,
            Above::Shelf => self.shelf(up, cooktop, hood)?,
            Above::Nothing => {}
        }
        if let Some(c) = cooktop
            && above != Above::Cabinets
            && !self.island
            && self.chance(0.6)
        {
            let y = self.run.top + self.r(0.65, 0.8);
            self.chimney_hood(c, y)?;
        }
        if let Some(h) = hood {
            self.fume_hood(h)?;
        }
        self.clutter()?;
        Ok((top_mat, layers, coat))
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Above {
    Cabinets,
    Shelf,
    Nothing,
}

impl Build<'_> {
    fn style(&mut self) -> Result<Style> {
        let u = self.f32();
        let front = match self.kind {
            Kind::Kitchen if u < 0.3 => self.named(VENEERS)?,
            Kind::Workshop if u < 0.25 => self.wood()?,
            _ => None,
        };
        let front = match front {
            Some(m) => {
                self.plain.apply(self.scene, m, &mut self.rng.borrow_mut())?;
                m
            }
            None => {
                let color = match self.kind {
                    Kind::Kitchen => self.pick(&[
                        Vec3::new(0.82, 0.81, 0.78),
                        Vec3::new(0.85, 0.85, 0.84),
                        Vec3::new(0.74, 0.71, 0.63),
                        Vec3::new(0.52, 0.53, 0.53),
                        Vec3::new(0.17, 0.18, 0.19),
                        Vec3::new(0.33, 0.4, 0.32),
                        Vec3::new(0.1, 0.14, 0.24),
                        Vec3::new(0.035, 0.035, 0.035),
                        Vec3::new(0.15, 0.23, 0.19),
                        Vec3::new(0.55, 0.45, 0.33),
                    ]),
                    Kind::Workshop => self.pick(&[
                        Vec3::new(0.45, 0.04, 0.03),
                        Vec3::new(0.3, 0.31, 0.32),
                        Vec3::new(0.06, 0.13, 0.32),
                        Vec3::new(0.09, 0.22, 0.1),
                        Vec3::new(0.04, 0.04, 0.045),
                        Vec3::new(0.6, 0.6, 0.58),
                    ]),
                    Kind::Lab => self.pick(&[
                        Vec3::new(0.8, 0.8, 0.78),
                        Vec3::new(0.62, 0.64, 0.65),
                        Vec3::new(0.7, 0.66, 0.58),
                        Vec3::new(0.5, 0.58, 0.64),
                    ]),
                };
                let tone = self.r(0.9, 1.08);
                let roughness = self.r(0.25, 0.7);
                self.worn(Material::plastic(color * tone, roughness))?
            }
        };
        let handle = match (self.kind, self.f32()) {
            (Kind::Lab, u) if u < 0.7 => Handle::DPull,
            (Kind::Workshop, u) if u < 0.5 => Handle::Edge,
            (_, u) if u < 0.3 => Handle::Bar,
            (_, u) if u < 0.45 => Handle::Square,
            (_, u) if u < 0.6 => Handle::Knob,
            (_, u) if u < 0.72 => Handle::Edge,
            (_, u) if u < 0.85 => Handle::DPull,
            _ => Handle::None,
        };
        let metal = match self.below(5) {
            0 => brushed(Vec3::splat(0.62), self.r(0.25, 0.4), Grain::U),
            1 => Material::metal(Vec3::splat(0.9), self.r(0.04, 0.12)),
            2 => Material::plastic(Vec3::splat(0.025), self.r(0.3, 0.6)),
            3 => Material::metal(Vec3::new(0.8, 0.6, 0.32), self.r(0.15, 0.35)),
            _ => Material::metal(Vec3::new(0.3, 0.24, 0.19), self.r(0.3, 0.5)),
        };
        let metal = self.worn(metal)?;
        let shaker = self.kind == Kind::Kitchen && self.chance(0.35);
        Ok(Style {
            front,
            frame: if shaker { self.r(0.05, 0.08) } else { 0.0 },
            radius: self.r(0.0005, 0.003),
            thick: self.r(0.017, 0.022),
            gap: self.r(0.002, 0.004),
            handle,
            bar: self.r(0.1, 0.35),
            metal,
            upright: self.chance(0.6),
        })
    }

    fn top_material(&mut self) -> Result<(MaterialId, TopKind, Vec<FinishLayer>, f32)> {
        let u = self.f32();
        let kind = match self.kind {
            Kind::Kitchen => match u {
                u if u < 0.3 => TopKind::Stone,
                u if u < 0.55 => TopKind::Laminate,
                u if u < 0.78 => TopKind::Butcher,
                u if u < 0.88 => TopKind::Concrete,
                _ => TopKind::Steel,
            },
            Kind::Workshop => match u {
                u if u < 0.4 => TopKind::Butcher,
                u if u < 0.65 => TopKind::Plywood,
                u if u < 0.8 => TopKind::Steel,
                _ => TopKind::Laminate,
            },
            Kind::Lab => match u {
                u if u < 0.6 => TopKind::Epoxy,
                u if u < 0.8 => TopKind::Steel,
                _ => TopKind::Laminate,
            },
        };
        let mut layers = Vec::new();
        let (m, coat) = match kind {
            TopKind::Stone => {
                let m = if self.chance(0.3) {
                    let seed = self.seed();
                    let dark = self.chance(0.25);
                    let t = self.scene.add_texture(marble(dark, seed))?;
                    let roughness = self.r(0.03, 0.2);
                    Some(self.mat(Material::plastic(Vec3::ONE, roughness).base_texture(t).uv_scale(Vec2::splat(1.0 / 1.2))))
                } else {
                    None
                };
                let m = match m {
                    Some(m) => m,
                    None => {
                        let palettes: [(Vec3, [Vec3; 3]); 5] = [
                            (Vec3::new(0.05, 0.05, 0.05), [Vec3::splat(0.5), Vec3::new(0.35, 0.3, 0.25), Vec3::splat(0.01)]),
                            (Vec3::new(0.6, 0.58, 0.55), [Vec3::splat(0.1), Vec3::new(0.4, 0.33, 0.27), Vec3::splat(0.85)]),
                            (Vec3::new(0.82, 0.8, 0.77), [Vec3::splat(0.55), Vec3::new(0.7, 0.66, 0.6), Vec3::splat(0.35)]),
                            (Vec3::new(0.3, 0.26, 0.22), [Vec3::splat(0.04), Vec3::new(0.55, 0.45, 0.35), Vec3::splat(0.7)]),
                            (Vec3::new(0.18, 0.19, 0.2), [Vec3::splat(0.6), Vec3::splat(0.05), Vec3::new(0.3, 0.32, 0.36)]),
                        ];
                        let (base, flecks) = self.pick(&palettes);
                        let density = self.r(0.1, 0.6);
                        let seed = self.seed();
                        let t = self.scene.add_texture(speckled(base * self.r(0.85, 1.15), &flecks, density, seed))?;
                        let roughness = self.r(0.05, 0.3);
                        self.mat(Material::plastic(Vec3::ONE, roughness).base_texture(t).uv_scale(Vec2::splat(1.0 / 0.5)))
                    }
                };
                (m, 0.6)
            }
            TopKind::Laminate => {
                let color = self.pick(&[
                    Vec3::new(0.8, 0.79, 0.76),
                    Vec3::new(0.5, 0.5, 0.49),
                    Vec3::new(0.25, 0.25, 0.26),
                    Vec3::new(0.62, 0.55, 0.45),
                    Vec3::new(0.06, 0.06, 0.065),
                    Vec3::new(0.4, 0.45, 0.42),
                ]);
                let roughness = self.r(0.3, 0.65);
                (self.mat(Material::plastic(color * self.r(0.9, 1.1), roughness)), 0.05)
            }
            TopKind::Butcher => {
                let m = if self.chance(0.35) { self.wood()? } else { None };
                let m = match m {
                    Some(m) => m,
                    None => {
                        let tone = self.pick(&[
                            Vec3::new(0.55, 0.36, 0.2),
                            Vec3::new(0.62, 0.45, 0.28),
                            Vec3::new(0.32, 0.2, 0.12),
                            Vec3::new(0.5, 0.3, 0.18),
                        ]);
                        let strip = self.r(0.02, 0.045);
                        let seed = self.seed();
                        let t = self.scene.add_texture(butcher_block(Vec2::new(1.6, 0.4), strip, tone, seed))?;
                        let roughness = self.r(0.35, 0.7);
                        self.mat(Material::plastic(Vec3::ONE, roughness).base_texture(t).uv_scale(Vec2::new(1.0 / 1.6, 1.0 / 0.4)))
                    }
                };
                (m, 0.25)
            }
            TopKind::Plywood => {
                let m = if self.chance(0.5) { self.named(&["stained_pine", "wood_table_001", "japanese_sycamore"])? } else { None };
                let m = match m {
                    Some(m) => m,
                    None => {
                        let color = self.pick(&[Vec3::new(0.55, 0.42, 0.28), Vec3::new(0.42, 0.3, 0.2), Vec3::new(0.3, 0.27, 0.24)]);
                        let roughness = self.r(0.6, 0.85);
                        self.mat(Material::plastic(color, roughness))
                    }
                };
                (m, 0.0)
            }
            TopKind::Steel => {
                layers.push(FinishLayer::scratches(self.r(0.15, 0.5)).scale(self.r(0.008, 0.02)));
                let roughness = self.r(0.15, 0.35);
                (self.mat(brushed(Vec3::splat(self.r(0.55, 0.68)), roughness, Grain::U)), 0.0)
            }
            TopKind::Concrete => {
                let m = if self.chance(0.5) { self.named(CONCRETES)? } else { None };
                let m = match m {
                    Some(m) => m,
                    None => {
                        let gray = Vec3::new(0.42, 0.41, 0.39) * self.r(0.7, 1.3);
                        let flecks = [gray * 0.6, gray * 1.3, gray * 0.85];
                        let seed = self.seed();
                        let t = self.scene.add_texture(speckled(gray, &flecks, 0.25, seed))?;
                        let roughness = self.r(0.3, 0.6);
                        self.mat(Material::plastic(Vec3::ONE, roughness).base_texture(t).uv_scale(Vec2::splat(1.0 / 0.5)))
                    }
                };
                (m, 0.4)
            }
            TopKind::Epoxy => {
                let c = self.pick(&[Vec3::splat(0.025), Vec3::splat(0.05), Vec3::new(0.12, 0.13, 0.14), Vec3::splat(0.7)]);
                let roughness = self.r(0.2, 0.5);
                (self.mat(Material::plastic(c, roughness)), 0.15)
            }
        };
        if self.kind == Kind::Workshop {
            self.wear.grime_probability = 0.9;
        }
        Ok((m, kind, layers, coat))
    }

    fn edge(&mut self, kind: TopKind) -> (f32, f32) {
        let t = self.run.thick;
        match (kind, self.below(4)) {
            (TopKind::Steel, _) => (0.004, 0.004),
            (TopKind::Plywood, _) => (0.001, 0.001),
            (TopKind::Laminate, 0 | 1) => (t * 0.6, 0.002),
            (_, 0) => (t * 0.5, t * 0.5),
            (_, 1) => (t * 0.45, 0.002),
            _ => (0.0015, 0.0015),
        }
    }

    fn modules(&mut self) -> Vec<Module> {
        const WIDTHS: [f32; 9] = [0.3, 0.4, 0.45, 0.5, 0.6, 0.6, 0.6, 0.8, 0.9];
        let r = self.run;
        let (a, b) = (r.x0 + if r.walls[0] { 0.0 } else { 0.018 }, r.x1 - if r.walls[1] { 0.0 } else { 0.018 });
        let mut widths = Vec::new();
        let mut left = b - a;
        loop {
            let fits: Vec<f32> = WIDTHS.iter().copied().filter(|&w| w <= left + 1e-4).collect();
            if fits.is_empty() {
                break;
            }
            let w = self.pick(&fits);
            widths.push(w);
            left -= w;
        }
        let rest = left.max(0.0);
        let at_start = self.chance(0.5);
        let mut out = Vec::new();
        let mut x = a;
        if at_start && rest > 0.003 {
            out.push(Module { x0: x, x1: x + rest, role: if rest >= 0.15 { Role::Doors } else { Role::Filler } });
            x += rest;
        }
        for w in widths {
            out.push(Module { x0: x, x1: x + w, role: Role::Doors });
            x += w;
        }
        if !at_start && rest > 0.003 {
            out.push(Module { x0: x, x1: b, role: if rest >= 0.15 { Role::Doors } else { Role::Filler } });
        }
        out
    }

    fn roles(&mut self, modules: &mut [Module]) {
        let wide: Vec<usize> = (0..modules.len()).filter(|&i| modules[i].x1 - modules[i].x0 > 0.59).collect();
        let (p_sink, p_cook) = match self.kind {
            Kind::Kitchen => (0.9, 0.7),
            Kind::Workshop => (0.25, 0.0),
            Kind::Lab => (0.7, 0.0),
        };
        let longest = |modules: &[Module], used: &[usize]| {
            let (mut best, mut start) = (0.0f32, modules[0].x0);
            for (i, m) in modules.iter().enumerate() {
                if used.contains(&i) {
                    best = best.max(m.x0 - start);
                    start = m.x1;
                }
            }
            best.max(modules.last().map_or(0.0, |m| m.x1) - start)
        };
        let mut used = Vec::new();
        if !wide.is_empty() && self.chance(p_sink) {
            let i = wide[self.below(wide.len())];
            if longest(modules, &[i]) > 0.8 {
                used.push(i);
                modules[i].role = Role::Sink;
            }
        }
        if self.chance(p_cook) {
            let far: Vec<usize> = wide.iter().copied().filter(|i| used.iter().all(|&s| i.abs_diff(s) > 1)).collect();
            if !far.is_empty() {
                let i = far[self.below(far.len())];
                let mut with = used.clone();
                with.push(i);
                if longest(modules, &with) > 0.8 {
                    used.push(i);
                    modules[i].role = if self.chance(0.6) { Role::Oven } else { Role::Cooktop };
                }
            }
        }
        if self.kind == Kind::Kitchen
            && let Some(s) = modules.iter().position(|m| m.role == Role::Sink)
            && self.chance(0.5)
        {
            for n in [s.wrapping_sub(1), s + 1] {
                if n < modules.len() && modules[n].role == Role::Doors && (modules[n].x1 - modules[n].x0 - 0.6).abs() < 0.01 {
                    modules[n].role = Role::Dishwasher;
                    break;
                }
            }
        }
        let open = match self.kind {
            Kind::Kitchen => 0.04,
            Kind::Workshop => 0.3,
            Kind::Lab => 0.15,
        };
        let drawers = if self.kind == Kind::Workshop { 0.5 } else { 0.3 };
        for m in modules.iter_mut() {
            if m.role != Role::Doors {
                continue;
            }
            let u = self.f32();
            m.role = if u < open {
                Role::Open
            } else if u < open + drawers {
                Role::Drawers(if self.kind == Kind::Workshop { 3 + self.below(4) as u32 } else { 2 + self.below(3) as u32 })
            } else if u < open + drawers + 0.3 {
                Role::DrawerDoor
            } else {
                Role::Doors
            };
        }
    }
}

impl Build<'_> {
    fn base_cabinets(&mut self, modules: &[Module], s: &Style) -> Result<()> {
        let r = self.run;
        let carcass = if self.chance(0.5) { s.front } else { self.mat(Material::plastic(Vec3::splat(self.r(0.55, 0.85)), 0.5)) };
        let interior = self.mat(Material::plastic(Vec3::splat(self.r(0.5, 0.8)), 0.6));
        let plinth = match self.below(3) {
            0 => s.front,
            1 => self.mat(Material::plastic(Vec3::splat(0.03), 0.6)),
            _ => self.worn(brushed(Vec3::splat(0.55), 0.35, Grain::U))?,
        };
        let back = r.face - s.thick;
        let recess = self.r(0.04, 0.08);
        self.slab(plinth, Vec3::new(r.x0, 0.0, 0.0), Vec3::new(r.x1, r.kick, back - recess));
        for m in modules {
            if m.role == Role::Open {
                let (y0, y1) = (r.kick, r.under());
                self.cuboid(interior, Vec3::new(m.x0, y0, 0.0), Vec3::new(m.x1, y1, 0.018));
                self.cuboid(carcass, Vec3::new(m.x0, y0, 0.0), Vec3::new(m.x1, y0 + 0.018, back + s.thick));
                self.cuboid(carcass, Vec3::new(m.x0, y1 - 0.06, 0.0), Vec3::new(m.x1, y1, back + s.thick));
                for x in [m.x0, m.x1 - 0.018] {
                    self.cuboid(carcass, Vec3::new(x, y0, 0.0), Vec3::new(x + 0.018, y1, back + s.thick));
                }
                let shelf = y0 + (y1 - y0) * self.r(0.45, 0.55);
                self.cuboid(carcass, Vec3::new(m.x0 + 0.018, shelf - 0.018, 0.018), Vec3::new(m.x1 - 0.018, shelf, back - 0.01));
                self.shelf_items(m.x0 + 0.04, m.x1 - 0.04, y0 + 0.018, shelf - y0 - 0.06, back - 0.03)?;
                self.shelf_items(m.x0 + 0.04, m.x1 - 0.04, shelf, y1 - shelf - 0.08, back - 0.03)?;
            } else {
                self.cuboid(carcass, Vec3::new(m.x0, r.kick, 0.0), Vec3::new(m.x1, r.under(), back));
            }
        }
        let z0 = if self.island { -0.018 } else { 0.0 };
        if self.island {
            self.rounded(s.front, Vec3::new(r.x0, 0.0, z0), Vec3::new(r.x1, r.under(), 0.0), 0.002);
        }
        for (k, x) in [(0, r.x0), (1, r.x1)] {
            if !r.walls[k] {
                let (a, b) = if k == 0 { (x, x + 0.018) } else { (x - 0.018, x) };
                self.rounded(s.front, Vec3::new(a, 0.0, z0), Vec3::new(b, r.under(), r.face), 0.002);
            }
        }
        let (y0, y1) = (r.kick + s.gap, r.under() - s.gap);
        for m in modules {
            let (x0, x1) = (m.x0 + s.gap * 0.5, m.x1 - s.gap * 0.5);
            let w = x1 - x0;
            match m.role {
                Role::Doors | Role::Sink => {
                    let top = if m.role == Role::Sink && self.chance(0.4) {
                        let h = self.r(0.1, 0.15);
                        self.front(s, Vec2::new(x0, y1 - h), Vec2::new(x1, y1), Pull::Drawer, false)?;
                        y1 - h - s.gap
                    } else {
                        y1
                    };
                    self.doors(s, x0, x1, y0, top, false)?;
                }
                Role::Drawers(n) => {
                    let graduated = self.chance(0.5);
                    let weights: Vec<f32> = (0..n).map(|i| if graduated { 1.0 + 0.35 * i as f32 } else { 1.0 }).collect();
                    let total: f32 = weights.iter().sum::<f32>();
                    let mut y = y1;
                    for wgt in weights {
                        let h = (y1 - y0 + s.gap) * wgt / total;
                        let open = self.chance(0.07);
                        self.front(s, Vec2::new(x0, y - h + s.gap), Vec2::new(x1, y), Pull::Drawer, open)?;
                        y -= h;
                    }
                }
                Role::DrawerDoor | Role::Cooktop => {
                    let h = self.r(0.12, 0.18);
                    self.front(s, Vec2::new(x0, y1 - h), Vec2::new(x1, y1), Pull::Drawer, false)?;
                    if m.role == Role::Cooktop && w > 0.55 {
                        let h2 = (y1 - h - s.gap - y0) * 0.5;
                        self.front(s, Vec2::new(x0, y1 - h - s.gap - h2), Vec2::new(x1, y1 - h - s.gap), Pull::Drawer, false)?;
                        self.front(s, Vec2::new(x0, y0), Vec2::new(x1, y1 - h - 2.0 * s.gap - h2), Pull::Drawer, false)?;
                    } else {
                        self.doors(s, x0, x1, y0, y1 - h - s.gap, false)?;
                    }
                }
                Role::Oven => self.oven(s, x0, x1, y0, y1)?,
                Role::Dishwasher => {
                    if self.chance(0.6) {
                        self.front(s, Vec2::new(x0, y0), Vec2::new(x1, y1), Pull::Drawer, false)?;
                    } else {
                        let steel = self.worn(brushed(Vec3::splat(0.62), 0.3, Grain::V))?;
                        let z = r.face;
                        self.rounded(steel, Vec3::new(x0, y0, z - s.thick), Vec3::new(x1, y1, z), 0.003);
                        let dark = self.mat(Material::plastic(Vec3::splat(0.02), 0.3));
                        self.cuboid(dark, Vec3::new(x0 + 0.05, y1 - 0.07, z), Vec3::new(x1 - 0.05, y1 - 0.02, z + 0.002));
                        self.bar(steel, Vec3::new(x0 + 0.08, y1 - 0.1, z), Vec3::new(x1 - 0.08, y1 - 0.1, z), Handle::Bar);
                    }
                }
                Role::Filler => {
                    let (a, b) = (m.x0, m.x1);
                    self.rounded(s.front, Vec3::new(a, y0, back), Vec3::new(b, y1, r.face), 0.001);
                }
                Role::Open => {}
            }
        }
        Ok(())
    }

    fn doors(&mut self, s: &Style, x0: f32, x1: f32, y0: f32, y1: f32, wall: bool) -> Result<()> {
        if x1 - x0 > 0.55 {
            let mid = (x0 + x1) * 0.5;
            self.front(s, Vec2::new(x0, y0), Vec2::new(mid - s.gap * 0.5, y1), Pull::Door { right: true, wall }, false)?;
            self.front(s, Vec2::new(mid + s.gap * 0.5, y0), Vec2::new(x1, y1), Pull::Door { right: false, wall }, false)?;
        } else {
            let right = self.chance(0.5);
            self.front(s, Vec2::new(x0, y0), Vec2::new(x1, y1), Pull::Door { right, wall }, false)?;
        }
        Ok(())
    }

    fn front(&mut self, s: &Style, lo: Vec2, hi: Vec2, pull: Pull, open: bool) -> Result<()> {
        let (x0, x1, y0, y1) = (lo.x, hi.x, lo.y, hi.y);
        let pulled = if open { self.r(0.01, 0.07) } else { 0.0 };
        let j = Vec3::new(self.r(-0.0006, 0.0006), self.r(-0.0006, 0.0006), 0.0);
        let z = self.run.face + pulled;
        let (min, max) = (Vec3::new(x0, y0, z - s.thick) + j, Vec3::new(x1, y1, z) + j);
        if s.frame > 0.0 && (x1 - x0) > 3.0 * s.frame && (y1 - y0) > 3.0 * s.frame {
            let f = s.frame.min((y1 - y0) * 0.3);
            let m = s.front;
            self.rounded(m, min, Vec3::new(min.x + f, max.y, max.z), s.radius);
            self.rounded(m, Vec3::new(max.x - f, min.y, min.z), max, s.radius);
            self.rounded(m, Vec3::new(min.x + f, max.y - f, min.z), Vec3::new(max.x - f, max.y, max.z), s.radius);
            self.rounded(m, Vec3::new(min.x + f, min.y, min.z), Vec3::new(max.x - f, min.y + f, max.z), s.radius);
            self.rounded(m, Vec3::new(min.x + f, min.y + f, min.z), Vec3::new(max.x - f, max.y - f, max.z - 0.006), 0.001);
        } else {
            self.rounded(s.front, min, max, s.radius);
        }
        self.fronts.push((min, max));
        if pulled > 0.0 {
            let sides = self.mat(Material::plastic(Vec3::splat(0.75), 0.5));
            let (a, b) = (min.x + 0.03, max.x - 0.03);
            let (top, bottom) = (max.y - 0.04, min.y + 0.02);
            for x in [a, b - 0.012] {
                self.cuboid(sides, Vec3::new(x, bottom, z - s.thick - 0.3), Vec3::new(x + 0.012, top, z - s.thick));
            }
        }
        let c = (min + max) * 0.5;
        let (a, b) = match pull {
            Pull::Drawer => {
                let y = if max.y - min.y > 0.25 { max.y - 0.06 } else { c.y };
                let len = s.bar.min(max.x - min.x - 0.1);
                (Vec3::new(c.x - len * 0.5, y, z), Vec3::new(c.x + len * 0.5, y, z))
            }
            Pull::Door { right, wall } => {
                let x = if right { max.x - 0.045 } else { min.x + 0.045 };
                let len = s.bar.min(max.y - min.y - 0.1);
                let (lo, hi) = if wall { (min.y + 0.04, min.y + 0.04 + len) } else { (max.y - 0.04 - len, max.y - 0.04) };
                if s.upright {
                    (Vec3::new(x, lo, z), Vec3::new(x, hi, z))
                } else {
                    let y = if wall { min.y + 0.05 } else { max.y - 0.05 };
                    let len = len.min(max.x - min.x - 0.1) * 0.6;
                    let x = if right { max.x - 0.04 - len * 0.5 } else { min.x + 0.04 + len * 0.5 };
                    (Vec3::new(x - len * 0.5, y, z), Vec3::new(x + len * 0.5, y, z))
                }
            }
        };
        match s.handle {
            Handle::Knob => {
                let p = if matches!(pull, Pull::Door { .. }) && !s.upright {
                    (a + b) * 0.5
                } else {
                    if a.y == b.y { (a + b) * 0.5 } else { b }
                };
                self.knob(s.metal, p, 0.7 + s.bar);
            }
            Handle::Edge => {
                let (l, r) = if matches!(pull, Pull::Drawer) { (a.x, b.x) } else { (a.x.min(b.x) - 0.06, a.x.max(b.x) + 0.06) };
                let (l, r) = (l.max(min.x + 0.01), r.min(max.x - 0.01));
                let wall = matches!(pull, Pull::Door { wall: true, .. });
                let y = if wall { min.y } else { max.y };
                let lo = if wall { y - 0.006 } else { y - 0.02 };
                self.rounded(s.metal, Vec3::new(l, lo, z - 0.004), Vec3::new(r, lo + 0.026, z + 0.016), 0.002);
            }
            Handle::None => {}
            h => {
                if a.y == b.y && b.x - a.x > 0.2 && a.y < self.run.top {
                    self.bars.push((a, b));
                }
                self.bar(s.metal, a, b, h)
            }
        }
        Ok(())
    }

    fn bar(&mut self, m: MaterialId, a: Vec3, b: Vec3, h: Handle) {
        let out = Vec3::Z * 0.03;
        let along = (b - a).normalize_or(Vec3::X);
        match h {
            Handle::Square => {
                let (lo, hi) = (a - along * 0.015 + out - Vec3::splat(0.006), b + along * 0.015 + out + Vec3::splat(0.006));
                self.rounded(m, lo.min(hi), lo.max(hi), 0.002);
                for p in [a, b] {
                    self.cuboid(m, p - Vec3::new(0.005, 0.005, 0.0), p + Vec3::new(0.005, 0.005, 0.026));
                }
            }
            Handle::DPull => {
                let r = 0.0045;
                let bend = 0.012;
                let path = [
                    a,
                    a + out * 0.6,
                    a + out - out * 0.15 + along * bend * 0.3,
                    a + out + along * bend,
                    b + out - along * bend,
                    b + out - out * 0.15 - along * bend * 0.3,
                    b + out * 0.6,
                    b,
                ];
                self.mesh(m).tube(&path, r, 10, false);
            }
            _ => {
                let r = 0.006;
                let (p, q) = (a - along * 0.02 + out, b + along * 0.02 + out);
                self.mesh(m).tube(&[p, q], r, 12, false);
                for e in [p, q] {
                    self.mesh(m).add(&Mesh::uv_sphere(r, 12, 6), at(e));
                }
                for e in [a, b] {
                    self.mesh(m).tube(&[e, e + out], 0.0045, 10, false);
                }
            }
        }
    }

    fn knob(&mut self, m: MaterialId, p: Vec3, scale: f32) {
        let s = scale.clamp(0.8, 1.2);
        let profile: Vec<Vec2> = [(0.0, 0.0), (0.007, 0.0), (0.006, 0.012), (0.012, 0.018), (0.015, 0.024), (0.014, 0.03), (0.0, 0.032)]
            .iter()
            .map(|&(r, y)| Vec2::new(r, y) * s)
            .collect();
        self.mesh(m).lathe(&profile, 20, at(p) * Affine3A::from_rotation_x(FRAC_PI_2));
    }

    fn oven(&mut self, s: &Style, x0: f32, x1: f32, y0: f32, y1: f32) -> Result<()> {
        let z = self.run.face;
        let body = if self.chance(0.5) {
            self.worn(brushed(Vec3::splat(0.62), self.r(0.2, 0.35), Grain::V))?
        } else {
            self.worn(Material::plastic(Vec3::splat(0.02), 0.15))?
        };
        let dark = self.mat(Material::plastic(Vec3::splat(0.01), 0.05));
        let strip = self.r(0.08, 0.12);
        let top = y1 - strip;
        let drawer = if self.chance(0.5) { self.r(0.12, 0.16) } else { 0.0 };
        if drawer > 0.0 {
            self.front(s, Vec2::new(x0, y0), Vec2::new(x1, y0 + drawer), Pull::Drawer, false)?;
        }
        let door0 = y0 + drawer + if drawer > 0.0 { s.gap } else { 0.0 };
        self.rounded(body, Vec3::new(x0, door0, z - 0.02), Vec3::new(x1, top - 0.003, z), 0.003);
        self.rounded(dark, Vec3::new(x0 + 0.06, door0 + 0.08, z), Vec3::new(x1 - 0.06, top - 0.12, z + 0.002), 0.002);
        self.rounded(body, Vec3::new(x0, top, z - 0.02), Vec3::new(x1, y1, z), 0.002);
        self.bar(body, Vec3::new(x0 + 0.05, top - 0.05, z), Vec3::new(x1 - 0.05, top - 0.05, z), Handle::Bar);
        self.bars.push((Vec3::new(x0 + 0.05, top - 0.05, z), Vec3::new(x1 - 0.05, top - 0.05, z)));
        let knobs = self.mat(Material::plastic(Vec3::splat(self.r(0.02, 0.6)), 0.4));
        let cy = top + strip * 0.5;
        for k in [0.12, 0.22, 0.78, 0.88] {
            self.knob(knobs, Vec3::new(x0 + (x1 - x0) * k, cy - 0.016, z), 1.1);
        }
        self.cuboid(dark, Vec3::new(x0 + (x1 - x0) * 0.4, cy - 0.015, z), Vec3::new(x0 + (x1 - x0) * 0.6, cy + 0.015, z + 0.002));
        Ok(())
    }
}

#[derive(Clone, Copy, Debug)]
enum Pull {
    Drawer,
    Door { right: bool, wall: bool },
}

impl Build<'_> {
    fn countertop(&mut self, m: MaterialId, holes: &[(f32, f32, f32, f32)], rt: f32, rb: f32) {
        let r = self.run;
        let (x0, x1) = r.top_x();
        let (y0, y1) = (r.under(), r.top);
        let zb = r.depth - 0.05;
        let mut holes = holes.to_vec();
        holes.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut x = x0;
        for &(hx0, hx1, hz0, hz1) in &holes {
            if hx0 > x {
                self.slab(m, Vec3::new(x, y0, 0.0), Vec3::new(hx0, y1, zb));
            }
            self.slab(m, Vec3::new(hx0, y0, 0.0), Vec3::new(hx1, y1, hz0));
            self.slab(m, Vec3::new(hx0, y0, hz1), Vec3::new(hx1, y1, zb));
            x = hx1;
        }
        if x1 > x {
            self.slab(m, Vec3::new(x, y0, 0.0), Vec3::new(x1, y1, zb));
        }
        let back = if self.island { -0.018 - r.back_over } else { 0.0 };
        if back < 0.0 {
            self.slab(m, Vec3::new(x0, y0, back), Vec3::new(x1, y1, 0.0));
        }
        let profile = edge_profile(zb, r.depth, y0, y1, rt, rb);
        self.mesh(m).add(&sweep_x(&profile, x0, x1), Affine3A::IDENTITY);
        self.block(Vec3::new(x0 - 0.02, 0.0, back), Vec3::new(x1 + 0.02, y0 - 0.005, r.depth));
    }

    fn sink(&mut self, m: &Module) -> Result<(f32, f32, f32, f32)> {
        let r = self.run;
        let w = m.x1 - m.x0;
        let cw = w - self.r(0.1, 0.16);
        let cx = (m.x0 + m.x1) * 0.5;
        let (hx0, hx1) = (cx - cw * 0.5, cx + cw * 0.5);
        let hz0 = r.splash + self.r(0.08, 0.12);
        let hz1 = r.depth - self.r(0.07, 0.1);
        let steel = match (self.kind, self.below(5)) {
            (Kind::Lab, 0..=2) => Material::plastic(Vec3::splat(0.03), 0.35),
            (_, 0) => Material::plastic(Vec3::splat(0.85), 0.08),
            (_, 1) => Material::plastic(Vec3::new(0.06, 0.06, 0.065), 0.5),
            _ => brushed(Vec3::splat(0.65), self.r(0.2, 0.35), Grain::U).worn(0.6, 0.0, 0.0),
        };
        let metal = steel.metallic > 0.5;
        let basin = self.worn(steel)?;
        let wt = if metal { 0.003 } else { 0.01 };
        let depth = self.r(0.15, 0.22);
        let drop_in = metal && self.chance(0.55);
        let rim = if drop_in { self.r(0.015, 0.03) } else { 0.0 };
        let yb = r.under() - depth;
        let (bx0, bx1, bz0, bz1) = (hx0, hx1, hz0, hz1);
        let y_top = if drop_in { r.top } else { r.under() };
        let wall = |b: &mut Self, min: Vec3, max: Vec3| b.cuboid(basin, min, max);
        wall(self, Vec3::new(bx0 - wt, yb, bz0 - wt), Vec3::new(bx0, y_top, bz1 + wt));
        wall(self, Vec3::new(bx1, yb, bz0 - wt), Vec3::new(bx1 + wt, y_top, bz1 + wt));
        wall(self, Vec3::new(bx0, yb, bz0 - wt), Vec3::new(bx1, y_top, bz0));
        wall(self, Vec3::new(bx0, yb, bz1), Vec3::new(bx1, y_top, bz1 + wt));
        wall(self, Vec3::new(bx0 - wt, yb - wt, bz0 - wt), Vec3::new(bx1 + wt, yb, bz1 + wt));
        let double = cw > 0.65 && self.chance(0.45);
        let drains: Vec<f32> = if double {
            let split = cx + self.r(-0.08, 0.08);
            wall(self, Vec3::new(split - wt, yb, bz0), Vec3::new(split + wt, y_top - 0.02, bz1));
            vec![(bx0 + split) * 0.5, (split + bx1) * 0.5]
        } else {
            vec![cx + self.r(-0.05, 0.05)]
        };
        let chrome = self.mat(Material::metal(Vec3::splat(0.85), 0.15));
        let hole = self.mat(Material::plastic(Vec3::splat(0.015), 0.5));
        let zc = (bz0 + bz1) * 0.5 + self.r(-0.03, 0.03);
        for x in drains {
            self.mesh(chrome).lathe(
                &[Vec2::new(0.0, 0.0), Vec2::new(0.042, 0.0), Vec2::new(0.042, 0.002), Vec2::new(0.034, 0.003)],
                28,
                at(Vec3::new(x, yb, zc)),
            );
            self.mesh(hole).add(&Mesh::cylinder(0.034, 0.003, 24), at(Vec3::new(x, yb + 0.0015, zc)));
        }
        let mut taken = (hx0 - 0.04, hx1 + 0.04);
        if drop_in {
            let top = r.top + 0.004;
            let (ox0, ox1, oz0, oz1) = (hx0 - rim, hx1 + rim, hz0 - rim, hz1 + rim);
            let board = self.r(0.3, 0.42);
            let side = if self.chance(0.5) { -1.0 } else { 1.0 };
            let has_board = self.chance(0.4) && {
                let (a, b) = if side < 0.0 { (ox0 - board, ox0) } else { (ox1, ox1 + board) };
                let (tx0, tx1) = r.top_x();
                a > tx0 + 0.02 && b < tx1 - 0.02
            };
            let (fx0, fx1) = match (has_board, side < 0.0) {
                (true, true) => (ox0 - board, ox1),
                (true, false) => (ox0, ox1 + board),
                _ => (ox0, ox1),
            };
            self.rounded(basin, Vec3::new(fx0, r.top, oz0), Vec3::new(fx1, top, hz0), 0.0015);
            self.rounded(basin, Vec3::new(fx0, r.top, hz1), Vec3::new(fx1, top, oz1), 0.0015);
            self.rounded(basin, Vec3::new(fx0, r.top, hz0), Vec3::new(hx0, top, hz1), 0.0015);
            self.rounded(basin, Vec3::new(hx1, r.top, hz0), Vec3::new(fx1, top, hz1), 0.0015);
            if has_board {
                let (a, b) = if side < 0.0 { (fx0 + 0.03, hx0 - 0.03) } else { (hx1 + 0.03, fx1 - 0.03) };
                let n = ((b - a) / 0.03) as usize;
                for k in 0..n {
                    let x = a + (k as f32 + 0.5) * (b - a) / n as f32;
                    self.rounded(basin, Vec3::new(x - 0.004, top, hz0 + 0.03), Vec3::new(x + 0.004, top + 0.003, hz1 - 0.03), 0.0015);
                }
            }
            taken = (fx0 - 0.02, fx1 + 0.02);
        }
        self.taken.push(taken);
        let deck = if drop_in { r.top + 0.004 } else { r.top };
        self.sink = Some((hx0, hx1, hz0, hz1));
        self.deck = deck;
        let fz = hz0 - if drop_in { rim * 0.5 } else { self.r(0.035, 0.05) };
        let fx = cx + if self.chance(0.2) { self.r(-0.15, 0.15) } else { 0.0 };
        self.faucet(Vec3::new(fx, deck, fz), (zc - fz).max(0.12))?;
        Ok((hx0, hx1, hz0, hz1))
    }

    fn faucet(&mut self, base: Vec3, reach: f32) -> Result<()> {
        let finish = match self.below(4) {
            0 => brushed(Vec3::splat(0.6), self.r(0.2, 0.35), Grain::U),
            1 if self.kind == Kind::Kitchen => Material::plastic(Vec3::splat(0.02), 0.4),
            _ => Material::metal(Vec3::splat(0.9), self.r(0.03, 0.1)),
        };
        let m = self.worn(finish)?;
        let rad = self.r(0.011, 0.016);
        self.mesh(m).lathe(
            &[Vec2::new(0.0, 0.0), Vec2::new(0.03, 0.0), Vec2::new(0.029, 0.01), Vec2::new(rad + 0.004, 0.04), Vec2::new(0.0, 0.042)],
            24,
            at(base),
        );
        let lab = self.kind == Kind::Lab;
        let u = self.f32();
        let mut path = Vec::new();
        if u < 0.55 || lab {
            let rise = if lab { self.r(0.3, 0.45) } else { self.r(0.15, 0.3) };
            let radius = (reach * 0.5).clamp(0.06, 0.12);
            let col = base + Vec3::Y * rise;
            path.push(base + Vec3::Y * 0.03);
            for k in 0..=14 {
                let t = PI * k as f32 / 14.0;
                path.push(col + Vec3::new(0.0, radius * t.sin(), radius - radius * t.cos()));
            }
            path.push(col + Vec3::new(0.0, -self.r(0.03, 0.08), 2.0 * radius));
        } else {
            let rise = self.r(0.1, 0.18);
            let col = base + Vec3::Y * rise;
            path.extend([
                base + Vec3::Y * 0.03,
                col,
                col + Vec3::new(0.0, 0.02, 0.03),
                col + Vec3::new(0.0, 0.03, reach * 0.6),
                col + Vec3::new(0.0, 0.015, reach),
            ]);
        }
        let end = *path.last().unwrap();
        self.mesh(m).tube(&spline(&path, 4), rad, 16, false);
        self.mesh(m).add(&Mesh::cylinder(rad * 0.9, 0.012, 16), at(end - Vec3::Y * 0.004));
        if self.chance(0.6) {
            let p = base + Vec3::new(0.035, 0.05, 0.0);
            self.mesh(m).add(&Mesh::cylinder(0.014, 0.03, 16), at(p) * Affine3A::from_rotation_z(FRAC_PI_2));
            let tilt = Quat::from_rotation_z(self.r(-0.2, 0.3)) * Quat::from_rotation_y(self.r(-0.4, 0.4));
            self.mesh(m).rounded_box(
                Vec3::new(0.012, 0.012, 0.09),
                0.004,
                2,
                Affine3A::from_rotation_translation(tilt, p + Vec3::new(0.02, 0.01, 0.035)),
            );
        } else {
            for s in [-1.0, 1.0] {
                let p = base + Vec3::new(s * self.r(0.08, 0.1), 0.0, 0.0);
                self.mesh(m).lathe(
                    &[Vec2::new(0.0, 0.0), Vec2::new(0.022, 0.0), Vec2::new(0.018, 0.012), Vec2::new(0.009, 0.05), Vec2::new(0.0, 0.052)],
                    18,
                    at(p),
                );
                let blade = if lab { Vec3::new(0.012, 0.008, 0.11) } else { Vec3::new(0.06, 0.012, 0.012) };
                self.mesh(m).rounded_box(blade, 0.004, 2, at(p + Vec3::new(0.0, 0.055, if lab { 0.04 } else { 0.0 })));
            }
        }
        let (lo, hi) = path.iter().fold((base, base), |(a, b), &p| (a.min(p), b.max(p)));
        self.block(lo - Vec3::splat(0.03), hi + Vec3::splat(0.03));
        Ok(())
    }

    fn cooktop(&mut self, m: &Module) -> Result<()> {
        let r = self.run;
        let w = (m.x1 - m.x0 - self.r(0.0, 0.04)).min(0.9);
        let d = self.r(0.48, 0.52).min(r.depth - r.splash - 0.08);
        let c = Vec3::new((m.x0 + m.x1) * 0.5, r.top, r.splash + 0.03 + (r.depth - 0.05 - r.splash - 0.03) * 0.5);
        let n = if w > 0.75 { 5 } else { 4 };
        let mut burners: Vec<(Vec2, f32)> = vec![
            (Vec2::new(-w * 0.25, -d * 0.22), self.r(0.07, 0.09)),
            (Vec2::new(w * 0.25, -d * 0.22), self.r(0.06, 0.08)),
            (Vec2::new(-w * 0.25, d * 0.22), self.r(0.06, 0.08)),
            (Vec2::new(w * 0.25, d * 0.22), self.r(0.08, 0.11)),
        ];
        if n == 5 {
            for b in &mut burners {
                b.0.x *= 1.35;
            }
            burners.push((Vec2::ZERO, 0.1));
        }
        if self.chance(0.55) {
            let seed = self.seed();
            let t = self.scene.add_texture(cooktop_texture(Vec2::new(w, d), &burners, seed))?;
            let glass = self.worn(Material::plastic(Vec3::ONE, 0.04).base_texture(t).uv_scale(Vec2::new(1.0 / w, 1.0 / d)))?;
            self.mesh(glass).rounded_box(Vec3::new(w, 0.006, d), 0.003, 2, at(c + Vec3::Y * 0.003));
        } else {
            let plate = self.worn(Material::metal(Vec3::splat(0.6), 0.3).worn(0.5, 0.3, 0.0))?;
            self.mesh(plate).rounded_box(Vec3::new(w, 0.01, d), 0.004, 2, at(c + Vec3::Y * 0.005));
            let crown = self.mat(Material::metal(Vec3::splat(0.35), 0.5));
            let cap = self.mat(Material::plastic(Vec3::splat(0.03), 0.35));
            let iron = self.mat(Material::plastic(Vec3::splat(0.03), 0.65));
            let y = r.top + 0.01;
            for &(p, s) in &burners {
                let s = s * 0.6;
                let q = c + Vec3::new(p.x, 0.0, p.y);
                self.mesh(crown).lathe(
                    &[Vec2::new(0.0, 0.0), Vec2::new(s, 0.0), Vec2::new(s, 0.018), Vec2::new(0.0, 0.018)],
                    24,
                    at(Vec3::new(q.x, y, q.z)),
                );
                self.mesh(cap).lathe(
                    &[Vec2::new(0.0, 0.0), Vec2::new(s * 0.85, 0.0), Vec2::new(s * 0.8, 0.006), Vec2::new(0.0, 0.009)],
                    24,
                    at(Vec3::new(q.x, y + 0.018, q.z)),
                );
            }
            let gy = y + 0.035;
            for half in [-1.0f32, 1.0] {
                let (gx0, gx1) = if half < 0.0 { (c.x - w * 0.5 + 0.01, c.x - 0.005) } else { (c.x + 0.005, c.x + w * 0.5 - 0.01) };
                let (gz0, gz1) = (c.z - d * 0.5 + 0.01, c.z + d * 0.5 - 0.01);
                let corners = [Vec3::new(gx0, gy, gz0), Vec3::new(gx1, gy, gz0), Vec3::new(gx1, gy, gz1), Vec3::new(gx0, gy, gz1)];
                self.mesh(iron).tube(&corners, 0.005, 6, true);
                for k in 0..4 {
                    let a = corners[k];
                    let b = corners[(k + 1) % 4];
                    let mid = (a + b) * 0.5;
                    let inward = (Vec3::new((gx0 + gx1) * 0.5, gy, (gz0 + gz1) * 0.5) - mid).normalize() * 0.08;
                    self.mesh(iron).tube(&[mid, mid + inward], 0.004, 6, false);
                    self.mesh(iron).tube(&[a, a + Vec3::new(0.0, -0.035, 0.0)], 0.005, 6, false);
                }
            }
            let knobs = self.mat(Material::plastic(Vec3::splat(self.r(0.02, 0.5)), 0.4));
            for k in 0..n {
                let x = c.x - w * 0.4 + w * 0.8 * k as f32 / (n - 1) as f32;
                self.mesh(knobs).lathe(
                    &[Vec2::new(0.0, 0.0), Vec2::new(0.018, 0.0), Vec2::new(0.016, 0.02), Vec2::new(0.0, 0.022)],
                    18,
                    at(Vec3::new(x, r.top + 0.01, c.z + d * 0.5 - 0.025)),
                );
            }
        }
        self.taken.push((c.x - w * 0.5 - 0.03, c.x + w * 0.5 + 0.03));
        self.block(Vec3::new(c.x - w * 0.5, r.top, c.z - d * 0.5), Vec3::new(c.x + w * 0.5, r.top + 0.05, c.z + d * 0.5));
        Ok(())
    }
}

impl Build<'_> {
    fn backsplash(&mut self, above: Above, up: f32, top_mat: MaterialId, top_kind: TopKind) -> Result<()> {
        let r = self.run;
        let (x0, x1) = r.top_x();
        let full = if above == Above::Cabinets { up - r.top } else { self.r(0.4, 0.65).min(up - r.top - 0.02) };
        let u = self.f32();
        let kind = match self.kind {
            Kind::Kitchen => match u {
                u if u < 0.45 => Splash::Tiles,
                u if u < 0.53 => Splash::Dirty,
                u if u < 0.75 => Splash::Paint,
                u if u < 0.85 => Splash::Steel,
                _ => Splash::Slab,
            },
            Kind::Workshop => match u {
                u if u < 0.5 => Splash::Pegboard,
                u if u < 0.7 => Splash::Plywood,
                u if u < 0.9 => Splash::Paint,
                _ => Splash::Steel,
            },
            Kind::Lab => match u {
                u if u < 0.35 => Splash::Tiles,
                u if u < 0.75 => Splash::Paint,
                _ => Splash::Steel,
            },
        };
        let kind = if kind == Splash::Slab && matches!(top_kind, TopKind::Steel | TopKind::Plywood) { Splash::Paint } else { kind };
        let (thick, height) = match kind {
            Splash::Tiles => {
                let tiles = self.tiles(full);
                let seed = self.seed();
                let (c, rough, n) = tiles.textures(seed);
                let (c, rough, n) = (self.scene.add_texture(c)?, self.scene.add_texture(rough)?, self.scene.add_texture(n)?);
                let rep = tiles.repeat();
                let mut m = Material::plastic(Vec3::ONE, 1.0).base_texture(c).normal_map(n).uv_scale(Vec2::ONE / rep);
                m.metallic_roughness_texture = Some(rough);
                let m = self.worn(m)?;
                let start = if self.chance(0.5) { x0 } else { x0 - self.r(0.0, rep.x) };
                let mesh = world_box(Vec3::new(x0 - start, 0.0, 0.0), Vec3::new(x1 - start, full, 0.01));
                self.mesh(m).add(&mesh, at(Vec3::new(start, r.top, 0.0)));
                (0.01, full)
            }
            Splash::Dirty => {
                let m = match self.named(&["dirty_tiles"])? {
                    Some(m) => m,
                    None => self.mat(Material::plastic(Vec3::splat(0.8), 0.2)),
                };
                self.mesh(m).add(&world_box(Vec3::new(x0, 0.0, 0.0), Vec3::new(x1, full, 0.01)), at(Vec3::new(0.0, r.top, 0.0)));
                (0.01, full)
            }
            Splash::Slab => {
                let h = if self.chance(0.5) { full } else { self.r(0.08, 0.15) };
                self.slab(top_mat, Vec3::new(x0, r.top, 0.0), Vec3::new(x1, r.top + h, 0.02));
                (0.02, h)
            }
            Splash::Steel => {
                let m = self.worn(brushed(Vec3::splat(0.62), self.r(0.35, 0.5), Grain::U).worn(0.4, 0.0, 0.0))?;
                let h = if self.chance(0.6) { full } else { self.r(0.3, 0.5).min(full) };
                self.slab(m, Vec3::new(x0, r.top, 0.0), Vec3::new(x1, r.top + h, 0.003));
                (0.003, h)
            }
            Splash::Paint => {
                if self.chance(0.5) && top_kind != TopKind::Plywood {
                    let h = self.r(0.05, 0.12);
                    self.slab(top_mat, Vec3::new(x0, r.top, 0.0), Vec3::new(x1, r.top + h, 0.02));
                    (0.02, h)
                } else {
                    (0.0, 0.0)
                }
            }
            Splash::Plywood => {
                let m = match self.named(&["stained_pine", "japanese_sycamore", "wood_table_001"])? {
                    Some(m) => m,
                    None => self.mat(Material::plastic(Vec3::new(0.6, 0.47, 0.32), 0.7)),
                };
                self.plain.apply(self.scene, m, &mut self.rng.borrow_mut())?;
                let h = full.max(0.5).min(up - r.top - 0.01);
                self.slab(m, Vec3::new(x0, r.top, 0.0), Vec3::new(x1, r.top + h, 0.018));
                (0.018, h)
            }
            Splash::Pegboard => {
                let h = (up - r.top - 0.03).min(self.r(0.6, 1.0));
                let (a, b) = (x0 + self.r(0.0, 0.3), x1 - self.r(0.0, 0.3));
                self.pegboard(a, b, r.top + 0.02, r.top + h)?;
                (0.026, h)
            }
        };
        self.run.splash = thick;
        if thick > 0.0 {
            self.obstacle(Vec3::new(x0, r.top, 0.0), Vec3::new(x1, r.top + height.max(0.05), thick));
        }
        Ok(())
    }

    fn tiles(&mut self, height: f32) -> Tiles {
        let (tile, bond) = match self.below(6) {
            0 | 1 => (Vec2::new(0.15, 0.075), 0.5),
            2 => (Vec2::splat(self.pick(&[0.1, 0.15, 0.2])), if self.chance(0.2) { 0.5 } else { 0.0 }),
            3 => (Vec2::new(0.3, 0.1), self.pick(&[0.5, 0.33, 0.0])),
            4 => (Vec2::new(0.065, 0.2), 0.0),
            _ => (Vec2::splat(self.r(0.024, 0.05)), 0.0),
        };
        let tile = if self.kind == Kind::Lab { Vec2::splat(0.1) } else { tile };
        let cols = ((0.8 / tile.x).round() as u32).max(2);
        let cols = if bond == 0.33 { cols.div_ceil(3) * 3 } else { cols };
        let rows = (((height + 0.01) / tile.y).ceil() as u32).max(2);
        let rows = if bond == 0.33 { rows.div_ceil(3) * 3 } else { rows + rows % 2 };
        let color = match self.below(9) {
            0..=3 => Vec3::new(0.86, 0.86, 0.84),
            4 => Vec3::new(0.8, 0.75, 0.62),
            5 => Vec3::splat(0.45),
            6 => Vec3::new(0.25, 0.42, 0.38),
            7 => Vec3::new(0.12, 0.2, 0.38),
            _ => Vec3::splat(0.04),
        };
        let grout_color = match self.below(4) {
            0 | 1 => Vec3::splat(0.75),
            2 => Vec3::splat(0.45),
            _ => Vec3::splat(0.12),
        };
        Tiles {
            tile,
            grout: self.r(0.0015, 0.004).min(tile.x * 0.08),
            bond,
            cols,
            rows,
            color: color * self.r(0.92, 1.05),
            grout_color,
            variation: if self.chance(0.2) { self.r(0.08, 0.2) } else { self.r(0.01, 0.05) },
            gloss: self.r(0.05, 0.3),
            tilt: if self.chance(0.2) { 0.02 } else { 0.006 },
        }
    }

    fn pegboard(&mut self, x0: f32, x1: f32, y0: f32, y1: f32) -> Result<()> {
        let palette = [Vec3::new(0.42, 0.29, 0.17), Vec3::new(0.85, 0.84, 0.8), Vec3::splat(0.3), Vec3::new(0.1, 0.18, 0.35)];
        let color = self.pick(&palette);
        let dots = self.scene.add_texture(texture(32, 32, move |u, v| {
            let d = Vec2::new(u - 0.5, v - 0.5).length();
            srgb(if d < 0.12 { Vec3::splat(0.04) } else { color })
        }))?;
        let pitch = 0.0254;
        let board = self.worn(Material::plastic(Vec3::ONE, 0.7).base_texture(dots).uv_scale(Vec2::splat(1.0 / pitch)))?;
        let (xs, ys) = (x0 - pitch * 0.5, y0 - pitch * 0.5);
        let mesh = world_box(Vec3::new(x0 - xs, y0 - ys, 0.02), Vec3::new(x1 - xs, y1 - ys, 0.026));
        self.mesh(board).add(&mesh, at(Vec3::new(xs, ys, 0.0)));
        let wood = self.mat(Material::plastic(Vec3::new(0.5, 0.38, 0.25), 0.7));
        self.cuboid(wood, Vec3::new(x0, y0, 0.0), Vec3::new(x1, y0 + 0.03, 0.02));
        self.cuboid(wood, Vec3::new(x0, y1 - 0.03, 0.0), Vec3::new(x1, y1, 0.02));
        let hook = self.mat(Material::metal(Vec3::splat(0.7), 0.3));
        let steel = self.worn(Material::metal(Vec3::splat(0.6), 0.35))?;
        let grips = [Vec3::new(0.5, 0.05, 0.03), Vec3::new(0.6, 0.45, 0.05), Vec3::new(0.05, 0.1, 0.3), Vec3::splat(0.04)];
        let grip = self.pick(&grips);
        let grip = self.mat(Material::plastic(grip, 0.5));
        let handle = self.mat(Material::plastic(Vec3::new(0.5, 0.33, 0.18), 0.55));
        let z = 0.026;
        let mut y = y1 - 0.06;
        while y > self.run.top + 0.35 {
            let mut x = x0 + self.r(0.03, 0.12);
            loop {
                let kind = self.below(6);
                let w = [0.04, 0.05, 0.12, 0.06, 0.1, 0.1][kind];
                if x + w > x1 - 0.03 {
                    break;
                }
                let p = Vec3::new(x + w * 0.5, y, z);
                if self.chance(0.75) {
                    self.mesh(hook).tube(&[p, p + Vec3::new(0.0, 0.0, 0.05), p + Vec3::new(0.0, 0.012, 0.06)], 0.0025, 6, false);
                    let hang = p + Vec3::new(0.0, 0.0, 0.03);
                    let low = (y - self.run.top - 0.3).max(0.12);
                    self.tool(kind, hang, low, steel, grip, handle);
                }
                x += w + self.r(0.03, 0.12);
            }
            y -= self.r(0.2, 0.32);
        }
        Ok(())
    }

    fn tool(&mut self, kind: usize, hang: Vec3, low: f32, steel: MaterialId, grip: MaterialId, handle: MaterialId) {
        match kind {
            0 => {
                let m = if self.chance(0.5) { grip } else { handle };
                let profile =
                    [Vec2::new(0.0, 0.0), Vec2::new(0.012, 0.005), Vec2::new(0.014, 0.08), Vec2::new(0.009, 0.1), Vec2::new(0.0, 0.1)];
                self.mesh(m).lathe(&profile, 12, at(hang - Vec3::Y * 0.1));
                let tip = self.r(0.18, 0.26).min(low);
                self.mesh(steel).tube(&[hang - Vec3::Y * 0.1, hang - Vec3::Y * tip], 0.003, 8, false);
            }
            1 => {
                let len = self.r(0.15, 0.25).min(low);
                self.mesh(steel).rounded_box(Vec3::new(0.016, len, 0.005), 0.0025, 2, at(hang - Vec3::Y * (len * 0.5)));
                self.mesh(steel).add(&Mesh::cylinder(0.016, 0.006, 16), at(hang - Vec3::Y * len) * Affine3A::from_rotation_x(FRAC_PI_2));
            }
            2 => {
                let len = self.r(0.25, 0.32).min(low + 0.03);
                self.mesh(handle).rounded_box(Vec3::new(0.022, len, 0.014), 0.006, 2, at(hang - Vec3::Y * (len * 0.5 - 0.03)));
                self.mesh(steel).rounded_box(Vec3::new(0.11, 0.026, 0.026), 0.004, 2, at(hang + Vec3::Y * 0.03));
            }
            3 => {
                for s in [-1.0f32, 1.0] {
                    self.mesh(grip).tube(
                        &[hang + Vec3::new(s * 0.004, -0.02, 0.0), hang + Vec3::new(s * 0.015, -0.13, 0.0)],
                        0.005,
                        8,
                        false,
                    );
                }
                self.mesh(steel).rounded_box(Vec3::new(0.016, 0.05, 0.008), 0.003, 2, at(hang + Vec3::Y * 0.01));
            }
            4 => {
                let colors = [Vec3::new(0.6, 0.4, 0.05), Vec3::splat(0.1), Vec3::new(0.5, 0.05, 0.03)];
                let color = self.pick(&colors);
                let m = self.mat(Material::plastic(color, 0.5));
                let r = self.r(0.03, 0.05);
                let ring: Vec<Vec3> = (0..20)
                    .map(|k| {
                        let a = k as f32 * TAU / 20.0;
                        hang + Vec3::new(a.cos() * r, -r + a.sin() * r, 0.004 * (k % 2) as f32)
                    })
                    .collect();
                self.mesh(m).tube(&ring, 0.005, 8, true);
            }
            _ => {
                self.mesh(handle).rounded_box(Vec3::new(0.1, 0.07, 0.022), 0.008, 2, at(hang - Vec3::Y * 0.03));
                let len = self.r(0.2, 0.3).min(low);
                self.mesh(steel).cuboid(hang + Vec3::new(-0.05, -len, -0.001), hang + Vec3::new(0.05, -0.065, 0.001));
            }
        }
    }

    fn outlet(&mut self, x: f32, y: f32, double: bool) -> Result<()> {
        let z = self.run.splash;
        let colors = [Vec3::splat(0.85), Vec3::new(0.82, 0.8, 0.72), Vec3::splat(0.03), Vec3::splat(0.6)];
        let k = self.below(colors.len());
        let color = colors[k];
        let plate = self.worn(if k == 3 { Material::metal(color, 0.3) } else { Material::plastic(color, 0.35) })?;
        let dark = self.mat(Material::plastic(Vec3::splat(0.02), 0.6));
        let n = if double { 2 } else { 1 };
        let half = (n - 1) as f32 * 0.5;
        if self.chance(0.6) {
            let w = 0.08;
            self.rounded(
                plate,
                Vec3::new(x - w * n as f32 * 0.5, y - w * 0.5, z),
                Vec3::new(x + w * n as f32 * 0.5, y + w * 0.5, z + 0.009),
                0.003,
            );
            let recess = self.mat(Material::plastic(color * 0.8, 0.4));
            for k in 0..n {
                let c = Vec3::new(x + (k as f32 - half) * w, y, z + 0.009);
                self.mesh(recess).add(&Mesh::cylinder(0.022, 0.001, 24), at(c) * Affine3A::from_rotation_x(FRAC_PI_2));
                for s in [-1.0, 1.0] {
                    let hole = at(c + Vec3::new(s * 0.0095, 0.0, 0.0)) * Affine3A::from_rotation_x(FRAC_PI_2);
                    self.mesh(dark).add(&Mesh::cylinder(0.0025, 0.0012, 10), hole);
                }
            }
            self.outlets.push(Vec3::new(x, y, z + 0.01));
        } else {
            let w = 0.072;
            self.rounded(
                plate,
                Vec3::new(x - w * n as f32 * 0.5, y - 0.058, z),
                Vec3::new(x + w * n as f32 * 0.5, y + 0.058, z + 0.006),
                0.002,
            );
            for k in 0..n {
                let cx = x + (k as f32 - half) * w;
                for dy in [-0.02, 0.02] {
                    let c = Vec3::new(cx, y + dy, z + 0.006);
                    self.rounded(plate, c - Vec3::new(0.017, 0.016, 0.0), c + Vec3::new(0.017, 0.016, 0.004), 0.003);
                    for s in [-1.0, 1.0] {
                        self.cuboid(
                            dark,
                            c + Vec3::new(s * 0.006 - 0.001, -0.002, 0.0035),
                            c + Vec3::new(s * 0.006 + 0.001, 0.006, 0.0042),
                        );
                    }
                }
            }
            self.outlets.push(Vec3::new(x, y - 0.02, z + 0.01));
        }
        Ok(())
    }

    fn wall_cabinets(&mut self, s: &Style, bottom: f32, cooktop: Option<(f32, f32)>, hood: Option<(f32, f32)>) -> Result<()> {
        let r = self.run;
        let ceiling = self.room.size.y;
        let depth = self.r(0.3, 0.36);
        let height = if self.chance(0.3) { ceiling - bottom } else { self.r(0.55, 0.9).min(ceiling - bottom - 0.02) };
        let (mut a, mut b) = (r.x0, r.x1);
        if self.chance(0.4) {
            let len = self.r(0.6, (b - a).max(0.61)).min(b - a);
            if self.chance(0.5) {
                b = a + len;
            } else {
                a = b - len;
            }
        }
        let gaps: Vec<(f32, f32)> =
            [cooktop.map(|c| (c.0 - 0.02, c.1 + 0.02)), hood.map(|h| (h.0 - 0.05, h.1 + 0.05))].into_iter().flatten().collect();
        let carcass = if self.chance(0.6) { s.front } else { self.mat(Material::plastic(Vec3::splat(self.r(0.6, 0.85)), 0.5)) };
        let lit = self.chance(0.55);
        let glow = self.mat(Material::emissive(Vec3::ONE, 0.0));
        let strip = 0.012;
        let top = bottom + height;
        for (a, b) in split(a, b, &gaps, 0.3) {
            self.cuboid(carcass, Vec3::new(a, bottom, 0.0), Vec3::new(b, top, depth - s.thick));
            let n = ((b - a) / 0.6).round().max(1.0);
            let w = (b - a) / n;
            let saved = self.run.face;
            self.run.face = depth;
            for k in 0..n as usize {
                let (x0, x1) = (a + w * k as f32 + s.gap * 0.5, a + w * (k + 1) as f32 - s.gap * 0.5);
                self.doors(s, x0, x1, bottom + s.gap, top - s.gap, true)?;
            }
            self.run.face = saved;
            if lit {
                self.cuboid(glow, Vec3::new(a + 0.04, bottom - 0.004, depth - 0.06), Vec3::new(b - 0.04, bottom, depth - 0.06 + strip));
                self.strips = Some((glow, 2.0 * (bottom - r.top) / (PI * strip)));
            }
            self.above.push((a, b, bottom - 0.005));
            self.block(Vec3::new(a, bottom - 0.005, 0.0), Vec3::new(b, top, depth + 0.04));
        }
        if let Some(c) = cooktop {
            let y = bottom + self.r(0.0, 0.15);
            self.chimney_hood(c, y)?;
        }
        Ok(())
    }

    fn shelf(&mut self, y: f32, cooktop: Option<(f32, f32)>, hood: Option<(f32, f32)>) -> Result<()> {
        let r = self.run;
        let ceiling = self.room.size.y;
        let depth = self.r(0.2, 0.3);
        let thick = self.r(0.022, 0.04);
        let m = if self.kind != Kind::Kitchen && self.chance(0.5) {
            self.worn(brushed(Vec3::splat(0.6), 0.35, Grain::U))?
        } else {
            match self.wood()? {
                Some(m) => m,
                None => self.mat(Material::plastic(Vec3::new(0.5, 0.36, 0.22), 0.5)),
            }
        };
        let bracket = self.mat(Material::plastic(Vec3::splat(self.r(0.02, 0.8)), 0.4));
        let (mut a, mut b) = (r.x0 + self.r(0.0, 0.2), r.x1 - self.r(0.0, 0.2));
        if self.chance(0.5) {
            let len = self.r(0.8, (b - a).max(0.81)).min(b - a);
            let s = self.r(0.0, b - a - len);
            (a, b) = (a + s, a + s + len);
        }
        let gaps: Vec<(f32, f32)> =
            [cooktop.map(|c| (c.0 - 0.1, c.1 + 0.1)), hood.map(|h| (h.0 - 0.05, h.1 + 0.05))].into_iter().flatten().collect();
        let boards = if ceiling - y > 0.85 && self.chance(0.4) { 2 } else { 1 };
        let pitch = self.r(0.32, 0.42);
        for (a, b) in split(a, b, &gaps, 0.4) {
            for k in 0..boards {
                let y0 = y + k as f32 * pitch;
                self.slab(m, Vec3::new(a, y0, 0.0), Vec3::new(b, y0 + thick, depth));
                let n = ((b - a) / 0.8).ceil() as usize + 1;
                for i in 0..n {
                    let x = a + 0.1 + (b - a - 0.2) * i as f32 / (n - 1) as f32;
                    self.cuboid(bracket, Vec3::new(x - 0.012, y0 - 0.1, 0.0), Vec3::new(x + 0.012, y0, 0.005));
                    if k == 0 {
                        self.obstacle(Vec3::new(x - 0.012, y0 - 0.1, 0.0), Vec3::new(x + 0.012, y0, depth * 0.8));
                    }
                    self.cuboid(bracket, Vec3::new(x - 0.012, y0 - 0.005, 0.0), Vec3::new(x + 0.012, y0, depth * 0.8));
                    self.mesh(bracket).tube(&[Vec3::new(x, y0 - 0.09, 0.004), Vec3::new(x, y0 - 0.004, depth * 0.7)], 0.005, 6, false);
                }
                let room = if k + 1 < boards { pitch - thick } else { (ceiling - y0 - thick - 0.05).min(0.4) };
                self.shelf_items(a + 0.03, b - 0.03, y0 + thick, room - 0.02, depth - 0.02)?;
            }
            self.above.push((a, b, y - 0.01));
            self.block(Vec3::new(a, y - 0.1, 0.0), Vec3::new(b, y + thick + (boards - 1) as f32 * pitch, depth + 0.01));
        }
        Ok(())
    }

    fn shelf_items(&mut self, x0: f32, x1: f32, y: f32, room: f32, depth: f32) -> Result<()> {
        if room < 0.08 {
            return Ok(());
        }
        let mut x = x0 + self.r(0.0, 0.1);
        while x < x1 - 0.06 {
            if self.chance(0.25) {
                x += self.r(0.05, 0.25);
                continue;
            }
            let fit = Vec3::new((x1 - x).min(0.5), room, depth);
            let kind = self.below(8);
            let mut kit = Kit::new();
            let size = {
                let mut rng = self.rng.borrow_mut();
                let (a, pal, rng) = (&mut kit.at(Affine3A::IDENTITY), &self.room.palette, &mut **rng);
                match kind {
                    0 => props::packages(a, pal, rng, fit),
                    1 => props::jars(a, pal, &self.scans, rng, fit),
                    2 => props::bottles(a, pal, &self.scans, rng, fit),
                    3 => props::plates(a, pal, &self.scans, rng, fit),
                    4 => props::cans(a, pal, &self.scans, rng, fit),
                    5 => props::books(a, pal, rng, fit),
                    6 => props::plant_in(a, pal, rng, fit),
                    _ => props::open_bin(a, pal, rng, fit),
                }
            };
            let Some(size) = size else {
                x += 0.05;
                continue;
            };
            let z = depth - size.z * 0.5 - self.r(0.0, (depth - size.z).clamp(0.0, 0.03));
            self.kit.absorb_at(kit, at(Vec3::new(x + size.x * 0.5, y, z)));
            self.adopt(at(Vec3::new(x + size.x * 0.5, y, z)));
            x += size.x + self.r(0.005, 0.06);
        }
        Ok(())
    }

    fn chimney_hood(&mut self, c: (f32, f32), y: f32) -> Result<()> {
        let ceiling = self.room.size.y;
        let y = y.max(self.run.top + 0.6).min(ceiling - 0.3);
        let m = match self.below(3) {
            0 => Material::plastic(Vec3::splat(0.03), 0.3),
            1 => Material::plastic(Vec3::splat(0.85), 0.35),
            _ => brushed(Vec3::splat(0.62), 0.3, Grain::U),
        };
        let m = self.worn(m)?;
        let filter = self.mat(Material::metal(Vec3::splat(0.35), 0.5));
        let (x0, x1) = c;
        let depth = self.r(0.45, 0.52);
        let h = self.r(0.05, 0.1);
        self.rounded(m, Vec3::new(x0, y, 0.0), Vec3::new(x1, y + h, depth), 0.003);
        self.cuboid(filter, Vec3::new(x0 + 0.03, y - 0.002, 0.04), Vec3::new(x1 - 0.03, y, depth - 0.06));
        let cx = (x0 + x1) * 0.5;
        let cw = self.r(0.12, 0.15);
        let cd = self.r(0.22, 0.28);
        self.rounded(m, Vec3::new(cx - cw, y + h, 0.0), Vec3::new(cx + cw, ceiling, cd), 0.002);
        self.block(Vec3::new(x0, y, 0.0), Vec3::new(x1, ceiling, depth));
        Ok(())
    }

    fn fume_hood_span(&mut self, modules: &[Module]) -> Option<(f32, f32)> {
        let (tx0, tx1) = self.run.top_x();
        let w = self.r(1.0, 1.3);
        let fixed = |m: &Module| matches!(m.role, Role::Sink | Role::Cooktop | Role::Oven);
        let fixtures: f32 = modules.iter().filter(|m| fixed(m)).map(|m| m.x1 - m.x0).sum();
        if tx1 - tx0 - w - fixtures < 1.0 {
            return None;
        }
        let ends = if self.chance(0.5) { [(tx0, tx0 + w), (tx1 - w, tx1)] } else { [(tx1 - w, tx1), (tx0, tx0 + w)] };
        ends.into_iter().find(|&(a, b)| modules.iter().all(|m| !fixed(m) || m.x1 < a || m.x0 > b))
    }

    fn fume_hood(&mut self, span: (f32, f32)) -> Result<()> {
        let r = self.run;
        let ceiling = self.room.size.y;
        let (x0, x1) = span;
        let top = (r.top + self.r(1.35, 1.6)).min(ceiling - 0.05);
        let colors = [Vec3::new(0.8, 0.79, 0.75), Vec3::new(0.7, 0.68, 0.6), Vec3::splat(0.55)];
        let color = self.pick(&colors);
        let body = self.worn(Material::plastic(color, 0.45))?;
        let dark = self.mat(Material::plastic(Vec3::splat(0.04), 0.6));
        let steel = self.mat(Material::metal(Vec3::splat(0.65), 0.3));
        let d = r.depth + 0.02;
        let side = 0.1;
        self.rounded(body, Vec3::new(x0, r.top, 0.0), Vec3::new(x0 + side, top, d), 0.004);
        self.rounded(body, Vec3::new(x1 - side, r.top, 0.0), Vec3::new(x1, top, d), 0.004);
        let fascia = r.top + self.r(1.0, 1.15);
        self.rounded(body, Vec3::new(x0 + side, fascia, 0.0), Vec3::new(x1 - side, top, d), 0.004);
        self.cuboid(body, Vec3::new(x0 + side, r.top, 0.0), Vec3::new(x1 - side, fascia, 0.02));
        for y in [r.top + 0.06, fascia - 0.15] {
            self.cuboid(dark, Vec3::new(x0 + side + 0.05, y, 0.02), Vec3::new(x1 - side - 0.05, y + 0.03, 0.021));
        }
        self.cuboid(dark, Vec3::new(x1 - side - 0.25, fascia + 0.05, d), Vec3::new(x1 - side - 0.05, fascia + 0.12, d + 0.003));
        let sash = r.top + self.r(0.35, 0.6);
        let alu = self.mat(Material::metal(Vec3::splat(0.75), 0.25));
        self.rounded(alu, Vec3::new(x0 + side, sash, d - 0.06), Vec3::new(x1 - side, sash + 0.04, d - 0.03), 0.004);
        for x in [x0 + side, x1 - side - 0.03] {
            self.cuboid(alu, Vec3::new(x, sash, d - 0.06), Vec3::new(x + 0.03, fascia, d - 0.03));
        }
        let sill = [Vec3::new(x0 + side, r.top + 0.025, d - 0.03), Vec3::new(x1 - side, r.top + 0.025, d - 0.03)];
        self.mesh(steel).tube(&sill, 0.012, 12, false);
        self.taken.push((x0 - 0.02, x1 + 0.02));
        self.block(Vec3::new(x0, r.top, 0.0), Vec3::new(x1, top, d + 0.02));
        for x in [x0, x1 - side] {
            self.obstacle(Vec3::new(x, r.top, 0.0), Vec3::new(x + side, top, d));
        }
        let y = r.top + self.r(0.5, 0.9);
        let x = if self.chance(0.5) { x0 + side * 0.5 } else { x1 - side * 0.5 };
        self.sticker(Vec3::new(x, y, d + 0.0005))?;
        Ok(())
    }

    fn sticker(&mut self, p: Vec3) -> Result<()> {
        let s = self.r(0.06, 0.1);
        let t = self.scene.add_texture(print::warning_sticker())?;
        self.decal(t, p, Vec2::splat(s), Quat::IDENTITY)
    }

    fn label(&mut self, p: Vec3, size: Vec2, turn: Quat) -> Result<()> {
        let (paper, ink) = (self.package_color(), if self.chance(0.5) { Vec3::splat(0.04) } else { Vec3::splat(0.9) });
        let accent = self.package_color();
        let lines = 2 + self.below(4) as u32;
        let t = self.scene.add_texture(print::product_label(paper, ink, accent, lines, self.seed()))?;
        self.decal(t, p, size, turn)
    }

    fn decal(&mut self, t: rrender_model::TextureId, p: Vec3, size: Vec2, turn: Quat) -> Result<()> {
        let m = self.mat(Material::plastic(Vec3::ONE, 0.4).base_texture(t));
        let quad = Mesh::new(
            vec![Vec3::new(-0.5, -0.5, 0.0), Vec3::new(0.5, -0.5, 0.0), Vec3::new(0.5, 0.5, 0.0), Vec3::new(-0.5, 0.5, 0.0)],
            vec![0, 1, 2, 0, 2, 3],
        )
        .with_uvs(vec![Vec2::new(0.0, 1.0), Vec2::new(1.0, 1.0), Vec2::new(1.0, 0.0), Vec2::new(0.0, 0.0)]);
        let tilt = turn * Quat::from_rotation_z(self.r(-0.05, 0.05));
        self.mesh(m).add(&quad, Affine3A::from_scale_rotation_translation(size.extend(1.0), tilt, p));
        Ok(())
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Splash {
    Tiles,
    Dirty,
    Paint,
    Steel,
    Slab,
    Pegboard,
    Plywood,
}

fn split(a: f32, b: f32, gaps: &[(f32, f32)], min: f32) -> Vec<(f32, f32)> {
    let mut spans = vec![(a, b)];
    for &(g0, g1) in gaps {
        spans = spans.into_iter().flat_map(|(s0, s1)| [(s0, s1.min(g0)), (s0.max(g1), s1)]).filter(|(s0, s1)| s1 - s0 >= min).collect();
    }
    spans
}

impl Build<'_> {
    fn free(&self) -> Vec<(f32, f32)> {
        let (a, b) = self.run.top_x();
        let mut taken = self.taken.clone();
        taken.sort_by(|p, q| p.0.total_cmp(&q.0));
        let mut out = Vec::new();
        let mut x = a;
        for (t0, t1) in taken {
            if t0 > x {
                out.push((x, t0));
            }
            x = x.max(t1);
        }
        if b > x {
            out.push((x, b));
        }
        out
    }

    fn place(&mut self, w: f32, near: Option<f32>) -> Option<f32> {
        let free = self.free();
        let mut options = Vec::new();
        for (i, &(a, b)) in free.iter().enumerate() {
            if b - a < w + 0.06 {
                continue;
            }
            let others = free.iter().enumerate().filter(|&(k, _)| k != i).map(|(_, f)| f.1 - f.0).fold(0.0f32, f32::max);
            if others.max(b - a - w - 0.06) < 0.8 {
                continue;
            }
            let gap = self.r(0.02, 0.08).min(b - a - w - 0.04);
            options.push(a + gap + w * 0.5);
            options.push(b - gap - w * 0.5);
        }
        let x = match near {
            Some(n) => options.iter().copied().min_by(|p, q| (p - n).abs().total_cmp(&(q - n).abs()))?,
            None if !options.is_empty() => options[self.below(options.len())],
            None => return None,
        };
        self.taken.push((x - w * 0.5 - 0.02, x + w * 0.5 + 0.02));
        Some(x)
    }

    fn place_back(&mut self, w: f32, d: f32, h: f32) -> Option<Vec3> {
        let free = self.free();
        let z0 = self.run.splash + 0.012;
        for _ in 0..30 {
            let (a, b) = self.pick(&free);
            if b - a < w + 0.04 {
                continue;
            }
            let x = self.r(a + w * 0.5 + 0.02, b - w * 0.5 - 0.02);
            if self.back.iter().any(|f| x - w * 0.5 < f.1 + 0.02 && x + w * 0.5 > f.0 - 0.02) {
                continue;
            }
            self.back.push((x - w * 0.5, x + w * 0.5, z0 + d));
            let top = self.run.top;
            self.obstacle(Vec3::new(x - w * 0.5, top, z0), Vec3::new(x + w * 0.5, top + h, z0 + d));
            return Some(Vec3::new(x, top, z0 + d * 0.5));
        }
        None
    }

    fn standing(&mut self, min: Vec3, max: Vec3) {
        self.obstacle(min, max);
        if max.y - min.y > 0.08 {
            self.block(min, max);
        }
    }

    fn appliance_finish(&mut self) -> Result<MaterialId> {
        let m = match self.below(6) {
            0 => brushed(Vec3::splat(0.65), self.r(0.15, 0.35), Grain::V),
            1 => Material::metal(Vec3::splat(0.9), self.r(0.03, 0.1)),
            2 => Material::plastic(Vec3::splat(0.02), self.r(0.2, 0.5)),
            3 => Material::plastic(Vec3::splat(0.85), self.r(0.2, 0.4)),
            _ => {
                let colors = [
                    Vec3::new(0.6, 0.05, 0.04),
                    Vec3::new(0.1, 0.25, 0.45),
                    Vec3::new(0.75, 0.68, 0.5),
                    Vec3::new(0.3, 0.45, 0.35),
                    Vec3::new(0.7, 0.4, 0.05),
                ];
                Material::plastic(self.pick(&colors), self.r(0.15, 0.4))
            }
        };
        self.worn(m)
    }

    fn clutter(&mut self) -> Result<()> {
        let mut plugs: Vec<Vec3> = Vec::new();
        match self.kind {
            Kind::Kitchen => {
                if let Some(s) = self.sink
                    && self.chance(0.6)
                {
                    self.sink_things(s)?;
                }
                if self.chance(0.35)
                    && let Some(x) = self.place(0.44, self.sink.map(|s| (s.0 + s.1) * 0.5))
                {
                    self.dish_rack(x)?;
                }
                for (p, w) in [(0.4, 0.24), (0.35, 0.33), (0.25, 0.26), (0.15, 0.5)] {
                    if !self.chance(p) {
                        continue;
                    }
                    let Some(x) = self.place(w, None) else { continue };
                    let z = self.run.splash + self.r(0.03, 0.08);
                    let plug = match w {
                        0.24 => self.kettle(Vec3::new(x, self.run.top, z + 0.11))?,
                        0.33 => self.toaster(Vec3::new(x, self.run.top, z), w - 0.03)?,
                        0.26 => self.coffee_maker(Vec3::new(x, self.run.top, z))?,
                        _ => self.microwave(Vec3::new(x, self.run.top, z))?,
                    };
                    plugs.push(plug);
                }
                if self.chance(0.15)
                    && let Some(x) = self.place(0.45, None)
                {
                    self.flat_board(x)?;
                }
                if !self.bars.is_empty() && self.chance(0.4) {
                    let bar = self.pick(&self.bars);
                    self.towel(bar)?;
                }
                if self.chance(0.3) {
                    self.fruit_bowl()?;
                }
                let mut back: Vec<usize> = (0..7).filter(|_| self.chance(0.5)).collect();
                self.rng.borrow_mut().shuffle(&mut back);
                for k in back {
                    match k {
                        0 => self.jars()?,
                        1 => self.bottles()?,
                        2 => self.crock()?,
                        3 => self.knife_block()?,
                        4 => self.towel_stand()?,
                        5 => self.herb_pot()?,
                        _ if self.island => {}
                        _ => self.leaning_board()?,
                    }
                }
                if self.chance(0.5) {
                    let n = self.below(60) + 5;
                    let colors = [Vec3::new(0.55, 0.4, 0.22), Vec3::new(0.75, 0.62, 0.42)];
                    self.crumbs(n, &colors, 0.0015..0.004)?;
                }
            }
            Kind::Workshop => {
                if self.chance(0.6) {
                    self.vise()?;
                }
                if self.chance(0.4)
                    && let Some(x) = self.place(0.46, None)
                {
                    self.toolbox(x)?;
                }
                if self.chance(0.4)
                    && let Some(x) = self.place(0.38, None)
                {
                    self.drill(x)?;
                }
                let mut back: Vec<usize> = (0..7).filter(|_| self.chance(0.45)).collect();
                self.rng.borrow_mut().shuffle(&mut back);
                for k in back {
                    match k {
                        0 => self.organizer()?,
                        1 => self.cans(true)?,
                        2 => self.cans(false)?,
                        3 => self.offcuts()?,
                        4 => {
                            if let Some(p) = self.power_strip()? {
                                plugs.push(p);
                            }
                        }
                        5 => self.rag()?,
                        _ => self.mug()?,
                    }
                }
                if self.chance(0.7) {
                    let n = self.below(150) + 20;
                    let colors = [Vec3::new(0.75, 0.6, 0.4), Vec3::new(0.62, 0.48, 0.3)];
                    self.crumbs(n, &colors, 0.001..0.004)?;
                }
            }
            Kind::Lab => {
                if let Some(s) = self.sink
                    && self.chance(0.5)
                {
                    self.sink_things(s)?;
                }
                if self.chance(0.5) {
                    self.turrets()?;
                }
                if self.chance(0.3)
                    && let Some(x) = self.place(0.3, None)
                {
                    self.notebook(x)?;
                }
                let mut back: Vec<usize> = (0..7).filter(|_| self.chance(0.5)).collect();
                self.rng.borrow_mut().shuffle(&mut back);
                for k in back {
                    match k {
                        0 | 1 => self.reagents()?,
                        2 => self.wash_bottle()?,
                        3 => self.tip_boxes()?,
                        4 => self.sharps()?,
                        5 => self.tube_rack()?,
                        _ => self.glove_box()?,
                    }
                }
            }
        }
        let fronts: Vec<(Vec3, Vec3)> = self.fronts.iter().copied().filter(|f| f.1.y < self.run.top).collect();
        let stickers = match self.kind {
            Kind::Kitchen => 0,
            Kind::Workshop => self.below(4),
            Kind::Lab => self.below(3),
        };
        for _ in 0..stickers {
            if fronts.is_empty() {
                break;
            }
            let (min, max) = self.pick(&fronts);
            let p = Vec3::new(
                self.r(min.x + 0.06, (max.x - 0.06).max(min.x + 0.061)),
                self.r(min.y + 0.04, (max.y - 0.04).max(min.y + 0.041)),
                max.z + 0.0005,
            );
            if self.kind == Kind::Lab {
                self.sticker(p)?;
            } else {
                let size = Vec2::new(self.r(0.05, 0.12), self.r(0.025, 0.05));
                self.label(p, size, Quat::IDENTITY)?;
            }
        }
        let mut sockets: Vec<f32> = plugs.iter().map(|p| p.x + self.r(-0.3, 0.3)).collect();
        for _ in 0..self.below(3) {
            let (a, b) = self.run.top_x();
            sockets.push(self.r(a + 0.2, b - 0.2));
        }
        if self.island || self.kind == Kind::Workshop && self.chance(0.5) {
            sockets.clear();
        }
        sockets.sort_by(f32::total_cmp);
        sockets.dedup_by(|a, b| (*a - *b).abs() < 0.25);
        let (a, b) = self.run.top_x();
        for x in sockets {
            let x = x.clamp(a + 0.12, b - 0.12);
            let ceiling = self.above.iter().filter(|o| o.0 < x + 0.1 && o.1 > x - 0.1).map(|o| o.2).fold(self.run.top + 0.5, f32::min);
            let y = (self.run.top + self.r(0.12, 0.3)).min(ceiling - 0.08);
            if y > self.run.top + 0.08 {
                let double = self.chance(0.4);
                self.outlet(x, y, double)?;
            }
        }
        if !self.island {
            for p in plugs {
                self.cable(p)?;
            }
        }
        Ok(())
    }

    fn towel(&mut self, bar: (Vec3, Vec3)) -> Result<()> {
        let w = self.r(0.2, 0.32).min(bar.1.x - bar.0.x + 0.06);
        let x = self.r(bar.0.x + w * 0.4, bar.1.x - w * 0.4);
        let hang = self.r(0.2, 0.32).min(bar.0.y - 0.02);
        let base = self.package_color();
        let stripe = if self.chance(0.5) { Vec3::splat(0.85) } else { self.package_color() };
        let checks = self.chance(0.4);
        let pitch = self.r(0.01, 0.03);
        let t = self.scene.add_texture(texture(128, 128, move |u, v| {
            let a = ((u * 8.0).floor() as i32 % 2 == 0) as i32;
            let b = ((v * 8.0).floor() as i32 % 2 == 0) as i32;
            let on = if checks { a ^ b == 1 } else { (u * 6.0).fract() < 0.3 };
            srgb(if on { stripe } else { base })
        }))?;
        let towel = Material::plastic(Vec3::ONE, 0.95).base_texture(t).uv_scale(Vec2::splat(pitch * 8.0 / 0.1));
        let m = self.worn(towel.sheen(fiber_sheen((base + stripe) * 0.5, 0.5), 0.4))?;
        let c = Vec3::new(x, bar.0.y, bar.0.z + 0.03);
        let r = 0.012;
        let fold: Vec<Vec3> =
            (0..=8).map(|k| c + Vec3::new(0.0, (PI * k as f32 / 8.0).sin() * r, -(PI * k as f32 / 8.0).cos() * r)).collect();
        for (k, z) in [(0, -r), (1, r)] {
            let len = if k == 0 { hang * 0.8 } else { hang };
            let skew = Quat::from_rotation_z(self.r(-0.04, 0.04));
            self.mesh(m)
                .add(&Mesh::cuboid(Vec3::new(w, len, 0.003)), Affine3A::from_rotation_translation(skew, c + Vec3::new(0.0, -len * 0.5, z)));
        }
        for pair in fold.windows(2) {
            let mid = (pair[0] + pair[1]) * 0.5;
            let d = pair[1] - pair[0];
            let q = Quat::from_rotation_x(d.z.atan2(d.y));
            self.mesh(m).add(&Mesh::cuboid(Vec3::new(w, d.length() + 0.001, 0.003)), Affine3A::from_rotation_translation(q, mid));
        }
        Ok(())
    }

    fn cable(&mut self, p: Vec3) -> Result<()> {
        let m = self.mat(Material::plastic(if self.chance(0.6) { Vec3::splat(0.02) } else { Vec3::splat(0.8) }, 0.5));
        let r = 0.0028;
        let z = self.run.splash + 0.004;
        let y = self.run.top + r;
        let socket =
            self.outlets.iter().copied().filter(|o| (o.x - p.x).abs() < 1.0).min_by(|a, b| (a.x - p.x).abs().total_cmp(&(b.x - p.x).abs()));
        let mut path = vec![p, Vec3::new(p.x, y + 0.004, p.z - 0.02), Vec3::new(p.x + self.r(-0.03, 0.03), y, z + 0.01)];
        match socket {
            Some(o) => {
                path.extend([
                    Vec3::new(o.x - (o.x - p.x).signum() * 0.04, y, z),
                    Vec3::new(o.x, y + 0.03, z),
                    Vec3::new(o.x, o.y - 0.035, z + 0.006),
                ]);
                let plug = self.mat(Material::plastic(Vec3::splat(if self.chance(0.5) { 0.02 } else { 0.85 }), 0.4));
                self.rounded(
                    plug,
                    Vec3::new(o.x - 0.018, o.y - 0.035, o.z - 0.002),
                    Vec3::new(o.x + 0.018, o.y + 0.015, o.z + 0.025),
                    0.006,
                );
            }
            None => path.push(Vec3::new(p.x + self.r(-0.1, 0.1), y, z)),
        }
        self.mesh(m).tube(&spline(&path, 6), r, 8, false);
        Ok(())
    }

    fn sink_things(&mut self, s: (f32, f32, f32, f32)) -> Result<()> {
        let r = self.run;
        let z = (r.splash + s.2) * 0.5 - 0.005;
        let side = if self.chance(0.5) { s.0 + self.r(0.04, 0.12) } else { s.1 - self.r(0.04, 0.12) };
        let p = Vec3::new(side, self.deck, z);
        if self.chance(0.4) {
            let colors = [Vec3::new(0.85, 0.8, 0.7), Vec3::new(0.75, 0.55, 0.6), Vec3::new(0.55, 0.7, 0.5), Vec3::new(0.85, 0.75, 0.45)];
            let soap = self.mat(materials::soap(self.pick(&colors)));
            let dish = self.mat(Material::plastic(Vec3::splat(0.85), 0.1).clearcoat(0.6, 0.05));
            let rad = ((s.2 - r.splash) * 0.5 - 0.008).clamp(0.04, 0.06);
            self.mesh(dish).lathe(&props::plate_profile(rad), 28, at(p));
            let q = Quat::from_rotation_y(self.r(-0.4, 0.4));
            let bar = Vec3::new(rad * 1.4, 0.026, rad * 0.95);
            self.mesh(soap).rounded_box(bar, 0.011, 3, Affine3A::from_rotation_translation(q, p + Vec3::Y * (0.009 + bar.y * 0.5)));
        } else {
            let colors = [Vec3::new(0.1, 0.5, 0.2), Vec3::new(0.85, 0.85, 0.82), Vec3::new(0.6, 0.15, 0.3), Vec3::new(0.85, 0.6, 0.1)];
            let color = self.pick(&colors);
            let bottle = self.mat(Material::plastic(color, 0.2));
            let rad = ((s.2 - r.splash) * 0.5 - 0.012).clamp(0.02, 0.032);
            let h = self.r(0.13, 0.19);
            let profile =
                [Vec2::new(0.0, 0.0), Vec2::new(rad, 0.0), Vec2::new(rad, h * 0.8), Vec2::new(rad * 0.5, h * 0.95), Vec2::new(0.0, h)];
            self.mesh(bottle).lathe(&profile, 20, at(p));
            let pump = self.mat(Material::plastic(Vec3::splat(if self.chance(0.5) { 0.05 } else { 0.85 }), 0.3));
            self.mesh(pump).tube(&[p + Vec3::Y * h, p + Vec3::Y * (h + 0.04), p + Vec3::new(0.0, h + 0.045, 0.035)], 0.005, 10, false);
        }
        if self.chance(0.7) {
            let x = side + if side < (s.0 + s.1) * 0.5 { 0.07 } else { -0.07 };
            let x = x.clamp(s.0 + 0.05, s.1 - 0.05);
            let yellow = self.mat(Material::plastic(Vec3::new(0.85, 0.7, 0.15), 0.9));
            let green = self.mat(Material::plastic(Vec3::new(0.1, 0.35, 0.12), 0.9));
            let q = Quat::from_rotation_y(self.r(-0.3, 0.3));
            let c = Vec3::new(x, self.deck + 0.012, z);
            self.mesh(yellow).rounded_box(Vec3::new(0.09, 0.022, 0.055), 0.006, 2, Affine3A::from_rotation_translation(q, c));
            self.mesh(green).rounded_box(
                Vec3::new(0.09, 0.008, 0.055),
                0.002,
                1,
                Affine3A::from_rotation_translation(q, c + Vec3::Y * 0.014),
            );
        }
        Ok(())
    }

    fn dish_rack(&mut self, x: f32) -> Result<()> {
        let r = self.run;
        let (w, d) = (0.4, self.r(0.28, 0.34).min(r.depth - r.splash - 0.1));
        let c = Vec3::new(x, r.top, r.splash + 0.04 + d * 0.5);
        let colors = [Vec3::splat(0.85), Vec3::splat(0.1), Vec3::new(0.4, 0.55, 0.6), Vec3::new(0.7, 0.75, 0.65)];
        let color = self.pick(&colors);
        let tray = self.worn(Material::plastic(color, 0.35))?;
        self.mesh(tray).rounded_box(Vec3::new(w, 0.018, d), 0.008, 2, at(c + Vec3::Y * 0.009));
        let wire =
            self.mat(if self.chance(0.6) { Material::metal(Vec3::splat(0.85), 0.15) } else { Material::plastic(Vec3::splat(0.85), 0.3) });
        let (hx, hz) = (w * 0.5 - 0.015, d * 0.5 - 0.015);
        for y in [0.03, 0.13] {
            let loop_ = [Vec3::new(-hx, y, -hz), Vec3::new(hx, y, -hz), Vec3::new(hx, y, hz), Vec3::new(-hx, y, hz)].map(|p| c + p);
            self.mesh(wire).tube(&loop_, 0.002, 6, true);
        }
        for k in 0..=8 {
            let x = -hx + 2.0 * hx * k as f32 / 8.0;
            self.mesh(wire).tube(&[c + Vec3::new(x, 0.03, -hz), c + Vec3::new(x, 0.03, hz)], 0.002, 6, false);
            for z in [-hz, hz] {
                self.mesh(wire).tube(&[c + Vec3::new(x, 0.03, z), c + Vec3::new(x, 0.13, z)], 0.002, 6, false);
            }
        }
        let plate = self.mat(Material::plastic(if self.chance(0.6) { Vec3::splat(0.85) } else { Vec3::new(0.3, 0.45, 0.6) }, 0.12));
        let n = 2 + self.below(4);
        let rad = self.r(0.1, 0.12);
        for k in 0..n {
            let x = -hx + 0.04 + k as f32 * 0.03;
            let p = c + Vec3::new(x, 0.03 + rad, -hz + 0.02 + rad * 0.2);
            let tilt = FRAC_PI_2 + self.r(-0.1, 0.1);
            self.mesh(plate).lathe(&props::plate_profile(rad), 28, at(p) * Affine3A::from_rotation_z(tilt));
            self.mesh(wire).tube(&[c + Vec3::new(x + 0.012, 0.03, -hz), c + Vec3::new(x + 0.012, 0.09, -hz + 0.02)], 0.002, 6, false);
        }
        if self.chance(0.7) {
            let colors = [Vec3::splat(0.85), Vec3::new(0.6, 0.15, 0.1), Vec3::new(0.2, 0.3, 0.5), Vec3::new(0.85, 0.75, 0.3)];
            let cup = self.mat(Material::plastic(self.pick(&colors), 0.15));
            let p = c + Vec3::new(hx - 0.06, 0.03, self.r(-0.05, 0.05));
            props::cup(&mut self.kit.at(at(p)), cup, None, 0.04, 0.09, true);
        }
        self.standing(c - Vec3::new(w * 0.5, 0.0, d * 0.5), c + Vec3::new(w * 0.5, 0.25, d * 0.5));
        Ok(())
    }

    fn kettle(&mut self, p: Vec3) -> Result<Vec3> {
        let m = self.appliance_finish()?;
        let dark = self.mat(Material::plastic(Vec3::splat(0.03), 0.4));
        let yaw = Affine3A::from_rotation_y(self.r(-1.0, 1.0));
        let t = at(p) * yaw;
        self.mesh(dark).lathe(&[Vec2::new(0.0, 0.0), Vec2::new(0.095, 0.0), Vec2::new(0.09, 0.018), Vec2::new(0.0, 0.018)], 32, t);
        let h = self.r(0.19, 0.24);
        let body = [
            Vec2::new(0.0, 0.018),
            Vec2::new(0.08, 0.018),
            Vec2::new(0.088, 0.04),
            Vec2::new(0.084, h * 0.7),
            Vec2::new(0.06, h),
            Vec2::new(0.0, h + 0.004),
        ];
        self.mesh(m).lathe(&body, 32, t);
        self.mesh(dark).add(&Mesh::uv_sphere(0.014, 12, 6), t * at(Vec3::Y * (h + 0.006)));
        let spout = [Vec3::new(0.0, h * 0.55, 0.075), Vec3::new(0.0, h * 0.8, 0.11), Vec3::new(0.0, h * 0.95, 0.13)];
        self.mesh(m).tube(&spout.map(|q| t.transform_point3(q)), 0.012, 12, false);
        let handle = [
            Vec3::new(0.0, h * 0.9, -0.06),
            Vec3::new(0.0, h * 0.95, -0.12),
            Vec3::new(0.0, h * 0.4, -0.13),
            Vec3::new(0.0, h * 0.25, -0.08),
        ];
        self.mesh(dark).tube(&spline(&handle, 4).iter().map(|&q| t.transform_point3(q)).collect::<Vec<_>>(), 0.012, 10, false);
        self.standing(p - Vec3::new(0.12, 0.0, 0.12), p + Vec3::new(0.12, h + 0.02, 0.12));
        Ok(p + Vec3::new(0.0, 0.008, -0.09))
    }

    fn toaster(&mut self, p: Vec3, w: f32) -> Result<Vec3> {
        let m = self.appliance_finish()?;
        let dark = self.mat(Material::plastic(Vec3::splat(0.02), 0.5));
        let (h, d) = (self.r(0.17, 0.2), self.r(0.15, 0.19));
        let c = p + Vec3::new(0.0, 0.0, d * 0.5);
        let radius = self.r(0.015, 0.04);
        self.mesh(m).rounded_box(Vec3::new(w, h, d), radius, 3, at(c + Vec3::Y * (h * 0.5 + 0.006)));
        let slots = if w > 0.3 && self.chance(0.4) { 4 } else { 2 };
        for k in 0..slots {
            let x = c.x
                + if slots == 2 {
                    0.0
                } else if k < 2 {
                    -w * 0.22
                } else {
                    w * 0.22
                };
            let z = c.z + if k % 2 == 0 { -0.03 } else { 0.03 };
            let len = if slots == 2 { w * 0.55 } else { w * 0.3 };
            self.cuboid(dark, Vec3::new(x - len * 0.5, c.y + h + 0.004, z - 0.014), Vec3::new(x + len * 0.5, c.y + h + 0.0065, z + 0.014));
        }
        self.rounded(
            dark,
            Vec3::new(c.x + w * 0.5 - 0.01, c.y + h * 0.6, c.z - 0.012),
            Vec3::new(c.x + w * 0.5 + 0.02, c.y + h * 0.7, c.z + 0.012),
            0.004,
        );
        for (x, z) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
            self.cuboid(
                dark,
                c + Vec3::new(x * (w * 0.5 - 0.03) - 0.01, 0.0, z * (d * 0.5 - 0.03) - 0.01),
                c + Vec3::new(x * (w * 0.5 - 0.03) + 0.01, 0.006, z * (d * 0.5 - 0.03) + 0.01),
            );
        }
        self.standing(c - Vec3::new(w * 0.5 + 0.02, 0.0, d * 0.5), c + Vec3::new(w * 0.5 + 0.02, h + 0.01, d * 0.5));
        Ok(p + Vec3::new(-w * 0.3, 0.02, 0.005))
    }

    fn coffee_maker(&mut self, p: Vec3) -> Result<Vec3> {
        let m = self.appliance_finish()?;
        let dark = self.mat(Material::plastic(Vec3::splat(0.015), 0.2));
        let w = 0.2;
        let (d, h) = (self.r(0.22, 0.26), self.r(0.32, 0.38));
        let r = 0.006;
        self.rounded(m, p + Vec3::new(-w * 0.5, 0.0, 0.0), p + Vec3::new(w * 0.5, 0.03, d), r);
        self.rounded(m, p + Vec3::new(-w * 0.5, 0.0, 0.0), p + Vec3::new(w * 0.5, h, 0.11), r);
        self.rounded(m, p + Vec3::new(-w * 0.5, h - 0.08, 0.0), p + Vec3::new(w * 0.5, h, d), r);
        let carafe = p + Vec3::new(0.0, 0.03, 0.11 + (d - 0.11) * 0.5);
        self.mesh(dark).lathe(
            &[Vec2::new(0.0, 0.0), Vec2::new(0.06, 0.0), Vec2::new(0.07, 0.05), Vec2::new(0.05, 0.12), Vec2::new(0.0, 0.125)],
            28,
            at(carafe),
        );
        let handle = [Vec3::new(0.06, 0.1, 0.0), Vec3::new(0.095, 0.1, 0.0), Vec3::new(0.095, 0.04, 0.0), Vec3::new(0.06, 0.04, 0.0)];
        self.mesh(dark).tube(&handle.map(|q| carafe + q), 0.007, 8, false);
        self.cuboid(dark, p + Vec3::new(-0.04, h - 0.06, d), p + Vec3::new(0.04, h - 0.035, d + 0.002));
        self.standing(p + Vec3::new(-w * 0.5, 0.0, 0.0), p + Vec3::new(w * 0.5, h, d));
        Ok(p + Vec3::new(0.05, 0.02, 0.005))
    }

    fn microwave(&mut self, p: Vec3) -> Result<Vec3> {
        let m = self.appliance_finish()?;
        let dark = self.mat(Material::plastic(Vec3::splat(0.01), 0.08));
        let (w, h, d) = (0.47, self.r(0.26, 0.3), self.r(0.34, 0.38));
        let feet = 0.01;
        self.rounded(m, p + Vec3::new(-w * 0.5, feet, 0.0), p + Vec3::new(w * 0.5, feet + h, d), 0.008);
        let z = p.z + d;
        self.rounded(
            dark,
            Vec3::new(p.x - w * 0.5 + 0.03, p.y + feet + 0.04, z - 0.003),
            Vec3::new(p.x + w * 0.5 - 0.14, p.y + feet + h - 0.04, z + 0.002),
            0.003,
        );
        self.cuboid(
            dark,
            Vec3::new(p.x + w * 0.5 - 0.1, p.y + feet + h - 0.07, z),
            Vec3::new(p.x + w * 0.5 - 0.04, p.y + feet + h - 0.045, z + 0.002),
        );
        let buttons = self.mat(Material::plastic(Vec3::splat(0.5), 0.4));
        for k in 0..4 {
            let y = p.y + feet + h - 0.1 - k as f32 * 0.03;
            self.cuboid(buttons, Vec3::new(p.x + w * 0.5 - 0.1, y - 0.008, z), Vec3::new(p.x + w * 0.5 - 0.04, y + 0.008, z + 0.003));
        }
        self.standing(p + Vec3::new(-w * 0.5, 0.0, 0.0), p + Vec3::new(w * 0.5, feet + h, d));
        Ok(p + Vec3::new(w * 0.3, 0.05, 0.0))
    }

    fn flat_board(&mut self, x: f32) -> Result<()> {
        let m = self.board_material()?;
        let r = self.run;
        let (w, t, d) = (self.r(0.3, 0.42), self.r(0.012, 0.03), self.r(0.2, 0.3).min(r.depth - r.splash - 0.1));
        let c = Vec3::new(x, r.top + t * 0.5, r.splash + 0.04 + d * 0.5 + self.r(0.0, 0.1));
        let q = Quat::from_rotation_y(self.r(-0.12, 0.12));
        self.mesh(m).rounded_box(Vec3::new(w, t, d), t * 0.4, 2, Affine3A::from_rotation_translation(q, c));
        self.obstacles.push((Affine3A::from_rotation_translation(q, c), Vec3::new(w, t, d) * 0.5));
        let colors = [Vec3::new(0.55, 0.4, 0.22), Vec3::new(0.7, 0.2, 0.1)];
        let n = self.below(12);
        for _ in 0..n {
            let p = c + Vec3::new(self.r(-w * 0.4, w * 0.4), t * 0.5, self.r(-d * 0.4, d * 0.4));
            self.crumb(p, &colors, 0.002..0.005)?;
        }
        Ok(())
    }

    fn board_material(&mut self) -> Result<MaterialId> {
        if self.chance(0.6)
            && let Some(m) = self.wood()?
        {
            return Ok(m);
        }
        let colors = [Vec3::new(0.85, 0.85, 0.82), Vec3::new(0.15, 0.35, 0.2), Vec3::new(0.55, 0.38, 0.22), Vec3::new(0.25, 0.25, 0.27)];
        let color = self.pick(&colors);
        self.worn(Material::plastic(color, 0.6))
    }

    fn leaning_board(&mut self) -> Result<()> {
        let m = self.board_material()?;
        let (w, h, t) = (self.r(0.25, 0.45), self.r(0.25, 0.42), self.r(0.012, 0.025));
        let tilt = self.r(0.1, 0.22);
        let foot = h * tilt.sin() + t / tilt.cos();
        let Some(p) = self.place_back(w, foot + 0.005, h) else { return Ok(()) };
        let base = Vec3::new(p.x, p.y, self.run.splash + 0.012 + h * tilt.sin());
        let q = Quat::from_rotation_x(-tilt);
        let center = base + q * Vec3::new(0.0, h * 0.5, t * 0.5);
        self.mesh(m).rounded_box(Vec3::new(w, h, t), t * 0.4, 2, Affine3A::from_rotation_translation(q, center));
        Ok(())
    }

    fn jars(&mut self) -> Result<()> {
        let n = 2 + self.below(3);
        let rad = self.r(0.045, 0.065);
        let Some(p) = self.place_back(n as f32 * (2.0 * rad + 0.01), 2.0 * rad, 0.25) else { return Ok(()) };
        let m = self.appliance_finish()?;
        let lid = if self.chance(0.5) { self.wood()?.unwrap_or(m) } else { self.mat(Material::metal(Vec3::splat(0.75), 0.25)) };
        let x0 = p.x - n as f32 * (rad + 0.005);
        let mut h = self.r(0.16, 0.24);
        for k in 0..n {
            let q = Vec3::new(x0 + (2 * k + 1) as f32 * (rad + 0.005), p.y, p.z);
            props::canister(&mut self.kit.at(at(q)), m, lid, rad, h);
            h *= self.r(0.75, 0.92);
        }
        Ok(())
    }

    fn bottles(&mut self) -> Result<()> {
        let n = 1 + self.below(3);
        let Some(p) = self.place_back(n as f32 * 0.08, 0.08, 0.32) else { return Ok(()) };
        for k in 0..n {
            let colors = [Vec3::new(0.05, 0.15, 0.05), Vec3::new(0.25, 0.12, 0.03), Vec3::new(0.5, 0.42, 0.1), Vec3::new(0.6, 0.1, 0.05)];
            let color = self.pick(&colors);
            let m = self.mat(Material::plastic(color, 0.08));
            let cap = self.mat(Material::plastic(Vec3::splat(self.r(0.02, 0.8)), 0.4));
            let (rad, h) = (self.r(0.025, 0.035), self.r(0.2, 0.3));
            let q = Vec3::new(p.x + (k as f32 - (n - 1) as f32 * 0.5) * 0.08, p.y, p.z + self.r(-0.01, 0.01));
            props::bottle(&mut self.kit.at(at(q)), m, cap, None, rad, h, rad * 0.42, 0.6);
        }
        Ok(())
    }

    fn crock(&mut self) -> Result<()> {
        let rad = self.r(0.05, 0.07);
        let h = self.r(0.12, 0.18);
        let Some(p) = self.place_back(2.0 * rad, 2.0 * rad, 0.35) else { return Ok(()) };
        let m = self.appliance_finish()?;
        self.mesh(m).lathe(
            &shell(&[Vec2::new(0.0, 0.0), Vec2::new(rad * 0.9, 0.0), Vec2::new(rad, 0.01), Vec2::new(rad, h)], 0.004),
            28,
            at(p),
        );
        let wood = self.mat(Material::plastic(Vec3::new(0.55, 0.38, 0.2), 0.6));
        let nylon = self.mat(Material::plastic(Vec3::splat(0.03), 0.5));
        let steel = self.mat(Material::metal(Vec3::splat(0.75), 0.25));
        for k in 0..3 + self.below(4) {
            let a = TAU * k as f32 / 6.0 + self.r(0.0, 0.5);
            let lean = Vec3::new(a.cos(), 0.0, a.sin()) * rad * 0.5;
            let base = p + Vec3::Y * 0.01 + lean * 0.4;
            let tip = base + Vec3::Y * self.r(0.22, 0.32) + lean * 1.8;
            let m = self.pick(&[wood, nylon, steel]);
            self.mesh(m).tube(&[base, tip], 0.005, 8, false);
            let dir = (tip - base).normalize();
            let q = Quat::from_rotation_arc(Vec3::Y, dir) * Quat::from_rotation_y(a);
            if self.chance(0.5) {
                self.mesh(m)
                    .add(&Mesh::uv_sphere(1.0, 12, 8), Affine3A::from_scale_rotation_translation(Vec3::new(0.028, 0.04, 0.008), q, tip));
            } else {
                self.mesh(m).rounded_box(Vec3::new(0.06, 0.07, 0.004), 0.002, 1, Affine3A::from_rotation_translation(q, tip + dir * 0.03));
            }
        }
        Ok(())
    }

    fn knife_block(&mut self) -> Result<()> {
        let Some(p) = self.place_back(0.11, 0.16, 0.3) else { return Ok(()) };
        let m = self.wood()?;
        let m = match m {
            Some(m) => m,
            None => self.mat(Material::plastic(Vec3::new(0.45, 0.3, 0.17), 0.5)),
        };
        let z0 = p.z - 0.075;
        let outline = [Vec2::new(0.0, 0.0), Vec2::new(0.15, 0.0), Vec2::new(0.1, 0.21), Vec2::new(0.0, 0.18)];
        self.mesh(m).add(&prism_x(&outline, -0.05, 0.05), at(Vec3::new(p.x, p.y, z0)));
        let dark = self.mat(Material::plastic(Vec3::splat(self.r(0.02, 0.2)), 0.4));
        let tilt = -(0.05f32).atan2(0.21);
        let q = Quat::from_rotation_x(tilt);
        for k in 0..3 + self.below(3) {
            let t = 0.2 + 0.15 * k as f32;
            let top = Vec2::new(0.1, 0.21).lerp(Vec2::new(0.0, 0.18), t.min(0.85));
            let x = p.x + self.r(-0.03, 0.03);
            let base = Vec3::new(x, p.y + top.y, z0 + top.x);
            let len = self.r(0.09, 0.12);
            self.mesh(dark).rounded_box(
                Vec3::new(0.018, len, 0.026),
                0.007,
                2,
                Affine3A::from_rotation_translation(q, base + q * Vec3::Y * (len * 0.5)),
            );
        }
        Ok(())
    }

    fn towel_stand(&mut self) -> Result<()> {
        let rad = self.r(0.055, 0.065);
        let Some(p) = self.place_back(2.0 * rad + 0.03, 2.0 * rad + 0.03, 0.36) else { return Ok(()) };
        let m = self.appliance_finish()?;
        self.mesh(m).lathe(
            &[Vec2::new(0.0, 0.0), Vec2::new(rad + 0.012, 0.0), Vec2::new(rad + 0.01, 0.012), Vec2::new(0.0, 0.014)],
            28,
            at(p),
        );
        self.mesh(m).tube(&[p, p + Vec3::Y * 0.33], 0.006, 10, false);
        let paper = self.mat(Material::plastic(Vec3::splat(0.85), 0.9));
        let h = self.r(0.2, 0.28);
        let roll =
            [Vec2::new(0.02, 0.016), Vec2::new(rad, 0.016), Vec2::new(rad, 0.016 + h), Vec2::new(0.02, 0.016 + h), Vec2::new(0.02, 0.016)];
        self.mesh(paper).lathe(&roll, 32, at(p));
        Ok(())
    }

    fn fruit_bowl(&mut self) -> Result<()> {
        let Some(p) = self.place_back(0.32, 0.32, 0.2) else { return Ok(()) };
        if let Some(s) = self.scans.bowl() {
            let turn = self.r(0.0, TAU);
            self.scans.put(props::YCB_BOWL, s, at(p), turn);
            self.adopt(Affine3A::IDENTITY);
            return Ok(());
        }
        let fruit = [
            (self.mat(materials::fruit(Vec3::new(0.45, 0.04, 0.03), 0.4)), false),
            (self.mat(materials::fruit(Vec3::new(0.35, 0.5, 0.08), 0.4)), false),
            (self.mat(materials::fruit(Vec3::new(0.8, 0.3, 0.02), 0.55)), false),
            (self.mat(materials::fruit(Vec3::new(0.8, 0.65, 0.05), 0.5)), true),
        ];
        let take = 1 + self.below(fruit.len());
        let bowl = self.room.palette.ceramics[self.below(3)];
        let stem = self.room.palette.wood2;
        props::fruit_bowl(&mut self.kit.at(at(p)), bowl, &fruit[..take], stem, true, &mut self.rng.borrow_mut());
        Ok(())
    }

    fn herb_pot(&mut self) -> Result<()> {
        let rad = self.r(0.05, 0.07);
        let Some(p) = self.place_back(2.0 * rad + 0.04, 2.0 * rad + 0.04, 0.3) else { return Ok(()) };
        let height = self.r(0.18, 0.28);
        furniture::plant(&mut self.kit.at(at(p)), &self.room.palette, &mut self.rng.borrow_mut(), height);
        Ok(())
    }

    fn package_color(&self) -> Vec3 {
        materials::package_color(&mut self.rng.borrow_mut())
    }

    fn crumbs(&mut self, n: usize, colors: &[Vec3], size: std::ops::Range<f32>) -> Result<()> {
        let (a, b) = self.run.top_x();
        let (z0, z1) = (self.run.splash + 0.01, self.run.depth - 0.02);
        let centers: Vec<Vec2> = (0..3).map(|_| Vec2::new(self.r(a + 0.1, b - 0.1), self.r(z0, z1))).collect();
        for _ in 0..n {
            let c = self.pick(&centers);
            let p = c + Vec2::new(self.normal(), self.normal()) * 0.08;
            if p.x < a || p.x > b || p.y < z0 || p.y > z1 {
                continue;
            }
            self.crumb(Vec3::new(p.x, self.run.top, p.y), colors, size.clone())?;
        }
        Ok(())
    }

    fn crumb(&mut self, p: Vec3, colors: &[Vec3], size: std::ops::Range<f32>) -> Result<()> {
        let s = self.r(size.start, size.end);
        let color = self.pick(colors) * self.r(0.7, 1.2);
        let m = self.mat(Material::plastic(color, 0.8));
        let scale = Vec3::new(s * self.r(0.8, 1.6), s * self.r(0.4, 0.7), s * self.r(0.8, 1.4));
        let q = Quat::from_rotation_y(self.r(0.0, TAU));
        self.mesh(m).add(&Mesh::uv_sphere(1.0, 6, 4), Affine3A::from_scale_rotation_translation(scale, q, p + Vec3::Y * scale.y * 0.5));
        Ok(())
    }

    fn vise(&mut self) -> Result<()> {
        let r = self.run;
        let Some(x) = self.place(0.24, Some(if self.chance(0.5) { r.x0 } else { r.x1 })) else { return Ok(()) };
        let colors = [Vec3::new(0.08, 0.2, 0.45), Vec3::splat(0.25), Vec3::new(0.1, 0.3, 0.15), Vec3::new(0.45, 0.06, 0.04)];
        let color = self.pick(&colors);
        let body = self.worn(Material::plastic(color, 0.45))?;
        let steel = self.worn(Material::metal(Vec3::splat(0.55), 0.35))?;
        let (y, z) = (r.top, r.depth);
        self.rounded(body, Vec3::new(x - 0.08, y, z - 0.2), Vec3::new(x + 0.08, y + 0.02, z - 0.04), 0.004);
        self.rounded(body, Vec3::new(x - 0.05, y + 0.02, z - 0.19), Vec3::new(x + 0.05, y + 0.1, z - 0.02), 0.01);
        let open = self.r(0.01, 0.08);
        self.rounded(body, Vec3::new(x - 0.07, y + 0.07, z - 0.04), Vec3::new(x + 0.07, y + 0.14, z - 0.01), 0.004);
        self.rounded(body, Vec3::new(x - 0.07, y + 0.07, z - 0.01 + open), Vec3::new(x + 0.07, y + 0.14, z + 0.02 + open), 0.004);
        self.rounded(body, Vec3::new(x - 0.035, y + 0.06, z - 0.06), Vec3::new(x + 0.035, y + 0.085, z + 0.02 + open), 0.004);
        for zz in [z - 0.01, z - 0.01 + open] {
            self.cuboid(steel, Vec3::new(x - 0.07, y + 0.1, zz - 0.004), Vec3::new(x + 0.07, y + 0.14, zz + 0.0));
        }
        let screw = z + 0.02 + open;
        self.mesh(steel).tube(&[Vec3::new(x, y + 0.075, screw), Vec3::new(x, y + 0.075, screw + 0.06)], 0.009, 12, false);
        let s = self.r(-0.09, 0.09);
        self.mesh(steel).tube(
            &[Vec3::new(x + s - 0.1, y + 0.075, screw + 0.055), Vec3::new(x + s + 0.1, y + 0.075, screw + 0.055)],
            0.0055,
            10,
            false,
        );
        for e in [-0.1, 0.1] {
            self.mesh(steel).add(&Mesh::uv_sphere(0.01, 10, 6), at(Vec3::new(x + s + e, y + 0.075, screw + 0.055)));
        }
        self.block(Vec3::new(x - 0.12, y, z - 0.2), Vec3::new(x + 0.12, y + 0.15, screw + 0.08));
        Ok(())
    }

    fn toolbox(&mut self, x: f32) -> Result<()> {
        let colors = [Vec3::new(0.55, 0.04, 0.03), Vec3::new(0.05, 0.12, 0.35), Vec3::splat(0.03), Vec3::new(0.7, 0.45, 0.02)];
        let color = self.pick(&colors);
        let m = self.worn(Material::plastic(color, 0.4))?;
        let dark = self.mat(Material::plastic(Vec3::splat(0.03), 0.5));
        let r = self.run;
        let (w, h, d) = (0.44, self.r(0.17, 0.24), self.r(0.2, 0.25));
        let c = Vec3::new(x, r.top, r.splash + self.r(0.05, 0.1) + d * 0.5);
        let q = Quat::from_rotation_y(self.r(-0.15, 0.15));
        let t = Affine3A::from_rotation_translation(q, c);
        props::toolbox(&mut self.kit.at(t), m, dark, Vec3::new(w, h, d));
        if self.chance(0.6) {
            let size = Vec2::new(self.r(0.06, 0.12), self.r(0.03, 0.05));
            let face = t.transform_point3(Vec3::new(self.r(-0.12, 0.12), h * 0.4, d * 0.5 + 0.0005));
            self.label(face, size, q)?;
        }
        let half = Vec3::new(w * 0.5, (h + 0.05) * 0.5, d * 0.5);
        self.obstacles.push((t * at(Vec3::Y * half.y), half));
        let bounds = Aabb { min: -half, max: half }.transform(&(t * at(Vec3::Y * half.y)));
        self.block(bounds.min, bounds.max);
        Ok(())
    }

    fn drill(&mut self, x: f32) -> Result<()> {
        let Some(s) = self.scans.drill() else { return Ok(()) };
        let r = self.run;
        let half = Vec3::new(s.x, s.y, s.z) * 0.5;
        let c = Vec3::new(x, r.top, r.splash + 0.03 + half.x.max(half.z) + self.r(0.0, 0.12));
        let turn = self.r(-0.3, 0.3);
        self.obstacles.push((at(c) * Affine3A::from_rotation_y(turn) * at(Vec3::Y * half.y), half));
        self.scans.put(props::YCB_DRILL, s, at(c), turn);
        self.adopt(Affine3A::IDENTITY);
        Ok(())
    }

    fn adopt(&mut self, local: Affine3A) {
        let placed = self.scans.take();
        self.mounts.extend(placed.into_iter().map(|m| Mount { pose: local * m.pose, ..m }));
    }

    fn organizer(&mut self) -> Result<()> {
        let (w, h, d) = (self.r(0.25, 0.4), self.r(0.2, 0.35), 0.15);
        let Some(p) = self.place_back(w, d, h) else { return Ok(()) };
        let body = self.mat(Material::plastic(Vec3::splat(self.r(0.2, 0.6)), 0.5));
        let fronts = self.mat(Material::plastic(Vec3::new(0.75, 0.78, 0.8) * self.r(0.8, 1.0), 0.2));
        self.rounded(body, p - Vec3::new(w * 0.5, 0.0, d * 0.5), p + Vec3::new(w * 0.5, h, d * 0.5 - 0.004), 0.004);
        let (cols, rows) = (3 + self.below(3), 4 + self.below(3));
        let (cw, rh) = ((w - 0.02) / cols as f32, (h - 0.02) / rows as f32);
        for i in 0..cols {
            for j in 0..rows {
                let x = p.x - w * 0.5 + 0.01 + (i as f32 + 0.5) * cw;
                let y = p.y + 0.01 + (j as f32 + 0.5) * rh;
                let out = if self.chance(0.08) { self.r(0.01, 0.04) } else { 0.0 };
                let z = p.z + d * 0.5 + out;
                self.cuboid(fronts, Vec3::new(x - cw * 0.45, y - rh * 0.42, z - 0.006), Vec3::new(x + cw * 0.45, y + rh * 0.42, z));
                self.cuboid(body, Vec3::new(x - 0.01, y - 0.004, z), Vec3::new(x + 0.01, y + 0.004, z + 0.008));
            }
        }
        Ok(())
    }

    fn cans(&mut self, paint: bool) -> Result<()> {
        let fit = if paint { Vec3::new(self.r(0.2, 0.55), 0.25, 0.18) } else { Vec3::new(self.r(0.1, 0.3), 0.26, 0.08) };
        let Some(p) = self.place_back(fit.x, fit.z, fit.y) else { return Ok(()) };
        let mut rng = self.rng.borrow_mut();
        let (a, pal, rng) = (&mut self.kit.at(at(p)), &self.room.palette, &mut **rng);
        if paint {
            props::paint_cans(a, pal, rng, fit)
        } else {
            props::spray_cans(a, pal, rng, fit)
        };
        Ok(())
    }

    fn offcuts(&mut self) -> Result<()> {
        let len = self.r(0.2, 0.45);
        let Some(p) = self.place_back(len + 0.04, 0.13, 0.1) else { return Ok(()) };
        let m = match self.wood()? {
            Some(m) => m,
            None => self.mat(Material::plastic(Vec3::new(0.62, 0.48, 0.3), 0.7)),
        };
        let mut y = p.y;
        for _ in 0..1 + self.below(3) {
            let (l, t, w) = (len * self.r(0.6, 1.0), self.r(0.012, 0.04), self.r(0.04, 0.1));
            let q = Quat::from_rotation_y(self.r(-0.08, 0.08));
            let c = Vec3::new(p.x + self.r(-0.02, 0.02), y + t * 0.5, p.z + self.r(-0.01, 0.01));
            self.mesh(m).rounded_box(Vec3::new(l, t, w), 0.001, 1, Affine3A::from_rotation_translation(q, c));
            y += t;
        }
        Ok(())
    }

    fn power_strip(&mut self) -> Result<Option<Vec3>> {
        let Some(p) = self.place_back(0.32, 0.06, 0.05) else { return Ok(None) };
        let white = self.chance(0.5);
        let m = self.worn(Material::plastic(Vec3::splat(if white { 0.85 } else { 0.04 }), 0.4))?;
        let dark = self.mat(Material::plastic(Vec3::splat(if white { 0.6 } else { 0.1 }), 0.5));
        self.rounded(m, p - Vec3::new(0.15, 0.0, 0.026), p + Vec3::new(0.15, 0.04, 0.026), 0.006);
        for k in 0..4 {
            let x = p.x - 0.09 + k as f32 * 0.055;
            self.mesh(dark).add(&Mesh::cylinder(0.018, 0.002, 20), at(Vec3::new(x, p.y + 0.04, p.z)));
        }
        self.rounded(dark, Vec3::new(p.x + 0.12, p.y + 0.04, p.z - 0.01), Vec3::new(p.x + 0.14, p.y + 0.044, p.z + 0.01), 0.002);
        Ok(Some(Vec3::new(p.x - 0.15, p.y + 0.02, p.z)))
    }

    fn rag(&mut self) -> Result<()> {
        let size = Vec2::new(self.r(0.18, 0.28), self.r(0.12, 0.18));
        let Some(p) = self.place_back(size.x, size.y, 0.04) else { return Ok(()) };
        let colors = [Vec3::new(0.55, 0.1, 0.08), Vec3::new(0.2, 0.3, 0.5), Vec3::new(0.8, 0.78, 0.7), Vec3::new(0.6, 0.55, 0.4)];
        let color = self.pick(&colors);
        let m = self.worn(Material::plastic(color, 0.95).sheen(fiber_sheen(color, 0.5), 0.4))?;
        let seed = self.seed();
        let h = move |x: f32, z: f32| {
            let e = (1.0 - (2.0 * x / size.x).powi(2)).max(0.0) * (1.0 - (2.0 * z / size.y).powi(2)).max(0.0);
            0.002 + e.sqrt() * 0.025 * crate::parts::noise::fbm2(Vec2::new(x, z) * 25.0, 3, seed)
        };
        let mesh = crate::parts::mesh::heightfield(size, [24, 18], h);
        let yaw = self.r(-0.3, 0.3);
        self.mesh(m).add(&mesh, at(p) * Affine3A::from_rotation_y(yaw));
        Ok(())
    }

    fn mug(&mut self) -> Result<()> {
        let household = self.scans.mug().is_none() && self.scans.has(crate::stage::Household::Mug);
        let room = if household { 0.16 } else { 0.12 };
        let Some(p) = self.place_back(room, room, if household { 0.115 } else { 0.1 }) else { return Ok(()) };
        let turn = self.r(0.0, TAU);
        if let Some(s) = self.scans.mug() {
            self.scans.put(props::YCB_MUG, s, at(p), turn);
            self.adopt(Affine3A::IDENTITY);
            return Ok(());
        }
        if household {
            self.scans.put_household(crate::stage::Household::Mug, at(p), Vec2::splat(0.08), 0.115);
            self.adopt(Affine3A::IDENTITY);
            return Ok(());
        }
        let colors = [Vec3::splat(0.85), Vec3::new(0.15, 0.2, 0.4), Vec3::new(0.6, 0.1, 0.08), Vec3::splat(0.05)];
        let m = self.mat(Material::plastic(self.pick(&colors), 0.15));
        props::cup(&mut self.kit.at(at(p)), m, None, 0.04, 0.095, false);
        Ok(())
    }

    fn turrets(&mut self) -> Result<()> {
        let chrome = self.mat(Material::metal(Vec3::splat(0.85), 0.15));
        let colors = [Vec3::new(0.85, 0.65, 0.05), Vec3::new(0.1, 0.4, 0.15), Vec3::new(0.1, 0.2, 0.6), Vec3::new(0.6, 0.06, 0.04)];
        for _ in 0..2 + self.below(3) {
            let Some(p) = self.place_back(0.05, 0.05, 0.14) else { continue };
            self.mesh(chrome).lathe(
                &[
                    Vec2::new(0.0, 0.0),
                    Vec2::new(0.022, 0.0),
                    Vec2::new(0.02, 0.01),
                    Vec2::new(0.009, 0.015),
                    Vec2::new(0.009, 0.1),
                    Vec2::new(0.0, 0.1),
                ],
                16,
                at(p),
            );
            self.mesh(chrome).tube(
                &[p + Vec3::new(0.0, 0.08, 0.0), p + Vec3::new(0.0, 0.08, 0.05), p + Vec3::new(0.0, 0.06, 0.06)],
                0.005,
                10,
                false,
            );
            let color = self.pick(&colors);
            let handle = self.mat(Material::plastic(color, 0.4));
            let q = Quat::from_rotation_y(self.r(-0.6, 0.6));
            self.mesh(handle).rounded_box(
                Vec3::new(0.06, 0.012, 0.014),
                0.005,
                2,
                Affine3A::from_rotation_translation(q, p + Vec3::Y * 0.105),
            );
        }
        Ok(())
    }

    fn notebook(&mut self, x: f32) -> Result<()> {
        let r = self.run;
        let c = Vec3::new(x, r.top, r.splash + self.r(0.15, 0.3));
        let t = Affine3A::from_rotation_translation(Quat::from_rotation_y(self.r(-0.3, 0.3)), c);
        let boxes = desk::notebook(&mut self.kit.at(t), self.scene, &self.room.palette, &mut self.rng.borrow_mut());
        for (min, max) in boxes {
            let (pose, half) = obstacle(min, max);
            self.obstacles.push((t * pose, half));
        }
        Ok(())
    }

    fn reagents(&mut self) -> Result<()> {
        let n = 2 + self.below(4);
        let Some(p) = self.place_back(n as f32 * 0.085, 0.09, 0.22) else { return Ok(()) };
        let label = self.mat(Material::plastic(Vec3::splat(0.88), 0.6));
        for k in 0..n {
            let colors = [Vec3::new(0.2, 0.08, 0.02), Vec3::new(0.85, 0.85, 0.82), Vec3::new(0.15, 0.3, 0.6), Vec3::new(0.25, 0.1, 0.03)];
            let color = self.pick(&colors);
            let glass = self.mat(Material::plastic(color, 0.08));
            let caps = [Vec3::new(0.7, 0.05, 0.05), Vec3::splat(0.03), Vec3::new(0.1, 0.2, 0.6), Vec3::new(0.85, 0.8, 0.1)];
            let cap = self.mat(Material::plastic(self.pick(&caps), 0.4));
            let (rad, h) = (self.r(0.028, 0.04), self.r(0.1, 0.19));
            let q = Vec3::new(p.x + (k as f32 - (n - 1) as f32 * 0.5) * 0.085, p.y, p.z + self.r(-0.005, 0.005));
            props::bottle(&mut self.kit.at(at(q)), glass, cap, None, rad, h, rad * 0.45, 0.72);
            if self.chance(0.8) {
                let turn = self.r(0.0, TAU);
                self.mesh(label).lathe(
                    &[Vec2::new(rad + 0.0006, h * 0.2), Vec2::new(rad + 0.0006, h * 0.55)],
                    20,
                    at(q) * Affine3A::from_rotation_y(turn),
                );
            }
        }
        Ok(())
    }

    fn wash_bottle(&mut self) -> Result<()> {
        let Some(p) = self.place_back(0.1, 0.1, 0.25) else { return Ok(()) };
        let body = self.mat(Material::plastic(Vec3::new(0.85, 0.85, 0.8), 0.35));
        let caps = [Vec3::new(0.7, 0.05, 0.05), Vec3::new(0.1, 0.2, 0.6), Vec3::new(0.85, 0.7, 0.1), Vec3::splat(0.85)];
        let cap = self.mat(Material::plastic(self.pick(&caps), 0.4));
        let h = self.r(0.13, 0.17);
        self.mesh(body).lathe(
            &[Vec2::new(0.0, 0.0), Vec2::new(0.04, 0.0), Vec2::new(0.042, h * 0.7), Vec2::new(0.015, h * 0.95), Vec2::new(0.0, h * 0.95)],
            24,
            at(p),
        );
        self.mesh(cap).lathe(
            &[Vec2::new(0.0, h * 0.9), Vec2::new(0.018, h * 0.9), Vec2::new(0.018, h + 0.015), Vec2::new(0.0, h + 0.015)],
            16,
            at(p),
        );
        let a = self.r(0.0, TAU);
        let out = Vec3::new(a.cos(), 0.0, a.sin());
        self.mesh(cap).tube(
            &spline(
                &[
                    p + Vec3::Y * (h + 0.01),
                    p + Vec3::Y * (h + 0.06),
                    p + out * 0.05 + Vec3::Y * (h + 0.07),
                    p + out * 0.08 + Vec3::Y * (h + 0.04),
                ],
                4,
            ),
            0.003,
            8,
            false,
        );
        Ok(())
    }

    fn tip_boxes(&mut self) -> Result<()> {
        let n = 1 + self.below(3);
        let Some(p) = self.place_back(0.13, 0.09, n as f32 * 0.07) else { return Ok(()) };
        for k in 0..n {
            let colors = [Vec3::new(0.1, 0.3, 0.7), Vec3::new(0.85, 0.75, 0.1), Vec3::splat(0.75), Vec3::new(0.3, 0.6, 0.3)];
            let color = self.pick(&colors);
            let m = self.mat(Material::plastic(color, 0.3));
            let lid = self.mat(Material::plastic(Vec3::splat(0.7), 0.15));
            let y = p.y + k as f32 * 0.068;
            self.rounded(m, Vec3::new(p.x - 0.06, y, p.z - 0.042), Vec3::new(p.x + 0.06, y + 0.055, p.z + 0.042), 0.003);
            self.rounded(lid, Vec3::new(p.x - 0.062, y + 0.055, p.z - 0.044), Vec3::new(p.x + 0.062, y + 0.067, p.z + 0.044), 0.003);
        }
        Ok(())
    }

    fn sharps(&mut self) -> Result<()> {
        let Some(p) = self.place_back(0.16, 0.12, 0.22) else { return Ok(()) };
        let color = if self.chance(0.5) { Vec3::new(0.7, 0.05, 0.04) } else { Vec3::new(0.85, 0.7, 0.05) };
        let m = self.mat(Material::plastic(color, 0.4));
        let dark = self.mat(Material::plastic(Vec3::splat(0.02), 0.5));
        self.rounded(m, p - Vec3::new(0.08, 0.0, 0.055), p + Vec3::new(0.08, 0.2, 0.055), 0.006);
        self.cuboid(dark, p + Vec3::new(-0.05, 0.2, -0.02), p + Vec3::new(0.05, 0.202, 0.02));
        Ok(())
    }

    fn tube_rack(&mut self) -> Result<()> {
        let Some(p) = self.place_back(0.2, 0.07, 0.13) else { return Ok(()) };
        let colors = [Vec3::new(0.1, 0.3, 0.7), Vec3::new(0.85, 0.85, 0.82), Vec3::new(0.85, 0.5, 0.1)];
        let rack = self.mat(Material::plastic(self.pick(&colors), 0.4));
        let tube = self.mat(Material::plastic(Vec3::new(0.85, 0.85, 0.8), 0.2));
        for y in [0.0, 0.045] {
            self.cuboid(rack, Vec3::new(p.x - 0.1, p.y + y, p.z - 0.03), Vec3::new(p.x + 0.1, p.y + y + 0.006, p.z + 0.03));
        }
        for s in [-1.0, 1.0] {
            self.cuboid(rack, Vec3::new(p.x + s * 0.1 - 0.003, p.y, p.z - 0.03), Vec3::new(p.x + s * 0.1 + 0.003, p.y + 0.05, p.z + 0.03));
        }
        for i in 0..8 {
            for j in 0..2 {
                if self.chance(0.35) {
                    continue;
                }
                let q = Vec3::new(p.x - 0.0875 + i as f32 * 0.025, p.y + 0.006, p.z - 0.012 + j as f32 * 0.024);
                self.mesh(tube).lathe(
                    &[Vec2::new(0.0, 0.0), Vec2::new(0.006, 0.004), Vec2::new(0.007, 0.1), Vec2::new(0.0, 0.1)],
                    12,
                    at(q),
                );
                let caps = [Vec3::new(0.7, 0.05, 0.05), Vec3::new(0.1, 0.2, 0.6), Vec3::new(0.85, 0.7, 0.1), Vec3::new(0.2, 0.6, 0.2)];
                let cap = self.mat(Material::plastic(self.pick(&caps), 0.4));
                self.mesh(cap).add(&Mesh::cylinder(0.0085, 0.015, 12), at(q + Vec3::Y * 0.105));
            }
        }
        Ok(())
    }

    fn glove_box(&mut self) -> Result<()> {
        let Some(p) = self.place_back(0.25, 0.13, 0.12) else { return Ok(()) };
        let white = self.mat(Material::plastic(Vec3::splat(0.85), 0.6));
        let colors = [Vec3::new(0.15, 0.3, 0.7), Vec3::new(0.4, 0.2, 0.6), Vec3::new(0.1, 0.1, 0.1)];
        let color = self.pick(&colors);
        let band = self.mat(Material::plastic(color, 0.5));
        let q = Quat::from_rotation_y(self.r(-0.1, 0.1));
        let t = Affine3A::from_rotation_translation(q, p);
        self.mesh(white).add(&Mesh::cuboid(Vec3::new(0.24, 0.09, 0.12)), t * at(Vec3::Y * 0.045));
        self.mesh(band).add(&Mesh::cuboid(Vec3::new(0.08, 0.091, 0.121)), t * at(Vec3::new(-0.06, 0.045, 0.0)));
        let dark = self.mat(Material::plastic(Vec3::splat(0.05), 0.6));
        self.mesh(dark).add(&Mesh::cuboid(Vec3::new(0.12, 0.002, 0.04)), t * at(Vec3::new(0.02, 0.09, 0.0)));
        let glove = self.mat(Material::plastic(color * 1.2, 0.5));
        self.mesh(glove).add(
            &Mesh::uv_sphere(1.0, 12, 8),
            t * Affine3A::from_scale_rotation_translation(
                Vec3::new(0.05, 0.02, 0.03),
                Quat::from_rotation_z(0.3),
                Vec3::new(0.03, 0.1, 0.0),
            ),
        );
        Ok(())
    }
}

#[derive(Clone, Debug)]
struct Stretch {
    frame: Affine3A,
    a: f32,
    b: f32,
    back: f32,
    front: f32,
    top: f32,
    clearance: f32,
    obstacles: Vec<(Affine3A, Vec3)>,
    two_sided: bool,
}

impl Stretch {
    fn support(&self, rng: &mut Rng) -> Support {
        let len = self.b - self.a;
        let hx = rng.range(&(0.35..0.8)).min(len * 0.5 - 0.03).max(0.05);
        let cx = rng.range(&(self.a + hx + 0.03..(self.b - hx - 0.03).max(self.a + hx + 0.03)));
        let front = self.front - 0.03;
        let cz = (self.back + front) * 0.5;
        let hz = ((front - self.back) * 0.5).max(0.05);
        let x_axis = self.frame.matrix3.x_axis;
        let behind = self.two_sided && rng.chance(0.5);
        Support {
            center: self.frame.transform_point3(Vec3::new(cx, self.top, cz)),
            yaw: (-x_axis.z).atan2(x_axis.x) + if behind { PI } else { 0.0 },
            half: Vec2::new(hx, hz),
            surface: Vec2::new((cx - self.a).min(self.b - cx), self.front - cz),
            clearance: self.clearance,
            obstacles: self.obstacles.clone(),
            views: Views { azimuth: -1.35..1.35, elevation: 0.2..1.1, distance: 0.5..1.4, target_jitter: 0.12 },
        }
    }
}

impl Build<'_> {
    fn stretches(&self, frame: Affine3A) -> Vec<Stretch> {
        let r = self.run;
        let free = self.free();
        let mut spans: Vec<(f32, f32)> = free.iter().copied().filter(|f| f.1 - f.0 >= 0.4).collect();
        if spans.is_empty()
            && let Some(&f) = free.iter().max_by(|p, q| (p.1 - p.0).total_cmp(&(q.1 - q.0)))
        {
            spans.push(f);
        }
        let (tx0, tx1) = r.top_x();
        spans
            .into_iter()
            .map(|(a, b)| {
                let back = self.back.iter().filter(|f| f.0 < b && f.1 > a).map(|f| f.2).fold(r.splash, f32::max) + 0.02;
                let clearance =
                    self.above.iter().filter(|o| o.0 < b && o.1 > a).map(|o| o.2 - r.top).fold(self.room.size.y - r.top, f32::min);
                let near = |(pose, half): &(Affine3A, Vec3)| {
                    let x = pose.translation.x;
                    let reach = half.length();
                    x + reach > a - 0.3 && x - reach < b + 0.3
                };
                let mut obstacles: Vec<(Affine3A, Vec3)> =
                    self.obstacles.iter().filter(|o| near(o)).map(|&(pose, half)| (frame * pose, half)).collect();
                if !self.island {
                    obstacles.push(self.room.wall_box(0));
                }
                if r.walls[0] && a <= tx0 + 0.01 {
                    obstacles.push(self.room.wall_box(3));
                }
                if r.walls[1] && b >= tx1 - 0.01 {
                    obstacles.push(self.room.wall_box(1));
                }
                Stretch { frame, a, b, back, front: r.depth, top: r.top, clearance, obstacles, two_sided: self.island }
            })
            .collect()
    }
}

fn marble(dark: bool, seed: u32) -> Texture {
    let (base, vein) =
        if dark { (Vec3::splat(0.03), Vec3::splat(0.6)) } else { (Vec3::new(0.85, 0.84, 0.81), Vec3::new(0.35, 0.35, 0.36)) };
    let (a, b) = (1.0 + (hash(1, 2, seed) * 2.0).floor(), (hash(3, 4, seed) * 3.0).floor() - 1.0);
    texture(1024, 1024, move |u, v| {
        let uv = Vec2::new(u, v);
        let warp = pfbm(uv, [4, 4], 5, seed);
        let stripe = u * a + v * b + 3.0 * warp;
        let band = (TAU * stripe).sin().abs();
        let fine = (TAU * (u * 5.0 + v * 3.0 + 6.0 * pfbm(uv, [8, 8], 4, seed + 9))).sin().abs();
        let w = (1.0 - band / 0.06).max(0.0).powi(2) + 0.4 * (1.0 - fine / 0.03).max(0.0);
        let cloud = 0.93 + 0.1 * pfbm(uv, [6, 6], 3, seed + 5);
        srgb((base * cloud).lerp(vein, w.min(1.0) * 0.8))
    })
}

fn butcher_block(rep: Vec2, strip: f32, tone: Vec3, seed: u32) -> Texture {
    let strips = (rep.y / strip).round().max(1.0) as i32;
    let h = ((2048.0 * rep.y / rep.x).round() as u32).max(64);
    texture(2048, h, move |u, v| {
        let j = ((v * strips as f32).floor() as i32).rem_euclid(strips);
        let fy = v * strips as f32 - j as f32;
        let staves = (1.0 + 4.0 * hash(j, 0, seed)).round();
        let fx = u * staves + hash(j, 1, seed);
        let k = (fx.floor() as i32).rem_euclid(staves as i32);
        let joint = fx - fx.floor();
        let shade = 0.7 + 0.5 * hash(j, k + 7, seed);
        let warm = Vec3::new(1.0, 0.9 + 0.15 * hash(j, k + 9, seed), 0.85 + 0.25 * hash(j, k + 11, seed));
        let grain = pfbm(Vec2::new(u, v), [6, 6 * 200], 3, seed + j as u32);
        let lines = (0.5 + 0.5 * ((grain * 40.0 + fy * 3.0).sin())).powi(3);
        let mut c = tone * warm * shade * (0.85 + 0.25 * lines);
        if !(0.03..=0.97).contains(&fy) || !(0.002..=0.998).contains(&joint) {
            c *= 0.6;
        }
        srgb(c)
    })
}

fn cooktop_texture(size: Vec2, burners: &[(Vec2, f32)], seed: u32) -> Texture {
    let burners = burners.to_vec();
    let h = ((512.0 * size.y / size.x).round() as u32).max(64);
    texture(512, h, move |u, v| {
        let p = Vec2::new(if u < 0.5 { u } else { u - 1.0 } * size.x, if v < 0.5 { v } else { v - 1.0 } * size.y);
        let mut c = 0.012 * (0.9 + 0.2 * hash((u * 64.0) as i32, (v * 64.0) as i32, seed));
        for &(b, r) in &burners {
            let d = (p - b).length();
            if (d - r).abs() < 0.0012 || ((d - r * 0.55).abs() < 0.0008 && r > 0.08) {
                c = 0.25;
            }
        }
        let front = size.y * 0.5 - 0.03;
        if (p.y - front).abs() < 0.008 && p.x.abs() < size.x * 0.3 {
            let k = ((p.x + size.x * 0.3) / 0.035).floor();
            let cx = -size.x * 0.3 + (k + 0.5) * 0.035;
            if (p.x - cx).abs() < 0.005 {
                c = 0.3;
            }
        }
        srgb(Vec3::splat(c))
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn inside(p: Vec3, pose: Affine3A, half: Vec3) -> bool {
        let q = pose.inverse().transform_point3(p);
        q.abs().cmplt(half).all()
    }

    #[test]
    fn builds_with_supports_on_free_top() {
        let mut scans = 0;
        for seed in 0..60 {
            let mut scene = Scene::new();
            let mut assets =
                if seed % 2 == 0 { crate::stages::room::tests::no_assets() } else { crate::stages::room::tests::scanned_assets() };
            let mut rng = Rng::new(seed);
            let start = std::time::Instant::now();
            let mut stage = build_counter(&mut scene, &mut assets, &mut rng).unwrap();
            stage.randomize(&mut scene, &mut assets, &mut rng).unwrap();
            let room = &stage.room;
            let ours: Vec<&Aabb> = room.items.iter().filter(|i| !i.furnishing).flat_map(|i| &i.boxes).collect();
            assert!(!ours.is_empty(), "seed {seed}: nothing reserved");
            let h = room.size * Vec3::new(0.5, 1.0, 0.5) + 1e-3;
            for b in &ours {
                assert!(b.min.cmpge(Vec3::new(-h.x, -1e-3, -h.z)).all() && b.max.cmple(h).all(), "seed {seed}: reserved outside: {b:?}");
                for item in room.items.iter().filter(|i| i.furnishing) {
                    for o in &item.boxes {
                        assert!(!crate::parts::place::overlaps(b, o, 1e-3), "seed {seed}: {} in the counter: {o:?}", item.name);
                    }
                }
            }
            assert!(seed % 2 == 1 || stage.mounts().is_empty(), "seed {seed}: mounts without scans");
            for m in stage.mounts() {
                assert!(matches!(m.role, crate::stage::Role::Scanned { .. }), "seed {seed}: {m:?}");
                let b = m.envelope();
                assert!(b.min.y > 0.05 && b.max.y < stage.room.size.y, "seed {seed}: a scan off the furniture: {b:?}");
            }
            scans += stage.mounts().len();
            let triangles = scene.meshes().map(Mesh::triangle_count).sum::<usize>() - stage.room.triangles;
            eprintln!("seed {seed}: {:.0} ms, {triangles} triangles", start.elapsed().as_secs_f64() * 1e3);
            assert!(triangles < 500_000, "{triangles} triangles");
            assert!(!stage.supports().is_empty(), "seed {seed}: no support");
            let space = stage.camera_space();
            for s in stage.supports() {
                assert!(s.area() > 0.0 && s.clearance > 0.2, "seed {seed}: {s:?}");
                let b = space.bounds;
                assert!(s.center.cmpge(b.min).all() && s.center.cmple(b.max).all(), "seed {seed}: support outside the room");
                let grid = (0..25).map(|k| ((k % 5) as f32 * 0.5 - 1.0, (k / 5) as f32 * 0.5 - 1.0));
                for (x, z) in grid {
                    let p = s.frame().transform_point3(Vec3::new(x * s.half.x, 0.01, z * s.half.y));
                    for blocker in &space.blockers {
                        assert!(!(p.cmpgt(blocker.min).all() && p.cmplt(blocker.max).all()), "seed {seed}: {p} in {blocker:?}");
                    }
                    for &(pose, half) in &s.obstacles {
                        assert!(!inside(p, pose, half), "seed {seed}: {p} in an obstacle at {} of half size {half}", pose.translation);
                    }
                }
                assert!(s.half.x <= s.surface.x && s.half.y <= s.surface.y, "seed {seed}: drop beyond the surface");
            }
        }
        eprintln!("{scans} scans placed");
        assert!(scans >= 30, "{scans} scans placed in 30 counters");
    }

    #[test]
    fn islands_are_seen_from_both_sides() {
        let intrinsics = rrender::Camera::look_at(Vec3::Z, Vec3::ZERO, Vec3::Y, 0.75, 64, 48);
        let (mut islands, mut behind) = (0, 0);
        for seed in 0..60 {
            let mut scene = Scene::new();
            let mut assets = crate::stages::room::tests::no_assets();
            let mut rng = Rng::new(seed);
            let mut stage = build_counter(&mut scene, &mut assets, &mut rng).unwrap();
            if !stage.stretches.iter().any(|s| s.two_sided) {
                continue;
            }
            islands += 1;
            for _ in 0..4 {
                stage.randomize(&mut scene, &mut assets, &mut rng).unwrap();
                for (support, stretch) in stage.supports.iter().zip(&stage.stretches).filter(|p| p.1.two_sided) {
                    let view = crate::stage::sample_view(support, &stage.space, &intrinsics, &mut rng);
                    let camera = view.unwrap_or_else(|| panic!("seed {seed}: no view of the island"));
                    let from_back = support.frame().matrix3.z_axis.dot(stretch.frame.matrix3.z_axis) < 0.0;
                    let to_local = stretch.frame.inverse();
                    let dz = to_local.transform_point3(camera.position()).z - to_local.transform_point3(support.center).z;
                    assert_eq!(dz < 0.0, from_back, "seed {seed}: camera {dz} m from the drop area");
                    behind += usize::from(from_back);
                }
            }
        }
        assert!(islands >= 5 && behind >= 5, "{islands} islands, {behind} views from behind");
    }

    #[test]
    fn rooms_furnish_around_the_counter() {
        let mut assets = crate::stages::room::tests::no_assets();
        for seed in 0..120 {
            let mut scene = Scene::new();
            let counter = build_counter(&mut scene, &mut assets, &mut Rng::new(seed)).unwrap();
            crate::stages::room::tests::check_room(&counter.room, seed);
        }
    }

    #[cfg(feature = "physics")]
    #[test]
    fn boxes_dropped_on_the_counter_rest_on_it() {
        use crate::physics::Physics;
        let mut physics = Physics::new(None);
        for seed in 0..4 {
            let mut scene = Scene::new();
            let cube = scene.add_mesh(Mesh::cuboid(Vec3::splat(0.06))).unwrap();
            let mat = scene.add_material(Material::default());
            let objects: Vec<Vec<rrender::InstanceId>> = (0..6).map(|_| vec![scene.add_instance(cube, mat, Affine3A::IDENTITY)]).collect();
            let mut assets = crate::stages::room::tests::no_assets();
            let mut rng = Rng::new(seed);
            let mut stage = build(&mut scene, &mut assets, &mut rng).unwrap();
            stage.randomize(&mut scene, &mut assets, &mut rng).unwrap();
            let support = stage.supports()[0].clone();
            let kept = physics.drop_objects(&mut scene, &objects, &support, &mut rng).unwrap();
            assert!(kept >= 4, "seed {seed}: {kept} of 6 kept");
            let to_local = support.frame().inverse();
            for o in objects.iter().filter(|o| scene.instance(o[0]).visible) {
                let b = scene.mesh_bounds(cube).transform(&scene.instance(o[0]).transform);
                let p = to_local.transform_point3(b.center());
                assert!(b.min.y > support.center.y - 0.005 && b.min.y < support.center.y + 0.15, "seed {seed}: not resting: {b:?}");
                assert!(p.x.abs() < support.surface.x && p.z.abs() < support.surface.y, "seed {seed}: off the top: {p}");
            }
        }
    }
}
