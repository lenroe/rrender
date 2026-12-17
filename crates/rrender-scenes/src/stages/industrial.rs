use std::f32::consts::{FRAC_PI_2, PI};
use std::sync::Arc;

use crate::assets::{ObjectEntry, ObjectLibrary};
use crate::bop::{Assembly, AssemblyMember};
use crate::random_scene::{Composition, Mounting, PoolModel, RandomScene, SceneModel, load_objects};
use crate::stage::{Household, RackDevice, Role};
use crate::stages::Objects;
use glam::{Quat, Vec2};
use rrender::Result;
use rrender::scene::Scene;
use rrender_industrial::assembly::Assembly as Built;
use rrender_industrial::families::packaging::KittingTray;
use rrender_industrial::{Part, assemblies};
use rrender_model::{Aabb, Rng};

pub const FIRST_PART_ID: u32 = 100_000;

pub const ASSEMBLY_SETS: f32 = 0.4;
const ASSEMBLY_KINDS: std::ops::Range<u32> = 1..3;
const PARTIAL_STATES: std::ops::Range<u32> = 1..4;
const ASSEMBLY_WEIGHT: f32 = 6.0;
const LARGE: f32 = 0.35;
const LARGEST: f32 = 1.8;

const CONTAINER_LIKE: &[&str] = &["kitting_tray", "assortment_box"];

fn industrial_kind(kind: &rrender_industrial::Kind) -> bool {
    let family = rrender_industrial::family_of(kind.name).unwrap_or_default();
    !CONTAINER_LIKE.contains(&kind.name) && (!rrender_industrial::HOUSEHOLD.contains(&family) || family == "hand_tools")
}

pub fn part_models(count: usize, next_id: &mut u32, rng: &mut Rng) -> Vec<PoolModel> {
    let kinds: Vec<&rrender_industrial::Kind> = rrender_industrial::kinds().filter(|k| industrial_kind(k)).collect();
    (0..count)
        .map(|_| {
            let kind = rng.choose(&kinds);
            let name = || format!("set.parts.{}", kind.name);
            let timer = rrender::timing::enabled().then(|| rrender::timing::span(name()));
            let part = kind.generate(rng);
            drop(timer);
            if rrender::timing::enabled() {
                rrender::timing::count(&name(), part.triangle_count() as u64);
            }
            part_model(&part, next_id)
        })
        .collect()
}

pub fn household_models(count: usize, next_id: &mut u32, rng: &mut Rng) -> Vec<PoolModel> {
    let kinds: Vec<&rrender_industrial::Kind> = rrender_industrial::household_kinds().collect();
    (0..count)
        .map(|_| {
            let kind = rng.choose(&kinds);
            let part = kind.generate(rng);
            let mut model = part_model(&part, next_id);
            model.copies = (2.0 * (0.25 / object_size(&part).max(0.01)).powi(2)).clamp(1.0, 6.0) as u32;
            if let Some(&(_, role)) = HOUSEHOLD_ROLES.iter().find(|(name, _)| *name == kind.name) {
                model.mount = Some(Mounting { role: Role::Household(role), upright: Quat::IDENTITY, loose: true });
            }
            model
        })
        .collect()
}

const HOUSEHOLD_ROLES: &[(&str, Household)] = &[
    ("mug", Household::Mug),
    ("plate", Household::Plate),
    ("bowl", Household::Bowl),
    ("screw_jar", Household::Jar),
    ("wine_bottle", Household::Bottle),
    ("beer_bottle", Household::Bottle),
    ("water_bottle", Household::Bottle),
    ("vase", Household::Vase),
];

fn object_size(part: &Part) -> f32 {
    let b = part.object_bounds();
    (b.max - b.min).length()
}

pub fn part_model(part: &Part, next_id: &mut u32) -> PoolModel {
    let built = part.to_model();
    let mut index = Vec::with_capacity(part.pieces.len());
    let mut k = 0;
    for p in &part.pieces {
        index.push(k);
        k += usize::from(!p.is_empty());
    }
    let outlets = part
        .outlets
        .iter()
        .map(|o| rrender_industrial::cabling::Outlet { pieces: o.pieces.iter().map(|&i| index[i]).collect(), ..o.clone() })
        .collect();
    let copies = (6.0 * (0.25 / object_size(part).max(0.01)).powi(2)).clamp(3.0, 60.0) as u32;
    let obj_id = *next_id;
    *next_id += 1;
    PoolModel {
        obj_id,
        name: format!("{} ({})", part.kind, part.name),
        links: built.links().map(Arc::new),
        symmetry: built.symmetry.clone(),
        hulls: Some(built.hulls.iter().map(|h| h.points.clone()).collect()),
        model: Arc::new(built),
        copies,
        own_materials: true,
        assembly: None,
        weight: 1.0,
        mount: None,
        outlets,
    }
}

fn model_size(model: &rrender_model::Model) -> f32 {
    let b = model
        .pieces
        .iter()
        .filter(|p| !p.dressing && !p.mesh.positions.is_empty())
        .fold(Aabb::EMPTY, |b, p| b.union(p.mesh.placed_bounds(p.mesh.bounds(), p.local)));
    (b.max - b.min).length()
}

pub fn assembly_group(next_id: &mut u32, rng: &mut Rng) -> Vec<PoolModel> {
    let mut a = assemblies::sample(rng);
    while object_size(&a.build(&a.complete()).part) > LARGEST {
        a = assemblies::sample(rng);
    }
    let mut states = vec![a.complete()];
    states.extend((0..rng.count(&PARTIAL_STATES)).map(|_| a.partial(rng)));
    let (mut models, parts) = assembly_states(&a, &states, next_id);
    for model in &mut models {
        let size = model_size(&model.model);
        model.copies = (2.0 * (0.25 / size.max(0.01)).powi(2)).clamp(1.0, 2.0) as u32;
        model.weight = ASSEMBLY_WEIGHT;
        if size > LARGE {
            model.mount = Some(Mounting { role: Role::Large, upright: Quat::IDENTITY, loose: true });
        }
    }
    models.extend(parts);
    models
}

fn assembly_states(a: &Built, states: &[Vec<bool>], next_id: &mut u32) -> (Vec<PoolModel>, Vec<PoolModel>) {
    let parts: Vec<PoolModel> = a.parts.iter().map(|p| part_model(p, next_id)).collect();
    let complete = *next_id;
    let mut models = Vec::with_capacity(states.len());
    for present in states {
        let built = a.build(present);
        let mut model = part_model(&built.part, next_id);
        model.copies = 1;
        model.assembly = Some(Arc::new(Assembly {
            kind: a.kind.into(),
            complete,
            members: built
                .members
                .iter()
                .map(|m| AssemblyMember {
                    index: m.member as u32,
                    obj_id: parts[m.part].obj_id,
                    link: m.link,
                    at: m.at,
                    parts: m.pieces.clone(),
                    joints: a.parts[m.part].articulation.joints.iter().zip(&m.joints).map(|(j, &k)| (j.name.clone(), k)).collect(),
                })
                .collect(),
        }));
        models.push(model);
    }
    (models, parts)
}

type MountKinds = &'static [(&'static str, Stand)];

#[derive(Clone, Copy)]
enum Stand {
    AsBuilt,
    FrontX,
    Wall,
    ShaftOut,
}

impl Stand {
    fn upright(self) -> Quat {
        match self {
            Stand::AsBuilt => Quat::IDENTITY,
            Stand::FrontX => Quat::from_rotation_y(-FRAC_PI_2),
            Stand::Wall => Quat::from_rotation_y(PI) * Quat::from_rotation_x(-FRAC_PI_2),
            Stand::ShaftOut => Quat::from_rotation_x(-FRAC_PI_2),
        }
    }
}

const MOUNT_KINDS: &[(Role, MountKinds, usize)] = &[
    (Role::Robot, &[("six_axis_robot", Stand::FrontX)], 1),
    (Role::Cobot, &[("cobot", Stand::FrontX)], 1),
    (Role::Vise, &[("machine_vise", Stand::FrontX)], 1),
    (Role::StackLight, &[("stack_light", Stand::AsBuilt)], 2),
    (Role::Gearmotor, &[("gearmotor", Stand::ShaftOut)], 2),
    (Role::Cylinder, &[("compact_cylinder", Stand::AsBuilt), ("mini_cylinder", Stand::AsBuilt), ("cylinder_unit", Stand::AsBuilt)], 2),
    (Role::PhotoSensor, &[("photoelectric_sensor", Stand::AsBuilt)], 1),
    (Role::ServiceUnit, &[("service_unit", Stand::Wall)], 1),
    (Role::ControlBox, &[("control_panel", Stand::Wall), ("distribution_box", Stand::Wall)], 1),
    (Role::ControlBox, &[("terminal_box", Stand::AsBuilt)], 1),
    (Role::OperatorStation, &[("operator_station", Stand::AsBuilt)], 1),
];

pub const TRAYS: &[[u16; 3]] = &[[300, 200, 50], [300, 200, 75], [400, 300, 75], [400, 300, 120], [600, 400, 75], [600, 400, 120]];

pub fn kitting_tray(size: [u16; 3], rng: &mut Rng) -> KittingTray {
    let mm = |v: u16| f32::from(v) * 0.001;
    let mut tray = KittingTray::new(Vec2::new(mm(size[0]), mm(size[1])), mm(size[2]), rng);
    (tray.wall, tray.draft) = (0.0025, 1.5f32.to_radians());
    tray
}

fn mount_group(role: Role, kinds: MountKinds, next_id: &mut u32, rng: &mut Rng) -> Vec<PoolModel> {
    let &(name, stand) = rng.choose(kinds);
    let _t = rrender::timing::enabled().then(|| rrender::timing::span(format!("set.mounts.{name}")));
    let mounting = |stand: Stand| Some(Mounting { role, upright: stand.upright(), loose: false });
    if let Some(kind) = rrender_industrial::find(name) {
        let part = kind.generate(rng);
        let mut model = part_model(&part, next_id);
        let servo = name == "gearmotor" && !part.name.starts_with("Worm");
        (model.copies, model.mount) = (0, mounting(if servo { Stand::AsBuilt } else { stand }));
        return vec![model];
    }
    let kind = assemblies::find(name).unwrap_or_else(|| panic!("no catalog kind {name}"));
    let draws = if role == Role::Robot { 3 } else { 1 };
    let a = (0..draws)
        .map(|_| {
            let a = kind.generate(rng);
            (object_size(&a.build(&a.complete()).part), a)
        })
        .max_by(|a, b| a.0.total_cmp(&b.0))
        .expect("drawn")
        .1;
    let (mut models, mut parts) = assembly_states(&a, &[a.complete()], next_id);
    for p in &mut parts {
        p.copies = 0;
    }
    (models[0].copies, models[0].mount) = (0, mounting(stand));
    models.extend(parts);
    models
}

fn mount_stock(next_id: &mut u32, rng: &mut Rng) -> Vec<PoolModel> {
    let _t = rrender::timing::span("set.mounts.trays+fits");
    let mut models = Vec::new();
    for &size in TRAYS {
        let mut model = part_model(&kitting_tray(size, rng).build(rng), next_id);
        let mounting = Mounting { role: Role::Tray { size }, upright: Quat::IDENTITY, loose: false };
        (model.copies, model.mount) = (0, Some(mounting));
        models.push(model);
    }
    for fit in super::fits::stock(rng) {
        let (part, upright) = super::fits::build(fit, rng);
        let mut model = part_model(&part, next_id);
        (model.copies, model.mount) = (0, Some(Mounting { role: Role::Fitted(fit), upright, loose: false }));
        models.push(model);
    }
    models
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PoolSize {
    pub parts: usize,
    pub assemblies: usize,
    pub mounts: usize,
    pub racks: usize,
    pub household: usize,
}

impl PoolSize {
    pub fn scene(parts: usize) -> Self {
        Self { parts, assemblies: ASSEMBLY_KINDS.end as usize - 1, mounts: 1, racks: 0, household: 0 }
    }
}

pub struct PartsPool {
    parts: Vec<PoolModel>,
    assemblies: Vec<Vec<PoolModel>>,
    mounts: Vec<Vec<Vec<PoolModel>>>,
    stock: Vec<PoolModel>,
    racks: Vec<Vec<PoolModel>>,
    household: Vec<PoolModel>,
}

impl PartsPool {
    pub fn generate(size: PoolSize, next_id: &mut u32, rng: &mut Rng) -> Self {
        let parts = rrender::timing::time("set.parts", || part_models(size.parts, next_id, rng));
        let assemblies = rrender::timing::time("set.assemblies", || (0..size.assemblies).map(|_| assembly_group(next_id, rng)).collect());
        let _t = rrender::timing::span("set.mounts");
        let mounts = MOUNT_KINDS
            .iter()
            .map(|&(role, kinds, count)| (0..count * size.mounts).map(|_| mount_group(role, kinds, next_id, rng)).collect())
            .collect();
        let stock = if size.mounts > 0 { mount_stock(next_id, rng) } else { Vec::new() };
        drop(_t);
        let _t = rrender::timing::span("set.datacenter");
        let racks = (0..size.racks).map(|_| datacenter_models(next_id, rng)).collect();
        drop(_t);
        let household = rrender::timing::time("set.household", || household_models(size.household, next_id, rng));
        Self { parts, assemblies, mounts, stock, racks, household }
    }

    pub fn models(&self) -> impl Iterator<Item = &PoolModel> {
        self.parts
            .iter()
            .chain(self.assemblies.iter().flatten())
            .chain(self.mounts.iter().flatten().flatten())
            .chain(&self.stock)
            .chain(self.racks.iter().flatten())
            .chain(&self.household)
    }

    pub fn scanned_scene(
        &self,
        scene: &mut Scene,
        objects: &[ObjectEntry],
        household: usize,
        assets: impl AsRef<std::path::Path>,
        rng: &mut Rng,
    ) -> Result<RandomScene> {
        let _t = rrender::timing::span("scene.models");
        let mut models = load_objects(scene, objects, assets.as_ref())?;
        for m in draw(&self.household, household, rng) {
            models.push(m.add_to(scene)?);
        }
        let mut random = RandomScene::with_models(scene, models, assets)?;
        random.composition = Composition { single_model_probability: 0.0, models: random.at_rest.clone() };
        Ok(random)
    }

    pub fn random_scene(
        &self,
        scene: &mut Scene,
        parts: usize,
        library: &ObjectLibrary,
        assets: impl AsRef<std::path::Path>,
        rng: &mut Rng,
    ) -> Result<RandomScene> {
        let _t = rrender::timing::span("scene.models");
        let mut drawn: Vec<&PoolModel> = draw(&self.parts, parts, rng).collect();
        if rng.chance(ASSEMBLY_SETS) {
            let kinds = rng.count(&ASSEMBLY_KINDS) as usize;
            drawn.extend(draw(&self.assemblies, kinds, rng).flatten());
        }
        for (row, &(_, _, count)) in self.mounts.iter().zip(MOUNT_KINDS) {
            drawn.extend(draw(row, count, rng).flatten());
        }
        drawn.extend(&self.stock);
        let mut models = drawn.into_iter().map(|m| m.add_to(scene)).collect::<Result<Vec<_>>>()?;
        if !library.is_empty() && rng.chance(0.33) {
            let n = rng.count(&(2..7)) as usize;
            models.extend(load_objects(scene, &library.sample(n, rng), assets.as_ref())?);
        }
        let mut random = RandomScene::with_models(scene, models, assets)?;
        random.at_rest = 4..61;
        Ok(random)
    }

    pub fn datacenter_scene(&self, scene: &mut Scene, assets: impl AsRef<std::path::Path>, rng: &mut Rng) -> Result<RandomScene> {
        let _t = rrender::timing::span("scene.models");
        let loose = |m: &PoolModel| m.copies > 0 && m.mount.is_none_or(|mount| mount.loose);
        let own = &self.racks[rng.below(self.racks.len())];
        let every: Vec<&PoolModel> = self.racks.iter().flatten().filter(|m| loose(m)).collect();
        let lying: Vec<&PoolModel> = draw(&every, own.iter().filter(|m| loose(m)).count(), rng).copied().collect();
        let mut models = Vec::with_capacity(own.len() + lying.len());
        for m in own.iter().filter(|m| !lying.iter().any(|l| l.obj_id == m.obj_id)) {
            let mut model = m.add_to(scene)?;
            if loose(m) {
                model.copies = 0;
            }
            models.push(model);
        }
        for m in &lying {
            models.push(m.add_to(scene)?);
        }
        let members: Vec<u32> = lying.iter().filter_map(|m| m.assembly.as_ref()).flat_map(|a| a.members.iter().map(|m| m.obj_id)).collect();
        for m in self.racks.iter().flatten().filter(|m| members.contains(&m.obj_id)) {
            if !models.iter().any(|known| known.obj_id == m.obj_id) {
                models.push(SceneModel { copies: 0, ..m.add_to(scene)? });
            }
        }
        let mut random = RandomScene::with_models(scene, models, assets)?;
        random.at_rest = 3..21;
        random.mount.budget = DATACENTER_MOUNT_BUDGET;
        Ok(random)
    }
}

fn draw<'a, T>(items: &'a [T], n: usize, rng: &mut Rng) -> impl Iterator<Item = &'a T> {
    let mut order: Vec<usize> = (0..items.len()).collect();
    rng.shuffle(&mut order);
    order.truncate(n);
    order.into_iter().map(move |i| &items[i])
}

pub const HOUSEHOLD_PER_SCENE: usize = 6;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SetSize {
    pub scans: usize,
    pub household: usize,
    pub parts: usize,
}

impl Default for SetSize {
    fn default() -> Self {
        Self { scans: 60, household: HOUSEHOLD_PER_SCENE, parts: 16 }
    }
}

impl PoolSize {
    pub fn of_one_set(objects: Objects, size: SetSize) -> Self {
        match objects {
            Objects::Scanned => Self { parts: 0, assemblies: 0, mounts: 0, racks: 0, household: size.household },
            Objects::Parts => Self::scene(size.parts),
            Objects::Datacenter => Self { parts: 0, assemblies: 0, mounts: 0, racks: 1, household: 0 },
        }
    }
}

impl PartsPool {
    pub fn object_set(
        &self,
        objects: Objects,
        size: SetSize,
        scene: &mut Scene,
        library: &ObjectLibrary,
        assets: impl AsRef<std::path::Path>,
        rng: &mut Rng,
    ) -> Result<RandomScene> {
        let scans = scans(objects, size, library, assets.as_ref(), rng)?;
        self.set_with(objects, &scans, size, scene, library, assets.as_ref(), rng)
    }

    #[allow(clippy::too_many_arguments)]
    fn set_with(
        &self,
        objects: Objects,
        scans: &[ObjectEntry],
        size: SetSize,
        scene: &mut Scene,
        library: &ObjectLibrary,
        assets: &std::path::Path,
        rng: &mut Rng,
    ) -> Result<RandomScene> {
        match objects {
            Objects::Scanned => {
                let _t = rrender::timing::span("set.scanned");
                self.scanned_scene(scene, scans, size.household, assets, rng)
            }
            Objects::Parts => self.random_scene(scene, size.parts, library, assets, rng),
            Objects::Datacenter => self.datacenter_scene(scene, assets, rng),
        }
    }
}

fn scans(objects: Objects, size: SetSize, library: &ObjectLibrary, assets: &std::path::Path, rng: &mut Rng) -> Result<Vec<ObjectEntry>> {
    match objects {
        Objects::Scanned if library.is_empty() => Err(rrender::Error::InvalidInput(format!(
            "no scanned objects in {}: run scripts/setup.sh for YCB and GSO, scripts/fetch-objaverse.py for Objaverse",
            assets.display()
        ))),
        Objects::Scanned => Ok(library.sample(size.scans, rng)),
        Objects::Parts | Objects::Datacenter => Ok(Vec::new()),
    }
}

pub fn object_set(
    objects: Objects,
    size: SetSize,
    scene: &mut Scene,
    library: &ObjectLibrary,
    assets: impl AsRef<std::path::Path>,
    rng: &mut Rng,
) -> Result<RandomScene> {
    let scans = scans(objects, size, library, assets.as_ref(), rng)?;
    let mut next_id = FIRST_PART_ID;
    let pool = PartsPool::generate(PoolSize::of_one_set(objects, size), &mut next_id, rng);
    pool.set_with(objects, &scans, size, scene, library, assets.as_ref(), rng)
}

const DATACENTER_LOOSE: &[&str] = &[
    "transceiver",
    "rj45_plug",
    "fiber_connector",
    "dac_cable_end",
    "power_cord_end",
    "keystone_jack",
    "u2_ssd",
    "e1s_ssd",
    "m2_ssd",
    "cage_nut",
    "cup_washer",
    "cross_pan_screw",
];

const SWAPPED: &[&str] = &[
    "disk_drive",
    "u2_ssd",
    "drive_carrier",
    "dimm",
    "fan_module",
    "server_psu",
    "pcie_card",
    "m2_ssd",
    "cpu_package",
    "axial_fan",
    "transceiver",
];

const SERVER_MODELS: usize = 2;

pub const DATACENTER_MOUNT_BUDGET: u32 = 800;

pub fn datacenter_models(next_id: &mut u32, rng: &mut Rng) -> Vec<PoolModel> {
    use rrender_industrial::assemblies::racks::{ServerCabinet, racked_switch};
    use rrender_industrial::assemblies::servers::{ServerRole, ServerSpec, rack_server, service_state};
    use rrender_industrial::families::networking::{BlankingPanel, BlankingStyle, CableManager, NetworkSwitch, PatchPanel};
    let mut models = Vec::new();
    let mounted = |role: Role| Some(Mounting { role, upright: Quat::IDENTITY, loose: false });
    let units = *rng.choose(&[42, 42, 42, 47, 48]);
    let width = if rng.chance(0.7) { 600 } else { 800 };
    let cabinet = ServerCabinet { units, width: f32::from(width) * 0.001, depth: 1.2 };
    let built = {
        let _t = rrender::timing::span("set.datacenter.cabinet");
        cabinet.build(rng)
    };
    let a = &built.assembly;
    let mut front_off = a.complete();
    front_off[built.doors[0]] = false;
    let states = [a.complete(), front_off];
    let (mut cabinets, mut parts) = assembly_states(a, &states, next_id);
    for (k, model) in cabinets.iter_mut().enumerate() {
        (model.copies, model.mount) = (0, mounted(Role::Cabinet { spec: [width, 1200, units as u16, k as u16] }));
    }
    for p in &mut parts {
        p.copies = 0;
    }
    models.extend(cabinets);
    models.extend(parts);
    let mut heights = vec![1u8];
    let mut keys: Vec<(ServerRole, u32)> = Vec::new();
    while keys.len() < SERVER_MODELS {
        let key = rng.weighted(&[
            ((ServerRole::Compute, 1), 4.0),
            ((ServerRole::Compute, 2), 3.0),
            ((ServerRole::Compute, 4), 0.4),
            ((ServerRole::Storage, 2), 1.0),
            ((ServerRole::Storage, 4), 0.5),
        ]);
        if keys.contains(&key) {
            continue;
        }
        keys.push(key);
        let _t = rrender::timing::span("set.datacenter.servers");
        let (role, units) = key;
        let mut spec = if role == ServerRole::Storage { ServerSpec::storage(units, rng) } else { ServerSpec::compute(units, rng) };
        (spec.rails, spec.post_flange, spec.rail_span, spec.bay_slides) = (true, built.post_flange, Some(built.span), true);
        let a = rack_server(&spec, rng);
        let states = [a.complete(), service_state(&a, rng)];
        let (servers, mut parts) = assembly_states(&a, &states, next_id);
        for (k, mut model) in servers.into_iter().enumerate() {
            let device = if k == 0 { RackDevice::Server } else { RackDevice::Serviced };
            (model.copies, model.mount) = (0, mounted(Role::Racked { units: units as u8, device }));
            models.push(model);
        }
        for (p, part) in parts.iter_mut().zip(&a.parts) {
            if !SWAPPED.contains(&part.kind) {
                p.copies = 0;
            }
        }
        models.extend(parts);
        heights.push(units as u8);
    }
    let mut switch = NetworkSwitch::sample(rng);
    switch.depth = switch.depth.min(cabinet.mounting_depth() + 0.02);
    let a = racked_switch(&switch, rng);
    let (mut built, mut parts) = assembly_states(&a, &[a.complete()], next_id);
    (built[0].copies, built[0].mount) = (0, mounted(Role::Racked { units: switch.units() as u8, device: RackDevice::Network }));
    for (p, part) in parts.iter_mut().zip(&a.parts) {
        if !SWAPPED.contains(&part.kind) {
            p.copies = 0;
        }
    }
    models.extend(built);
    models.extend(parts);
    let panel = PatchPanel::sample(rng);
    let manager = CableManager::sample(rng);
    let mut devices =
        vec![(panel.build(rng), panel.units as u8, RackDevice::Network), (manager.build(rng), manager.units as u8, RackDevice::Network)];
    heights.sort_unstable();
    heights.dedup();
    let snap = rng.chance(0.6);
    for &u in &heights {
        let style = if snap && u <= 2 { BlankingStyle::SnapIn } else { BlankingStyle::Steel };
        let blank = BlankingPanel::of(u32::from(u), style, rng);
        devices.push((blank.build(rng), u, RackDevice::Blank));
    }
    for (part, units, device) in devices {
        let mut model = part_model(&part, next_id);
        (model.copies, model.mount) = (0, mounted(Role::Racked { units, device }));
        models.push(model);
    }
    for name in DATACENTER_LOOSE {
        let Some(kind) = rrender_industrial::find(name) else { continue };
        models.push(part_model(&kind.generate(rng), next_id));
    }
    if let Some(kind) = assemblies::find("drive_in_carrier") {
        let a = kind.generate(rng);
        let (mut built, parts) = assembly_states(&a, &[a.complete()], next_id);
        built[0].copies = 2;
        models.extend(built);
        models.extend(parts);
    }
    let mut wheels = vec![75u16, 80, 100, 125];
    rng.shuffle(&mut wheels);
    for &wheel in &wheels[..2] {
        let fit = crate::stage::Fit { kind: crate::stage::FitKind::Castor, spec: [wheel, 1, 0, 0] };
        let (part, upright) = super::fits::build(fit, rng);
        let mut model = part_model(&part, next_id);
        (model.copies, model.mount) = (0, Some(Mounting { role: Role::Fitted(fit), upright, loose: false }));
        models.push(model);
    }
    models
}
