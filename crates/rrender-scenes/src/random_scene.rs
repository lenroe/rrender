use std::f32::consts::{FRAC_PI_2, PI, TAU};
use std::ops::Range;
use std::path::Path;
use std::sync::Arc;

use glam::{Affine3A, Quat, Vec2, Vec3};

use crate::assets::ObjectEntry;
use crate::cables::{CablePool, CableSettings};
use crate::random::WearRandomizer;
use crate::stage::{Cabling, Fill, Mount, Packing, Role, Stage, StageAssets, StageBuilder, Support};
use crate::stages::table::Table;
use rrender::Result;
use rrender::scene::{Camera, Checkpoint, InstanceId, MeshId, ModelId, Scene};
use rrender_industrial::cabling::{CableExit, Outlet};
use rrender_model::articulation::Links;
use rrender_model::{Aabb, Material, Mesh, Rng};

#[derive(Clone, Debug)]
pub struct ForegroundSettings {
    pub probability: f32,
    pub objects: Range<u32>,
    pub depth: Range<f32>,
    pub overlap: f32,
    pub max_size: f32,
    pub lift: f32,
}

impl Default for ForegroundSettings {
    fn default() -> Self {
        Self { probability: 0.5, objects: 1..6, depth: 0.25..0.8, overlap: 0.5, max_size: 0.5, lift: 0.08 }
    }
}

#[derive(Clone, Debug)]
pub struct FillSettings {
    pub budget: u32,
    pub per_fill: u32,
    pub layers: u32,
    pub tilt: f32,
    pub assembly_probability: f32,
    pub full_probability: f32,
    pub sparse_probability: f32,
    pub full_support_probability: f32,
}

impl Default for FillSettings {
    fn default() -> Self {
        Self {
            budget: 1500,
            per_fill: 600,
            layers: 4,
            tilt: 0.15,
            assembly_probability: 0.3,
            full_probability: 0.5,
            sparse_probability: 0.2,
            full_support_probability: 0.3,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Fullness {
    Sparse,
    Partial,
    Full { flat: bool },
}

struct Pour {
    floor: f32,
    top: f32,
    layers: u32,
    tilt: f32,
    top_layer_gaps: f32,
    most: usize,
}

struct FillRequest<'a> {
    per_fill: usize,
    budget: usize,
    fullness: Option<Fullness>,
    prefer: &'a [usize],
}

struct Laid {
    model: usize,
    copies: Copies,
    bed: f32,
    top: f32,
}

#[derive(Clone, Debug)]
pub struct MountSettings {
    pub budget: u32,
    pub tries: u32,
}

impl Default for MountSettings {
    fn default() -> Self {
        Self { budget: 400, tries: 24 }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Mounting {
    pub role: Role,
    pub upright: Quat,
    pub loose: bool,
}

#[derive(Clone, Debug)]
pub struct ObjectMaterials {
    pub roughness: Range<f32>,
    pub metallic_probability: f32,
    pub metallic: Range<f32>,
    pub ior: Range<f32>,
    pub sheen_probability: f32,
    pub sheen_weight: Range<f32>,
    pub sheen_roughness: Range<f32>,
    pub subsurface_probability: f32,
    pub subsurface_radius: Range<f32>,
}

impl Default for ObjectMaterials {
    fn default() -> Self {
        Self {
            roughness: 0.25..0.9,
            metallic_probability: 0.15,
            metallic: 0.2..0.8,
            ior: 1.4..1.65,
            sheen_probability: 0.08,
            sheen_weight: 0.1..0.6,
            sheen_roughness: 0.3..1.0,
            subsurface_probability: 0.04,
            subsurface_radius: 0.001..0.02,
        }
    }
}

impl ObjectMaterials {
    fn apply(&self, scene: &mut Scene, parts: &[InstanceId], rng: &mut Rng) {
        let subsurface = (parts.len() == 1 && rng.chance(self.subsurface_probability))
            .then(|| (rng.range(&(0.5..1.0)), Vec3::new(1.0, 0.5, 0.25) * rng.log_range(&self.subsurface_radius)));
        for &p in parts {
            let m = scene.instance(p).material;
            let mat = scene.material_mut(m);
            mat.roughness = rng.range(&self.roughness);
            mat.metallic = if rng.chance(self.metallic_probability) { rng.range(&self.metallic) } else { 0.0 };
            mat.ior = rng.range(&self.ior);
            (mat.sheen_color, mat.sheen_roughness, mat.sheen_color_texture) = if rng.chance(self.sheen_probability) {
                let (weight, roughness, own_color) = (rng.range(&self.sheen_weight), rng.range(&self.sheen_roughness), rng.chance(0.5));
                let tint = if own_color { mat.base_color } else { Vec3::ONE };
                (tint * weight, roughness, mat.base_color_texture.filter(|_| own_color))
            } else {
                (Vec3::ZERO, 0.5, None)
            };
            mat.subsurface = 0.0;
            if let Some((weight, radius)) = subsurface {
                (mat.subsurface, mat.subsurface_radius, mat.subsurface_scale) = (weight, radius, 1.0);
            }
        }
    }
}

#[derive(Clone, Debug)]
pub struct SceneModel<M = ModelId> {
    pub obj_id: u32,
    pub name: String,
    pub model: M,
    pub symmetry: rrender_model::Symmetry,
    pub hulls: Option<Vec<Vec<Vec3>>>,
    pub copies: u32,
    pub own_materials: bool,
    pub links: Option<Arc<Links>>,
    pub assembly: Option<Arc<crate::bop::Assembly>>,
    pub weight: f32,
    pub mount: Option<Mounting>,
    pub outlets: Vec<Outlet>,
}

pub type PoolModel = SceneModel<Arc<rrender_model::Model>>;

impl PoolModel {
    pub fn add_to(&self, scene: &mut Scene) -> Result<SceneModel> {
        Ok(SceneModel {
            obj_id: self.obj_id,
            name: self.name.clone(),
            model: scene.add_model(&self.model)?,
            symmetry: self.symmetry.clone(),
            hulls: self.hulls.clone(),
            copies: self.copies,
            own_materials: self.own_materials,
            links: self.links.clone(),
            assembly: self.assembly.clone(),
            weight: self.weight,
            mount: self.mount,
            outlets: self.outlets.clone(),
        })
    }
}

pub fn load_objects(scene: &mut Scene, objects: &[ObjectEntry], assets: impl AsRef<Path>) -> Result<Vec<SceneModel>> {
    let cache = assets.as_ref().join("texture_cache");
    let obj: Vec<&Path> = objects.iter().filter(|o| o.size.is_none()).map(|o| o.path.as_path()).collect();
    let glb: Vec<(&Path, f32)> = objects.iter().filter_map(|o| Some((o.path.as_path(), o.size?))).collect();
    let z_up = Affine3A::from_rotation_x(-FRAC_PI_2);
    let mut obj = rrender_model::obj::load_many_with(&obj, z_up, Some(1024), Some(&cache))?.into_iter();
    let mut glb = crate::objaverse::load_many(&glb, assets.as_ref())?.into_iter();
    let models = objects
        .iter()
        .map(|o| match o.size {
            None => Ok((scene.add_model(&obj.next().expect("one per OBJ entry"))?, false)),
            Some(_) => {
                let (model, appearance) = glb.next().expect("one per GLB entry");
                Ok((scene.add_model(&model)?, appearance == crate::objaverse::Appearance::Bare))
            }
        })
        .collect::<Result<Vec<(ModelId, bool)>>>()?;
    Ok(objects
        .iter()
        .zip(models)
        .map(|(entry, (model, own_materials))| {
            let bounds = scene.model_bounds(model);
            let size = (bounds.max - bounds.min) * 1000.0;
            let size = [size.x, size.y, size.z].map(|v| v.round().clamp(0.0, f32::from(u16::MAX)) as u16);
            let role = Role::Scanned { obj_id: entry.obj_id, size };
            SceneModel {
                obj_id: entry.obj_id,
                name: entry.name.clone(),
                model,
                symmetry: rrender_model::Symmetry::none(),
                hulls: None,
                copies: 1,
                own_materials,
                links: None,
                assembly: None,
                weight: 1.0,
                mount: Some(Mounting { role, upright: Quat::IDENTITY, loose: true }),
                outlets: Vec::new(),
            }
        })
        .collect())
}

#[derive(Clone, Debug)]
pub struct Composition {
    pub single_model_probability: f32,
    pub models: Range<u32>,
}

impl Default for Composition {
    fn default() -> Self {
        Self { single_model_probability: 0.4, models: 2..13 }
    }
}

struct ModelEntry {
    obj_id: u32,
    name: String,
    links: Option<Arc<Links>>,
    assembly: Option<Arc<crate::bop::Assembly>>,
    weight: f32,
    model: ModelId,
    symmetry: rrender_model::Symmetry,
    own_materials: bool,
    mount: Option<Mounting>,
    outlets: Vec<(Outlet, usize)>,
    copies: Vec<usize>,
}

impl ModelEntry {
    fn loose(&self) -> bool {
        !self.copies.is_empty()
    }
}

struct Object {
    model: usize,
    parts: Vec<InstanceId>,
    base: Vec<rrender_model::Material>,
}

struct Lying {
    bounds: Aabb,
    faces: [Affine3A; 2],
    flip: bool,
    footprint: Vec2,
    height: f32,
    joints: Vec<Vec<f32>>,
}

type Copies = Vec<(Affine3A, Vec<f32>)>;

const SORTED_GAP: f32 = 0.003;
const SORTED_TURN: f32 = 0.05;

fn resting_on_origin(bounds: Aabb) -> Affine3A {
    Affine3A::from_translation(-Vec3::new((bounds.min.x + bounds.max.x) * 0.5, bounds.min.y, (bounds.min.z + bounds.max.z) * 0.5))
}

fn cells(half: f32, size: f32) -> Option<(usize, f32, f32)> {
    let span = 2.0 * half - size;
    if span < 0.0 {
        return None;
    }
    let n = (span / size.max(1e-4)).floor() as usize + 1;
    Some((n, if n > 1 { span / (n - 1) as f32 } else { 0.0 }, -0.5 * span))
}

impl Lying {
    fn new(bounds: Aabb, upright: bool, joints: Vec<Vec<f32>>) -> Self {
        let e = bounds.max - bounds.min;
        let up = if upright || (e.y <= e.x && e.y <= e.z) {
            Affine3A::IDENTITY
        } else if e.x <= e.z {
            Affine3A::from_rotation_z(FRAC_PI_2)
        } else {
            Affine3A::from_rotation_x(FRAC_PI_2)
        };
        let faces = [up, Affine3A::from_rotation_x(PI) * up].map(|r| resting_on_origin(bounds.transform(&r)) * r);
        let lying = bounds.transform(&faces[0]);
        let size = lying.max - lying.min;
        Self { bounds, faces, flip: !upright, footprint: Vec2::new(size.x, size.z), height: size.y, joints }
    }

    fn radius(&self) -> f32 {
        0.5 * self.footprint.length() + 0.001
    }

    fn sorted_footprint(&self, fill: &Fill) -> (Vec2, f32) {
        let turn = if (fill.half.x >= fill.half.y) == (self.footprint.x >= self.footprint.y) { 0.0 } else { FRAC_PI_2 };
        let f = if turn == 0.0 { self.footprint } else { Vec2::new(self.footprint.y, self.footprint.x) };
        let (s, c) = SORTED_TURN.sin_cos();
        (Vec2::new(f.x * c + f.y * s, f.x * s + f.y * c) + Vec2::splat(SORTED_GAP), turn)
    }

    fn per_layer(&self, fill: &Fill) -> usize {
        let size = match fill.packing {
            Packing::Poured => Vec2::splat(2.0 * self.radius()),
            Packing::Sorted | Packing::Shelf => self.sorted_footprint(fill).0,
        };
        match (cells(fill.half.x, size.x), cells(fill.half.y, size.y)) {
            (Some((nx, ..)), Some((nz, ..))) => nx * nz,
            _ => 0,
        }
    }

    fn pose(&self, turn: Quat, rng: &mut Rng) -> (Affine3A, Aabb, Vec<f32>) {
        let face = self.faces[usize::from(self.flip && rng.chance(0.5))];
        let r = Affine3A::from_quat(turn) * face;
        (r, self.bounds.transform(&r), rng.choose(&self.joints).clone())
    }

    fn poured(&self, fill: &Fill, pour: &Pour, rng: &mut Rng) -> Copies {
        let &Pour { floor, top, layers, tilt, top_layer_gaps, most } = pour;
        let mut out = Vec::new();
        let mut below: Vec<Aabb> = Vec::new();
        for layer in 0..layers.max(1) {
            let t = if layer == 0 { 0.0 } else { tilt };
            let size = 2.0 * (self.radius() + self.height * t.sin());
            let (Some(ax), Some(az)) = (cells(fill.half.x, size), cells(fill.half.y, size)) else { break };
            let axis = |(n, pitch, first): (usize, f32, f32)| {
                let slack = if n > 1 { 0.5 * (pitch - size) } else { -first };
                if layer % 2 == 1 && n > 1 { (n - 1, pitch, first + 0.5 * pitch, slack) } else { (n, pitch, first, slack) }
            };
            let ((nx, px, x0, sx), (nz, pz, z0, sz)) = (axis(ax), axis(az));
            let (lo, hi) = (Vec2::new(ax.2, az.2), -Vec2::new(ax.2, az.2));
            let skip = if layer + 1 == layers { top_layer_gaps } else { 0.08 };
            let mut this = Vec::new();
            for i in 0..nx {
                for j in 0..nz {
                    if rng.chance(skip) {
                        continue;
                    }
                    let grid = Vec2::new(x0 + px * i as f32, z0 + pz * j as f32);
                    let c = (grid + Vec2::new(rng.range(&(-sx..sx + 1e-6)), rng.range(&(-sz..sz + 1e-6)))).clamp(lo, hi);
                    let turn = Quat::from_rotation_y(rng.f32() * TAU) * Quat::from_rotation_x(rng.range(&(-t..t + 1e-6)));
                    let (r, b, q) = self.pose(turn, rng);
                    let (lo, hi) = (b.min + Vec3::new(c.x, 0.0, c.y), b.max + Vec3::new(c.x, 0.0, c.y));
                    let ground = below
                        .iter()
                        .filter(|o| o.min.x < hi.x && lo.x < o.max.x && o.min.z < hi.z && lo.z < o.max.z)
                        .fold(floor, |g, o| g.max(o.max.y));
                    let y = ground - b.min.y + 0.0005;
                    if y + b.max.y > top {
                        continue;
                    }
                    let p = Vec3::new(c.x, y, c.y);
                    this.push((Affine3A::from_translation(p) * r, Aabb { min: b.min + p, max: b.max + p }, q));
                }
            }
            if this.is_empty() {
                break;
            }
            rng.shuffle(&mut this);
            below.extend(this.iter().map(|c| c.1));
            out.extend(this.into_iter().map(|(pose, _, q)| (pose, q)));
            if out.len() >= most {
                break;
            }
        }
        out.truncate(most);
        out
    }

    fn sorted(&self, fill: &Fill, most: usize, rng: &mut Rng) -> Copies {
        let (cell, turn) = self.sorted_footprint(fill);
        let (Some((nx, px, x0)), Some((nz, pz, z0))) = (cells(fill.half.x, cell.x), cells(fill.half.y, cell.y)) else { return Vec::new() };
        let (back, either) = (rng.chance(0.5), rng.chance(0.4));
        let mut out = Vec::new();
        for i in 0..nx {
            for j in 0..nz {
                if rng.chance(0.1) {
                    continue;
                }
                let c = Vec2::new(x0 + px * i as f32, z0 + pz * j as f32);
                let half_turn = if either { rng.chance(0.5) } else { back };
                let yaw = turn + if half_turn { PI } else { 0.0 } + rng.range(&(-SORTED_TURN..SORTED_TURN));
                let (r, b, q) = self.pose(Quat::from_rotation_y(yaw), rng);
                out.push((Affine3A::from_translation(Vec3::new(c.x, 0.0005 - b.min.y, c.y)) * r, q));
            }
        }
        rng.shuffle(&mut out);
        out.truncate(most);
        out
    }
}

fn sorted_extents(scene: &Scene, object: &Object) -> [f32; 3] {
    let b =
        object.parts.iter().filter(|&&p| scene.instance(p).semantic != 0).map(|&p| scene.instance_bounds(p)).fold(Aabb::EMPTY, Aabb::union);
    let mut e = (b.max - b.min).to_array();
    e.sort_by(f32::total_cmp);
    e
}

fn instantiate_copies(scene: &mut Scene, m: &SceneModel, count: u32, model: usize, objects: &mut Vec<Object>) -> Vec<usize> {
    let mut copies = Vec::with_capacity(count as usize);
    for _ in 0..count {
        let parts = scene.instantiate(m.model, Affine3A::IDENTITY, m.obj_id, &m.name);
        let mut base = Vec::with_capacity(parts.len());
        for &p in &parts {
            let material = scene.material(scene.instance(p).material).clone();
            let own = scene.add_material(material.clone());
            let inst = scene.instance_mut(p);
            (inst.material, inst.visible) = (own, false);
            base.push(material);
        }
        copies.push(objects.len());
        objects.push(Object { model, parts, base });
    }
    copies
}

fn mounted_joints(m: &ModelEntry, mount: &Mount, rest: bool, rng: &mut Rng) -> Vec<f32> {
    let Some(l) = &m.links else { return Vec::new() };
    let mut q = if rest { vec![0.0; l.articulation.joints.len()] } else { l.articulation.sample(rng) };
    if !mount.joint_ranges.is_empty() {
        for (k, j) in l.articulation.joints.iter().enumerate() {
            if let Some(&(_, lo, hi)) = mount.joint_ranges.iter().find(|(name, ..)| j.name.ends_with(name)) {
                let f = if hi > lo { rng.range(&(lo..hi)) } else { lo };
                q[k] = j.limits.start + f * (j.limits.end - j.limits.start);
            }
        }
        q = l.articulation.resolve(&q);
    }
    q
}

pub struct RandomScene {
    models: Vec<ModelEntry>,
    objects: Vec<Object>,
    loaded: Checkpoint,
    stage: Box<dyn Stage>,
    pub assets: StageAssets,
    pub materials: ObjectMaterials,
    pub wear: WearRandomizer,
    pub at_rest: Range<u32>,
    pub sparse_probability: f32,
    pub far_view_probability: f32,
    pub composition: Composition,
    pub exposure: Option<f32>,
    pub foreground: ForegroundSettings,
    pub fill: FillSettings,
    pub mount: MountSettings,
    pool: Vec<InstanceId>,
    filled: Vec<Object>,
    mounted: Vec<Object>,
    pool_used: usize,
    beds: Vec<(InstanceId, MeshId)>,
    raised: Option<Support>,
    rest_boxes: Vec<Aabb>,
    pub cable: CableSettings,
    cables: CablePool,
    #[cfg(feature = "physics")]
    pub physics: Option<crate::physics::Physics>,
    support: usize,
    floating: Vec<usize>,
    pub light_in_view_probability: f32,
    bright: Vec<Vec3>,
}

impl RandomScene {
    pub fn new(scene: &mut Scene, objects: &[ObjectEntry], assets: impl AsRef<Path>) -> Result<Self> {
        let models = load_objects(scene, objects, assets.as_ref())?;
        Self::with_models(scene, models, assets)
    }

    pub fn with_models(scene: &mut Scene, models: Vec<SceneModel>, assets: impl AsRef<Path>) -> Result<Self> {
        let assets = assets.as_ref();
        #[cfg(feature = "physics")]
        let mut physics = crate::physics::Physics::new(Some(assets.join("collision_cache")));
        let mut entries = Vec::with_capacity(models.len());
        let mut objects = Vec::new();
        for m in models {
            if scene.model_parts(m.model).is_empty() {
                continue;
            }
            let loose = m.copies > 0 && m.mount.is_none_or(|mount| mount.loose);
            #[cfg(feature = "physics")]
            let first = objects.len();
            let copies = instantiate_copies(scene, &m, if loose { m.copies } else { 0 }, entries.len(), &mut objects);
            #[cfg(feature = "physics")]
            if let Some(hulls) = m.hulls.as_ref().filter(|_| loose) {
                let instances: Vec<Vec<InstanceId>> = objects[first..].iter().map(|o| o.parts.clone()).collect();
                physics.set_linked_hulls(&instances, hulls, m.links.as_deref())?;
            }
            let parts = scene.model_parts(m.model).len();
            let link_of = |i: usize| m.links.as_ref().map_or(0, |l| l.of_part[i]);
            let outlets = m.outlets.iter().filter_map(|o| (0..parts).find(|&i| link_of(i) == o.link).map(|i| (o.clone(), i))).collect();
            entries.push(ModelEntry {
                obj_id: m.obj_id,
                name: m.name,
                links: m.links,
                assembly: m.assembly,
                weight: m.weight,
                model: m.model,
                symmetry: m.symmetry,
                own_materials: m.own_materials,
                mount: m.mount,
                outlets,
                copies,
            });
        }
        for (entry, member) in entries.iter().flat_map(|e| e.assembly.iter().flat_map(move |a| a.members.iter().map(move |m| (e, m)))) {
            if !entries.iter().any(|e| e.obj_id == member.obj_id) {
                return Err(rrender::Error::InvalidInput(format!(
                    "{} (model {}) has a member of model {}, which is not in the scene",
                    entry.name, entry.obj_id, member.obj_id
                )));
            }
        }
        let loaded = scene.checkpoint();
        let mut stage_assets = StageAssets::open(assets);
        for role in entries.iter().filter_map(|m| m.mount.map(|mount| mount.role)) {
            if !stage_assets.mounts.contains(&role) {
                stage_assets.mounts.push(role);
            }
        }
        let stage = Table::build(scene, &mut stage_assets, &mut Rng::new(0))?;
        Ok(Self {
            models: entries,
            objects,
            loaded,
            stage,
            materials: ObjectMaterials::default(),
            wear: WearRandomizer { library: stage_assets.finishes.clone(), ..Default::default() },
            assets: stage_assets,
            at_rest: 10..41,
            sparse_probability: 0.1,
            far_view_probability: 0.1,
            composition: Composition::default(),
            exposure: None,
            foreground: ForegroundSettings::default(),
            fill: FillSettings::default(),
            mount: MountSettings::default(),
            pool: Vec::new(),
            filled: Vec::new(),
            mounted: Vec::new(),
            pool_used: 0,
            beds: Vec::new(),
            raised: None,
            rest_boxes: Vec::new(),
            cable: CableSettings::default(),
            cables: CablePool::default(),
            #[cfg(feature = "physics")]
            physics: Some(physics),
            support: 0,
            floating: Vec::new(),
            light_in_view_probability: 0.3,
            bright: Vec::new(),
        })
    }

    pub fn set_stage(&mut self, scene: &mut Scene, build: StageBuilder, rng: &mut Rng) -> Result<()> {
        self.floating.clear();
        for k in 0..self.objects.len() {
            self.set_visible(scene, k, false);
        }
        self.pool.clear();
        self.beds.clear();
        self.raised = None;
        self.filled.clear();
        self.mounted.clear();
        self.cables.clear();
        scene.truncate(self.loaded);
        self.assets.forget(self.loaded);
        self.stage = build(scene, &mut self.assets, rng)?;
        self.support = 0;
        Ok(())
    }

    pub fn stage(&self) -> &dyn Stage {
        self.stage.as_ref()
    }

    pub fn support(&self) -> &Support {
        self.raised.as_ref().unwrap_or(&self.stage.supports()[self.support])
    }

    pub fn randomize(&mut self, scene: &mut Scene, rng: &mut Rng) -> Result<()> {
        #[cfg(feature = "physics")]
        if self.physics.is_some() {
            self.randomize_with_drop(scene, rng)?.finish(scene);
            return self.lay_cables(scene, rng);
        }
        let active = self.vary(scene, rng)?;
        let support = self.support().clone();
        let parts: Vec<Vec<InstanceId>> = active.iter().map(|&k| self.objects[k].parts.clone()).collect();
        crate::random::scatter_on_ground(scene, &parts, (-support.half, support.half), 0.0, 200, rng);
        for &k in &active {
            let base = support.frame() * scene.instance(self.objects[k].parts[0]).transform;
            let q = self.sample_joints(k, rng);
            self.pose(scene, k, base, &q);
        }
        self.fill_stage(scene, None, rng)?;
        self.lay_cables(scene, rng)
    }

    #[cfg(feature = "physics")]
    pub fn randomize_with_drop(&mut self, scene: &mut Scene, rng: &mut Rng) -> Result<crate::physics::Drop> {
        let active = self.vary(scene, rng)?;
        let raise = self.fill_stage(scene, Some(&active), rng)?;
        if raise > 0.0 {
            let mut support = self.support().clone();
            (support.center.y, support.clearance) = (support.center.y + raise, support.clearance - raise);
            self.raised = Some(support);
        }
        let support = self.support().clone();
        let objects: Vec<crate::physics::DropObject> = active
            .iter()
            .map(|&k| {
                let links = self.models[self.objects[k].model].links.clone();
                let q = self.sample_joints(k, rng);
                crate::physics::DropObject { parts: self.objects[k].parts.clone(), links: links.map(|l| (l, q)) }
            })
            .collect();
        let physics = self.physics.as_mut().ok_or_else(|| rrender::Error::InvalidInput("physics is disabled".into()))?;
        let drop = physics.start_drop_linked(scene, &objects, &support, rng)?;
        drop.snapshot().apply(scene);
        Ok(drop)
    }

    fn sample_joints(&self, k: usize, rng: &mut Rng) -> Vec<f32> {
        self.models[self.objects[k].model].links.as_ref().map(|l| l.articulation.sample(rng)).unwrap_or_default()
    }

    fn pose(&self, scene: &mut Scene, k: usize, base: Affine3A, q: &[f32]) {
        let object = &self.objects[k];
        self.pose_parts(scene, object.model, &object.parts, base, q);
    }

    fn pose_parts(&self, scene: &mut Scene, model: usize, parts: &[InstanceId], base: Affine3A, q: &[f32]) {
        match &self.models[model].links {
            Some(links) => {
                let t = links.articulation.link_transforms(q);
                for (&p, &l) in parts.iter().zip(&links.of_part) {
                    scene.instance_mut(p).transform = base * t[l];
                }
            }
            None => {
                for &p in parts {
                    scene.instance_mut(p).transform = base;
                }
            }
        }
    }

    fn vary_materials(
        &mut self,
        scene: &mut Scene,
        model: usize,
        parts: &[InstanceId],
        base: &[rrender_model::Material],
        rng: &mut Rng,
    ) -> Result<()> {
        if self.models[model].own_materials {
            for (&p, base) in parts.iter().zip(base) {
                let m = scene.instance(p).material;
                self.wear.apply_over(scene, m, base, rng)?;
            }
            return Ok(());
        }
        self.materials.apply(scene, parts, rng);
        for &p in parts {
            let m = scene.instance(p).material;
            self.wear.apply(scene, m, rng)?;
        }
        Ok(())
    }

    fn clear_fills(&mut self, scene: &mut Scene) {
        for object in std::mem::take(&mut self.filled).into_iter().chain(std::mem::take(&mut self.mounted)) {
            for p in object.parts {
                scene.instance_mut(p).visible = false;
            }
        }
        for &(bed, _) in &self.beds {
            scene.instance_mut(bed).visible = false;
        }
    }

    fn pool_copy(&mut self, scene: &mut Scene, model: usize, used: &mut usize) -> Object {
        let entry = &self.models[model];
        let model_parts = scene.model_parts(entry.model).to_vec();
        let mut parts = Vec::with_capacity(model_parts.len());
        let mut base = Vec::with_capacity(model_parts.len());
        for part in &model_parts {
            if *used == self.pool.len() {
                let own = scene.add_material(scene.material(part.material).clone());
                self.pool.push(scene.add_instance(part.mesh, own, Affine3A::IDENTITY));
            }
            let p = self.pool[*used];
            *used += 1;
            let inst = scene.instance_mut(p);
            let semantic = if part.dressing { 0 } else { entry.obj_id };
            (inst.mesh, inst.local, inst.semantic, inst.visible) = (part.mesh, part.local, semantic, true);
            inst.name.clone_from(&entry.name);
            let own = inst.material;
            let m = scene.material(part.material).clone();
            *scene.material_mut(own) = m.clone();
            base.push(m);
            parts.push(p);
        }
        Object { model, parts, base }
    }

    fn fill_stage(&mut self, scene: &mut Scene, dropped: Option<&[usize]>, rng: &mut Rng) -> Result<f32> {
        self.clear_fills(scene);
        self.cables.begin();
        let (mut used, mut beds) = (0, 0);
        self.fill_mounts(scene, &mut used, rng)?;
        let mut left = self.fill.budget as usize;
        let mut raise = 0.0;
        let own = self.stage.fills().iter().find(|f| f.support == Some(self.support) && f.packing == Packing::Poured).copied();
        if let (Some(dropped), Some(fill)) = (dropped, own)
            && rng.chance(self.fill.full_support_probability)
        {
            let prefer: Vec<usize> = dropped.iter().map(|&k| self.objects[k].model).collect();
            if let Some(laid) = self.lay_out_fill(
                scene,
                &fill,
                &FillRequest { per_fill: left, budget: left, fullness: Some(Fullness::Full { flat: true }), prefer: &prefer },
                rng,
            ) {
                raise = (fill.pose.transform_point3(Vec3::Y * laid.top).y - self.support().center.y).max(0.0);
                left -= self.place(scene, &fill, laid, &mut used, &mut beds, rng)?;
            }
        }
        let center = self.support().center;
        let mut fills: Vec<Fill> = self.stage.fills().iter().filter(|f| f.support != Some(self.support)).copied().collect();
        fills.sort_by(|a, b| {
            center.distance_squared(a.pose.translation.into()).total_cmp(&center.distance_squared(b.pose.translation.into()))
        });
        for fill in &fills {
            if left == 0 {
                break;
            }
            let request = FillRequest { per_fill: self.fill.per_fill as usize, budget: left, fullness: None, prefer: &[] };
            let Some(laid) = self.lay_out_fill(scene, fill, &request, rng) else { continue };
            left -= self.place(scene, fill, laid, &mut used, &mut beds, rng)?;
        }
        self.pool_used = used;
        self.cables.end(scene)?;
        Ok(raise)
    }

    fn place(&mut self, scene: &mut Scene, fill: &Fill, laid: Laid, used: &mut usize, beds: &mut usize, rng: &mut Rng) -> Result<usize> {
        let annotated = laid.copies.len() * self.annotations(laid.model);
        for (local, q) in laid.copies {
            let object = self.pool_copy(scene, laid.model, used);
            self.pose_parts(scene, laid.model, &object.parts, fill.pose * local, &q);
            self.vary_materials(scene, laid.model, &object.parts, &object.base, rng)?;
            self.filled.push(object);
        }
        if laid.bed > 0.001 {
            let part = scene.model_parts(self.models[laid.model].model)[0];
            let material = Material::diffuse(scene.material(part.material).base_color * 0.3);
            let mesh = Mesh::cuboid(Vec3::new(2.0 * fill.half.x, laid.bed, 2.0 * fill.half.y));
            if *beds == self.beds.len() {
                let (mesh, material) = (scene.add_mesh(mesh)?, scene.add_material(material));
                self.beds.push((scene.add_instance(mesh, material, Affine3A::IDENTITY), mesh));
            } else {
                let (instance, id) = self.beds[*beds];
                scene.replace_mesh(id, mesh)?;
                let m = scene.instance(instance).material;
                *scene.material_mut(m) = material;
            }
            let instance = scene.instance_mut(self.beds[*beds].0);
            (instance.transform, instance.visible) = (fill.pose * Affine3A::from_translation(Vec3::Y * (0.5 * laid.bed)), true);
            *beds += 1;
        }
        Ok(annotated)
    }

    fn fill_mounts(&mut self, scene: &mut Scene, used: &mut usize, rng: &mut Rng) -> Result<()> {
        let center = self.stage.focus().unwrap_or(self.support().center);
        let mut mounts: Vec<Mount> = self.stage.mounts().to_vec();
        let rank = |m: &Mount| match m.support {
            Some(k) if k == self.support => 0,
            Some(_) => 1,
            None => 2,
        };
        mounts.sort_by(|a, b| {
            let d = |m: &Mount| center.distance_squared(m.pose.translation.into());
            rank(a).cmp(&rank(b)).then(d(a).total_cmp(&d(b)))
        });
        let mut left = self.mount.budget as usize;
        for mount in &mounts {
            let carries = mount.support.is_some() || mount.role.load_bearing();
            let resting = |k: usize| {
                matches!(mount.role, Role::Scanned { .. })
                    && self.models[k].copies.iter().any(|&o| scene.instance(self.objects[o].parts[0]).visible)
            };
            let roles = [Some(mount.role), mount.fallback];
            let Some((model, (pose, q, dressed))) = roles.iter().flatten().find_map(|&role| {
                let mut models: Vec<usize> = (0..self.models.len())
                    .filter(|&k| self.models[k].mount.is_some_and(|m| m.role == role) && !resting(k))
                    .filter(|&k| carries || self.annotations(k) <= left)
                    .collect();
                rng.shuffle(&mut models);
                models.iter().find_map(|&k| self.stand(scene, k, mount, rng).map(|stood| (k, stood)))
            }) else {
                continue;
            };
            if !carries {
                left = left.saturating_sub(self.annotations(model));
            }
            let object = self.pool_copy(scene, model, used);
            self.pose_parts(scene, model, &object.parts, pose, &q);
            self.vary_materials(scene, model, &object.parts, &object.base, rng)?;
            self.dress_mounted(scene, model, &object.parts, dressed, mount, rng)?;
            self.mounted.push(object);
        }
        Ok(())
    }

    fn dress_mounted(
        &mut self,
        scene: &mut Scene,
        model: usize,
        parts: &[InstanceId],
        dressed: bool,
        mount: &Mount,
        rng: &mut Rng,
    ) -> Result<()> {
        let entry = &self.models[model];
        let anew = self.laid_anew(scene, model);
        for (i, (&p, part)) in parts.iter().zip(scene.model_parts(entry.model).to_vec()).enumerate() {
            if part.dressing && (anew[i] || !dressed) {
                scene.instance_mut(p).visible = false;
            }
        }
        let exits: Vec<(CableExit, rrender_industrial::cabling::Cable)> =
            entry.outlets.iter().map(|(o, i)| (o.exit.placed(scene.instance(parts[*i]).transform), o.cable.clone())).collect();
        if exits.is_empty() {
            return Ok(());
        }
        let _t = rrender::timing::span("scene.cables");
        let none = Cabling::default();
        let cabling = self.stage.cabling().unwrap_or(&none);
        let mut part = rrender_industrial::Part::new("dressing", "Installed cables");
        let focus = self.stage.focus().unwrap_or(self.support().center);
        crate::cables::lay_mounted(&mut part, &exits, mount, cabling, self.cable.reach, focus, rng);
        self.cables.add(scene, &part)
    }

    fn laid_anew(&self, scene: &Scene, k: usize) -> Vec<bool> {
        let mut anew = vec![false; scene.model_parts(self.models[k].model).len()];
        for i in self.models[k].outlets.iter().flat_map(|(o, _)| &o.pieces) {
            if let Some(a) = anew.get_mut(*i) {
                *a = true;
            }
        }
        anew
    }

    pub fn lay_cables(&mut self, scene: &mut Scene, rng: &mut Rng) -> Result<()> {
        let _t = rrender::timing::span("scene.cables");
        self.rest_boxes = self
            .objects
            .iter()
            .filter(|o| scene.instance(o.parts[0]).visible)
            .map(|o| {
                o.parts.iter().filter(|&&p| scene.instance(p).semantic != 0).map(|&p| scene.world_bounds(p)).fold(Aabb::EMPTY, Aabb::union)
            })
            .collect();
        let support = self.support().clone();
        let floor = match self.stage.cabling() {
            Some(c) => c.floor,
            None if support.center.y > 0.2 => 0.0,
            None => support.center.y,
        };
        let mut part = rrender_industrial::Part::new("dressing", "Loose cables");
        let mut mates: Vec<(usize, Affine3A)> = Vec::new();
        let mut carrying = 0;
        for object in &self.objects {
            let entry = &self.models[object.model];
            if carrying >= self.cable.most || entry.assembly.is_some() || !scene.instance(object.parts[0]).visible {
                continue;
            }
            let outlets: Vec<&(Outlet, usize)> = entry.outlets.iter().filter(|(o, _)| o.pieces.is_empty() && o.carried > 0.0).collect();
            let chance = outlets.iter().map(|(o, _)| o.carried).fold(0.0, f32::max) * self.cable.loose;
            if outlets.is_empty() || !rng.chance(chance) {
                continue;
            }
            carrying += 1;
            let u = rng.f32();
            for (o, i) in outlets {
                let exit = o.exit.placed(scene.instance(object.parts[*i]).transform);
                let length = crate::cables::log_length(&o.length, u + rng.range(&(-0.05..0.05)));
                let mate = o.mate.filter(|_| rng.chance(self.cable.mate)).and_then(|kind| self.mate(scene, kind));
                let lift = mate.map_or(0.0, |(_, own, radius)| (radius - 0.5 * own.diameter).max(0.0));
                let path = crate::cables::lay_loose(&mut part, exit, o, length, &support, floor, lift, rng);
                if let Some((m, own, _)) = mate.filter(|_| path.len() > 1) {
                    let tip = CableExit::at_end(&path, Vec3::Y, own.diameter);
                    mates.push((m, tip.mate(&own, rng.range(&(0.0..TAU)))));
                }
            }
        }
        let mut used = self.pool_used;
        for (m, pose) in mates {
            let object = self.pool_copy(scene, m, &mut used);
            let q = self.models[m].links.as_ref().map_or_else(Vec::new, |l| vec![0.0; l.articulation.joints.len()]);
            self.pose_parts(scene, m, &object.parts, pose, &q);
            self.vary_materials(scene, m, &object.parts, &object.base, rng)?;
            self.filled.push(object);
        }
        self.pool_used = used;
        self.cables.add(scene, &part)?;
        rrender::timing::count("scene.cables", self.cables.triangles() as u64);
        self.cables.end(scene)
    }

    fn mate(&self, scene: &Scene, kind: &str) -> Option<(usize, CableExit, f32)> {
        let prefix = format!("{kind} (");
        let k = self.models.iter().position(|m| m.loose() && m.assembly.is_none() && m.name.starts_with(&prefix))?;
        let (o, _) = self.models[k].outlets.first()?;
        let b = scene.model_bounds(self.models[k].model);
        Some((k, o.exit, 0.5 * (b.max - b.min).min_element()))
    }

    fn stand(&self, scene: &Scene, k: usize, mount: &Mount, rng: &mut Rng) -> Option<(Affine3A, Vec<f32>, bool)> {
        let m = &self.models[k];
        let up = Affine3A::from_quat(m.mount?.upright);
        let link_of = |i: usize| m.links.as_ref().map_or(0, |l| l.of_part[i]);
        let parts = scene.model_parts(m.model);
        let anew = self.laid_anew(scene, k);
        let root = parts
            .iter()
            .enumerate()
            .filter(|&(i, p)| link_of(i) == 0 && !p.dressing)
            .fold(Aabb::EMPTY, |b, (_, p)| b.union(p.bounds(scene, Affine3A::IDENTITY)));
        let (lo, hi) = (Vec3::new(-mount.half.x, 0.0, -mount.half.y), Vec3::new(mount.half.x, mount.height, mount.half.y));
        let rest = matches!(mount.role, Role::Fitted(_));
        for _ in 0..self.mount.tries.max(1) {
            let q = mounted_joints(m, mount, rest, rng);
            let t = m.links.as_ref().map(|l| l.articulation.link_transforms(&q));
            let turn = Affine3A::from_rotation_y(mount.yaw.unwrap_or_else(|| rng.f32() * TAU));
            let r = turn * up;
            let base = root.transform(&r);
            let local = if mount.role.at_origin() { r } else { resting_on_origin(base) * r };
            let bounds = |dressing: bool| {
                parts.iter().enumerate().filter(|&(i, p)| p.dressing == dressing && !anew[i]).fold(Aabb::EMPTY, |b, (i, p)| {
                    let link = t.as_ref().map_or(Affine3A::IDENTITY, |t| t[link_of(i)]);
                    b.union(p.bounds(scene, local * link))
                })
            };
            let posed = bounds(false);
            let slack = if mount.role.at_origin() { 0.003 } else { 1e-4 };
            let inside = |b: Aabb| b.is_empty() || (b.min.cmpge(lo - slack).all() && b.max.cmple(hi + slack).all());
            if inside(posed) {
                let foot = root.transform(&local);
                let raised = mount.pose.translation.y > 0.02;
                let floored = parts.iter().enumerate().filter(|&(i, p)| p.dressing && !anew[i]).any(|(i, p)| {
                    let link = t.as_ref().map_or(Affine3A::IDENTITY, |t| t[link_of(i)]);
                    let b = p.bounds(scene, local * link);
                    let outside = b.min.x < foot.min.x - 0.01
                        || b.max.x > foot.max.x + 0.01
                        || b.min.z < foot.min.z - 0.01
                        || b.max.z > foot.max.z + 0.01;
                    b.min.y < -0.005 || (outside && b.min.y < 0.02)
                });
                let dressed = inside(bounds(true)) && !(raised && floored);
                return Some((mount.pose * Affine3A::from_translation(Vec3::Y * 0.0005) * local, q, dressed));
            }
        }
        None
    }

    fn annotations(&self, k: usize) -> usize {
        1 + self.models[k].assembly.as_ref().map_or(0, |a| a.members.len())
    }

    fn lay_out_fill(&self, scene: &Scene, fill: &Fill, request: &FillRequest, rng: &mut Rng) -> Option<Laid> {
        let &FillRequest { per_fill, budget, fullness, prefer } = request;
        let top = fill.height.min(fill.clearance - 0.005);
        let assembly = fill.packing == Packing::Shelf && rng.chance(self.fill.assembly_probability);
        let mut fits: Vec<(Lying, usize, usize)> = self
            .models
            .iter()
            .enumerate()
            .filter(|(_, m)| m.loose() && if assembly { m.assembly.is_some() } else { m.assembly.is_none() && m.copies.len() > 1 })
            .filter(|&(k, _)| self.annotations(k) <= budget)
            .filter_map(|(k, _)| {
                let lying = self.lying(scene, k, rng);
                let n = lying.per_layer(fill);
                (lying.height <= top && (1..=per_fill).contains(&n)).then_some((lying, k, n))
            })
            .collect();
        if !assembly && fits.iter().any(|f| f.2 >= 3) {
            fits.retain(|f| f.2 >= 3);
        }
        if fits.iter().any(|f| prefer.contains(&f.1)) {
            fits.retain(|f| prefer.contains(&f.1));
        }
        if fits.is_empty() {
            return None;
        }
        let (lying, model, per_layer) = fits.swap_remove(rng.below(fits.len()));
        let most = per_fill.min(budget / self.annotations(model));
        let fullness = fullness.unwrap_or_else(|| {
            let r = rng.f32();
            if r < self.fill.full_probability {
                Fullness::Full { flat: false }
            } else if r < self.fill.full_probability + self.fill.sparse_probability {
                Fullness::Sparse
            } else {
                Fullness::Partial
            }
        });
        let (copies, bed) = match (fill.packing, fullness) {
            (Packing::Sorted | Packing::Shelf, _) => (lying.sorted(fill, most, rng), 0.0),
            (_, Fullness::Sparse) => {
                (lying.poured(fill, &Pour { floor: 0.0, top, layers: 1, tilt: self.fill.tilt, top_layer_gaps: 0.4, most }, rng), 0.0)
            }
            (_, Fullness::Full { flat }) if most >= per_layer => {
                let tilt = if flat { 0.0 } else { self.fill.tilt };
                let thickness = lying.height + 2.0 * lying.radius() * tilt.sin();
                let bed = (top - (most / per_layer) as f32 * thickness).max(0.0);
                (lying.poured(fill, &Pour { floor: bed, top, layers: u32::MAX, tilt, top_layer_gaps: 0.0, most }, rng), bed)
            }
            (_, Fullness::Full { flat: true }) => return None,
            _ => {
                let layers = rng.count(&(1..self.fill.layers + 1));
                (lying.poured(fill, &Pour { floor: 0.0, top, layers, tilt: self.fill.tilt, top_layer_gaps: 0.4, most }, rng), 0.0)
            }
        };
        let top = copies.iter().map(|(pose, _)| lying.bounds.transform(pose).max.y).fold(bed, f32::max);
        (!copies.is_empty()).then_some(Laid { model, copies, bed, top })
    }

    fn lying(&self, scene: &Scene, k: usize, rng: &mut Rng) -> Lying {
        let m = &self.models[k];
        let joints: Vec<Vec<f32>> = match &m.links {
            Some(links) => (0..6).map(|_| links.articulation.sample(rng)).collect(),
            None => vec![Vec::new()],
        };
        let mut bounds = Aabb::EMPTY;
        for q in &joints {
            let t = m.links.as_ref().map(|l| l.articulation.link_transforms(q));
            for (i, p) in scene.model_parts(m.model).iter().enumerate().filter(|(_, p)| !p.dressing) {
                let link = match (&m.links, &t) {
                    (Some(l), Some(t)) => t[l.of_part[i]],
                    _ => Affine3A::IDENTITY,
                };
                bounds = bounds.union(p.bounds(scene, link));
            }
        }
        Lying::new(bounds, m.assembly.is_some(), joints)
    }

    fn vary(&mut self, scene: &mut Scene, rng: &mut Rng) -> Result<Vec<usize>> {
        self.clear_foreground(scene);
        (self.raised, self.rest_boxes) = (None, Vec::new());
        self.exposure = self.stage.randomize(scene, &mut self.assets, rng)?.exposure;
        self.bright = scene
            .lights()
            .iter()
            .filter_map(|l| match *l {
                rrender::Light::Point { position, .. } | rrender::Light::Spot { position, .. } => Some(position),
                rrender::Light::Directional { .. } => None,
            })
            .chain(self.stage.bright_spots().iter().copied())
            .collect();
        let areas: Vec<f32> = self.stage.supports().iter().map(Support::area).collect();
        let mut pick = rng.f32() * areas.iter().sum::<f32>();
        self.support = areas
            .iter()
            .position(|&a| {
                pick -= a;
                pick < 0.0
            })
            .unwrap_or(areas.len().saturating_sub(1));
        let objects = std::mem::take(&mut self.objects);
        let varied = objects.iter().try_for_each(|o| self.vary_materials(scene, o.model, &o.parts, &o.base, rng));
        self.objects = objects;
        varied?;
        Ok(self.choose_resting_objects(scene, rng))
    }

    fn choose_resting_objects(&self, scene: &mut Scene, rng: &mut Rng) -> Vec<usize> {
        let sparse = rng.chance(self.sparse_probability);
        let at_rest = if sparse { 1..4 } else { self.at_rest.clone() };
        let chosen = if self.models.iter().all(|m| m.copies.len() <= 1) {
            self.draw_distinct_objects(scene, &at_rest, rng)
        } else {
            self.draw_copies_of_kinds(scene, &at_rest, sparse, rng)
        };
        for k in 0..self.objects.len() {
            if !chosen.contains(&k) {
                self.set_visible(scene, k, false);
            }
        }
        chosen
    }

    fn fits_support(&self, scene: &Scene, object: &Object) -> bool {
        let support = self.support();
        let e = sorted_extents(scene, object);
        e[0] + 0.01 <= support.clearance && e[1] <= 2.0 * support.half.min_element()
    }

    fn draw_distinct_objects(&self, scene: &Scene, at_rest: &Range<u32>, rng: &mut Rng) -> Vec<usize> {
        let fit = (self.support().area() / 0.015).ceil().max(1.0) as usize;
        let n = (rng.count(at_rest) as usize).min(fit).min(self.objects.len());
        let mut order: Vec<usize> = (0..self.objects.len()).collect();
        rng.shuffle(&mut order);
        order.sort_by_key(|&k| !self.fits_support(scene, &self.objects[k]));
        order.truncate(n);
        order
    }

    fn draw_copies_of_kinds(&self, scene: &Scene, at_rest: &Range<u32>, sparse: bool, rng: &mut Rng) -> Vec<usize> {
        let mut models: Vec<usize> = (0..self.models.len()).filter(|&m| self.models[m].loose()).collect();
        if self.models.iter().all(|m| m.weight == 1.0) {
            rng.shuffle(&mut models);
        } else {
            let keys: Vec<f32> = self.models.iter().map(|m| rng.f32().powf(1.0 / m.weight.max(1e-3))).collect();
            models.sort_by(|&a, &b| keys[b].total_cmp(&keys[a]));
        }
        models.sort_by_key(|&m| !self.fits_support(scene, &self.objects[self.models[m].copies[0]]));
        let kinds = if sparse || rng.chance(self.composition.single_model_probability) {
            1
        } else {
            let r = &self.composition.models;
            (rng.log_range(&(r.start.max(1) as f32..r.end.max(r.start + 1) as f32)) as usize).max(1)
        }
        .min(models.len());
        models.truncate(kinds);
        let footprint = models
            .iter()
            .map(|&m| {
                let e = sorted_extents(scene, &self.objects[self.models[m].copies[0]]);
                e[1] * e[2]
            })
            .sum::<f32>()
            / kinds as f32;
        let fit = (2.0 * self.support().area() / footprint.max(1e-4)).ceil() as usize;
        let n = (rng.count(at_rest) as usize).min(fit).max(1);
        let weights: Vec<f32> = (0..kinds).map(|_| -(1.0 - rng.f32()).ln()).collect();
        let total: f32 = weights.iter().sum();
        let mut chosen = Vec::with_capacity(n);
        for (k, &m) in models.iter().enumerate() {
            let share = ((weights[k] / total * n as f32).round() as usize).max(1);
            let copies = &self.models[m].copies;
            chosen.extend(copies.iter().take(share.min(copies.len())));
        }
        chosen
    }

    fn set_visible(&self, scene: &mut Scene, object: usize, visible: bool) {
        for &p in &self.objects[object].parts {
            scene.instance_mut(p).visible = visible;
        }
    }

    pub fn sample_camera(&self, intrinsics: &Camera, rng: &mut Rng) -> Option<Camera> {
        let inside = |c: &Camera| {
            let p = c.position();
            self.rest_boxes.iter().any(|b| (b.min - Vec3::splat(0.03)).cmple(p).all() && p.cmple(b.max + Vec3::splat(0.03)).all())
        };
        let raised = self.support();
        let floor = &self.stage.supports()[self.support];
        (0..16)
            .filter_map(|_| self.sample_camera_once(raised, intrinsics, rng))
            .find(|c| !inside(c))
            .or_else(|| (0..16).filter_map(|_| self.sample_camera_once(floor, intrinsics, rng)).find(|c| !inside(c)))
    }

    fn sample_camera_once(&self, support: &Support, intrinsics: &Camera, rng: &mut Rng) -> Option<Camera> {
        let space = self.stage.camera_space();
        let sights = self.stage.sights();
        let mut pick = if sights.is_empty() { 1.0 } else { rng.f32() };
        for sight in sights {
            pick -= sight.share;
            if pick < 0.0 {
                if let Some(camera) = crate::stage::sample_sight(sight, space, intrinsics, rng) {
                    return Some(camera);
                }
                break;
            }
        }
        if !self.bright.is_empty() && rng.chance(self.light_in_view_probability) {
            let mut bright = self.bright.clone();
            rng.shuffle(&mut bright);
            let toward = bright.iter().take(6).find_map(|&b| crate::stage::sample_view_toward(support, space, intrinsics, b, rng));
            if toward.is_some() {
                return toward;
            }
        }
        if rng.chance(self.far_view_probability) {
            let mut far = support.clone();
            far.views.distance = 1.5..2.4;
            if let Some(camera) = crate::stage::sample_view(&far, space, intrinsics, rng) {
                return Some(camera);
            }
        }
        crate::stage::sample_view(support, space, intrinsics, rng)
    }

    pub fn randomize_view(&mut self, scene: &mut Scene, camera: &Camera, rng: &mut Rng) {
        self.clear_foreground(scene);
        if rng.chance(self.foreground.probability) {
            self.float_objects(scene, camera, rng);
        }
    }

    pub fn float_objects(&mut self, scene: &mut Scene, camera: &Camera, rng: &mut Rng) {
        self.clear_foreground(scene);
        let world_box = |scene: &Scene, p: InstanceId| scene.world_bounds(p);
        let support = self.support().clone();
        let mut obstacles: Vec<Aabb> = self
            .objects
            .iter()
            .chain(&self.filled)
            .chain(&self.mounted)
            .flat_map(|o| &o.parts)
            .filter(|&&p| scene.instance(p).visible)
            .map(|&p| world_box(scene, p))
            .collect();
        obstacles.extend(support.obstacles.iter().map(|&(pose, half)| Aabb { min: -half, max: half }.transform(&pose)));
        obstacles.extend(self.stage.camera_space().blockers.iter().copied());
        let mut placed: Vec<(Vec2, f32, f32)> = Vec::new();
        let mut free: Vec<usize> = (0..self.objects.len()).filter(|&k| !scene.instance(self.objects[k].parts[0]).visible).collect();
        rng.shuffle(&mut free);
        for &k in free.iter().take(rng.count(&self.foreground.objects) as usize) {
            let radius = crate::stage::parts_radius(scene, &self.objects[k].parts);
            let target = (!placed.is_empty() && rng.chance(self.foreground.overlap)).then(|| placed[rng.below(placed.len())]);
            let Some((p, pixel, d)) = (0..30).find_map(|_| self.floating_spot(camera, &support, target, radius, &obstacles, rng)) else {
                continue;
            };
            let q = self.sample_joints(k, rng);
            self.pose(scene, k, Affine3A::from_rotation_translation(rng.rotation(), p), &q);
            self.set_visible(scene, k, true);
            placed.push((pixel, d, radius));
            self.floating.push(k);
        }
    }

    fn floating_spot(
        &self,
        camera: &Camera,
        support: &Support,
        target: Option<(Vec2, f32, f32)>,
        radius: f32,
        obstacles: &[Aabb],
        rng: &mut Rng,
    ) -> Option<(Vec3, Vec2, f32)> {
        let (w, h) = (camera.width as f32, camera.height as f32);
        let pixel = match target {
            Some((center, d, r)) => {
                let footprint = 0.8 * r * camera.fy / d;
                let a = rng.f32() * TAU;
                center + Vec2::new(a.cos(), a.sin()) * footprint * rng.f32().sqrt()
            }
            None => Vec2::new(rng.range(&(0.15..0.85)) * w, rng.range(&(0.15..0.85)) * h),
        };
        let pixel = pixel.clamp(Vec2::new(0.05 * w, 0.05 * h), Vec2::new(0.95 * w, 0.95 * h));
        let (eye, dir) = (camera.position(), camera.pixel_ray(pixel));
        let ground = support.center.y;
        let to_support = if dir.y < -1e-3 { ((eye.y - ground) / -dir.y).min(3.0) } else { 2.0 };
        let d = rng.range(&self.foreground.depth) * to_support;
        let p = eye + dir * d;
        let small = 2.0 * radius * camera.fy / d <= self.foreground.max_size * h;
        let clear = obstacles.iter().all(|b| p.clamp(b.min, b.max).distance(p) > radius);
        (d - radius > 0.08 && small && p.y - radius > ground + self.foreground.lift && clear).then_some((p, pixel, d))
    }

    pub fn clear_foreground(&mut self, scene: &mut Scene) {
        for k in std::mem::take(&mut self.floating) {
            self.set_visible(scene, k, false);
        }
    }

    pub fn cable_triangles(&self) -> usize {
        self.cables.triangles()
    }

    pub fn fill_copies(&self) -> usize {
        self.filled.len()
    }

    pub fn mounted(&self) -> impl Iterator<Item = &str> {
        self.mounted.iter().map(|o| self.models[o.model].name.as_str())
    }

    pub fn bop_objects(&self, scene: &Scene) -> Vec<crate::bop::BopObject> {
        let mut objects = Vec::new();
        for o in self.objects.iter().chain(&self.filled).chain(&self.mounted).filter(|o| scene.instance(o.parts[0]).visible) {
            let model = &self.models[o.model];
            let posed = model.links.as_ref().map(|links| {
                let transforms: Vec<Affine3A> = o.parts.iter().map(|&p| scene.instance(p).transform).collect();
                let q = links.joint_values(&transforms);
                (links, links.articulation.link_transforms(&q), q)
            });
            let joints: Vec<(String, f32)> = posed.as_ref().map_or_else(Vec::new, |(links, _, q)| {
                let unit = |j: &rrender_model::articulation::Joint| {
                    if j.kind == rrender_model::articulation::JointKind::Prismatic { 1000.0 } else { 1.0 }
                };
                links.articulation.joints.iter().zip(q).map(|(j, q)| (j.name.clone(), q * unit(j))).collect()
            });
            let from_link = |part: usize, link: usize| match &posed {
                Some((links, at, _)) if links.of_part[part] != link => at[links.of_part[part]].inverse() * at[link],
                _ => Affine3A::IDENTITY,
            };
            let instances = crate::bop::BopObject::object_instances(scene, model.model, &o.parts);
            let first = instances.first().and_then(|i| o.parts.iter().position(|p| p == i)).unwrap_or(0);
            let whole = objects.len();
            objects.push(crate::bop::BopObject {
                obj_id: model.obj_id,
                instances,
                joints: joints.clone(),
                frame: from_link(first, 0),
                part_of: None,
            });
            for m in model.assembly.iter().flat_map(|a| &a.members) {
                objects.push(crate::bop::BopObject {
                    obj_id: m.obj_id,
                    instances: m.parts.iter().map(|&p| o.parts[p]).collect(),
                    joints: m.joints.iter().map(|(name, k)| (name.clone(), joints[*k].1)).collect(),
                    frame: from_link(m.parts[0], m.link) * m.at,
                    part_of: Some((whole, m.index)),
                });
            }
        }
        objects
    }

    fn entry(&self, obj_id: u32) -> Option<&ModelEntry> {
        self.models.iter().find(|m| m.obj_id == obj_id)
    }

    pub fn name(&self, obj_id: u32) -> Option<&str> {
        self.entry(obj_id).map(|m| m.name.as_str())
    }

    pub fn assembly(&self, obj_id: u32) -> Option<&Arc<crate::bop::Assembly>> {
        self.entry(obj_id).and_then(|m| m.assembly.as_ref())
    }

    pub fn links(&self, obj_id: u32) -> Option<&Arc<Links>> {
        self.entry(obj_id).and_then(|m| m.links.as_ref())
    }

    pub fn bop_models<'a>(&self, scene: &'a Scene) -> Vec<(u32, &'a [rrender::scene::ModelPart])> {
        self.models.iter().map(|m| (m.obj_id, scene.model_parts(m.model))).collect()
    }

    pub fn symmetry(&self, obj_id: u32) -> Option<&rrender_model::Symmetry> {
        self.entry(obj_id).map(|m| &m.symmetry)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fill(half: Vec2, height: f32, packing: Packing) -> Fill {
        Fill { pose: Affine3A::IDENTITY, half, height, clearance: f32::INFINITY, support: None, packing }
    }

    fn part(size: Vec3) -> Lying {
        let min = Vec3::new(0.01, -0.02, 0.005);
        Lying::new(Aabb { min, max: min + size }, false, vec![Vec::new()])
    }

    #[test]
    fn poured_copies_lie_inside_the_fill_without_intersecting() {
        let settings = FillSettings::default();
        let mut rng = Rng::new(3);
        for (size, half) in [
            (Vec3::new(0.012, 0.03, 0.006), Vec2::new(0.1, 0.07)),
            (Vec3::new(0.05, 0.02, 0.05), Vec2::new(0.18, 0.12)),
            (Vec3::new(0.004, 0.04, 0.004), Vec2::new(0.05, 0.08)),
        ] {
            let lying = part(size);
            assert!(lying.height <= size.min_element() + 1e-6, "lies on its largest face");
            let f = fill(half, 0.08, Packing::Poured);
            let pour = Pour { floor: 0.0, top: f.height, layers: settings.layers, tilt: settings.tilt, top_layer_gaps: 0.4, most: 200 };
            let copies = lying.poured(&f, &pour, &mut rng);
            assert!(copies.len() > lying.per_layer(&f), "{size}: {} copies, not layered", copies.len());
            let boxes: Vec<Aabb> = copies.iter().map(|(pose, _)| lying.bounds.transform(pose)).collect();
            let r = lying.radius();
            for (k, b) in boxes.iter().enumerate() {
                let reach = Vec3::new(half.x, f.height, half.y) + Vec3::splat(1e-4);
                assert!(b.min.y >= 0.0 && b.min.cmpge(-reach).all() && b.max.cmple(reach).all(), "{size}: copy {k} outside: {b:?}");
                for (j, o) in boxes.iter().enumerate().take(k) {
                    let overlap = (0..3).all(|a| b.min[a] < o.max[a] && o.min[a] < b.max[a]);
                    let (p, q) = (copies[k].0.translation, copies[j].0.translation);
                    let apart = Vec2::new(p.x - q.x, p.z - q.z).length() >= 2.0 * r - 1e-4;
                    assert!(!overlap || apart, "{size}: copies {j} and {k} intersect");
                }
            }
        }
    }

    #[test]
    fn sorted_copies_lie_in_rows_along_the_fill() {
        let mut rng = Rng::new(5);
        let lying = part(Vec3::new(0.06, 0.012, 0.015));
        let f = fill(Vec2::new(0.15, 0.1), 0.03, Packing::Sorted);
        let copies = lying.sorted(&f, 100, &mut rng);
        assert!(copies.len() >= 8, "{} copies", copies.len());
        let boxes: Vec<Aabb> = copies.iter().map(|(pose, _)| lying.bounds.transform(pose)).collect();
        for (k, b) in boxes.iter().enumerate() {
            assert!(b.min.y >= 0.0 && b.max.y <= 0.0125 + 1e-3, "one layer: {b:?}");
            assert!(b.max.x - b.min.x > b.max.z - b.min.z, "turned across: {b:?}");
            assert!(b.min.x >= -0.15 && b.max.x <= 0.15 && b.min.z >= -0.1 && b.max.z <= 0.1, "outside: {b:?}");
            for o in &boxes[..k] {
                assert!(b.max.x <= o.min.x || o.max.x <= b.min.x || b.max.z <= o.min.z || o.max.z <= b.min.z, "overlap");
            }
        }
    }
}
