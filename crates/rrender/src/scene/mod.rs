mod camera;
mod light;

pub use camera::{Camera, Distortion};
pub use light::{Environment, HdrImage, Light};

use glam::Affine3A;
use rrender_model::{Aabb, Material, Mesh, Model, Texture, TextureId};
use std::collections::HashMap;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, OnceLock, Weak};

use crate::bvh::Bvh;

macro_rules! id_type {
    ($($name:ident),*) => {$(
        #[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
        pub struct $name(pub u32);
    )*};
}
id_type!(MeshId, MaterialId, InstanceId, ModelId);

#[derive(Clone, Debug)]
pub struct Instance {
    pub mesh: MeshId,
    pub material: MaterialId,
    pub transform: Affine3A,
    pub local: Affine3A,
    pub label: u32,
    pub semantic: u32,
    pub visible: bool,
    pub name: String,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ModelPart {
    pub mesh: MeshId,
    pub material: MaterialId,
    pub local: Affine3A,
    pub dressing: bool,
}

impl ModelPart {
    pub fn new(mesh: MeshId, material: MaterialId) -> Self {
        Self { mesh, material, local: Affine3A::IDENTITY, dressing: false }
    }

    pub fn bounds(&self, scene: &Scene, t: Affine3A) -> Aabb {
        scene.mesh_bounds(self.mesh).transform(&(t * self.local))
    }
}

impl Instance {
    pub fn world(&self) -> Affine3A {
        self.transform * self.local
    }
}

pub(crate) struct MeshEntry {
    pub mesh: Mesh,
    pub bounds: Aabb,
    bvh: OnceLock<Bvh>,
}

impl MeshEntry {
    fn new(mut mesh: Mesh) -> crate::Result<Self> {
        mesh.validate()?;
        let bounds = mesh.indices.iter().fold(Aabb::EMPTY, |b, &i| b.grow(mesh.positions[i as usize]));
        Ok(Self { mesh, bounds, bvh: OnceLock::new() })
    }

    pub fn bvh(&self) -> &Bvh {
        self.bvh.get_or_init(|| Bvh::of_mesh(&self.mesh))
    }

    pub fn triangles(&self, software: bool) -> impl Iterator<Item = [u32; 3]> + '_ {
        let (leaf_order, own) = if software { (&self.bvh().prim_order[..], 0) } else { (&[][..], self.mesh.triangle_count() as u32) };
        leaf_order.iter().copied().chain(0..own).map(|p| {
            let i = &self.mesh.indices[p as usize * 3..p as usize * 3 + 3];
            [i[0], i[1], i[2]]
        })
    }
}

struct ModelEntry {
    parts: Vec<ModelPart>,
    bounds: Aabb,
}

#[derive(Default)]
struct Shared {
    meshes: HashMap<usize, (MeshId, Weak<Mesh>)>,
    textures: HashMap<usize, (TextureId, Weak<Texture>)>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Checkpoint {
    meshes: usize,
    materials: usize,
    textures: usize,
    instances: usize,
    lights: usize,
    models: usize,
}

impl Checkpoint {
    pub fn materials(&self) -> usize {
        self.materials
    }

    pub fn textures(&self) -> usize {
        self.textures
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub(crate) struct Revisions {
    pub geometry: u64,
    pub textures: u64,
    pub materials: u64,
    pub instances: u64,
    pub lights: u64,
    pub environment: u64,
}

fn next_rev() -> u64 {
    static REV: AtomicU64 = AtomicU64::new(1);
    REV.fetch_add(1, Ordering::Relaxed)
}

pub struct Scene {
    pub(crate) uid: u64,
    pub(crate) meshes: Vec<MeshEntry>,
    pub(crate) materials: Vec<Material>,
    pub(crate) textures: Vec<Texture>,
    pub(crate) texture_stamps: Vec<u64>,
    pub(crate) instances: Vec<Instance>,
    pub(crate) lights: Vec<Light>,
    pub(crate) environment: Environment,
    pub(crate) rev: Revisions,
    models: Vec<ModelEntry>,
    shared: Shared,
}

impl Default for Scene {
    fn default() -> Self {
        Self::new()
    }
}

impl Scene {
    pub fn new() -> Self {
        let r = next_rev();
        Self {
            uid: r,
            meshes: Vec::new(),
            materials: Vec::new(),
            textures: Vec::new(),
            texture_stamps: Vec::new(),
            instances: Vec::new(),
            lights: Vec::new(),
            environment: Environment::default(),
            rev: Revisions { geometry: r, textures: r, materials: r, instances: r, lights: r, environment: r },
            models: Vec::new(),
            shared: Shared::default(),
        }
    }

    pub fn add_mesh(&mut self, mesh: Mesh) -> crate::Result<MeshId> {
        self.meshes.push(MeshEntry::new(mesh)?);
        self.rev.geometry = next_rev();
        Ok(MeshId(self.meshes.len() as u32 - 1))
    }

    pub fn replace_mesh(&mut self, id: MeshId, mesh: Mesh) -> crate::Result<()> {
        self.meshes[id.0 as usize] = MeshEntry::new(mesh)?;
        self.rev.geometry = next_rev();
        Ok(())
    }

    pub fn add_texture(&mut self, texture: Texture) -> crate::Result<TextureId> {
        texture.validate()?;
        self.textures.push(texture);
        self.rev.textures = next_rev();
        self.texture_stamps.push(self.rev.textures);
        Ok(TextureId(self.textures.len() as u32 - 1))
    }

    pub fn add_material(&mut self, material: Material) -> MaterialId {
        self.materials.push(material);
        self.rev.materials = next_rev();
        MaterialId(self.materials.len() as u32 - 1)
    }

    pub fn add_instance(&mut self, mesh: MeshId, material: MaterialId, transform: Affine3A) -> InstanceId {
        assert!((mesh.0 as usize) < self.meshes.len(), "unknown mesh");
        assert!((material.0 as usize) < self.materials.len(), "unknown material");
        let label = self.instances.len() as u32 + 1;
        self.instances.push(Instance {
            mesh,
            material,
            transform,
            local: Affine3A::IDENTITY,
            label,
            semantic: 0,
            visible: true,
            name: String::new(),
        });
        self.rev.instances = next_rev();
        InstanceId(label - 1)
    }

    pub fn add_model(&mut self, model: &Model) -> crate::Result<ModelId> {
        let mut textures = Vec::with_capacity(model.textures.len());
        for t in &model.textures {
            let key = Arc::as_ptr(t) as usize;
            let id = match self.shared.textures.get(&key) {
                Some(&(id, _)) => id,
                None => {
                    let id = self.add_texture((**t).clone())?;
                    self.shared.textures.insert(key, (id, Arc::downgrade(t)));
                    id
                }
            };
            textures.push(id);
        }
        let materials: Vec<MaterialId> = model
            .materials
            .iter()
            .map(|m| {
                let mut m = m.clone();
                m.map_textures(|t| textures[t.0 as usize]);
                self.add_material(m)
            })
            .collect();
        let mut parts = Vec::with_capacity(model.pieces.len());
        for p in &model.pieces {
            let key = Arc::as_ptr(&p.mesh) as usize;
            let mesh = match self.shared.meshes.get(&key) {
                Some(&(id, _)) => id,
                None => {
                    let id = self.add_mesh((*p.mesh).clone())?;
                    self.shared.meshes.insert(key, (id, Arc::downgrade(&p.mesh)));
                    id
                }
            };
            parts.push(ModelPart { local: p.local, dressing: p.dressing, ..ModelPart::new(mesh, materials[p.material]) });
        }
        self.models.push(ModelEntry { parts, bounds: model.bounds() });
        Ok(ModelId(self.models.len() as u32 - 1))
    }

    pub fn model_parts(&self, id: ModelId) -> &[ModelPart] {
        &self.models[id.0 as usize].parts
    }

    pub fn model_bounds(&self, id: ModelId) -> Aabb {
        self.models[id.0 as usize].bounds
    }

    pub fn instantiate(&mut self, model: ModelId, transform: Affine3A, semantic: u32, name: &str) -> Vec<InstanceId> {
        let parts = self.models[model.0 as usize].parts.clone();
        parts
            .iter()
            .map(|p| {
                let id = self.add_instance(p.mesh, p.material, transform);
                let inst = self.instance_mut(id);
                inst.local = p.local;
                inst.semantic = if p.dressing { 0 } else { semantic };
                inst.name = name.to_string();
                id
            })
            .collect()
    }

    pub fn add_light(&mut self, light: Light) {
        self.lights.push(light);
        self.rev.lights = next_rev();
    }

    pub fn set_environment(&mut self, env: Environment) {
        self.environment = env;
        self.rev.environment = next_rev();
    }

    pub fn environment(&self) -> &Environment {
        &self.environment
    }

    pub fn mesh(&self, id: MeshId) -> &Mesh {
        &self.meshes[id.0 as usize].mesh
    }

    pub fn meshes(&self) -> impl ExactSizeIterator<Item = &Mesh> {
        self.meshes.iter().map(|e| &e.mesh)
    }

    pub fn textures(&self) -> &[Texture] {
        &self.textures
    }

    pub fn mesh_bounds(&self, id: MeshId) -> Aabb {
        self.meshes[id.0 as usize].bounds
    }

    pub fn instance_bounds(&self, id: InstanceId) -> Aabb {
        let inst = self.instance(id);
        let b = self.mesh_bounds(inst.mesh);
        if inst.local == Affine3A::IDENTITY { b } else { b.transform(&inst.local) }
    }

    pub fn world_bounds(&self, id: InstanceId) -> Aabb {
        let inst = self.instance(id);
        self.mesh_bounds(inst.mesh).transform(&inst.world())
    }

    pub fn material(&self, id: MaterialId) -> &Material {
        &self.materials[id.0 as usize]
    }

    pub fn materials(&self) -> &[Material] {
        &self.materials
    }

    pub fn material_mut(&mut self, id: MaterialId) -> &mut Material {
        self.rev.materials = next_rev();
        &mut self.materials[id.0 as usize]
    }

    pub fn instance(&self, id: InstanceId) -> &Instance {
        &self.instances[id.0 as usize]
    }

    pub fn instance_mut(&mut self, id: InstanceId) -> &mut Instance {
        self.rev.instances = next_rev();
        &mut self.instances[id.0 as usize]
    }

    pub fn instances(&self) -> &[Instance] {
        &self.instances
    }

    pub fn lights(&self) -> &[Light] {
        &self.lights
    }

    pub fn lights_mut(&mut self) -> &mut Vec<Light> {
        self.rev.lights = next_rev();
        &mut self.lights
    }

    pub fn checkpoint(&self) -> Checkpoint {
        Checkpoint {
            meshes: self.meshes.len(),
            materials: self.materials.len(),
            textures: self.textures.len(),
            instances: self.instances.len(),
            lights: self.lights.len(),
            models: self.models.len(),
        }
    }

    pub fn truncate(&mut self, checkpoint: Checkpoint) {
        let c = checkpoint;
        let kept = &self.instances[..c.instances.min(self.instances.len())];
        assert!(
            kept.iter().all(|i| (i.mesh.0 as usize) < c.meshes && (i.material.0 as usize) < c.materials),
            "a remaining instance uses a removed mesh or material"
        );
        let rev = next_rev();
        if self.meshes.len() > c.meshes {
            self.meshes.truncate(c.meshes);
            self.rev.geometry = rev;
        }
        if self.materials.len() > c.materials {
            self.materials.truncate(c.materials);
            self.rev.materials = rev;
        }
        if self.textures.len() > c.textures {
            self.textures.truncate(c.textures);
            self.texture_stamps.truncate(c.textures);
            self.rev.textures = rev;
            for m in &mut self.materials {
                m.retain_textures(|t| (t.0 as usize) < c.textures);
            }
            self.rev.materials = rev;
        }
        if self.instances.len() > c.instances {
            self.instances.truncate(c.instances);
            self.rev.instances = rev;
        }
        if self.lights.len() > c.lights {
            self.lights.truncate(c.lights);
            self.rev.lights = rev;
        }
        self.models.truncate(c.models);
        self.shared.meshes.retain(|_, (id, _)| (id.0 as usize) < c.meshes);
        self.shared.textures.retain(|_, (id, _)| (id.0 as usize) < c.textures);
    }

    pub fn validate(&self) -> crate::Result<()> {
        let invalid = |what: String| Err(crate::Error::InvalidInput(what));
        for (k, i) in self.instances.iter().enumerate() {
            if i.mesh.0 as usize >= self.meshes.len() {
                return invalid(format!("instance {k} uses mesh {}, but the scene has {}", i.mesh.0, self.meshes.len()));
            }
            if i.material.0 as usize >= self.materials.len() {
                return invalid(format!("instance {k} uses material {}, but the scene has {}", i.material.0, self.materials.len()));
            }
        }
        if let Environment::Hdri { image, .. } = &self.environment {
            image.validate()?;
        }
        Ok(())
    }

    pub(crate) fn build_bvhs(&self) {
        let mut pending: Vec<&MeshEntry> = self.meshes.iter().filter(|e| e.bvh.get().is_none()).collect();
        pending.sort_by_key(|e| std::cmp::Reverse(e.mesh.triangle_count()));
        rrender_model::par_map(&pending, |e| {
            e.bvh();
        });
    }

    pub fn bounds(&self) -> Aabb {
        self.instances
            .iter()
            .filter(|i| i.visible)
            .map(|i| self.meshes[i.mesh.0 as usize].bounds.transform(&i.world()))
            .fold(Aabb::EMPTY, Aabb::union)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::Vec3;

    #[test]
    fn malformed_input_is_an_error_not_a_panic() {
        let mut scene = Scene::new();
        let bad_count = Mesh { positions: vec![Vec3::ZERO; 3], indices: vec![0, 1], ..Default::default() };
        let out_of_range = Mesh { positions: vec![Vec3::ZERO; 3], indices: vec![0, 1, 7], ..Default::default() };
        let not_finite = Mesh::new(vec![Vec3::ZERO, Vec3::X, Vec3::splat(f32::NAN)], vec![0, 1, 2]);
        for mesh in [bad_count, out_of_range, not_finite] {
            assert!(matches!(scene.add_mesh(mesh), Err(crate::Error::Model(rrender_model::Error::InvalidInput(_)))));
        }
        assert!(Texture::from_rgba8(2, 2, vec![0; 15]).is_err());
        let wrong = Texture { width: 4, height: 4, data: vec![0; 4] };
        assert!(matches!(scene.add_texture(wrong), Err(crate::Error::Model(rrender_model::Error::InvalidInput(_)))));
        assert!(scene.add_mesh(Mesh::cuboid(Vec3::ONE)).is_ok());
    }

    #[test]
    fn validation_names_dangling_ids_and_malformed_environments() {
        let mut scene = Scene::new();
        let mesh = scene.add_mesh(Mesh::cuboid(Vec3::ONE)).unwrap();
        let material = scene.add_material(Material::default());
        let instance = scene.add_instance(mesh, material, Affine3A::IDENTITY);
        assert!(scene.validate().is_ok());

        scene.instance_mut(instance).material = MaterialId(7);
        assert!(matches!(scene.validate(), Err(crate::Error::InvalidInput(_))));
        scene.instance_mut(instance).material = material;
        scene.instance_mut(instance).mesh = MeshId(7);
        assert!(matches!(scene.validate(), Err(crate::Error::InvalidInput(_))));
        scene.instance_mut(instance).mesh = mesh;

        for (width, height, texels) in [(4, 2, 7), (0, 2, 0), (4, 0, 0)] {
            let image = Arc::new(HdrImage { width, height, data: vec![Vec3::ONE; texels] });
            scene.set_environment(Environment::Hdri { image, intensity: 1.0, rotation: 0.0 });
            assert!(matches!(scene.validate(), Err(crate::Error::InvalidInput(_))), "{width}x{height} with {texels} texels");
        }
        let image = Arc::new(HdrImage { width: 4, height: 2, data: vec![Vec3::ONE; 8] });
        scene.set_environment(Environment::Hdri { image, intensity: 1.0, rotation: 0.0 });
        assert!(scene.validate().is_ok());
    }
}
