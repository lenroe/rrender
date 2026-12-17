mod geometry;
mod hw;
mod light_tree;
mod lights;
mod materials;
mod sheen_ltc;
mod tables;
pub(crate) mod util;

use glam::{Affine3A, Vec3};

use crate::scene::{Revisions, Scene};
use rrender_model::Aabb;
use rrender_model::Material;
use rrender_model::color::luminance;

use hw::HwAccel;
use lights::env_texture;
use materials::{GpuFinishLayer, GpuMaterial, TextureArrays, color_textures, pack_material};
use tables::ggx_albedo_table;

pub(crate) use geometry::{INSTANCE_ALPHA_TEST, INSTANCE_THIN_GLASS, INSTANCE_VERTEX_COLOR};
pub(crate) use light_tree::LIGHT_TREE_DEPTH;
pub(crate) use lights::{LIGHT_POINT, LIGHT_SPOT, LIGHT_TRIANGLE};
pub(crate) use materials::{
    FINISH_CELLS, FINISH_CLEARCOAT, FINISH_COLOR, FINISH_GROOVES, FINISH_METALLIC, FINISH_NOISE, FINISH_ROUGHNESS, FINISH_SCRATCHES,
    FINISH_THIN_FILM, MAT_ALPHA_MASK, MAT_THIN,
};
pub(crate) use sheen_ltc::SHEEN_TABLE;
pub(crate) use tables::{GGX_TABLE, GGX_TABLE_MAX_ALPHA};

pub(crate) const NONE: u32 = u32::MAX;

pub(crate) struct SceneGpu {
    rev: Option<Revisions>,
    vertices: wgpu::Buffer,
    vertex_colors: wgpu::Buffer,
    tris: wgpu::Buffer,
    blas_nodes: wgpu::Buffer,
    tlas_nodes: wgpu::Buffer,
    instances: wgpu::Buffer,
    materials: wgpu::Buffer,
    finish_layers: wgpu::Buffer,
    lights: wgpu::Buffer,
    light_nodes: wgpu::Buffer,
    env_cdf: wgpu::Buffer,
    env_view: wgpu::TextureView,
    env_image: Option<std::sync::Arc<crate::scene::HdrImage>>,
    env_scale: f32,
    textures: TextureArrays,
    sampler: wgpu::Sampler,
    env_sampler: wgpu::Sampler,
    bsdf_tables: wgpu::Buffer,
    mesh_offsets: Vec<(u32, u32)>,
    mesh_colors: Vec<Option<(u32, bool)>>,
    hw: Option<HwAccel>,
    bind_group: Option<wgpu::BindGroup>,

    pub instance_labels: Vec<u32>,
    pub num_instances: u32,
    pub num_lights: u32,
    pub sphere_lights: [u32; 2],
    pub directional_lights: [u32; 2],
    pub light_nodes_count: u32,
    pub env_mode: u32,
    pub env_size: [u32; 2],
    pub env_color: Vec3,
    pub env_rotation: f32,
    pub env_sampling: f32,
    pub bounds: Aabb,
    pub subsurface: bool,
}

fn storage(device: &wgpu::Device, label: &str, size: u64) -> wgpu::Buffer {
    device.create_buffer(&wgpu::BufferDescriptor {
        label: Some(label),
        size: size.max(256),
        usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    })
}

fn upload(ctx: &crate::Context, buf: &mut wgpu::Buffer, data: &[u8]) -> bool {
    let recreate = (data.len() as u64) > buf.size();
    if recreate {
        *buf = storage(&ctx.device, "scene data", (data.len() as u64).next_power_of_two());
    }
    if !data.is_empty() {
        ctx.queue.write_buffer(buf, 0, data);
    }
    recreate
}

fn affine_rows(m: &Affine3A) -> [[f32; 4]; 3] {
    let c = m.matrix3;
    let t = m.translation;
    [[c.x_axis.x, c.y_axis.x, c.z_axis.x, t.x], [c.x_axis.y, c.y_axis.y, c.z_axis.y, t.y], [c.x_axis.z, c.y_axis.z, c.z_axis.z, t.z]]
}

impl SceneGpu {
    pub fn new(ctx: &crate::Context) -> Self {
        let d = &ctx.device;
        let sampler = d.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("material sampler"),
            address_mode_u: wgpu::AddressMode::Repeat,
            address_mode_v: wgpu::AddressMode::Repeat,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::MipmapFilterMode::Linear,
            ..Default::default()
        });
        let env_sampler = d.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("env sampler"),
            address_mode_u: wgpu::AddressMode::Repeat,
            address_mode_v: wgpu::AddressMode::ClampToEdge,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            ..Default::default()
        });
        Self {
            rev: None,
            vertices: storage(d, "vertices", 0),
            vertex_colors: storage(d, "vertex colors", 0),
            tris: storage(d, "tris", 0),
            blas_nodes: storage(d, "blas", 0),
            tlas_nodes: storage(d, "tlas", 0),
            instances: storage(d, "instances", 0),
            materials: storage(d, "materials", 0),
            finish_layers: storage(d, "finish layers", 0),
            lights: storage(d, "lights", 0),
            light_nodes: storage(d, "light tree", 0),
            env_cdf: storage(d, "env cdf", 0),
            env_view: env_texture(ctx, 1, 1, &[[half::f16::ZERO; 4]]),
            env_image: None,
            env_scale: 1.0,
            textures: TextureArrays::new(ctx),
            sampler,
            env_sampler,
            bsdf_tables: {
                let mut table = ggx_albedo_table();
                table.extend(sheen_ltc::SHEEN_LTC.as_flattened());
                let buf = d.create_buffer(&wgpu::BufferDescriptor {
                    label: Some("bsdf tables"),
                    size: (table.len() * 4) as u64,
                    usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
                    mapped_at_creation: false,
                });
                ctx.queue.write_buffer(&buf, 0, bytemuck::cast_slice(&table));
                buf
            },
            mesh_offsets: Vec::new(),
            mesh_colors: Vec::new(),
            hw: ctx.hardware_ray_tracing().then(|| HwAccel {
                vertices: storage(d, "rt vertices", 0),
                meshes: Vec::new(),
                tlas: HwAccel::create_tlas(d, 1),
                tlas_capacity: 1,
            }),
            bind_group: None,
            instance_labels: Vec::new(),
            num_instances: 0,
            num_lights: 0,
            sphere_lights: [0, 0],
            directional_lights: [0, 0],
            light_nodes_count: 0,
            env_mode: 0,
            env_size: [1, 1],
            env_color: Vec3::ZERO,
            env_rotation: 0.0,
            env_sampling: 0.0,
            subsurface: false,
            bounds: Aabb::EMPTY,
        }
    }

    pub fn sync(&mut self, ctx: &crate::Context, scene: &Scene) -> crate::Result<bool> {
        let changed = self.sync_changed(ctx, scene);
        if changed.is_err() {
            self.rev = None;
            self.bind_group = None;
        }
        changed
    }

    fn sync_changed(&mut self, ctx: &crate::Context, scene: &Scene) -> crate::Result<bool> {
        let new = scene.rev;
        let old = self.rev;
        let changed = |f: fn(&Revisions) -> u64| old.is_none_or(|o| f(&o) != f(&new));
        let geometry = changed(|r| r.geometry);
        let textures = changed(|r| r.textures);
        let materials = changed(|r| r.materials) || textures;
        let instances = geometry || materials || changed(|r| r.instances) || changed(|r| r.lights);
        let environment = changed(|r| r.environment);
        if !(geometry || materials || instances || environment) {
            return Ok(false);
        }

        let mut rebind = self.bind_group.is_none();
        if geometry {
            let _t = crate::timing::scoped("r.sync.geometry");
            rebind |= self.upload_geometry(ctx, scene)?;
        }
        if materials {
            let _t = crate::timing::scoped("r.sync.textures");
            let color = color_textures(&scene.materials, scene.textures.len());
            rebind |= self.textures.sync(ctx, scene.uid, &scene.textures, &scene.texture_stamps, &color);
        }
        let _t = crate::timing::scoped("r.sync.materials+env");
        if materials {
            let mut layers: Vec<GpuFinishLayer> = Vec::new();
            let mut mats: Vec<GpuMaterial> = scene.materials.iter().map(|m| pack_material(m, &self.textures.refs, &mut layers)).collect();
            if mats.is_empty() {
                mats.push(pack_material(&Material::default(), &[], &mut layers));
            }
            if layers.is_empty() {
                layers.push(bytemuck::Zeroable::zeroed());
            }
            rebind |= upload(ctx, &mut self.materials, bytemuck::cast_slice(&mats));
            rebind |= upload(ctx, &mut self.finish_layers, bytemuck::cast_slice(&layers));
        }
        if environment {
            rebind |= self.upload_environment(ctx, &scene.environment);
            let env_on = self.env_mode == 1 || luminance(self.env_color) > 0.0;
            self.env_sampling = if env_on { 1.0 } else { 0.0 };
        }
        drop(_t);
        if instances {
            let _t = crate::timing::scoped("r.sync.instances+tlas");
            rebind |= self.upload_instances_and_lights(ctx, scene)?;
        }
        if rebind {
            self.bind_group = None;
        }
        self.rev = Some(new);
        Ok(true)
    }

    pub fn bind_group(&mut self, device: &wgpu::Device, layout: &wgpu::BindGroupLayout, params: &wgpu::Buffer) -> &wgpu::BindGroup {
        self.bind_group.get_or_insert_with(|| {
            let buffers = [
                &self.vertices,
                &self.tris,
                &self.blas_nodes,
                &self.tlas_nodes,
                &self.instances,
                &self.materials,
                &self.lights,
                &self.env_cdf,
            ];
            let mut entries = vec![wgpu::BindGroupEntry { binding: 0, resource: params.as_entire_binding() }];
            entries.extend(
                buffers.iter().enumerate().map(|(i, b)| wgpu::BindGroupEntry { binding: 1 + i as u32, resource: b.as_entire_binding() }),
            );
            entries.push(wgpu::BindGroupEntry { binding: 9, resource: wgpu::BindingResource::Sampler(&self.sampler) });
            entries.push(wgpu::BindGroupEntry { binding: 10, resource: wgpu::BindingResource::Sampler(&self.env_sampler) });
            entries.push(wgpu::BindGroupEntry { binding: 11, resource: wgpu::BindingResource::TextureView(&self.env_view) });
            entries.extend(
                self.textures
                    .views()
                    .enumerate()
                    .map(|(i, v)| wgpu::BindGroupEntry { binding: 12 + i as u32, resource: wgpu::BindingResource::TextureView(v) }),
            );
            entries.extend(
                self.textures
                    .srgb_views()
                    .enumerate()
                    .map(|(i, v)| wgpu::BindGroupEntry { binding: 22 + i as u32, resource: wgpu::BindingResource::TextureView(v) }),
            );
            entries.push(wgpu::BindGroupEntry { binding: 17, resource: self.bsdf_tables.as_entire_binding() });
            entries.push(wgpu::BindGroupEntry { binding: 19, resource: self.finish_layers.as_entire_binding() });
            entries.push(wgpu::BindGroupEntry { binding: 20, resource: self.light_nodes.as_entire_binding() });
            entries.push(wgpu::BindGroupEntry { binding: 21, resource: self.vertex_colors.as_entire_binding() });
            if let Some(hw) = &self.hw {
                entries.push(wgpu::BindGroupEntry { binding: 18, resource: hw.tlas.as_binding() });
            }
            device.create_bind_group(&wgpu::BindGroupDescriptor { label: Some("scene"), layout, entries: &entries })
        })
    }
}

#[cfg(test)]
mod tests {
    use super::geometry::{GpuInstance, GpuTri, GpuVertex};
    use super::light_tree::GpuLightNode;
    use super::lights::GpuLight;
    use super::*;
    use crate::bvh::GpuNode;
    use std::mem::offset_of;

    macro_rules! layout {
        ($ty:ty { $($wgsl:literal: $field:ident $(+ $within:literal)?),* $(,)? }) => {
            (size_of::<$ty>(), vec![$(($wgsl, offset_of!($ty, $field) $(+ $within)?)),*])
        };
    }

    #[test]
    fn struct_layouts_match_wgsl() {
        let module = naga::front::wgsl::parse_str(&crate::render::shader_source(false)).expect("shader parses");
        let mut layouter = naga::proc::Layouter::default();
        layouter.update(module.to_ctx()).unwrap();
        let wgsl = |name: &str| {
            let (handle, ty) =
                module.types.iter().find(|(_, t)| t.name.as_deref() == Some(name)).unwrap_or_else(|| panic!("no struct {name}"));
            let naga::TypeInner::Struct { members, .. } = &ty.inner else { panic!("{name} is a struct") };
            let fields: Vec<(&str, usize)> = members.iter().map(|m| (m.name.as_deref().unwrap_or(""), m.offset as usize)).collect();
            (layouter[handle].size as usize, fields)
        };
        for (name, rust) in [
            ("Vertex", layout!(GpuVertex { "p": p, "u": u, "n": n, "v": v })),
            ("Tri", layout!(GpuTri { "v0": v0, "i0": i0, "e1": e1, "i1": i1, "e2": e2, "i2": i2 })),
            (
                "Node",
                layout!(GpuNode {
                    "a_min": a_min,
                    "a_ref": a_ref,
                    "a_max": a_max,
                    "a_count": a_count,
                    "b_min": b_min,
                    "b_ref": b_ref,
                    "b_max": b_max,
                    "b_count": b_count,
                }),
            ),
            (
                "Instance",
                layout!(GpuInstance {
                    "w2o0": world_to_object,
                    "w2o1": world_to_object + 16,
                    "w2o2": world_to_object + 32,
                    "o2w0": object_to_world,
                    "o2w1": object_to_world + 16,
                    "o2w2": object_to_world + 32,
                    "blas_root": blas_root,
                    "tri_base": tri_base,
                    "material": material,
                    "light_offset": light_offset,
                    "label": label,
                    "semantic": semantic,
                    "flags": flags,
                    "colors": colors,
                }),
            ),
            (
                "Material",
                layout!(GpuMaterial {
                    "base_color": base_color,
                    "emission": emission,
                    "absorption": absorption,
                    "params": params,
                    "params2": params2,
                    "tex": tex,
                    "tex2": tex2,
                    "coat_aniso": coat_aniso,
                    "sheen": sheen,
                    "sheen_tex": sheen_tex,
                    "subsurface": subsurface,
                    "film_uv": film_uv,
                }),
            ),
            ("FinishLayer", layout!(GpuFinishLayer { "kind": kind, "mask": mask, "targets": targets, "color": color, "film": film })),
            (
                "Light",
                layout!(GpuLight { "a": a, "b": b, "c": c, "emission": emission, "kind": kind, "node": node, "pad": _pad, "area": area }),
            ),
            (
                "LightNode",
                layout!(GpuLightNode {
                    "min": min,
                    "phi": phi,
                    "max": max,
                    "cos_o": cos_o,
                    "w": w,
                    "cos_e": cos_e,
                    "child": child,
                    "parent": parent,
                    "two_sided": two_sided,
                    "pad": _pad,
                }),
            ),
        ] {
            assert_eq!(wgsl(name), rust, "layout of {name}");
        }
        assert_eq!(wgsl("Aov").0, crate::render::AOV_STRIDE as usize);
    }
}
