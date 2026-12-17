use bytemuck::{Pod, Zeroable};
use glam::{Affine3A, Vec3};
use std::f32::consts::TAU;

use super::light_tree::{self, LightBounds};
use super::lights::{GpuLight, LIGHT_TRIANGLE, analytic_light};
use super::materials::{has_subsurface, needs_alpha_test};
use super::{NONE, SceneGpu, affine_rows, luminance, upload};
use crate::bvh::{Bvh, GpuNode, LEAF_BIT};
use crate::scene::{Light, MeshEntry, Scene};
use rrender_model::{Aabb, AlphaMode};

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub(super) struct GpuVertex {
    pub(super) p: [f32; 3],
    pub(super) u: f32,
    pub(super) n: [f32; 3],
    pub(super) v: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub(super) struct GpuTri {
    pub(super) v0: [f32; 3],
    pub(super) i0: u32,
    pub(super) e1: [f32; 3],
    pub(super) i1: u32,
    pub(super) e2: [f32; 3],
    pub(super) i2: u32,
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub(super) struct GpuInstance {
    pub(super) world_to_object: [[f32; 4]; 3],
    pub(super) object_to_world: [[f32; 4]; 3],
    pub(super) blas_root: u32,
    pub(super) tri_base: u32,
    pub(super) material: u32,
    pub(super) light_offset: u32,
    pub(super) label: u32,
    pub(super) semantic: u32,
    pub(super) flags: u32,
    pub(super) colors: u32,
}

pub(crate) const INSTANCE_ALPHA_TEST: u32 = 1;
pub(crate) const INSTANCE_THIN_GLASS: u32 = 2;
pub(crate) const INSTANCE_VERTEX_COLOR: u32 = 4;

fn pack_color(c: glam::Vec4) -> [u32; 2] {
    let q = |x: f32| (x.clamp(0.0, 1.0) * 65535.0).round() as u32;
    [q(c.x) | q(c.y) << 16, q(c.z) | q(c.w) << 16]
}

type BoundedLight = (GpuLight, Option<LightBounds>);

fn is_invertible(world: &Affine3A) -> bool {
    let det = world.matrix3.determinant();
    det.is_finite() && det != 0.0 && world.translation.is_finite()
}

fn push_triangle_lights(lights: &mut Vec<BoundedLight>, entry: &MeshEntry, world: Affine3A, radiance: Vec3, software: bool) {
    let m = &entry.mesh;
    for i in entry.triangles(software) {
        let [a, b, c] = i.map(|i| world.transform_point3(m.positions[i as usize]));
        let area = 0.5 * (b - a).cross(c - a).length();
        let light = GpuLight {
            a: a.extend(0.0).to_array(),
            b: b.extend(0.0).to_array(),
            c: c.extend(0.0).to_array(),
            emission: radiance.extend(0.0).to_array(),
            kind: LIGHT_TRIANGLE,
            area,
            ..GpuLight::zeroed()
        };
        lights.push((light, Some(LightBounds::triangle(a, b, c, luminance(radiance) * area * TAU))));
    }
}

impl SceneGpu {
    fn push_scene_lights(&mut self, lights: &mut Vec<BoundedLight>, scene_lights: &[Light]) -> usize {
        let is_sphere = |l: &&Light| matches!(l, Light::Point { radius, .. } | Light::Spot { radius, .. } if *radius > 0.0);
        let is_directional = |l: &&Light| matches!(l, Light::Directional { .. });
        self.sphere_lights = [lights.len() as u32, scene_lights.iter().filter(is_sphere).count() as u32];
        let (spheres, others): (Vec<&Light>, Vec<&Light>) = scene_lights.iter().partition(is_sphere);
        let (directional, others): (Vec<&Light>, Vec<&Light>) = others.into_iter().partition(is_directional);
        for l in spheres.into_iter().chain(others) {
            lights.push(analytic_light(l));
        }
        let in_tree = lights.len();
        self.directional_lights = [in_tree as u32, directional.len() as u32];
        lights.extend(directional.into_iter().map(analytic_light));
        in_tree
    }

    pub(super) fn upload_geometry(&mut self, ctx: &crate::Context, scene: &Scene) -> crate::Result<bool> {
        let software = self.hw.is_none();
        if software {
            scene.build_bvhs();
        }
        let (mut verts, mut tris, mut nodes) = (Vec::new(), Vec::new(), Vec::<GpuNode>::new());
        let mut corners: Vec<[f32; 3]> = Vec::new();
        let mut colors: Vec<[u32; 2]> = Vec::new();
        self.mesh_offsets.clear();
        self.mesh_colors.clear();
        for entry in &scene.meshes {
            let m = &entry.mesh;
            let vbase = verts.len() as u32;
            let tbase = tris.len() as u32;
            let nbase = nodes.len() as u32;
            verts.extend(m.positions.iter().zip(&m.normals).zip(&m.uvs).map(|((p, n), uv)| GpuVertex {
                p: p.to_array(),
                u: uv.x,
                n: n.to_array(),
                v: uv.y,
            }));
            let translucent = m.colors.iter().any(|c| c.w < 1.0);
            self.mesh_colors.push((!m.colors.is_empty()).then(|| ((colors.len() as u32).wrapping_sub(vbase), translucent)));
            colors.extend(m.colors.iter().map(|&c| pack_color(c)));
            for i in entry.triangles(software) {
                let [a, b, c] = i.map(|i| m.positions[i as usize]);
                if !software {
                    corners.extend([a, b, c].map(|p| p.to_array()));
                }
                tris.push(GpuTri {
                    v0: a.to_array(),
                    i0: vbase + i[0],
                    e1: (b - a).to_array(),
                    i1: vbase + i[1],
                    e2: (c - a).to_array(),
                    i2: vbase + i[2],
                });
            }
            let root = if m.indices.is_empty() { NONE } else { nbase };
            if software {
                let relocate = |r: u32, count: u32| if count & LEAF_BIT != 0 { r + tbase } else { r + nbase };
                nodes.extend(entry.bvh().nodes.iter().map(|n| GpuNode {
                    a_ref: relocate(n.a_ref, n.a_count),
                    b_ref: relocate(n.b_ref, n.b_count),
                    ..*n
                }));
            }
            self.mesh_offsets.push((root, tbase));
        }
        let mut rebind = upload(ctx, &mut self.vertices, bytemuck::cast_slice(&verts));
        rebind |= upload(ctx, &mut self.vertex_colors, bytemuck::cast_slice(&colors));
        rebind |= upload(ctx, &mut self.tris, bytemuck::cast_slice(&tris));
        if software {
            rebind |= upload(ctx, &mut self.blas_nodes, bytemuck::cast_slice(&nodes));
        } else {
            self.build_hw_meshes(ctx, &corners)?;
        }
        Ok(rebind)
    }

    pub(super) fn upload_instances_and_lights(&mut self, ctx: &crate::Context, scene: &Scene) -> crate::Result<bool> {
        let live: Vec<usize> = scene
            .instances
            .iter()
            .enumerate()
            .filter(|(_, i)| i.visible && self.mesh_offsets[i.mesh.0 as usize].0 != NONE && is_invertible(&i.world()))
            .map(|(k, _)| k)
            .collect();
        self.subsurface = live.iter().any(|&k| has_subsurface(&scene.materials[scene.instances[k].material.0 as usize]));
        let world_bounds: Vec<Aabb> = live
            .iter()
            .map(|&k| {
                let inst = &scene.instances[k];
                scene.meshes[inst.mesh.0 as usize].bounds.transform(&inst.world())
            })
            .collect();
        let tlas = Bvh::build(&world_bounds);
        self.bounds = tlas.bounds;

        let mut lights: Vec<BoundedLight> = Vec::new();
        let mut instances = Vec::with_capacity(live.len());
        let mut hw_instances = Vec::new();
        for &p in &tlas.prim_order {
            let inst = &scene.instances[live[p as usize]];
            let mat = &scene.materials[inst.material.0 as usize];
            let entry = &scene.meshes[inst.mesh.0 as usize];
            let (blas_root, tri_base) = self.mesh_offsets[inst.mesh.0 as usize];
            let world = inst.world();
            let radiance = mat.radiance();
            let mut light_offset = NONE;
            if luminance(radiance) > 0.0 && mat.emission_texture.is_none() {
                light_offset = lights.len() as u32;
                push_triangle_lights(&mut lights, entry, world, radiance, self.hw.is_none());
            }
            let colors = self.mesh_colors[inst.mesh.0 as usize];
            let alpha = needs_alpha_test(mat) || (mat.alpha_mode != AlphaMode::Opaque && colors.is_some_and(|c| c.1));
            hw_instances.push((inst.mesh.0 as usize, world, alpha));
            let flags = (if alpha { INSTANCE_ALPHA_TEST } else { 0 })
                | (if mat.is_thin_glass() { INSTANCE_THIN_GLASS } else { 0 })
                | (if colors.is_some() { INSTANCE_VERTEX_COLOR } else { 0 });
            instances.push(GpuInstance {
                world_to_object: affine_rows(&world.inverse()),
                object_to_world: affine_rows(&world),
                blas_root,
                tri_base,
                material: inst.material.0,
                light_offset,
                label: inst.label,
                semantic: inst.semantic,
                flags,
                colors: colors.map_or(0, |c| c.0),
            });
        }

        let in_tree = self.push_scene_lights(&mut lights, &scene.lights);
        let bounds: Vec<LightBounds> = lights[..in_tree].iter().map(|l| l.1.expect("only directional lights lack bounds")).collect();
        let (nodes, leaf_of) = light_tree::build(&bounds);
        let mut packed: Vec<GpuLight> = lights.into_iter().map(|l| l.0).collect();
        for (l, leaf) in packed.iter_mut().zip(leaf_of) {
            l.node = leaf;
        }
        self.num_lights = packed.len() as u32;
        self.light_nodes_count = nodes.len() as u32;
        self.num_instances = instances.len() as u32;
        self.instance_labels = instances.iter().map(|i| i.label).collect();

        let mut rebind = upload(ctx, &mut self.instances, bytemuck::cast_slice(&instances));
        if self.hw.is_none() {
            rebind |= upload(ctx, &mut self.tlas_nodes, bytemuck::cast_slice(&tlas.nodes));
        }
        rebind |= upload(ctx, &mut self.lights, bytemuck::cast_slice(&packed));
        rebind |= upload(ctx, &mut self.light_nodes, bytemuck::cast_slice(&nodes));
        if self.hw.is_some() {
            rebind |= self.build_hw_tlas(ctx, &hw_instances)?;
        }
        Ok(rebind)
    }
}
