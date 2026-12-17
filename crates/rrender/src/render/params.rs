use bytemuck::{Pod, Zeroable};
use glam::Vec3;

use super::{Outputs, RenderSettings};
use crate::gpu::{self, SceneGpu};
use crate::scene::{Camera, Distortion};
use crate::sensor::SensorResponse;

pub(crate) const FLAG_SHOW_ENV: u32 = 1;
pub(crate) const FLAG_DEPTH_THROUGH_TRANSMISSIVE: u32 = 2;
pub(crate) const FLAG_DEPTH_SENSOR: u32 = 4;
pub(crate) const FLAG_MULTISCATTER: u32 = 8;
pub(crate) const FLAG_SHOW_LIGHTS: u32 = 16;

#[repr(C)]
#[derive(Clone, Copy, Debug, Pod, Zeroable, PartialEq)]
pub(crate) struct Params {
    pub cam_origin: [f32; 3],
    pub aperture_radius: f32,
    pub cam_right: [f32; 3],
    pub focus_distance: f32,
    pub cam_up: [f32; 3],
    pub fx: f32,
    pub cam_forward: [f32; 3],
    pub fy: f32,
    pub cx: f32,
    pub cy: f32,
    pub pixel_spread: f32,
    pub lens_model: u32,
    pub k1: f32,
    pub k2: f32,
    pub k3: f32,
    pub padding: u32,
    pub p1: f32,
    pub p2: f32,
    pub width: u32,
    pub height: u32,
    pub env_color: [f32; 3],
    pub env_rotation: f32,
    pub sample_offset: u32,
    pub seed: u32,
    pub max_bounces: u32,
    pub samples_this_pass: u32,
    pub num_lights: u32,
    pub env_mode: u32,
    pub env_width: u32,
    pub env_height: u32,
    pub num_instances: u32,
    pub flags: u32,
    pub clamp_indirect: f32,
    pub env_sampling: f32,
    pub regularize: f32,
    pub view_mode: u32,
    pub accumulated: u32,
    pub outputs: u32,
    pub exposure: f32,
    pub depth_reference: f32,
    pub sphere_light_start: u32,
    pub sphere_light_count: u32,
    pub sensor_emitter: [f32; 3],
    pub sensor_occlusion: u32,
    pub mirror_roughness: f32,
    pub min_reflectance: f32,
    pub transparent_response: u32,
    pub mirror_response: u32,
    pub light_node_count: u32,
    pub directional_start: u32,
    pub directional_count: u32,
    pub row_offset: u32,
}

impl Params {
    pub fn new(camera: &Camera, settings: &RenderSettings, scene: &SceneGpu) -> Self {
        let t = camera.transform;
        let mut p = Self {
            cam_origin: Vec3::from(t.translation).to_array(),
            aperture_radius: camera.aperture_radius,
            cam_right: Vec3::from(t.matrix3.x_axis).to_array(),
            focus_distance: camera.focus_distance,
            cam_up: Vec3::from(t.matrix3.y_axis).to_array(),
            fx: camera.fx,
            cam_forward: (-Vec3::from(t.matrix3.z_axis)).to_array(),
            fy: camera.fy,
            cx: camera.cx,
            cy: camera.cy,
            pixel_spread: 1.0 / camera.fy,
            width: camera.width,
            height: camera.height,
            env_color: scene.env_color.to_array(),
            env_rotation: scene.env_rotation,
            seed: settings.seed,
            max_bounces: settings.max_bounces,
            num_lights: scene.num_lights,
            sphere_light_start: scene.sphere_lights[0],
            sphere_light_count: scene.sphere_lights[1],
            light_node_count: scene.light_nodes_count,
            directional_start: scene.directional_lights[0],
            directional_count: scene.directional_lights[1],
            env_mode: scene.env_mode,
            env_width: scene.env_size[0],
            env_height: scene.env_size[1],
            num_instances: scene.num_instances,
            clamp_indirect: settings.clamp_indirect,
            env_sampling: scene.env_sampling,
            regularize: settings.regularize,
            ..Self::zeroed()
        };
        let flag = |on: bool, bit: u32| if on { bit } else { 0 };
        p.flags = flag(settings.show_environment, FLAG_SHOW_ENV)
            | flag(settings.depth_through_transmissive, FLAG_DEPTH_THROUGH_TRANSMISSIVE)
            | flag(settings.depth_sensor.is_some(), FLAG_DEPTH_SENSOR)
            | flag(settings.multiscatter, FLAG_MULTISCATTER)
            | flag(settings.show_lights, FLAG_SHOW_LIGHTS);
        match camera.distortion {
            Distortion::None => {}
            Distortion::BrownConrady { k1, k2, p1, p2, k3 } => {
                (p.lens_model, p.k1, p.k2, p.k3, p.p1, p.p2) = (1, k1, k2, k3, p1, p2);
            }
        }
        if let Some(d) = &settings.depth_sensor {
            p.sensor_emitter = t.transform_point3(d.emitter_offset).to_array();
            p.sensor_occlusion = (d.emitter_offset != Vec3::ZERO) as u32;
            p.mirror_roughness = d.mirror_roughness;
            p.min_reflectance = d.min_reflectance;
            p.transparent_response = d.transparent as u32;
            p.mirror_response = d.mirror as u32;
        }
        p
    }

    pub fn has_sensor(&self) -> bool {
        self.flags & FLAG_DEPTH_SENSOR != 0
    }
}

fn shared_constants() -> String {
    let constants: &[(&str, u32)] = &[
        ("NONE", gpu::NONE),
        ("WORKGROUP", super::WORKGROUP),
        ("LEAF_BIT", crate::bvh::LEAF_BIT),
        ("BVH_STACK", crate::bvh::TRAVERSAL_STACK),
        ("LIGHT_TREE_DEPTH", gpu::LIGHT_TREE_DEPTH),
        ("GGX_TABLE", gpu::GGX_TABLE as u32),
        ("SHEEN_TABLE", gpu::SHEEN_TABLE as u32),
        ("INSTANCE_ALPHA_TEST", gpu::INSTANCE_ALPHA_TEST),
        ("INSTANCE_THIN_GLASS", gpu::INSTANCE_THIN_GLASS),
        ("INSTANCE_VERTEX_COLOR", gpu::INSTANCE_VERTEX_COLOR),
        ("MAT_THIN", gpu::MAT_THIN),
        ("MAT_ALPHA_MASK", gpu::MAT_ALPHA_MASK),
        ("FINISH_NOISE", gpu::FINISH_NOISE),
        ("FINISH_SCRATCHES", gpu::FINISH_SCRATCHES),
        ("FINISH_CELLS", gpu::FINISH_CELLS),
        ("FINISH_GROOVES", gpu::FINISH_GROOVES),
        ("FINISH_COLOR", gpu::FINISH_COLOR),
        ("FINISH_ROUGHNESS", gpu::FINISH_ROUGHNESS),
        ("FINISH_METALLIC", gpu::FINISH_METALLIC),
        ("FINISH_CLEARCOAT", gpu::FINISH_CLEARCOAT),
        ("FINISH_THIN_FILM", gpu::FINISH_THIN_FILM),
        ("LIGHT_TRIANGLE", gpu::LIGHT_TRIANGLE),
        ("LIGHT_POINT", gpu::LIGHT_POINT),
        ("LIGHT_SPOT", gpu::LIGHT_SPOT),
        ("FLAG_SHOW_ENV", FLAG_SHOW_ENV),
        ("FLAG_DEPTH_THROUGH_TRANSMISSIVE", FLAG_DEPTH_THROUGH_TRANSMISSIVE),
        ("FLAG_DEPTH_SENSOR", FLAG_DEPTH_SENSOR),
        ("FLAG_MULTISCATTER", FLAG_MULTISCATTER),
        ("FLAG_SHOW_LIGHTS", FLAG_SHOW_LIGHTS),
        ("RESPONSE_SURFACE", SensorResponse::Surface as u32),
        ("RESPONSE_INVALID", SensorResponse::Invalid as u32),
        ("OUT_COLOR", Outputs::COLOR.0),
        ("OUT_DEPTH", Outputs::DEPTH.0),
        ("OUT_DISTANCE", Outputs::DISTANCE.0),
        ("OUT_NORMAL", Outputs::NORMAL.0),
        ("OUT_ALBEDO", Outputs::ALBEDO.0),
        ("OUT_IDS", Outputs::IDS.0),
        ("OUT_SENSOR_DEPTH", Outputs::SENSOR_DEPTH.0),
        ("OUT_AUX_ALBEDO", Outputs::AUX_ALBEDO.0),
        ("OUT_AUX_NORMAL", Outputs::AUX_NORMAL.0),
    ];
    let mut wgsl: String = constants.iter().map(|(name, v)| format!("const {name}: u32 = {v}u;\n")).collect();
    wgsl.push_str(&format!("const GGX_TABLE_MAX_ALPHA: f32 = {:?};\n", gpu::GGX_TABLE_MAX_ALPHA));
    wgsl
}

pub(crate) fn shader_source(hardware_ray_tracing: bool) -> String {
    let mut s = String::new();
    if hardware_ray_tracing {
        s.push_str("enable wgpu_ray_query;\n");
    }
    s.push_str(&shared_constants());
    for part in [
        include_str!("../../shaders/common.wgsl"),
        include_str!("../../shaders/sampling.wgsl"),
        include_str!("../../shaders/hit.wgsl"),
        if hardware_ray_tracing { include_str!("../../shaders/trace_hw.wgsl") } else { include_str!("../../shaders/trace_sw.wgsl") },
        include_str!("../../shaders/surface.wgsl"),
        include_str!("../../shaders/bsdf.wgsl"),
        include_str!("../../shaders/lights.wgsl"),
        include_str!("../../shaders/subsurface.wgsl"),
        include_str!("../../shaders/integrator.wgsl"),
        include_str!("../../shaders/resolve.wgsl"),
        include_str!("../../shaders/pack.wgsl"),
        include_str!("../../shaders/masks.wgsl"),
    ] {
        s.push_str(part);
    }
    s
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::mem::offset_of;

    #[test]
    fn layout_matches_wgsl() {
        let module = naga::front::wgsl::parse_str(&shader_source(false)).expect("shader parses");
        let mut layouter = naga::proc::Layouter::default();
        layouter.update(module.to_ctx()).unwrap();
        let (handle, ty) = module.types.iter().find(|(_, t)| t.name.as_deref() == Some("Params")).expect("Params");
        let naga::TypeInner::Struct { members, span } = &ty.inner else { panic!("Params is a struct") };
        assert_eq!(*span as usize, size_of::<Params>(), "struct size");
        assert_eq!(layouter[handle].size as usize, size_of::<Params>());
        macro_rules! check {
            ($($field:ident),* $(,)?) => {{
                let rust = [$((stringify!($field), offset_of!(Params, $field))),*];
                assert_eq!(rust.len(), members.len(), "field count");
                for ((name, offset), member) in rust.iter().zip(members) {
                    assert_eq!(member.name.as_deref(), Some(*name), "field order");
                    assert_eq!(member.offset as usize, *offset, "offset of {name}");
                }
            }};
        }
        check!(
            cam_origin,
            aperture_radius,
            cam_right,
            focus_distance,
            cam_up,
            fx,
            cam_forward,
            fy,
            cx,
            cy,
            pixel_spread,
            lens_model,
            k1,
            k2,
            k3,
            padding,
            p1,
            p2,
            width,
            height,
            env_color,
            env_rotation,
            sample_offset,
            seed,
            max_bounces,
            samples_this_pass,
            num_lights,
            env_mode,
            env_width,
            env_height,
            num_instances,
            flags,
            clamp_indirect,
            env_sampling,
            regularize,
            view_mode,
            accumulated,
            outputs,
            exposure,
            depth_reference,
            sphere_light_start,
            sphere_light_count,
            sensor_emitter,
            sensor_occlusion,
            mirror_roughness,
            min_reflectance,
            transparent_response,
            mirror_response,
            light_node_count,
            directional_start,
            directional_count,
            row_offset,
        );
    }

    #[test]
    fn hardware_variant_parses() {
        naga::front::wgsl::parse_str(&shader_source(true)).expect("ray-query shader parses");
    }
}
