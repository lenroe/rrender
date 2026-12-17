const PI: f32 = 3.14159265358979;
const TAU: f32 = 6.28318530717959;
const INV_PI: f32 = 0.318309886183791;
const INF: f32 = 1e30;

struct Params {
    cam_origin: vec3f, aperture_radius: f32,
    cam_right: vec3f, focus_distance: f32,
    cam_up: vec3f, fx: f32,
    cam_forward: vec3f, fy: f32,
    cx: f32, cy: f32, pixel_spread: f32, lens_model: u32,
    k1: f32, k2: f32, k3: f32, padding: u32,
    p1: f32, p2: f32, width: u32, height: u32,
    env_color: vec3f, env_rotation: f32,
    sample_offset: u32, seed: u32, max_bounces: u32, samples_this_pass: u32,
    num_lights: u32, env_mode: u32, env_width: u32, env_height: u32,
    num_instances: u32, flags: u32, clamp_indirect: f32, env_sampling: f32,
    regularize: f32, view_mode: u32, accumulated: u32, outputs: u32,
    exposure: f32, depth_reference: f32, sphere_light_start: u32, sphere_light_count: u32,
    sensor_emitter: vec3f, sensor_occlusion: u32,
    mirror_roughness: f32, min_reflectance: f32, transparent_response: u32, mirror_response: u32,
    light_node_count: u32, directional_start: u32, directional_count: u32, row_offset: u32,
}

struct Vertex { p: vec3f, u: f32, n: vec3f, v: f32 }
struct Tri { v0: vec3f, i0: u32, e1: vec3f, i1: u32, e2: vec3f, i2: u32 }
struct Node {
    a_min: vec3f, a_ref: u32, a_max: vec3f, a_count: u32,
    b_min: vec3f, b_ref: u32, b_max: vec3f, b_count: u32,
}
struct Instance {
    w2o0: vec4f, w2o1: vec4f, w2o2: vec4f,
    o2w0: vec4f, o2w1: vec4f, o2w2: vec4f,
    blas_root: u32, tri_base: u32, material: u32, light_offset: u32,
    label: u32, semantic: u32, flags: u32,
    colors: u32,
}
struct Material {
    base_color: vec4f,
    emission: vec4f,
    absorption: vec4f,
    params: vec4f,
    params2: vec4f,
    tex: vec4u,
    tex2: vec4u,
    coat_aniso: vec4f,
    sheen: vec4f,
    sheen_tex: vec4u,
    subsurface: vec4f,
    film_uv: vec4f,
}
struct FinishLayer {
    kind: vec4u,
    mask: vec4f,
    targets: vec4f,
    color: vec4f,
    film: vec4f,
}
struct Light { a: vec4f, b: vec4f, c: vec4f, emission: vec4f, kind: u32, node: u32, pad: f32, area: f32 }
struct LightNode {
    min: vec3f, phi: f32,
    max: vec3f, cos_o: f32,
    w: vec3f, cos_e: f32,
    child: u32, parent: u32, two_sided: u32, pad: u32,
}
struct Aov { normal: vec3f, depth: f32, albedo: vec3f, dist: f32, ids: vec4u }

@group(0) @binding(0) var<uniform> P: Params;
@group(0) @binding(1) var<storage, read> vertices: array<Vertex>;
@group(0) @binding(2) var<storage, read> tris: array<Tri>;
@group(0) @binding(3) var<storage, read> blas: array<Node>;
@group(0) @binding(4) var<storage, read> tlas: array<Node>;
@group(0) @binding(5) var<storage, read> instances: array<Instance>;
@group(0) @binding(6) var<storage, read> materials: array<Material>;
@group(0) @binding(7) var<storage, read> lights: array<Light>;
@group(0) @binding(8) var<storage, read> env_cdf: array<u32>;
@group(0) @binding(9) var tex_sampler: sampler;
@group(0) @binding(10) var env_sampler: sampler;
@group(0) @binding(11) var env_map: texture_2d<f32>;
@group(0) @binding(12) var tex0: texture_2d_array<f32>;
@group(0) @binding(13) var tex1: texture_2d_array<f32>;
@group(0) @binding(14) var tex2: texture_2d_array<f32>;
@group(0) @binding(15) var tex3: texture_2d_array<f32>;
@group(0) @binding(16) var tex4: texture_2d_array<f32>;
@group(0) @binding(17) var<uniform> bsdf_tables: array<vec4f, (GGX_TABLE * GGX_TABLE + 3u * SHEEN_TABLE * SHEEN_TABLE) / 4u>;
@group(0) @binding(19) var<storage, read> finish_layers: array<FinishLayer>;
@group(0) @binding(20) var<storage, read> light_nodes: array<LightNode>;
@group(0) @binding(21) var<storage, read> vertex_colors: array<vec2u>;
@group(0) @binding(22) var tex0_srgb: texture_2d_array<f32>;
@group(0) @binding(23) var tex1_srgb: texture_2d_array<f32>;
@group(0) @binding(24) var tex2_srgb: texture_2d_array<f32>;
@group(0) @binding(25) var tex3_srgb: texture_2d_array<f32>;
@group(0) @binding(26) var tex4_srgb: texture_2d_array<f32>;

@group(1) @binding(0) var<storage, read_write> accum: array<vec4f>;
@group(1) @binding(1) var<storage, read_write> aovs: array<Aov>;
@group(1) @binding(2) var display: texture_storage_2d<rgba8unorm, write>;
@group(1) @binding(3) var<storage, read_write> packed: array<u32>;
@group(1) @binding(4) var<storage, read_write> aux_accum: array<vec4f>;

fn samples_in_row(y: u32) -> u32 {
    return P.accumulated + select(0u, P.samples_this_pass, y < P.row_offset);
}

struct Ray { o: vec3f, d: vec3f }

fn luminance(c: vec3f) -> f32 {
    return dot(c, vec3f(0.2126, 0.7152, 0.0722));
}

fn max3(v: vec3f) -> f32 {
    return max(v.x, max(v.y, v.z));
}

fn xform_point(r0: vec4f, r1: vec4f, r2: vec4f, p: vec3f) -> vec3f {
    return vec3f(dot(r0.xyz, p) + r0.w, dot(r1.xyz, p) + r1.w, dot(r2.xyz, p) + r2.w);
}

fn xform_vector(r0: vec4f, r1: vec4f, r2: vec4f, v: vec3f) -> vec3f {
    return vec3f(dot(r0.xyz, v), dot(r1.xyz, v), dot(r2.xyz, v));
}

fn xform_normal(w0: vec4f, w1: vec4f, w2: vec4f, n: vec3f) -> vec3f {
    return w0.xyz * n.x + w1.xyz * n.y + w2.xyz * n.z;
}

fn is_finite3(v: vec3f) -> bool {
    let e = bitcast<vec3u>(v) & vec3u(0x7f800000u);
    return all(e != vec3u(0x7f800000u));
}

fn linear_to_srgb(c: vec3f) -> vec3f {
    let x = clamp(c, vec3f(0.0), vec3f(1.0));
    return select(x * 12.92, 1.055 * pow(x, vec3f(1.0 / 2.4)) - 0.055, x > vec3f(0.0031308));
}
