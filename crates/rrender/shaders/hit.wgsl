struct Hit { t: f32, u: f32, v: f32, inst: u32, prim: u32 }

fn occluded(o: vec3f, d: vec3f, tmax: f32, rnd: f32) -> bool {
    return trace(o, d, tmax, true, rnd).inst != NONE;
}

const FREE_THIN_GLASS_LAYERS: u32 = 8u;
const FINEST_LOD: f32 = -20.0;
const GRAZING_COSINE: f32 = 0.01;

fn is_thin_glass(hit: Hit) -> bool {
    return (instances[hit.inst].flags & INSTANCE_THIN_GLASS) != 0u;
}

struct ThinGlass { clear: bool, reflectance: f32, transmittance: vec3f }

fn thin_glass_at(hit: Hit, o: vec3f, d: vec3f, cone_width: f32) -> ThinGlass {
    let inst = instances[hit.inst];
    let m = materials[inst.material];
    let r = thin_reflectance(fresnel_dielectric(abs(dot(d, geometric_normal(hit))), m.params.z));
    if finish_layer_count(m) > 0u {
        let s = get_surface(Ray(o, d), hit);
        let finished = eval_material(s, cone_width, dot(d, s.ng));
        let clear = finished.roughness * finished.roughness < ALPHA_MIN && finished.metallic <= 0.0 && finished.clearcoat <= 0.0;
        return ThinGlass(clear, r, (1.0 - r) * finished.base);
    }
    let tri = tris[hit.prim];
    var tint = m.base_color.rgb * vertex_color(inst, tri, hit.u, hit.v).rgb;
    if m.tex.x != NONE {
        let uv = tri_uv(tri, hit.u, hit.v) * material_uv_scale(m);
        tint *= sample_color_texture(m.tex.x, uv, FINEST_LOD).rgb;
    }
    return ThinGlass(true, r, (1.0 - r) * tint);
}

fn transmittance(o: vec3f, d: vec3f, tmax: f32, rnd: f32, max_layers: u32) -> vec3f {
    var hit = trace(o, d, tmax, true, rnd);
    if hit.inst == NONE {
        return vec3f(1.0);
    }
    if !is_thin_glass(hit) {
        return vec3f(0.0);
    }
    var tr = vec3f(1.0);
    var passed = 0.0;
    for (var layer = 0u; layer <= max_layers; layer++) {
        let origin = o + d * passed;
        hit = trace(origin, d, tmax - passed, false, rnd);
        if hit.inst == NONE {
            return tr;
        }
        if !is_thin_glass(hit) || layer == max_layers {
            break;
        }
        let glass = thin_glass_at(hit, origin, d, 0.0);
        if !glass.clear {
            break;
        }
        tr *= glass.transmittance;
        if max3(tr) <= 0.0 {
            break;
        }
        let p = origin + d * hit.t;
        let ng = geometric_normal(hit);
        let clearance = distance(offset_origin(p, ng, d), p);
        passed += hit.t + clearance / max(abs(dot(d, ng)), GRAZING_COSINE);
    }
    return vec3f(0.0);
}

fn geometric_normal(hit: Hit) -> vec3f {
    let inst = instances[hit.inst];
    let tri = tris[hit.prim];
    return normalize(xform_normal(inst.w2o0, inst.w2o1, inst.w2o2, cross(tri.e1, tri.e2)));
}

fn tri_uv(tri: Tri, u: f32, v: f32) -> vec2f {
    let a = vertices[tri.i0];
    let b = vertices[tri.i1];
    let c = vertices[tri.i2];
    return vec2f(a.u, a.v) * (1.0 - u - v) + vec2f(b.u, b.v) * u + vec2f(c.u, c.v) * v;
}

fn vertex_color(inst: Instance, tri: Tri, u: f32, v: f32) -> vec4f {
    if (inst.flags & INSTANCE_VERTEX_COLOR) == 0u {
        return vec4f(1.0);
    }
    let a = vertex_colors[tri.i0 + inst.colors];
    let b = vertex_colors[tri.i1 + inst.colors];
    let c = vertex_colors[tri.i2 + inst.colors];
    return unpack_color(a) * (1.0 - u - v) + unpack_color(b) * u + unpack_color(c) * v;
}

fn unpack_color(x: vec2u) -> vec4f {
    return vec4f(unpack2x16unorm(x.x), unpack2x16unorm(x.y));
}

const ALPHA_CUT_AT_HALF: f32 = -1.0;

fn blend_threshold(rnd: f32, inst_index: u32, prim: u32) -> f32 {
    if rnd < 0.0 {
        return 0.5;
    }
    return hash_unit(hash_u32(bitcast<u32>(rnd) ^ hash_u32(prim ^ hash_u32(inst_index))));
}

fn alpha_accepts(inst_index: u32, prim: u32, u: f32, v: f32, rnd: f32) -> bool {
    let inst = instances[inst_index];
    let tri = tris[prim];
    let m = materials[inst.material];
    var alpha = m.base_color.a * vertex_color(inst, tri, u, v).a;
    if m.tex.x != NONE {
        alpha *= sample_texture(m.tex.x, tri_uv(tri, u, v) * material_uv_scale(m), FINEST_LOD).a;
    }
    if (m.tex2.y & MAT_ALPHA_MASK) != 0u {
        return alpha >= m.params2.y;
    }
    return alpha > blend_threshold(rnd, inst_index, prim);
}
