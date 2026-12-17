struct LightSample {
    wi: vec3f,
    dist: f32,
    radiance: vec3f,
    pdf: f32,
    no_mis: bool,
    n: vec3f,
}

const SPHERE_MIN_SIN2: f32 = 1e-6;

fn sphere_one_minus_cos(l: Light, p: vec3f) -> f32 {
    let r = l.a.w;
    let d = l.a.xyz - p;
    let sin2 = r * r / max(dot(d, d), 1e-20);
    if r <= 0.0 || sin2 < SPHERE_MIN_SIN2 || sin2 >= 1.0 {
        return 0.0;
    }
    return sin2 / (1.0 + sqrt(1.0 - sin2));
}

fn spot_falloff(l: Light, from_center: vec3f) -> f32 {
    if l.kind != LIGHT_SPOT {
        return 1.0;
    }
    return smoothstep(l.b.w, l.c.w, dot(from_center, l.b.xyz));
}

fn sphere_radiance(l: Light, p: vec3f) -> vec3f {
    let r = l.a.w;
    return l.emission.rgb / (PI * r * r) * spot_falloff(l, normalize(p - l.a.xyz));
}

struct SphereHit { index: u32, t: f32 }

fn hit_sphere_light(o: vec3f, d: vec3f, t_max: f32, enabled: bool) -> SphereHit {
    var h = SphereHit(NONE, t_max);
    if !enabled {
        return h;
    }
    let end = P.sphere_light_start + P.sphere_light_count;
    for (var i = P.sphere_light_start; i < end; i++) {
        let l = lights[i];
        let oc = o - l.a.xyz;
        if spot_falloff(l, normalize(oc)) <= 0.0 {
            continue;
        }
        let b = dot(oc, d);
        let c = dot(oc, oc) - l.a.w * l.a.w;
        let disc = b * b - c;
        if c <= 0.0 || disc < 0.0 {
            continue;
        }
        let t = -b - sqrt(disc);
        if t > 0.0 && t < h.t {
            h = SphereHit(i, t);
        }
    }
    return h;
}

struct LightContext { p: vec3f, n: vec3f, two_sided: bool }

fn cos_sub_clamped(sin_a: f32, cos_a: f32, sin_b: f32, cos_b: f32) -> f32 {
    return select(cos_a * cos_b + sin_a * sin_b, 1.0, cos_a > cos_b);
}

fn sin_sub_clamped(sin_a: f32, cos_a: f32, sin_b: f32, cos_b: f32) -> f32 {
    return select(sin_a * cos_b - cos_a * sin_b, 0.0, cos_a > cos_b);
}

// Conty Estevez & Kulla 2018.
fn light_importance(nd: LightNode, c: LightContext) -> f32 {
    if nd.phi <= 0.0 {
        return 0.0;
    }
    let center = 0.5 * (nd.min + nd.max);
    let r2 = 0.25 * dot(nd.max - nd.min, nd.max - nd.min);
    let to_p = c.p - center;
    let dist2 = dot(to_p, to_p);
    let wi = select(vec3f(0.0, 0.0, 1.0), to_p / sqrt(dist2), dist2 > 0.0);
    let cos_b = select(-1.0, sqrt(max(1.0 - r2 / dist2, 0.0)), dist2 > r2);
    let sin_b = sqrt(max(1.0 - cos_b * cos_b, 0.0));
    var cos_w = dot(nd.w, wi);
    if nd.two_sided != 0u {
        cos_w = abs(cos_w);
    }
    let sin_w = sqrt(max(1.0 - cos_w * cos_w, 0.0));
    let sin_o = sqrt(max(1.0 - nd.cos_o * nd.cos_o, 0.0));
    let cos_x = cos_sub_clamped(sin_w, cos_w, sin_o, nd.cos_o);
    let sin_x = sin_sub_clamped(sin_w, cos_w, sin_o, nd.cos_o);
    let cos_p = cos_sub_clamped(sin_x, cos_x, sin_b, cos_b);
    if cos_p <= nd.cos_e {
        return 0.0;
    }
    var cos_i = -dot(wi, c.n);
    if c.two_sided {
        cos_i = abs(cos_i);
    }
    let sin_i = sqrt(max(1.0 - cos_i * cos_i, 0.0));
    let cos_ip = max(cos_sub_clamped(sin_i, cos_i, sin_b, cos_b), 0.0);
    return nd.phi * cos_p * cos_ip / max(max(dist2, r2), 1e-12);
}

struct TreePick { light: u32, pmf: f32 }

fn sample_light_tree(c: LightContext, rng: ptr<function, Rng>) -> TreePick {
    var node = 0u;
    var pmf = 1.0;
    for (var depth = 0u; depth < LIGHT_TREE_DEPTH; depth++) {
        let nd = light_nodes[node];
        if (nd.child & LEAF_BIT) != 0u {
            return TreePick(nd.child & ~LEAF_BIT, pmf);
        }
        let a = light_importance(light_nodes[nd.child], c);
        let b = light_importance(light_nodes[nd.child + 1u], c);
        if a + b <= 0.0 {
            return TreePick(NONE, 0.0);
        }
        let p_a = a / (a + b);
        if rand1(rng) < p_a {
            node = nd.child;
            pmf *= p_a;
        } else {
            node = nd.child + 1u;
            pmf *= 1.0 - p_a;
        }
    }
    return TreePick(NONE, 0.0);
}

fn light_tree_pmf(i: u32, c: LightContext) -> f32 {
    var node = lights[i].node;
    var pmf = 1.0;
    for (var depth = 0u; depth < LIGHT_TREE_DEPTH; depth++) {
        let parent = light_nodes[node].parent;
        if parent == NONE {
            return pmf;
        }
        let first = light_nodes[parent].child;
        let a = light_importance(light_nodes[first], c);
        let b = light_importance(light_nodes[first + 1u], c);
        let mine = select(b, a, node == first);
        if mine <= 0.0 {
            return 0.0;
        }
        pmf *= mine / (a + b);
        node = parent;
    }
    return 0.0;
}

fn directional_weight(l: Light, c: LightContext) -> f32 {
    var cos_i = -dot(l.a.xyz, c.n);
    if c.two_sided {
        cos_i = abs(cos_i);
    }
    let sin_i = sqrt(max(1.0 - cos_i * cos_i, 0.0));
    let sin_r = sqrt(max(1.0 - l.a.w * l.a.w, 0.0));
    return luminance(l.emission.rgb) * max(cos_sub_clamped(sin_i, cos_i, sin_r, l.a.w), 0.0);
}

fn directional_total(c: LightContext) -> f32 {
    var e = 0.0;
    for (var k = 0u; k < P.directional_count; k++) {
        e += directional_weight(lights[P.directional_start + k], c);
    }
    return e;
}

fn tree_probability(c: LightContext) -> f32 {
    if P.light_node_count == 0u {
        return 0.0;
    }
    if P.directional_count == 0u {
        return 1.0;
    }
    let t = light_importance(light_nodes[0], c) / (4.0 * PI);
    let e = directional_total(c);
    return select(0.0, t / (t + e), t + e > 0.0);
}

fn light_select_pdf(i: u32, c: LightContext) -> f32 {
    let p_tree = tree_probability(c);
    return select(0.0, p_tree * light_tree_pmf(i, c), p_tree > 0.0);
}

fn sphere_light_pdf(i: u32, p: vec3f, c: LightContext) -> f32 {
    let omc = sphere_one_minus_cos(lights[i], p);
    return select(0.0, light_select_pdf(i, c) / (TAU * omc), omc > 0.0);
}

fn rotate_y(d: vec3f, angle: f32) -> vec3f {
    let c = cos(angle);
    let s = sin(angle);
    return vec3f(c * d.x + s * d.z, d.y, -s * d.x + c * d.z);
}

fn env_uv(d_world: vec3f) -> vec2f {
    let d = rotate_y(d_world, -P.env_rotation);
    return vec2f(0.5 + atan2(d.x, -d.z) / TAU, acos(clamp(d.y, -1.0, 1.0)) * INV_PI);
}

fn env_direction(uv: vec2f) -> vec3f {
    let phi = (uv.x - 0.5) * TAU;
    let theta = uv.y * PI;
    let st = sin(theta);
    return rotate_y(vec3f(st * sin(phi), cos(theta), -st * cos(phi)), P.env_rotation);
}

fn env_radiance(d: vec3f) -> vec3f {
    if P.env_mode == 0u {
        return P.env_color;
    }
    return textureSampleLevel(env_map, env_sampler, env_uv(d), 0.0).rgb * P.env_color;
}

const ENV_CDF_TOTAL = 2147483648.0;

struct EnvCell { index: u32, share: f32, offset: f32 }

fn env_row_cdf(y: u32) -> u32 {
    return P.env_height + 1u + y * (P.env_width + 1u);
}

fn env_share(first: u32, i: u32) -> f32 {
    return f32(env_cdf[first + i + 1u] - env_cdf[first + i]) / ENV_CDF_TOTAL;
}

fn pick_env_cell(first: u32, count: u32, bits: u32) -> EnvCell {
    let at = bits >> 1u;
    var lo = 0u;
    var hi = count;
    while hi - lo > 1u {
        let mid = (lo + hi) / 2u;
        if env_cdf[first + mid] <= at {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let start = env_cdf[first + lo];
    let width = f32(env_cdf[first + lo + 1u] - start);
    return EnvCell(lo, width / ENV_CDF_TOTAL, (f32(at - start) + 0.5) / width);
}

fn env_texel_pdf(share: f32, sin_theta: f32) -> f32 {
    return share * f32(P.env_width * P.env_height) / (2.0 * PI * PI * sin_theta);
}

fn env_pdf(d: vec3f) -> f32 {
    if P.env_mode == 0u {
        return 1.0 / (4.0 * PI);
    }
    let w = P.env_width;
    let h = P.env_height;
    let uv = env_uv(d);
    let x = min(u32(uv.x * f32(w)), w - 1u);
    let y = min(u32(uv.y * f32(h)), h - 1u);
    let sin_theta = sin(uv.y * PI);
    if sin_theta <= 0.0 {
        return 0.0;
    }
    return env_texel_pdf(env_share(0u, y) * env_share(env_row_cdf(y), x), sin_theta);
}

fn sample_env(rng: ptr<function, Rng>) -> LightSample {
    var s: LightSample;
    s.dist = INF;
    s.no_mis = false;
    let bits = rand2_bits(rng);
    if P.env_mode == 0u {
        s.wi = sample_sphere(vec2f(hash_unit(bits.x), hash_unit(bits.y)));
        s.pdf = 1.0 / (4.0 * PI);
        s.radiance = P.env_color;
        return s;
    }
    let row = pick_env_cell(0u, P.env_height, bits.y);
    let column = pick_env_cell(env_row_cdf(row.index), P.env_width, bits.x);
    let texel = vec2f(f32(column.index) + column.offset, f32(row.index) + row.offset);
    let uv = texel / vec2f(f32(P.env_width), f32(P.env_height));
    let sin_theta = sin(uv.y * PI);
    s.wi = env_direction(uv);
    s.pdf = select(0.0, env_texel_pdf(row.share * column.share, sin_theta), sin_theta > 0.0);
    s.radiance = env_radiance(s.wi);
    return s;
}

fn sample_emitter(c: LightContext, rng: ptr<function, Rng>) -> LightSample {
    var s: LightSample;
    s.pdf = 0.0;
    let p = c.p;
    let p_tree = tree_probability(c);
    var i = NONE;
    var select_pdf = 0.0;
    if rand1(rng) < p_tree {
        let pick = sample_light_tree(c, rng);
        i = pick.light;
        select_pdf = p_tree * pick.pmf;
    } else {
        let total = directional_total(c);
        var u = rand1(rng) * total;
        for (var k = 0u; k < P.directional_count && total > 0.0; k++) {
            let w = directional_weight(lights[P.directional_start + k], c);
            if u < w || k + 1u == P.directional_count {
                i = P.directional_start + k;
                select_pdf = (1.0 - p_tree) * w / total;
                break;
            }
            u -= w;
        }
    }
    if i == NONE || select_pdf <= 0.0 {
        return s;
    }
    let l = lights[i];
    let u = rand2(rng);
    s.no_mis = l.kind != LIGHT_TRIANGLE;
    switch l.kind {
        case LIGHT_TRIANGLE: {
            let su = sqrt(u.x);
            let b0 = 1.0 - su;
            let b1 = u.y * su;
            let q = l.a.xyz * b0 + l.b.xyz * b1 + l.c.xyz * (1.0 - b0 - b1);
            let d = q - p;
            let dist2 = dot(d, d);
            s.dist = sqrt(dist2);
            s.wi = d / s.dist;
            s.n = normalize(cross(l.b.xyz - l.a.xyz, l.c.xyz - l.a.xyz));
            let cos_l = abs(dot(s.n, s.wi));
            if cos_l > 1e-6 && l.area > 0.0 {
                s.pdf = select_pdf * dist2 / (cos_l * l.area);
                s.radiance = l.emission.rgb;
            }
        }
        case LIGHT_POINT, LIGHT_SPOT: {
            let d = l.a.xyz - p;
            let dist2 = max(dot(d, d), 1e-12);
            let omc = sphere_one_minus_cos(l, p);
            if omc > 0.0 {
                s.wi = onb(d / sqrt(dist2)) * sample_cone(u, 1.0 - omc);
                let b = dot(s.wi, d);
                s.dist = b - sqrt(max(b * b - dist2 + l.a.w * l.a.w, 0.0));
                s.pdf = select_pdf / (TAU * omc);
                s.radiance = sphere_radiance(l, p);
                s.no_mis = false;
            } else {
                s.dist = sqrt(dist2);
                s.wi = d / s.dist;
                s.pdf = select_pdf;
                s.radiance = l.emission.rgb / dist2 * spot_falloff(l, -s.wi);
            }
        }
        default: {
            let cos_max = l.a.w;
            s.dist = INF;
            if cos_max < 0.9999999 {
                let solid_angle = TAU * (1.0 - cos_max);
                s.wi = onb(-l.a.xyz) * sample_cone(u, cos_max);
                s.pdf = select_pdf / solid_angle;
                s.radiance = l.emission.rgb / solid_angle;
            } else {
                s.wi = -l.a.xyz;
                s.pdf = select_pdf;
                s.radiance = l.emission.rgb;
            }
        }
    }
    return s;
}

fn emitter_pdf(inst: Instance, prim: u32, t: f32, wi: vec3f, ng: vec3f, c: LightContext) -> f32 {
    if inst.light_offset == NONE {
        return 0.0;
    }
    let i = inst.light_offset + prim - inst.tri_base;
    let l = lights[i];
    let cos_l = abs(dot(ng, wi));
    if cos_l <= 1e-6 || l.area <= 0.0 {
        return 0.0;
    }
    return light_select_pdf(i, c) * t * t / (cos_l * l.area);
}
