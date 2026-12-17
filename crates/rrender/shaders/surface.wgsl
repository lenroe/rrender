struct Surface {
    p: vec3f,
    ng: vec3f,
    ns: vec3f,
    tangent: vec3f,
    bitangent: vec3f,
    uv: vec2f,
    color: vec4f,
    front: bool,
    material: u32,
    inst: u32,
    p_wear: vec3f,
    lod_base: f32,
}

fn get_surface(ray: Ray, hit: Hit) -> Surface {
    let inst = instances[hit.inst];
    let tri = tris[hit.prim];
    let a = vertices[tri.i0];
    let b = vertices[tri.i1];
    let c = vertices[tri.i2];
    let w = 1.0 - hit.u - hit.v;

    var s: Surface;
    s.p = ray.o + ray.d * hit.t;
    s.ng = geometric_normal(hit);
    let ns = a.n * w + b.n * hit.u + c.n * hit.v;
    s.ns = normalize(xform_normal(inst.w2o0, inst.w2o1, inst.w2o2, ns));
    if dot(s.ns, s.ns) != dot(s.ns, s.ns) || dot(s.ns, s.ns) < 0.5 {
        s.ns = s.ng;
    }
    s.front = dot(s.ng, ray.d) < 0.0;
    s.material = inst.material;
    s.inst = hit.inst;
    let seed = hash_u32(inst.label * 0x9e3779b9u + 0x632be5abu);
    s.p_wear = xform_point(inst.w2o0, inst.w2o1, inst.w2o2, s.p) + vec3f(hash_unit(seed), hash_unit(hash_u32(seed)), hash_unit(hash_u32(seed + 1u))) * 97.0;

    let uv0 = vec2f(a.u, a.v);
    let duv1 = vec2f(b.u, b.v) - uv0;
    let duv2 = vec2f(c.u, c.v) - uv0;
    s.uv = uv0 * w + vec2f(b.u, b.v) * hit.u + vec2f(c.u, c.v) * hit.v;
    s.color = vertex_color(inst, tri, hit.u, hit.v);

    let e1 = xform_vector(inst.o2w0, inst.o2w1, inst.o2w2, tri.e1);
    let e2 = xform_vector(inst.o2w0, inst.o2w1, inst.o2w2, tri.e2);
    let det = duv1.x * duv2.y - duv1.y * duv2.x;
    if abs(det) > 1e-12 {
        s.tangent = (e1 * duv2.y - e2 * duv1.y) / det;
        s.bitangent = (e2 * duv1.x - e1 * duv2.x) / det;
    } else {
        let f = onb(s.ns);
        s.tangent = f[0];
        s.bitangent = f[1];
    }
    let world_area = length(cross(e1, e2));
    s.lod_base = 0.5 * log2(max(abs(det), 1e-20) / max(world_area, 1e-20));
    return s;
}

fn material_uv_scale(m: Material) -> vec2f {
    return m.film_uv.zw;
}

fn finish_layer_count(m: Material) -> u32 {
    return m.tex2.w;
}

fn sample_texture(r: u32, uv: vec2f, lod_base: f32) -> vec4f {
    let bucket = r >> 24u;
    let layer = i32(r & 0xffffffu);
    let lod = max(lod_base + 8.0 + f32(bucket), 0.0);
    switch bucket {
        case 0u: { return textureSampleLevel(tex0, tex_sampler, uv, layer, lod); }
        case 1u: { return textureSampleLevel(tex1, tex_sampler, uv, layer, lod); }
        case 2u: { return textureSampleLevel(tex2, tex_sampler, uv, layer, lod); }
        case 3u: { return textureSampleLevel(tex3, tex_sampler, uv, layer, lod); }
        default: { return textureSampleLevel(tex4, tex_sampler, uv, layer, lod); }
    }
}

fn sample_color_texture(r: u32, uv: vec2f, lod_base: f32) -> vec4f {
    let bucket = r >> 24u;
    let layer = i32(r & 0xffffffu);
    let lod = max(lod_base + 8.0 + f32(bucket), 0.0);
    switch bucket {
        case 0u: { return textureSampleLevel(tex0_srgb, tex_sampler, uv, layer, lod); }
        case 1u: { return textureSampleLevel(tex1_srgb, tex_sampler, uv, layer, lod); }
        case 2u: { return textureSampleLevel(tex2_srgb, tex_sampler, uv, layer, lod); }
        case 3u: { return textureSampleLevel(tex3_srgb, tex_sampler, uv, layer, lod); }
        default: { return textureSampleLevel(tex4_srgb, tex_sampler, uv, layer, lod); }
    }
}

struct MaterialSample {
    base: vec3f,
    metallic: f32,
    roughness: f32,
    ior: f32,
    transmission: f32,
    thin: bool,
    emission: vec3f,
    absorption: vec4f,
    n: vec3f,
    diffuse_scale: f32,
    clearcoat: f32,
    clearcoat_roughness: f32,
    sheen: vec3f,
    sheen_roughness: f32,
    subsurface: f32,
    subsurface_radius: vec3f,
    subsurface_anisotropy: f32,
    anisotropy: f32,
    tangent: vec3f,
    film_thickness: f32,
    film_ior: f32,
}

fn wear_hash3(c: vec3i) -> u32 {
    return hash_u32(u32(c.x) * 0x8da6b343u ^ u32(c.y) * 0xd8163841u ^ u32(c.z) * 0xcb1ab31fu);
}

fn value_noise(p: vec3f) -> vec4f {
    let i = vec3i(floor(p));
    let f = fract(p);
    let u = f * f * (3.0 - 2.0 * f);
    let du = 6.0 * f * (1.0 - f);
    var c: array<f32, 8>;
    for (var k = 0; k < 8; k++) {
        c[k] = hash_unit(wear_hash3(i + vec3i(k & 1, (k >> 1) & 1, (k >> 2) & 1)));
    }
    let x00 = mix(c[0], c[1], u.x);
    let x10 = mix(c[2], c[3], u.x);
    let x01 = mix(c[4], c[5], u.x);
    let x11 = mix(c[6], c[7], u.x);
    let y0 = mix(x00, x10, u.y);
    let y1 = mix(x01, x11, u.y);
    let dx = mix(mix(c[1] - c[0], c[3] - c[2], u.y), mix(c[5] - c[4], c[7] - c[6], u.y), u.z) * du.x;
    let dy = mix(x10 - x00, x11 - x01, u.z) * du.y;
    return vec4f(dx, dy, (y1 - y0) * du.z, mix(y0, y1, u.z));
}

fn fbm(p: vec3f, footprint: f32) -> vec4f {
    var sum = vec4f(0.0);
    var amp = 0.5;
    var q = p;
    var freq = 1.0;
    var period = 1.0;
    for (var o = 0; o < 4; o++) {
        if footprint > period {
            sum.w += amp * 0.5;
        } else {
            let n = value_noise(q);
            sum += amp * vec4f(n.xyz * freq, n.w);
        }
        q = q * 2.03 + vec3f(17.1, 5.3, 11.7);
        amp *= 0.5;
        freq *= 2.03;
        period *= 0.49;
    }
    return sum / 0.9375;
}

fn fbm_lines(x: f32, seed: u32, footprint: f32) -> vec2f {
    var sum = vec2f(0.0);
    var amp = 0.5;
    var q = x;
    var freq = 1.0;
    var period = 1.0;
    for (var o = 0u; o < 4u; o++) {
        if footprint > period {
            sum.x += amp * 0.5;
        } else {
            let i = floor(q);
            let f = q - i;
            let h = hash_u32(seed + o * 0x632be5abu) ^ (bitcast<u32>(i32(i)) * 0x8da6b343u);
            let a = hash_unit(hash_u32(h));
            let b = hash_unit(hash_u32(h + 0x8da6b343u));
            let u = f * f * (3.0 - 2.0 * f);
            sum += amp * vec2f(mix(a, b, u), (b - a) * 6.0 * f * (1.0 - f) * freq);
        }
        q = q * 2.03 + 7.3;
        amp *= 0.5;
        freq *= 2.03;
        period *= 0.49;
    }
    return sum / 0.9375;
}

struct Cell {
    value: f32,
    tilt: vec3f,
}

fn cell_at(q: vec3f) -> Cell {
    let base = vec3i(floor(q));
    var best = 1e9;
    var id = 0u;
    for (var k = 0; k < 27; k++) {
        let c = base + vec3i(k % 3 - 1, (k / 3) % 3 - 1, k / 9 - 1);
        let h = wear_hash3(c);
        let d = q - (vec3f(c) + vec3f(hash_unit(h), hash_unit(hash_u32(h)), hash_unit(hash_u32(h + 1u))));
        let d2 = dot(d, d);
        if d2 < best {
            best = d2;
            id = h;
        }
    }
    let h = hash_u32(id ^ 0x5bd1e995u);
    let dir = sample_sphere(vec2f(hash_unit(hash_u32(h)), hash_unit(hash_u32(h + 7u))));
    return Cell(hash_unit(h), dir * sqrt(hash_unit(hash_u32(h + 13u))));
}

struct Scratch {
    coverage: f32,
    across: vec3f,
}

fn scratch_at(p: vec3f, cell: f32, density: f32, footprint: f32) -> Scratch {
    var out = Scratch(0.0, vec3f(0.0));
    let base = vec3i(floor(p / cell - 0.5));
    for (var k = 0; k < 8; k++) {
        let c = base + vec3i(k & 1, (k >> 1) & 1, (k >> 2) & 1);
        let cell_hash = wear_hash3(c);
        for (var j = 0u; j < 3u; j++) {
            var h = hash_u32(cell_hash + j * 0x9e3779b9u);
            var r: array<f32, 9>;
            for (var n = 0; n < 4; n++) {
                h = hash_u32(h);
                r[n] = hash_unit(h);
            }
            if r[0] >= density {
                continue;
            }
            let center = (vec3f(c) + vec3f(r[1], r[2], r[3])) * cell;
            if distance(p, center) > 0.8 * cell {
                continue;
            }
            for (var n = 4; n < 9; n++) {
                h = hash_u32(h);
                r[n] = hash_unit(h);
            }
            let d = sample_sphere(vec2f(r[4], r[5]));
            let normal = normalize(cross(d, sample_sphere(vec2f(r[6], r[7]))));
            let len = cell * (0.4 + 1.2 * r[8]);
            let width = cell * (0.002 + 0.004 * r[1]);
            let q = p - center;
            let along = abs(dot(q, d));
            if along > 0.5 * len {
                continue;
            }
            let dist = dot(q, normal);
            let w = max(width, 0.5 * footprint);
            if abs(dist) >= w {
                continue;
            }
            let a = (width / w) * (1.0 - smoothstep(0.35 * len, 0.5 * len, along));
            if a > out.coverage {
                out = Scratch(a, normal * select(-1.0, 1.0, dist >= 0.0));
            }
        }
    }
    return out;
}

fn triplanar_mask(tex: u32, p: vec3f, n: vec3f, lod_base: f32) -> f32 {
    var w = pow(abs(n), vec3f(4.0));
    w /= max(w.x + w.y + w.z, 1e-6);
    var v = 0.0;
    if w.x > 0.01 { v += w.x * sample_texture(tex, p.yz, lod_base).r; }
    if w.y > 0.01 { v += w.y * sample_texture(tex, p.xz, lod_base).r; }
    if w.z > 0.01 { v += w.z * sample_texture(tex, p.xy, lod_base).r; }
    return v;
}

fn smoothstep_slope(e0: f32, e1: f32, x: f32) -> f32 {
    let t = clamp((x - e0) / (e1 - e0), 0.0, 1.0);
    return 6.0 * t * (1.0 - t) / (e1 - e0);
}

fn apply_finish(r: ptr<function, MaterialSample>, m: Material, s: Surface, cone_width: f32) {
    let first = m.tex2.z;
    let count = finish_layer_count(m);
    let inst = instances[s.inst];
    let n_obj = normalize(xform_normal(inst.o2w0, inst.o2w1, inst.o2w2, s.ns));
    for (var k = 0u; k < count; k++) {
        let l = finish_layers[first + k];
        let scale = l.mask.x;
        let bump = l.targets.y;
        let p = s.p_wear + vec3f(f32(k) * 41.7, f32(k) * 13.1, f32(k) * 29.3);
        var w = 0.0;
        var tilt = vec3f(0.0);
        var slope = vec3f(0.0);
        switch l.kind.x {
            case FINISH_SCRATCHES: {
                if cone_width < 0.6 * scale {
                    let sc = scratch_at(p, scale, l.mask.w, cone_width);
                    let u = hash_unit(hash_u32(bitcast<u32>(s.p.x) ^ hash_u32(bitcast<u32>(s.p.y) ^ hash_u32(bitcast<u32>(s.p.z) ^ (P.sample_offset + k * 0x51ed27u)))));
                    if u < sc.coverage {
                        w = 1.0;
                        tilt = xform_vector(inst.o2w0, inst.o2w1, inst.o2w2, sc.across);
                    }
                }
            }
            case FINISH_NOISE: {
                let v = fbm(p / scale, cone_width / scale);
                w = smoothstep(l.mask.y, l.mask.y + l.mask.z, v.w) * l.mask.w;
                if bump != 0.0 {
                    let g = v.xyz * (bump * l.mask.w * smoothstep_slope(l.mask.y, l.mask.y + l.mask.z, v.w));
                    slope = xform_normal(inst.w2o0, inst.w2o1, inst.w2o2, g);
                }
            }
            case FINISH_CELLS: {
                let c = cell_at(p / scale);
                w = smoothstep(l.mask.y, l.mask.y + l.mask.z, c.value) * l.mask.w;
                tilt = xform_vector(inst.o2w0, inst.o2w1, inst.o2w2, c.tilt) * w;
            }
            case FINISH_GROOVES: {
                let angle = TAU * m.coat_aniso.w;
                let dir = vec2f(cos(angle), sin(angle));
                let uv_scale = material_uv_scale(m);
                let gu = s.tangent * (uv_scale.x / max(dot(s.tangent, s.tangent), 1e-20));
                let gv = s.bitangent * (uv_scale.y / max(dot(s.bitangent, s.bitangent), 1e-20));
                let across = (gu * dir.x + gv * dir.y) / scale;
                let seed = hash_u32(inst.label * 0x9e3779b9u + k * 0x51ed27u);
                let x = dot(s.uv * uv_scale, dir) / scale + 1000.0 * hash_unit(seed);
                let v = fbm_lines(x, seed, cone_width * length(across));
                w = smoothstep(l.mask.y, l.mask.y + l.mask.z, v.x) * l.mask.w;
                if bump != 0.0 {
                    slope = across * (scale * bump * l.mask.w * smoothstep_slope(l.mask.y, l.mask.y + l.mask.z, v.x) * v.y);
                }
            }
            default: {
                let v = triplanar_mask(l.kind.y, p / scale, n_obj, log2(max(cone_width, 1e-12) / scale));
                w = smoothstep(l.mask.y, l.mask.y + l.mask.z, v) * l.mask.w;
            }
        }
        let up = mix(1.0, smoothstep(0.2, 0.9, s.ns.y), l.targets.x);
        w *= up;
        if l.kind.x != FINISH_SCRATCHES && bump != 0.0 {
            let t = (tilt * bump - slope) * up;
            let tt = t - (*r).n * dot((*r).n, t);
            if dot(tt, tt) > 1e-12 {
                (*r).n = normalize((*r).n + tt);
            }
        }
        if w <= 0.0 {
            continue;
        }
        let flags = l.kind.z;
        let deposit = (flags & FINISH_COLOR) != 0u;
        if deposit {
            (*r).base = mix((*r).base, l.color.rgb, w);
        }
        if (flags & FINISH_ROUGHNESS) != 0u {
            if deposit || (*r).clearcoat <= 0.0 {
                (*r).roughness = mix((*r).roughness, l.targets.z, w);
            }
            (*r).clearcoat_roughness = mix((*r).clearcoat_roughness, l.targets.z, w);
        }
        if (flags & FINISH_METALLIC) != 0u {
            (*r).metallic = mix((*r).metallic, l.targets.w, w);
        }
        if deposit {
            (*r).clearcoat *= 1.0 - w;
            (*r).sheen *= 1.0 - w;
            (*r).subsurface *= 1.0 - w;
        }
        if (flags & FINISH_CLEARCOAT) != 0u {
            (*r).clearcoat = mix((*r).clearcoat, l.color.w, w);
        }
        if (flags & FINISH_THIN_FILM) != 0u {
            (*r).film_thickness = mix((*r).film_thickness, l.film.x, w);
        }
        if l.kind.x == FINISH_SCRATCHES && bump != 0.0 && dot(tilt, tilt) > 0.0 {
            let t = tilt - (*r).n * dot((*r).n, tilt);
            if dot(t, t) > 1e-12 {
                (*r).n = normalize((*r).n + normalize(t) * l.targets.y);
            }
        }
    }
}

fn eval_material(s: Surface, cone_width: f32, cos_view: f32) -> MaterialSample {
    let m = materials[s.material];
    let scale = material_uv_scale(m);
    let uv = s.uv * scale;
    let lod = s.lod_base + 0.5 * log2(max(abs(scale.x * scale.y), 1e-20)) + log2(max(cone_width, 1e-12) / max(abs(cos_view), 0.05));
    var r: MaterialSample;
    r.base = m.base_color.rgb * s.color.rgb;
    r.metallic = m.params.x;
    r.roughness = m.params.y;
    r.ior = m.params.z;
    r.transmission = m.params.w;
    r.thin = (m.tex2.y & MAT_THIN) != 0u;
    r.emission = m.emission.rgb;
    r.absorption = m.absorption;
    r.diffuse_scale = m.params2.z;
    r.clearcoat = m.coat_aniso.x;
    r.clearcoat_roughness = m.coat_aniso.y;
    r.sheen = m.sheen.rgb;
    r.sheen_roughness = m.sheen.w;
    r.subsurface = m.subsurface.w;
    r.subsurface_radius = m.subsurface.xyz;
    r.subsurface_anisotropy = m.params2.w;
    r.film_thickness = m.film_uv.x;
    r.film_ior = m.film_uv.y;
    r.n = s.ns;
    if m.tex.x != NONE {
        r.base *= sample_color_texture(m.tex.x, uv, lod).rgb;
    }
    if m.tex.y != NONE {
        let mr = sample_texture(m.tex.y, uv, lod);
        r.roughness *= mr.g;
        r.metallic *= mr.b;
    }
    if m.tex.z != NONE {
        var t = sample_texture(m.tex.z, uv, lod).xyz * 2.0 - 1.0;
        t = vec3f(t.xy * m.params2.x, t.z);
        let tg = normalize(s.tangent - s.ns * dot(s.ns, s.tangent));
        let bt = cross(s.ns, tg) * select(-1.0, 1.0, dot(cross(s.ns, tg), s.bitangent) >= 0.0);
        let n = tg * t.x + bt * t.y + s.ns * t.z;
        if dot(n, n) > 1e-12 {
            r.n = normalize(n);
        }
    }
    if m.tex.w != NONE {
        r.emission *= sample_color_texture(m.tex.w, uv, lod).rgb;
    }
    if m.tex2.x != NONE {
        r.transmission *= sample_texture(m.tex2.x, uv, lod).r;
    }
    if m.sheen_tex.x != NONE {
        r.sheen *= sample_color_texture(m.sheen_tex.x, uv, lod).rgb;
    }
    if m.sheen_tex.y != NONE {
        r.sheen_roughness *= sample_texture(m.sheen_tex.y, uv, lod).a;
    }
    if finish_layer_count(m) > 0u {
        apply_finish(&r, m, s, cone_width);
    }
    r.anisotropy = m.coat_aniso.z;
    if r.anisotropy > 0.0 {
        var t = s.tangent - r.n * dot(r.n, s.tangent);
        t = select(onb(r.n)[0], normalize(t), dot(t, t) > 1e-12);
        let angle = TAU * m.coat_aniso.w;
        r.tangent = t * cos(angle) + cross(r.n, t) * sin(angle);
    }
    return r;
}
