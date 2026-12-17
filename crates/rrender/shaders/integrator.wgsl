fn offset_origin(p: vec3f, ng: vec3f, dir: vec3f) -> vec3f {
    let n = select(-ng, ng, dot(dir, ng) > 0.0);
    let of_i = vec3i(256.0 * n);
    let p_i = bitcast<vec3f>(bitcast<vec3i>(p) + select(of_i, -of_i, p < vec3f(0.0)));
    return select(p_i, p + n * (1.0 / 65536.0), abs(p) < vec3f(1.0 / 32.0));
}

fn shadow_distance(o: vec3f, d: vec3f, q: vec3f, n: vec3f) -> f32 {
    let margin = max(max3(abs(q)) * (512.0 / 8388608.0), 1.0 / 32768.0);
    let cos_n = dot(d, n);
    if abs(cos_n) < 1e-6 {
        return distance(o, q) * 0.9999 - margin;
    }
    return (dot(q - o, n) - margin * sign(cos_n)) / cos_n;
}

fn undistort(d: vec2f) -> vec3f {
    let model = P.lens_model;
    let k1 = P.k1;
    let k2 = P.k2;
    let k3 = P.k3;
    if model == 1u {
        let p1 = P.p1;
        let p2 = P.p2;
        var u = d;
        for (var i = 0; i < 8; i++) {
            let r2 = dot(u, u);
            let radial = 1.0 + r2 * (k1 + r2 * (k2 + r2 * k3));
            let dradial = k1 + r2 * (2.0 * k2 + r2 * 3.0 * k3);
            let fx = u.x * radial + 2.0 * p1 * u.x * u.y + p2 * (r2 + 2.0 * u.x * u.x) - d.x;
            let fy = u.y * radial + p1 * (r2 + 2.0 * u.y * u.y) + 2.0 * p2 * u.x * u.y - d.y;
            let jxx = radial + 2.0 * u.x * u.x * dradial + 2.0 * p1 * u.y + 6.0 * p2 * u.x;
            let jxy = 2.0 * u.x * u.y * dradial + 2.0 * p1 * u.x + 2.0 * p2 * u.y;
            let jyy = radial + 2.0 * u.y * u.y * dradial + 6.0 * p1 * u.y + 2.0 * p2 * u.x;
            let det = jxx * jyy - jxy * jxy;
            if abs(det) < 1e-12 {
                break;
            }
            u -= vec2f(jyy * fx - jxy * fy, jxx * fy - jxy * fx) / det;
        }
        return normalize(vec3f(u, 1.0));
    }
    return normalize(vec3f(d, 1.0));
}

fn camera_ray(pixel: vec2f, lens_u: vec2f) -> Ray {
    let d = vec2f((pixel.x - P.cx) / P.fx, (pixel.y - P.cy) / P.fy);
    let cv = undistort(d);
    let dir = normalize(P.cam_right * cv.x - P.cam_up * cv.y + P.cam_forward * cv.z);
    let o = P.cam_origin;
    if P.aperture_radius > 0.0 && cv.z > 1e-4 {
        let focus = o + dir * (P.focus_distance / cv.z);
        let lens = concentric_disk(lens_u) * P.aperture_radius;
        let lo = o + P.cam_right * lens.x + P.cam_up * lens.y;
        return Ray(lo, normalize(focus - lo));
    }
    return Ray(o, dir);
}

fn sensor_depth(primary: Ray) -> f32 {
    var ray = primary;
    var travelled = 0.0;
    var direct = true;
    let transparent = P.transparent_response;
    let mirror = P.mirror_response;
    for (var bounce = 0u; bounce < 8u; bounce++) {
        let hit = trace(ray.o, ray.d, INF, false, ALPHA_CUT_AT_HALF);
        if hit.inst == NONE {
            return 0.0;
        }
        let s = get_surface(ray, hit);
        let m = eval_material(s, P.pixel_spread * (travelled + hit.t), dot(ray.d, s.ng));
        travelled += hit.t;
        let ng = select(-s.ng, s.ng, s.front);
        if m.transmission >= 0.5 && m.metallic < 0.5 && transparent != RESPONSE_SURFACE {
            if transparent == RESPONSE_INVALID {
                return 0.0;
            }
            ray = Ray(offset_origin(s.p, ng, ray.d), ray.d);
            direct = false;
            continue;
        }
        if m.metallic >= 0.5 && m.roughness < P.mirror_roughness && mirror != RESPONSE_SURFACE {
            if mirror == RESPONSE_INVALID {
                return 0.0;
            }
            let n = select(-m.n, m.n, s.front);
            let r = reflect(ray.d, n);
            ray = Ray(offset_origin(s.p, ng, r), r);
            direct = false;
            continue;
        }
        if luminance(m.base) < P.min_reflectance {
            return 0.0;
        }
        if direct && P.sensor_occlusion != 0u {
            let to_emitter = P.sensor_emitter - s.p;
            let dist = length(to_emitter);
            let dir = to_emitter / dist;
            if dot(dir, ng) <= 0.0 || occluded(offset_origin(s.p, ng, dir), dir, dist * 0.9999, ALPHA_CUT_AT_HALF) {
                return 0.0;
            }
        }
        return travelled * dot(primary.d, P.cam_forward);
    }
    return 0.0;
}

fn clamp_indirect(c: vec3f, depth: u32) -> vec3f {
    let limit = P.clamp_indirect;
    if depth == 0u || limit <= 0.0 {
        return c;
    }
    let m = max3(c);
    return select(c, c * (limit / m), m > limit);
}

struct Aux { albedo: vec3f, normal: vec3f, done: bool }

fn trace_path(primary: Ray, rng: ptr<function, Rng>, aux: ptr<function, Aux>) -> vec4f {
    var ray = primary;
    var radiance = vec3f(0.0);
    var throughput = vec3f(1.0);
    var alpha = 0.0;
    var prev_pdf = 0.0;
    var prev_delta = true;
    var prev_light = LightContext(vec3f(0.0), vec3f(0.0), true);
    var cone_width = 0.0;
    var cone_spread = P.pixel_spread;
    var min_roughness = 0.0;
    let show_env = (P.flags & FLAG_SHOW_ENV) != 0u;
    var exiting = false;
    var hit = Hit(0.0, 0.0, 0.0, NONE, NONE);
    var seg_o = ray.o;
    var crossed = 0u;

    for (var depth = 0u; ; depth++) {
        if !exiting {
            hit = trace(ray.o, ray.d, INF, false, rand1(rng));
            let directly_seen = depth == 0u && crossed == 0u;
            let see_lights = !directly_seen || (P.flags & FLAG_SHOW_LIGHTS) != 0u;
            let bulb = hit_sphere_light(ray.o, ray.d, hit.t, see_lights);
            if bulb.index != NONE {
                var w = 1.0;
                if !prev_delta && depth > 0u {
                    let light_pdf = sphere_light_pdf(bulb.index, seg_o, prev_light);
                    w = select(0.0, power_heuristic(prev_pdf, light_pdf), light_pdf > 0.0);
                }
                let le = sphere_radiance(lights[bulb.index], ray.o);
                let c = clamp_indirect(throughput * le * w, max(depth, 1u) - 1u);
                radiance += c;
                if !(*aux).done {
                    (*aux).albedo = clamp(throughput * le, vec3f(0.0), vec3f(1.0));
                    (*aux).done = true;
                }
                if depth == 0u {
                    alpha = 1.0;
                }
                break;
            }
            if hit.inst == NONE {
                let background = select(vec3f(0.0), throughput * env_radiance(ray.d), !directly_seen || show_env);
                if !(*aux).done {
                    (*aux).albedo = clamp(background, vec3f(0.0), vec3f(1.0));
                    (*aux).done = true;
                }
                if directly_seen {
                    radiance += background;
                    alpha = select(0.0, 1.0, show_env);
                } else {
                    var w = 1.0;
                    if !prev_delta {
                        w = power_heuristic(prev_pdf, env_pdf(ray.d) * P.env_sampling);
                    }
                    radiance += clamp_indirect(background * w, max(depth, 1u) - 1u);
                }
                break;
            }
        }
        if depth == 0u {
            alpha = 1.0;
        }

        var thin_reflect = false;
        if !exiting && is_thin_glass(hit) {
            let g = thin_glass_at(hit, ray.o, ray.d, cone_width + cone_spread * hit.t);
            if g.clear {
                let lt = luminance(g.transmittance);
                if lt + g.reflectance <= 0.0 {
                    break;
                }
                let p_through = lt / (lt + g.reflectance);
                if rand1(rng) < p_through {
                    if crossed < FREE_THIN_GLASS_LAYERS {
                        depth -= 1u;
                    } else if depth >= P.max_bounces {
                        break;
                    }
                    crossed += 1u;
                    throughput *= g.transmittance / p_through;
                    cone_width += cone_spread * hit.t;
                    ray = Ray(offset_origin(ray.o + ray.d * hit.t, geometric_normal(hit), ray.d), ray.d);
                    continue;
                }
                throughput /= 1.0 - p_through;
                thin_reflect = true;
            }
        }

        let s = get_surface(ray, hit);
        if !exiting {
            cone_width += cone_spread * hit.t;
        }
        var m = eval_material(s, cone_width, dot(ray.d, s.ng));
        m.roughness = max(m.roughness, min_roughness);
        m.clearcoat_roughness = max(m.clearcoat_roughness, min_roughness);

        if !s.front && m.absorption.w > 0.0 && !exiting {
            throughput *= exp(-m.absorption.xyz * hit.t);
        }

        if max3(m.emission) > 0.0 && !exiting {
            var w = 1.0;
            if !prev_delta && depth > 0u {
                let t = hit.t + dot(ray.o - seg_o, ray.d);
                w = power_heuristic(prev_pdf, emitter_pdf(instances[hit.inst], hit.prim, t, ray.d, s.ng, prev_light));
            }
            let c = clamp_indirect(throughput * m.emission * w, max(depth, 1u) - 1u);
            radiance += c;
        }
        if depth >= P.max_bounces {
            break;
        }

        let wo_world = -ray.d;
        var ng = s.ng;
        var n = m.n;
        if !s.front {
            ng = -ng;
            n = -n;
        }
        if dot(n, wo_world) <= 1e-4 {
            n = ng;
        }
        var frame = onb(n);
        if m.anisotropy > 0.0 && !exiting {
            let t = m.tangent - n * dot(n, m.tangent);
            if dot(t, t) > 1e-12 {
                let tn = normalize(t);
                frame = mat3x3f(tn, cross(n, tn), n);
            }
        }
        let wo = wo_world * frame;
        var b: Bsdf;
        if exiting {
            b = subsurface_exit_bsdf();
        } else {
            b = make_bsdf(m, s.front, wo);
            b.reflect_only = thin_reflect;
        }
        let light_ctx = LightContext(s.p, ng, b.w_glass > 0.0 && !b.reflect_only);
        if !(*aux).done && (!bsdf_has_smooth_lobes_only(b) || depth >= P.max_bounces) {
            (*aux).albedo = clamp(throughput * m.base, vec3f(0.0), vec3f(1.0));
            (*aux).normal = n;
            (*aux).done = true;
        }

        if !bsdf_has_smooth_lobes_only(b) {
            for (var k = 0u; k < 2u; k++) {
                var ls: LightSample;
                if k == 0u {
                    if P.env_sampling == 0.0 { continue; }
                    ls = sample_env(rng);
                } else {
                    if P.num_lights == 0u { continue; }
                    ls = sample_emitter(light_ctx, rng);
                }
                if ls.pdf <= 0.0 || max3(ls.radiance) <= 0.0 {
                    continue;
                }
                let wi = ls.wi * frame;
                if (dot(ls.wi, ng) > 0.0) != (wi.z > 0.0) {
                    continue;
                }
                let e = bsdf_eval(b, wo, wi);
                if max3(e.f) <= 0.0 {
                    continue;
                }
                let o = offset_origin(s.p, ng, ls.wi);
                let t_max = select(INF, shadow_distance(o, ls.wi, s.p + ls.wi * ls.dist, ls.n), ls.dist < INF);
                let tr = transmittance(o, ls.wi, t_max, rand1(rng), FREE_THIN_GLASS_LAYERS + P.max_bounces - depth - 1u);
                if max3(tr) > 0.0 {
                    let w = select(power_heuristic(ls.pdf, e.pdf), 1.0, ls.no_mis);
                    let c = clamp_indirect(throughput * e.f * ls.radiance * tr * (w / ls.pdf), depth);
                    radiance += c;
                }
            }
        }

        let u_lobe = rand1(rng);
        let bs = bsdf_sample(b, wo, u_lobe, rand2(rng));
        if max3(bs.weight) <= 0.0 {
            break;
        }
        let wi = frame * bs.wi;
        if (dot(wi, ng) > 0.0) != (bs.wi.z > 0.0) {
            break;
        }
        throughput *= bs.weight;
        prev_pdf = bs.pdf;
        prev_delta = bs.delta;
        prev_light = light_ctx;
        if !bs.delta {
            cone_spread += m.roughness * 0.5;
            if b.p_diff > 0.0 || b.p_sheen > 0.0 || m.roughness >= 0.3 {
                min_roughness = max(min_roughness, P.regularize);
            }
        }
        exiting = false;
        if SUBSURFACE && bs.subsurface {
            let walk = subsurface_walk(s.p, ng, wi, s.inst, m, throughput, rng);
            if !walk.found {
                break;
            }
            throughput *= walk.weight;
            hit = walk.hit;
            ray = walk.ray;
            seg_o = ray.o;
            crossed = 0u;
            exiting = true;
            depth -= 1u;
            continue;
        }
        ray = Ray(offset_origin(s.p, ng, wi), wi);
        seg_o = ray.o;
        crossed = 0u;

        if depth >= 3u {
            let q = max(0.05, 1.0 - max3(throughput));
            if rand1(rng) < q {
                break;
            }
            throughput /= 1.0 - q;
        }
    }
    if !is_finite3(radiance) {
        return vec4f(0.0, 0.0, 0.0, alpha);
    }
    return vec4f(radiance, alpha);
}

@compute @workgroup_size(WORKGROUP, WORKGROUP)
fn trace_main(@builtin(global_invocation_id) id: vec3u) {
    let gid = vec3u(id.x, id.y + P.row_offset, id.z);
    if gid.x >= P.width || gid.y >= P.height {
        return;
    }
    let idx = gid.y * P.width + gid.x;
    var sum = vec4f(0.0);
    var albedo = vec3f(0.0);
    var normal = vec3f(0.0);
    for (var i = 0u; i < P.samples_this_pass; i++) {
        var rng = rng_init(gid.xy, P.sample_offset + i);
        let jitter = rand2(&rng);
        let lens = rand2(&rng);
        var aux = Aux(vec3f(0.0), vec3f(0.0), false);
        sum += trace_path(camera_ray(vec2f(gid.xy) + jitter, lens), &rng, &aux);
        albedo += aux.albedo;
        normal += aux.normal;
    }
    accum[idx] += sum;
    aux_accum[2u * idx] += vec4f(albedo, 0.0);
    aux_accum[2u * idx + 1u] += vec4f(normal, 0.0);
}

@compute @workgroup_size(WORKGROUP, WORKGROUP)
fn aov_main(@builtin(global_invocation_id) gid: vec3u) {
    if gid.x >= P.width || gid.y >= P.height {
        return;
    }
    let idx = gid.y * P.width + gid.x;
    accum[idx] = vec4f(0.0);
    aux_accum[2u * idx] = vec4f(0.0);
    aux_accum[2u * idx + 1u] = vec4f(0.0);
    let primary = camera_ray(vec2f(gid.xy) + 0.5, vec2f(0.5));
    var ray = primary;
    var hit = trace(ray.o, ray.d, INF, false, ALPHA_CUT_AT_HALF);
    var behind_transmissive = false;
    if (P.flags & FLAG_DEPTH_THROUGH_TRANSMISSIVE) != 0u {
        for (var layer = 0u; layer < 16u && hit.inst != NONE; layer++) {
            if materials[instances[hit.inst].material].params.w < 0.5 {
                break;
            }
            let p = ray.o + ray.d * hit.t;
            let ng = geometric_normal(hit);
            behind_transmissive = true;
            ray = Ray(offset_origin(p, ng, ray.d), ray.d);
            hit = trace(ray.o, ray.d, INF, false, ALPHA_CUT_AT_HALF);
        }
    }
    var a: Aov;
    a.normal = vec3f(0.0);
    a.depth = 0.0;
    a.albedo = vec3f(0.0);
    a.dist = 0.0;
    a.ids = vec4u(0u);
    if hit.inst != NONE {
        let s = get_surface(ray, hit);
        let inst = instances[hit.inst];
        let m = eval_material(s, P.pixel_spread * hit.t, dot(ray.d, s.ng));
        a.normal = select(-s.ns, s.ns, s.front);
        a.dist = select(hit.t, dot(s.p - primary.o, primary.d), behind_transmissive);
        a.depth = a.dist * dot(ray.d, P.cam_forward);
        a.albedo = m.base;
        a.ids = vec4u(inst.label, inst.semantic, inst.material, 0u);
    }
    if (P.flags & FLAG_DEPTH_SENSOR) != 0u {
        a.ids.w = bitcast<u32>(sensor_depth(primary));
    }
    aovs[idx] = a;
}
