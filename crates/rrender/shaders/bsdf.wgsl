const ALPHA_MIN: f32 = 1e-3;
const COAT_IOR: f32 = 1.5;

struct Bsdf {
    base: vec3f,
    alpha: f32,
    alpha_xy: vec2f,
    ior: f32,
    eta: f32,
    thin: bool,
    reflect_only: bool,
    diffuse_scale: f32,
    film: vec2f,
    ms_metal: vec3f,
    ms_spec: f32,
    w_metal: f32,
    w_glass: f32,
    w_plastic: f32,
    w_diffuse: f32,
    w_sss: f32,
    coat: f32,
    coat_alpha: f32,
    coat_ms: f32,
    sheen: vec3f,
    sheen_a: f32,
    sheen_b: f32,
    sheen_t: vec2f,
    below: f32,
    p_sheen: f32,
    p_coat: f32,
    p_metal: f32,
    p_glass: f32,
    p_spec: f32,
    p_diff: f32,
    p_sss: f32,
}

struct BsdfEval { f: vec3f, pdf: f32 }

struct BsdfSample { wi: vec3f, weight: vec3f, pdf: f32, delta: bool, subsurface: bool }

fn fresnel_dielectric(cos_i_in: f32, eta_in: f32) -> f32 {
    var cos_i = clamp(cos_i_in, -1.0, 1.0);
    var eta = eta_in;
    if cos_i < 0.0 {
        eta = 1.0 / eta;
        cos_i = -cos_i;
    }
    let sin2_t = (1.0 - cos_i * cos_i) / (eta * eta);
    if sin2_t >= 1.0 {
        return 1.0;
    }
    let cos_t = sqrt(max(0.0, 1.0 - sin2_t));
    let rs = (cos_i - eta * cos_t) / (cos_i + eta * cos_t);
    let rp = (eta * cos_i - cos_t) / (eta * cos_i + cos_t);
    return 0.5 * (rs * rs + rp * rp);
}

fn schlick(f0: vec3f, c: f32) -> vec3f {
    let m = clamp(1.0 - c, 0.0, 1.0);
    let m2 = m * m;
    return f0 + (1.0 - f0) * (m2 * m2 * m);
}

fn thin_reflectance(f: f32) -> f32 {
    return 2.0 * f / (1.0 + f);
}

fn cmul(a: vec2f, b: vec2f) -> vec2f {
    return vec2f(a.x * b.x - a.y * b.y, a.x * b.y + a.y * b.x);
}

fn cdiv(a: vec2f, b: vec2f) -> vec2f {
    return vec2f(a.x * b.x + a.y * b.y, a.y * b.x - a.x * b.y) / dot(b, b);
}

fn csqrt(a: vec2f) -> vec2f {
    let r = length(a);
    let im = sqrt(max(0.5 * (r - a.x), 0.0));
    return vec2f(sqrt(max(0.5 * (r + a.x), 0.0)), select(im, -im, a.y < 0.0));
}

fn conductor_ior(r_in: f32) -> vec2f {
    let r = clamp(r_in, 0.0, 0.99);
    let sr = sqrt(r);
    let n = r * (1.0 - r) / (1.0 + r) + (1.0 - r) * (1.0 + sr) / (1.0 - sr);
    let k2 = (r * (n + 1.0) * (n + 1.0) - (n - 1.0) * (n - 1.0)) / (1.0 - r);
    return vec2f(n, sqrt(max(k2, 0.0)));
}

fn film_reflectance(cos1: f32, cos2: f32, n2: f32, n3: vec2f, phase: f32) -> vec2f {
    let cos3 = csqrt(vec2f(1.0, 0.0) - cdiv(vec2f(1.0 - cos1 * cos1, 0.0), cmul(n3, n3)));
    let n3c3 = cmul(n3, cos3);
    let r12s = (cos1 - n2 * cos2) / (cos1 + n2 * cos2);
    let r12p = (n2 * cos1 - cos2) / (n2 * cos1 + cos2);
    let r23s = cdiv(vec2f(n2 * cos2, 0.0) - n3c3, vec2f(n2 * cos2, 0.0) + n3c3);
    let r23p = cdiv(n3 * cos2 - cos3 * n2, n3 * cos2 + cos3 * n2);
    let r13s = cdiv(vec2f(cos1, 0.0) - n3c3, vec2f(cos1, 0.0) + n3c3);
    let r13p = cdiv(n3 * cos1 - cos3, n3 * cos1 + cos3);
    let e = vec2f(cos(phase), sin(phase));
    let ts = cmul(r23s, e);
    let tp = cmul(r23p, e);
    let rs = cdiv(vec2f(r12s, 0.0) + ts, vec2f(1.0, 0.0) + r12s * ts);
    let rp = cdiv(vec2f(r12p, 0.0) + tp, vec2f(1.0, 0.0) + r12p * tp);
    return 0.5 * vec2f(dot(rs, rs) + dot(rp, rp), dot(r13s, r13s) + dot(r13p, r13p));
}

// CIE 1931 observer, fit of Wyman et al. 2013.
const FILM_LAMBDA = array<f32, 8>(414.4, 453.1, 491.9, 530.6, 569.4, 608.1, 646.9, 685.6);
const FILM_RGB = array<vec3f, 8>(
    vec3f(0.026169, -0.029753, 0.232961),
    vec3f(0.026221, -0.053190, 0.699554),
    vec3f(-0.148771, 0.175158, 0.193015),
    vec3f(-0.211307, 0.527899, -0.041358),
    vec3f(0.300953, 0.389451, -0.058331),
    vec3f(0.695991, 0.022496, -0.021689),
    vec3f(0.285909, -0.031596, -0.003545),
    vec3f(0.024835, -0.000465, -0.000608),
);

fn metal_fresnel(b: Bsdf, c: f32) -> vec3f {
    let f = schlick(b.base, c);
    if b.film.x <= 0.0 {
        return f;
    }
    let cos1 = clamp(c, 1e-4, 1.0);
    let n2 = b.film.y;
    let cos2 = sqrt(1.0 - (1.0 - cos1 * cos1) / (n2 * n2));
    var delta = vec3f(0.0);
    for (var i = 0; i < 8; i++) {
        let lambda = FILM_LAMBDA[i];
        let r = select(mix(b.base.b, b.base.g, clamp((lambda - 465.0) / 85.0, 0.0, 1.0)),
                       mix(b.base.g, b.base.r, clamp((lambda - 550.0) / 60.0, 0.0, 1.0)), lambda > 550.0);
        let rr = film_reflectance(cos1, cos2, n2, conductor_ior(r), 4.0 * PI * n2 * b.film.x * cos2 / lambda);
        delta += FILM_RGB[i] * (rr.x - rr.y);
    }
    return clamp(f + delta, vec3f(0.0), vec3f(1.0));
}

fn ggx_d(h: vec3f, a: vec2f) -> f32 {
    let s = h.xy / a;
    let t = dot(s, s) + h.z * h.z;
    return 1.0 / (PI * a.x * a.y * t * t);
}

fn ggx_lambda(w: vec3f, a: vec2f) -> f32 {
    let z2 = max(w.z * w.z, 1e-12);
    let s = w.xy * a;
    return 0.5 * (sqrt(1.0 + dot(s, s) / z2) - 1.0);
}

fn ggx_g1(w: vec3f, a: vec2f) -> f32 {
    return 1.0 / (1.0 + ggx_lambda(w, a));
}

fn ggx_g2(wo: vec3f, wi: vec3f, a: vec2f) -> f32 {
    return 1.0 / (1.0 + ggx_lambda(wo, a) + ggx_lambda(wi, a));
}

fn vndf_pdf(wo: vec3f, h: vec3f, a: vec2f) -> f32 {
    return ggx_g1(wo, a) * max(0.0, dot(wo, h)) * ggx_d(h, a) / max(wo.z, 1e-8);
}

// Visible normal sampling via spherical caps (Dupuy & Benyoub 2023).
fn sample_vndf(wo: vec3f, a: vec2f, u: vec2f) -> vec3f {
    let wi = normalize(vec3f(wo.xy * a, wo.z));
    let phi = TAU * u.x;
    let z = (1.0 - u.y) * (1.0 + wi.z) - wi.z;
    let st = sqrt(clamp(1.0 - z * z, 0.0, 1.0));
    let h = vec3f(st * cos(phi), st * sin(phi), z) + wi;
    return normalize(vec3f(h.xy * a, max(h.z, 1e-6)));
}

fn reflect_about(wo: vec3f, h: vec3f) -> vec3f {
    return 2.0 * dot(wo, h) * h - wo;
}

fn refract_about(wo: vec3f, n: vec3f, eta: f32) -> vec3f {
    let cos_i = dot(wo, n);
    let sin2_t = max(0.0, 1.0 - cos_i * cos_i) / (eta * eta);
    if sin2_t >= 1.0 {
        return vec3f(0.0);
    }
    let cos_t = sqrt(1.0 - sin2_t);
    return -wo / eta + (cos_i / eta - cos_t) * n;
}

fn table_entry(i: u32) -> f32 {
    return bsdf_tables[i >> 2u][i & 3u];
}

fn table_2d(offset: u32, size: u32, x_in: f32, y_in: f32) -> f32 {
    let last = f32(size - 1u);
    let x = clamp(x_in, 0.0, 1.0) * last;
    let y = clamp(y_in, 0.0, 1.0) * last;
    let x0 = min(u32(x), size - 2u);
    let y0 = min(u32(y), size - 2u);
    let fx = x - f32(x0);
    let fy = y - f32(y0);
    let row0 = offset + y0 * size + x0;
    let row1 = row0 + size;
    let e0 = mix(table_entry(row0), table_entry(row0 + 1u), fx);
    let e1 = mix(table_entry(row1), table_entry(row1 + 1u), fx);
    return mix(e0, e1, fy);
}

fn ggx_e(mu: f32, alpha: f32) -> f32 {
    let a = min(alpha, GGX_TABLE_MAX_ALPHA);
    return table_2d(0u, GGX_TABLE, mu, a / (1.0 + a) * ((1.0 + GGX_TABLE_MAX_ALPHA) / GGX_TABLE_MAX_ALPHA));
}

// Sheen as a linearly transformed cosine (Zeltner et al. 2022).
fn sheen_fit(k: u32, mu: f32, r: f32) -> f32 {
    return table_2d(GGX_TABLE * GGX_TABLE + k * SHEEN_TABLE * SHEEN_TABLE, SHEEN_TABLE, mu, r);
}

fn sheen_lobe(b: Bsdf, wi: vec3f) -> f32 {
    let x = dot(wi.xy, b.sheen_t);
    let y = b.sheen_t.x * wi.y - b.sheen_t.y * wi.x;
    let a = b.sheen_a;
    let len2 = (a * x + b.sheen_b * wi.z) * (a * x + b.sheen_b * wi.z) + a * a * y * y + wi.z * wi.z;
    let k = a / len2;
    return INV_PI * wi.z * k * k;
}

fn make_bsdf(m: MaterialSample, front: bool, wo: vec3f) -> Bsdf {
    var b: Bsdf;
    b.base = m.base;
    let r = clamp(m.roughness, 0.0, 1.0);
    b.alpha = r * r;
    let k = sqrt(1.0 - 0.9 * clamp(m.anisotropy, 0.0, 1.0));
    b.alpha_xy = max(vec2f(b.alpha / k, b.alpha * k), vec2f(ALPHA_MIN));
    b.ior = m.ior;
    b.eta = select(1.0 / m.ior, m.ior, front);
    b.thin = m.thin;
    b.diffuse_scale = m.diffuse_scale;
    b.film = vec2f(m.film_thickness, m.film_ior);
    // Multiple-scattering compensation (Turquin 2019).
    b.ms_metal = vec3f(1.0);
    b.ms_spec = 1.0;
    if (P.flags & FLAG_MULTISCATTER) != 0u && r * r >= ALPHA_MIN {
        let e = max(sqrt(ggx_e(wo.z, b.alpha_xy.x) * ggx_e(wo.z, b.alpha_xy.y)), 0.05);
        b.ms_metal = 1.0 + m.base * ((1.0 - e) / e);
        let f0 = (m.ior - 1.0) / (m.ior + 1.0);
        b.ms_spec = 1.0 + f0 * f0 * ((1.0 - e) / e);
    }
    b.w_metal = m.metallic;
    b.w_glass = (1.0 - m.metallic) * m.transmission;
    b.w_plastic = (1.0 - m.metallic) * (1.0 - m.transmission);
    let radius = m.subsurface_radius;
    let walkable = SUBSURFACE && front && !m.thin && min(radius.x, min(radius.y, radius.z)) > 0.0;
    b.w_sss = select(0.0, b.w_plastic * clamp(m.subsurface, 0.0, 1.0), walkable);
    b.w_diffuse = b.w_plastic - b.w_sss;

    let fs = fresnel_dielectric(wo.z, m.ior);
    let lum = luminance(m.base);
    var spec_share = 1.0;
    if lum > 0.0 {
        spec_share = clamp(fs / (fs + (1.0 - fs) * lum), 0.1, 0.9);
    }
    b.sheen = vec3f(0.0);
    b.below = 1.0;
    b.p_sheen = 0.0;
    if front && max3(m.sheen) > 0.0 {
        let rs = clamp(m.sheen_roughness, 1e-3, 1.0);
        let a = sheen_fit(0u, wo.z, rs);
        let albedo = sheen_fit(2u, wo.z, rs);
        if a >= 1e-5 && albedo >= 1e-5 {
            b.sheen = m.sheen * albedo;
            b.sheen_a = a;
            b.sheen_b = sheen_fit(1u, wo.z, rs);
            let t = length(wo.xy);
            b.sheen_t = select(vec2f(1.0, 0.0), wo.xy / t, t > 1e-7);
            b.below = clamp(1.0 - max3(b.sheen), 0.0, 1.0);
            let ls = luminance(b.sheen);
            b.p_sheen = clamp(ls / (ls + b.below * max(luminance(m.base), 0.2)), 0.05, 0.9);
        }
    }
    b.coat = select(0.0, clamp(m.clearcoat, 0.0, 1.0), front);
    let rc = clamp(m.clearcoat_roughness, 0.0, 1.0);
    b.coat_alpha = rc * rc;
    b.coat_ms = 1.0;
    b.p_coat = 0.0;
    if b.coat > 0.0 {
        if (P.flags & FLAG_MULTISCATTER) != 0u && b.coat_alpha >= ALPHA_MIN {
            let e = max(ggx_e(wo.z, b.coat_alpha), 0.05);
            b.coat_ms = 1.0 + 0.04 * ((1.0 - e) / e);
        }
        b.p_coat = (1.0 - b.p_sheen) * clamp(2.0 * b.coat * fresnel_dielectric(wo.z, COAT_IOR), 0.05, 0.5);
    }
    let rest = 1.0 - b.p_sheen - b.p_coat;
    b.p_metal = rest * b.w_metal;
    b.p_glass = rest * b.w_glass;
    b.p_spec = rest * b.w_plastic * spec_share;
    b.p_diff = rest * b.w_diffuse * (1.0 - spec_share);
    b.p_sss = rest * b.w_sss * (1.0 - spec_share);
    return b;
}

fn subsurface_exit_bsdf() -> Bsdf {
    var b: Bsdf;
    b.base = vec3f(1.0);
    b.alpha = 1.0;
    b.alpha_xy = vec2f(1.0);
    b.ior = 1.0;
    b.eta = 1.0;
    b.diffuse_scale = 1.0;
    b.ms_metal = vec3f(1.0);
    b.ms_spec = 1.0;
    b.coat_ms = 1.0;
    b.below = 1.0;
    b.w_plastic = 1.0;
    b.w_diffuse = 1.0;
    b.p_diff = 1.0;
    return b;
}

fn coat_transmission(b: Bsdf, cos_o: f32, cos_i: f32) -> f32 {
    if b.coat <= 0.0 {
        return 1.0;
    }
    return (1.0 - b.coat * fresnel_dielectric(abs(cos_o), COAT_IOR)) * (1.0 - b.coat * fresnel_dielectric(abs(cos_i), COAT_IOR));
}

fn bsdf_has_smooth_lobes_only(b: Bsdf) -> bool {
    return b.alpha < ALPHA_MIN && b.p_diff == 0.0 && b.p_sss == 0.0 && b.p_sheen == 0.0 && (b.coat <= 0.0 || b.coat_alpha < ALPHA_MIN);
}

fn bsdf_eval(b: Bsdf, wo: vec3f, wi: vec3f) -> BsdfEval {
    var e = base_eval(b, wo, wi);
    if b.coat > 0.0 {
        e.f *= coat_transmission(b, wo.z, wi.z);
        if wi.z > 0.0 && b.coat_alpha >= ALPHA_MIN {
            let h = normalize(wo + wi);
            let woh = dot(wo, h);
            if woh > 0.0 {
                let a = vec2f(b.coat_alpha);
                let spec = ggx_d(h, a) * ggx_g2(wo, wi, a) / (4.0 * wo.z);
                e.f += vec3f(b.coat * fresnel_dielectric(woh, COAT_IOR) * spec * b.coat_ms);
                e.pdf += b.p_coat * vndf_pdf(wo, h, a) / (4.0 * woh);
            }
        }
    }
    if b.p_sheen > 0.0 {
        e.f *= b.below;
        if wi.z > 0.0 {
            let d = sheen_lobe(b, wi);
            e.f += b.sheen * d;
            e.pdf += b.p_sheen * d;
        }
    }
    return e;
}

fn base_eval(b: Bsdf, wo: vec3f, wi: vec3f) -> BsdfEval {
    var e = BsdfEval(vec3f(0.0), 0.0);
    let a = b.alpha_xy;
    let rough = b.alpha >= ALPHA_MIN;
    if wi.z > 0.0 {
        if b.p_diff > 0.0 {
            let fd = (1.0 - fresnel_dielectric(wo.z, b.ior)) * (1.0 - fresnel_dielectric(wi.z, b.ior)) * b.diffuse_scale;
            e.f += b.w_diffuse * fd * b.base * (INV_PI * wi.z);
            e.pdf += b.p_diff * wi.z * INV_PI;
        }
        if rough {
            let h = normalize(wo + wi);
            let woh = dot(wo, h);
            if woh <= 0.0 {
                return e;
            }
            let spec = ggx_d(h, a) * ggx_g2(wo, wi, a) / (4.0 * wo.z);
            let pdf_r = vndf_pdf(wo, h, a) / (4.0 * woh);
            if b.p_metal > 0.0 {
                e.f += b.w_metal * metal_fresnel(b, woh) * spec * b.ms_metal;
                e.pdf += b.p_metal * pdf_r;
            }
            if b.p_spec > 0.0 {
                e.f += vec3f(b.w_plastic * fresnel_dielectric(woh, b.ior) * spec * b.ms_spec);
                e.pdf += b.p_spec * pdf_r;
            }
            if b.p_glass > 0.0 {
                var f = fresnel_dielectric(woh, b.eta);
                if b.thin {
                    f = thin_reflectance(fresnel_dielectric(woh, b.ior));
                }
                e.f += vec3f(b.w_glass * f * spec);
                e.pdf += b.p_glass * select(f, 1.0, b.reflect_only) * pdf_r;
            }
        }
    } else if wi.z < 0.0 && b.p_glass > 0.0 && rough && !b.reflect_only {
        if b.thin {
            let wr = vec3f(wi.x, wi.y, -wi.z);
            let h = normalize(wo + wr);
            let woh = dot(wo, h);
            if woh <= 0.0 {
                return e;
            }
            let t = 1.0 - thin_reflectance(fresnel_dielectric(woh, b.ior));
            e.f += b.w_glass * t * b.base * ggx_d(h, a) * ggx_g2(wo, wr, a) / (4.0 * wo.z);
            e.pdf += b.p_glass * t * vndf_pdf(wo, h, a) / (4.0 * woh);
        } else {
            let etap = b.eta;
            var h = normalize(wi * etap + wo);
            if h.z < 0.0 {
                h = -h;
            }
            let wih = dot(wi, h);
            let woh = dot(wo, h);
            if wih >= 0.0 || woh <= 0.0 {
                return e;
            }
            let t = 1.0 - fresnel_dielectric(woh, etap);
            let denom = (wih + woh / etap) * (wih + woh / etap);
            let d = ggx_d(h, a);
            // Walter et al. 2007.
            let ft = t * d * ggx_g2(wo, wi, a) * abs(wih * woh / (wo.z * denom)) / (etap * etap);
            e.f += b.w_glass * b.base * ft;
            e.pdf += b.p_glass * t * vndf_pdf(wo, h, a) * abs(wih) / denom;
        }
    }
    return e;
}

fn from_eval(b: Bsdf, wo: vec3f, wi: vec3f) -> BsdfSample {
    let e = bsdf_eval(b, wo, wi);
    if e.pdf <= 0.0 {
        return BsdfSample(wi, vec3f(0.0), 0.0, false, false);
    }
    return BsdfSample(wi, e.f / e.pdf, e.pdf, false, false);
}

fn bsdf_sample(b: Bsdf, wo: vec3f, u_select: f32, u: vec2f) -> BsdfSample {
    let fail = BsdfSample(vec3f(0.0, 0.0, 1.0), vec3f(0.0), 0.0, false, false);
    let a = b.alpha_xy;
    let rough = b.alpha >= ALPHA_MIN;
    let mirror = vec3f(-wo.x, -wo.y, wo.z);

    if u_select < b.p_sheen {
        let c = sample_cosine_hemisphere(u);
        let l = normalize(vec3f(c.x - c.z * b.sheen_b, c.y, c.z * b.sheen_a));
        let t = b.sheen_t;
        let wi = vec3f(l.x * t.x - l.y * t.y, l.x * t.y + l.y * t.x, l.z);
        if wi.z <= 0.0 { return fail; }
        return from_eval(b, wo, wi);
    }
    let u_coat = u_select - b.p_sheen;
    if u_coat < b.p_coat {
        if b.coat_alpha < ALPHA_MIN {
            return BsdfSample(mirror, vec3f(b.below * b.coat * fresnel_dielectric(wo.z, COAT_IOR) / b.p_coat), 1.0, true, false);
        }
        let wi = reflect_about(wo, sample_vndf(wo, vec2f(b.coat_alpha), u));
        if wi.z <= 0.0 { return fail; }
        return from_eval(b, wo, wi);
    }
    let u_lobe = u_coat - b.p_coat;
    let through = b.below * coat_transmission(b, wo.z, wo.z);

    if u_lobe < b.p_metal {
        if !rough {
            return BsdfSample(mirror, through * b.w_metal * metal_fresnel(b, wo.z) / b.p_metal, 1.0, true, false);
        }
        let wi = reflect_about(wo, sample_vndf(wo, a, u));
        if wi.z <= 0.0 { return fail; }
        return from_eval(b, wo, wi);
    }

    if u_lobe < b.p_metal + b.p_glass {
        let u_rt = (u_lobe - b.p_metal) / b.p_glass;
        if !rough {
            var f = fresnel_dielectric(wo.z, b.eta);
            if b.thin {
                f = thin_reflectance(fresnel_dielectric(wo.z, b.ior));
            }
            if b.reflect_only {
                return BsdfSample(mirror, vec3f(through * b.w_glass * f / b.p_glass), 1.0, true, false);
            }
            if u_rt < f {
                return BsdfSample(mirror, vec3f(through * b.w_glass / b.p_glass), 1.0, true, false);
            }
            if b.thin {
                return BsdfSample(-wo, through * b.w_glass * b.base / b.p_glass, 1.0, true, false);
            }
            let wt = refract_about(wo, vec3f(0.0, 0.0, 1.0), b.eta);
            return BsdfSample(wt, b.below * coat_transmission(b, wo.z, wt.z) * b.w_glass * b.base / (b.p_glass * b.eta * b.eta), 1.0, true, false);
        }
        let h = sample_vndf(wo, a, u);
        var f = fresnel_dielectric(dot(wo, h), b.eta);
        if b.thin {
            f = thin_reflectance(fresnel_dielectric(dot(wo, h), b.ior));
        }
        var wi = reflect_about(wo, h);
        if b.reflect_only || u_rt < f {
            if wi.z <= 0.0 { return fail; }
        } else if b.thin {
            if wi.z <= 0.0 { return fail; }
            wi = vec3f(wi.x, wi.y, -wi.z);
        } else {
            wi = refract_about(wo, h, b.eta);
            if wi.z >= 0.0 { return fail; }
        }
        return from_eval(b, wo, wi);
    }

    if u_lobe < b.p_metal + b.p_glass + b.p_spec {
        if !rough {
            return BsdfSample(mirror, vec3f(through * b.w_plastic * fresnel_dielectric(wo.z, b.ior) / b.p_spec), 1.0, true, false);
        }
        let wi = reflect_about(wo, sample_vndf(wo, a, u));
        if wi.z <= 0.0 { return fail; }
        return from_eval(b, wo, wi);
    }

    if u_lobe < b.p_metal + b.p_glass + b.p_spec + b.p_diff {
        return from_eval(b, wo, sample_cosine_hemisphere(u));
    }

    if !SUBSURFACE || b.p_sss <= 0.0 {
        return fail;
    }
    var h = vec3f(0.0, 0.0, 1.0);
    if rough {
        h = sample_vndf(wo, vec2f(b.alpha), u);
    }
    let wi = refract_about(wo, h, b.ior);
    if wi.z >= 0.0 { return fail; }
    let into = 1.0 - fresnel_dielectric(wo.z, b.ior);
    return BsdfSample(wi, vec3f(through * b.w_sss * into / b.p_sss), 1.0, true, true);
}
