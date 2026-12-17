override SUBSURFACE: bool = true;

const SUBSURFACE_MAX_STEPS: u32 = 1024u;

struct SubsurfaceExit {
    found: bool,
    hit: Hit,
    ray: Ray,
    weight: vec3f,
}

// Random-walk subsurface scattering; albedo fit of Chiang et al. 2016.
fn subsurface_single_albedo(a: f32, g: f32) -> f32 {
    let g2 = g * g;
    let g3 = g2 * g;
    let g4 = g3 * g;
    let g5 = g4 * g;
    let g6 = g5 * g;
    let g7 = g6 * g;
    let fa = 1.8260523782 - 1.28451056436 * g - 1.79904629312 * g2 + 9.19393289202 * g3 - 22.8215585862 * g4 + 32.0234874259 * g5
        - 23.6264803333 * g6 + 7.21067002658 * g7;
    let fb = 4.98511194385 + 0.127355959438 * exp(31.1491581433 * g - 201.847017512 * g2 + 841.576016723 * g3 - 2018.09288505 * g4
        + 2731.71560286 * g5 - 1935.41424244 * g6 + 559.009054474 * g7);
    let fc = 1.09686102424 - 0.394704063468 * g + 1.05258115941 * g2 - 8.83963712726 * g3 + 28.8643230661 * g4 - 46.8802913581 * g5
        + 38.5402837518 * g6 - 12.7181042538 * g7;
    let fd = 0.496310210422 + 0.360146581622 * g - 2.15139309747 * g2 + 17.8896899217 * g3 - 55.2984010333 * g4 + 82.065982243 * g5
        - 58.5106008578 * g6 + 15.8478295021 * g7;
    let fe = 4.23190299701 + 0.00310603949088 * exp(76.7316253952 * g - 594.356773233 * g2 + 2448.8834203 * g3 - 5576.68528998 * g4
        + 7116.60171912 * g5 - 4763.54467887 * g6 + 1303.5318055 * g7);
    let ff = 2.40602999408 - 2.51814844609 * g + 9.18494908356 * g2 - 79.2191708682 * g3 + 259.082868209 * g4 - 403.613804597 * g5
        + 302.85712436 * g6 - 87.4370473567 * g7;
    let blend = pow(a, 0.25);
    let alpha = (1.0 - blend) * fa * pow(atan(fb * a), fc) + blend * fd * pow(atan(fe * a), ff);
    return clamp(alpha, 0.0, 0.999999);
}

fn henyey_greenstein(cos_t: f32, g: f32) -> f32 {
    let d = 1.0 + g * g - 2.0 * g * cos_t;
    return (1.0 - g * g) / (4.0 * PI * d * sqrt(d));
}

fn sample_henyey_greenstein(d: vec3f, g: f32, u: vec2f) -> vec3f {
    var cos_t = 1.0 - 2.0 * u.x;
    if abs(g) > 1e-3 {
        let k = (1.0 - g * g) / (1.0 - g + 2.0 * g * u.x);
        cos_t = clamp((1.0 + g * g - k * k) / (2.0 * g), -1.0, 1.0);
    }
    return from_cosine(d, cos_t, u.y);
}

fn from_cosine(axis: vec3f, cos_t: f32, u: f32) -> vec3f {
    let sin_t = sqrt(max(0.0, 1.0 - cos_t * cos_t));
    let phi = TAU * u;
    return onb(axis) * vec3f(sin_t * cos(phi), sin_t * sin(phi), cos_t);
}

// Dwivedi sampling (Křivánek & d'Eon 2014, Meng et al. 2016).
fn flight_pdf(sigma_t: vec3f, t: f32, through: bool) -> vec3f {
    let tr = exp(-sigma_t * t);
    return select(sigma_t * tr, tr, through);
}

fn subsurface_walk(p: vec3f, ng: vec3f, d_in: vec3f, inst: u32, m: MaterialSample, throughput: vec3f, rng: ptr<function, Rng>)
    -> SubsurfaceExit {
    var result = SubsurfaceExit(false, Hit(0.0, 0.0, 0.0, NONE, NONE), Ray(p, d_in), vec3f(0.0));
    let g = m.subsurface_anisotropy;
    let base = clamp(m.base, vec3f(0.0), vec3f(1.0));
    var alpha = vec3f(subsurface_single_albedo(base.x, g), subsurface_single_albedo(base.y, g), subsurface_single_albedo(base.z, g));
    var weight = select(vec3f(1.0), alpha / 0.2, alpha < vec3f(0.2));
    alpha = max(alpha, vec3f(0.2));
    let sigma_t = (4.0 * PI) / (max(m.subsurface_radius, vec3f(1e-9)) * (1.0 - g));
    let sigma_s = sigma_t * alpha;

    let a = max3(alpha);
    let v = 1.0 / sqrt(1.0 - pow(a, 2.44294 - 0.0215813 * a + 0.578637 / a));
    let phase_log = log((v + 1.0) / (v - 1.0));
    let guided_fraction = 1.0 - max(0.5, pow(abs(g), 0.125));
    var opposite = -1.0;

    var o = offset_origin(p, ng, d_in);
    var d = d_in;
    for (var step = 0u; step < SUBSURFACE_MAX_STEPS; step++) {
        let share = throughput * weight * alpha;
        let total = share.x + share.y + share.z;
        if total <= 0.0 {
            break;
        }
        let pc = share / total;
        let u = rand1(rng);
        var st = select(select(sigma_t.z, sigma_t.y, u < pc.x + pc.y), sigma_t.x, u < pc.x);

        var forward = 0.0;
        var backward = 0.0;
        var stretch_forward = 1.0;
        var stretch_backward = 1.0;
        var backward_fraction = 0.0;
        if step > 0u {
            let guided = rand1(rng) < guided_fraction;
            var toward_opposite = false;
            if opposite >= 0.0 {
                let x = clamp(dot(o - p, -ng), 0.0, opposite);
                backward_fraction = 1.0 / (1.0 + exp((opposite - 2.0 * x) / v));
                toward_opposite = rand1(rng) < backward_fraction;
            }
            let r = rand2(rng);
            let prev = d;
            var cos_n: f32;
            if guided {
                cos_n = v - (v + 1.0) * exp(-r.x * phase_log);
                cos_n = select(cos_n, -cos_n, toward_opposite);
                d = from_cosine(ng, cos_n, r.y);
            } else {
                d = sample_henyey_greenstein(prev, g, r);
                cos_n = dot(d, ng);
            }
            let hg = henyey_greenstein(dot(prev, d), g);
            forward = 1.0 / (TAU * (v - cos_n) * phase_log * hg);
            backward = 1.0 / (TAU * (v + cos_n) * phase_log * hg);
            stretch_forward = 1.0 - cos_n / v;
            stretch_backward = 1.0 + cos_n / v;
            if guided {
                st *= select(stretch_forward, stretch_backward, toward_opposite);
            }
        }

        let t = -log(1.0 - rand1(rng)) / st;
        let reach = select(t, max(t, 10.0 / min(sigma_t.x, min(sigma_t.y, sigma_t.z))), step == 0u);
        var hit = trace_instance(o, d, reach, inst, rand1(rng));
        if step == 0u && hit.inst != NONE {
            opposite = max(dot(o + d * hit.t - p, -ng), 0.0);
            if hit.t >= t {
                hit.inst = NONE;
            }
        }
        let through = hit.inst != NONE;
        let dist = select(t, hit.t, through);
        var pdf = flight_pdf(sigma_t, dist, through);
        if step > 0u {
            var guided_pdf = flight_pdf(stretch_forward * sigma_t, dist, through) * forward;
            if opposite >= 0.0 {
                let toward = flight_pdf(stretch_backward * sigma_t, dist, through) * backward;
                guided_pdf = mix(guided_pdf, toward, backward_fraction);
            }
            pdf = mix(pdf, guided_pdf, guided_fraction);
        }
        let tr = exp(-sigma_t * dist);
        weight *= select(sigma_s * tr, tr, through) / dot(pc, pdf);
        if through {
            result.found = true;
            result.hit = hit;
            result.ray = Ray(o + d * (2.0 * hit.t), -d);
            result.weight = weight;
            break;
        }
        o += d * t;
        if step >= 8u {
            let survive = min(1.0, max3(weight));
            if rand1(rng) >= survive {
                break;
            }
            weight /= survive;
        }
    }
    return result;
}
