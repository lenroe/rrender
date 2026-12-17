fn hash_u32(x_in: u32) -> u32 {
    var x = x_in;
    x ^= x >> 16u;
    x *= 0x7feb352du;
    x ^= x >> 15u;
    x *= 0x846ca68bu;
    x ^= x >> 16u;
    return x;
}

struct Rng { seed: u32, index: u32, dim: u32 }

fn rng_init(pixel: vec2u, sample: u32) -> Rng {
    return Rng(hash_u32(pixel.x ^ hash_u32(pixel.y ^ hash_u32(P.seed))), sample, 0u);
}

fn lk_permute(x_in: u32, seed: u32) -> u32 {
    var x = x_in + seed;
    x ^= x * 0x6c50b47cu;
    x ^= x * 0xb82f1e52u;
    x ^= x * 0xc7afe638u;
    x ^= x * 0x8d22f6e6u;
    return x;
}

// Owen-scrambled Sobol (Burley 2020).
fn nested_uniform_scramble(x: u32, seed: u32) -> u32 {
    return reverseBits(lk_permute(reverseBits(x), seed));
}

fn sobol_dim1(index: u32) -> u32 {
    var v = 1u << 31u;
    var r = 0u;
    var i = index;
    while i != 0u {
        if (i & 1u) != 0u {
            r ^= v;
        }
        i >>= 1u;
        v ^= v >> 1u;
    }
    return r;
}

fn rand2_bits(rng: ptr<function, Rng>) -> vec2u {
    let s = hash_u32((*rng).seed ^ ((*rng).dim * 0x9e3779b9u));
    (*rng).dim += 1u;
    let i = nested_uniform_scramble((*rng).index, s);
    let x = nested_uniform_scramble(reverseBits(i), hash_u32(s ^ 0xa511e9b3u));
    let y = nested_uniform_scramble(sobol_dim1(i), hash_u32(s ^ 0x63d83595u));
    return vec2u(x, y);
}

fn rand2(rng: ptr<function, Rng>) -> vec2f {
    let bits = rand2_bits(rng);
    return vec2f(hash_unit(bits.x), hash_unit(bits.y));
}

fn rand1(rng: ptr<function, Rng>) -> f32 {
    let s = hash_u32((*rng).seed ^ ((*rng).dim * 0x68bc21ebu) ^ 0x2f2b5c4du);
    (*rng).dim += 1u;
    let i = nested_uniform_scramble((*rng).index, s);
    let x = nested_uniform_scramble(reverseBits(i), hash_u32(s ^ 0x1b873593u));
    return hash_unit(x);
}

fn hash_unit(h: u32) -> f32 {
    return f32(h >> 8u) * (1.0 / 16777216.0);
}

fn sample_sphere(u: vec2f) -> vec3f {
    let z = 1.0 - 2.0 * u.x;
    let r = sqrt(max(0.0, 1.0 - z * z));
    return vec3f(r * cos(TAU * u.y), r * sin(TAU * u.y), z);
}

fn sample_cosine_hemisphere(u: vec2f) -> vec3f {
    let r = sqrt(u.x);
    let phi = TAU * u.y;
    return vec3f(r * cos(phi), r * sin(phi), sqrt(max(0.0, 1.0 - u.x)));
}

fn concentric_disk(u: vec2f) -> vec2f {
    let o = 2.0 * u - 1.0;
    if o.x == 0.0 && o.y == 0.0 {
        return vec2f(0.0);
    }
    var r: f32;
    var theta: f32;
    if abs(o.x) > abs(o.y) {
        r = o.x;
        theta = (PI / 4.0) * (o.y / o.x);
    } else {
        r = o.y;
        theta = PI / 2.0 - (PI / 4.0) * (o.x / o.y);
    }
    return r * vec2f(cos(theta), sin(theta));
}

fn sample_cone(u: vec2f, cos_max: f32) -> vec3f {
    let z = 1.0 - u.x * (1.0 - cos_max);
    let r = sqrt(max(0.0, 1.0 - z * z));
    let phi = TAU * u.y;
    return vec3f(r * cos(phi), r * sin(phi), z);
}

// Duff et al. 2017.
fn onb(n: vec3f) -> mat3x3f {
    let s = select(-1.0, 1.0, n.z >= 0.0);
    let a = -1.0 / (s + n.z);
    let b = n.x * n.y * a;
    return mat3x3f(
        vec3f(1.0 + s * n.x * n.x * a, s * b, -s * n.x),
        vec3f(b, s + n.y * n.y * a, -n.y),
        n,
    );
}

fn power_heuristic(a: f32, b: f32) -> f32 {
    let a2 = a * a;
    let b2 = b * b;
    return select(a2 / (a2 + b2), 1.0, b2 == 0.0);
}
