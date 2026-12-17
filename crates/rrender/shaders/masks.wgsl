struct MaskParams { words: u32, pad0: u32, pad1: u32, pad2: u32 }

@group(3) @binding(0) var<uniform> M: MaskParams;
@group(3) @binding(1) var<storage, read> mask_class: array<u32>;
@group(3) @binding(2) var<storage, read_write> mask_bits: array<u32>;

var<private> mask_base: u32;

@compute @workgroup_size(WORKGROUP, WORKGROUP)
fn masks_main(@builtin(global_invocation_id) gid: vec3u) {
    if gid.x >= P.width || gid.y >= P.height {
        return;
    }
    mask_base = (gid.y * P.width + gid.x) * M.words;
    for (var w = 0u; w < M.words; w++) {
        mask_bits[mask_base + w] = 0u;
    }
    let ray = camera_ray(vec2f(gid.xy) + 0.5, vec2f(0.5));
    trace_through(ray.o, ray.d);
}

fn class_bit(inst: u32) -> vec2u {
    let c = mask_class[inst];
    if c == NONE {
        return vec2u(0u);
    }
    return vec2u(mask_base + c / 32u, 1u << (c % 32u));
}

fn crossing_wanted(inst: u32) -> bool {
    let b = class_bit(inst);
    return b.y != 0u && (mask_bits[b.x] & b.y) == 0u;
}

fn crossed(inst: u32) {
    let b = class_bit(inst);
    mask_bits[b.x] |= b.y;
}
