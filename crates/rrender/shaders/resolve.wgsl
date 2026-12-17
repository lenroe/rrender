fn id_color(id: u32) -> vec3f {
    if id == 0u {
        return vec3f(0.0);
    }
    let h = hash_u32(id * 0x9e3779b9u);
    return vec3f(f32(h & 255u), f32((h >> 8u) & 255u), f32((h >> 16u) & 255u)) / 255.0 * 0.8 + 0.2;
}

@compute @workgroup_size(WORKGROUP, WORKGROUP)
fn resolve_main(@builtin(global_invocation_id) gid: vec3u) {
    if gid.x >= P.width || gid.y >= P.height {
        return;
    }
    let idx = gid.y * P.width + gid.x;
    let a = aovs[idx];
    var c = vec3f(0.0);
    switch P.view_mode {
        case 0u: {
            let spp = samples_in_row(gid.y);
            if spp == 0u && P.row_offset > 0u {
                return;
            }
            if spp > 0u {
                c = linear_to_srgb(accum[idx].rgb / f32(spp) * P.exposure);
            }
        }
        case 1u: {
            if a.dist > 0.0 {
                c = vec3f(P.depth_reference / (P.depth_reference + a.depth));
            }
        }
        case 2u: {
            if a.dist > 0.0 {
                c = a.normal * 0.5 + 0.5;
            }
        }
        case 3u: {
            c = linear_to_srgb(a.albedo);
        }
        default: {
            c = id_color(a.ids.x);
        }
    }
    textureStore(display, gid.xy, vec4f(c, 1.0));
}
