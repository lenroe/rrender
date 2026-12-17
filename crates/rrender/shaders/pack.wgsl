@compute @workgroup_size(WORKGROUP, WORKGROUP)
fn pack_main(@builtin(global_invocation_id) gid: vec3u) {
    if gid.x >= P.width || gid.y >= P.height {
        return;
    }
    let n = P.width * P.height;
    let i = gid.y * P.width + gid.x;
    let outputs = P.outputs;
    let a = aovs[i];
    let spp = samples_in_row(gid.y);
    let inv_spp = select(0.0, 1.0 / f32(spp), spp > 0u);
    var base = 0u;
    if (outputs & OUT_COLOR) != 0u {
        let c = bitcast<vec4u>(accum[i] * inv_spp);
        packed[base + i * 4u] = c.x;
        packed[base + i * 4u + 1u] = c.y;
        packed[base + i * 4u + 2u] = c.z;
        packed[base + i * 4u + 3u] = c.w;
        base += 4u * n;
    }
    if (outputs & OUT_DEPTH) != 0u {
        packed[base + i] = bitcast<u32>(a.depth);
        base += n;
    }
    if (outputs & OUT_DISTANCE) != 0u {
        packed[base + i] = bitcast<u32>(a.dist);
        base += n;
    }
    if (outputs & OUT_NORMAL) != 0u {
        packed[base + i * 3u] = bitcast<u32>(a.normal.x);
        packed[base + i * 3u + 1u] = bitcast<u32>(a.normal.y);
        packed[base + i * 3u + 2u] = bitcast<u32>(a.normal.z);
        base += 3u * n;
    }
    if (outputs & OUT_ALBEDO) != 0u {
        packed[base + i * 3u] = bitcast<u32>(a.albedo.x);
        packed[base + i * 3u + 1u] = bitcast<u32>(a.albedo.y);
        packed[base + i * 3u + 2u] = bitcast<u32>(a.albedo.z);
        base += 3u * n;
    }
    if (outputs & OUT_IDS) != 0u {
        packed[base + i * 3u] = a.ids.x;
        packed[base + i * 3u + 1u] = a.ids.y;
        packed[base + i * 3u + 2u] = a.ids.z;
        base += 3u * n;
    }
    if (outputs & OUT_SENSOR_DEPTH) != 0u {
        packed[base + i] = a.ids.w;
        base += n;
    }
    if (outputs & OUT_AUX_ALBEDO) != 0u {
        let v = bitcast<vec4u>(aux_accum[2u * i] * inv_spp);
        packed[base + i * 3u] = v.x;
        packed[base + i * 3u + 1u] = v.y;
        packed[base + i * 3u + 2u] = v.z;
        base += 3u * n;
    }
    if (outputs & OUT_AUX_NORMAL) != 0u {
        let v = bitcast<vec4u>(aux_accum[2u * i + 1u] * inv_spp);
        packed[base + i * 3u] = v.x;
        packed[base + i * 3u + 1u] = v.y;
        packed[base + i * 3u + 2u] = v.z;
    }
}
