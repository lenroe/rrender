@group(0) @binding(18) var scene_tlas: acceleration_structure;

fn trace(o: vec3f, d: vec3f, tmax: f32, any_hit: bool, rnd: f32) -> Hit {
    var hit = Hit(tmax, 0.0, 0.0, NONE, NONE);
    if P.num_instances == 0u {
        return hit;
    }
    var rq: ray_query;
    let flags = select(RAY_FLAG_NONE, RAY_FLAG_TERMINATE_ON_FIRST_HIT, any_hit);
    rayQueryInitialize(&rq, scene_tlas, RayDesc(flags, 0xffu, 0.0, tmax, o, d));
    while rayQueryProceed(&rq) {
        let c = rayQueryGetCandidateIntersection(&rq);
        let inst = c.instance_custom_data;
        if alpha_accepts(inst, instances[inst].tri_base + c.primitive_index, c.barycentrics.x, c.barycentrics.y, rnd) {
            rayQueryConfirmIntersection(&rq);
        }
    }
    let h = rayQueryGetCommittedIntersection(&rq);
    if h.kind == RAY_QUERY_INTERSECTION_TRIANGLE {
        let inst = h.instance_custom_data;
        hit = Hit(h.t, h.barycentrics.x, h.barycentrics.y, inst, instances[inst].tri_base + h.primitive_index);
    }
    return hit;
}

fn trace_instance(o: vec3f, d: vec3f, tmax: f32, inst: u32, rnd: f32) -> Hit {
    var hit = Hit(tmax, 0.0, 0.0, NONE, NONE);
    var rq: ray_query;
    rayQueryInitialize(&rq, scene_tlas, RayDesc(RAY_FLAG_FORCE_NO_OPAQUE, 0xffu, 0.0, tmax, o, d));
    while rayQueryProceed(&rq) {
        let c = rayQueryGetCandidateIntersection(&rq);
        if c.instance_custom_data != inst {
            continue;
        }
        let i = instances[inst];
        if (i.flags & INSTANCE_ALPHA_TEST) == 0u || alpha_accepts(inst, i.tri_base + c.primitive_index, c.barycentrics.x, c.barycentrics.y, rnd) {
            rayQueryConfirmIntersection(&rq);
        }
    }
    let h = rayQueryGetCommittedIntersection(&rq);
    if h.kind == RAY_QUERY_INTERSECTION_TRIANGLE {
        hit = Hit(h.t, h.barycentrics.x, h.barycentrics.y, inst, instances[inst].tri_base + h.primitive_index);
    }
    return hit;
}

fn trace_through(o: vec3f, d: vec3f) {
    if P.num_instances == 0u {
        return;
    }
    var rq: ray_query;
    rayQueryInitialize(&rq, scene_tlas, RayDesc(RAY_FLAG_FORCE_NO_OPAQUE, 0xffu, 0.0, INF, o, d));
    while rayQueryProceed(&rq) {
        let c = rayQueryGetCandidateIntersection(&rq);
        let inst = c.instance_custom_data;
        if !crossing_wanted(inst) {
            continue;
        }
        let i = instances[inst];
        if (i.flags & INSTANCE_ALPHA_TEST) == 0u || alpha_accepts(inst, i.tri_base + c.primitive_index, c.barycentrics.x, c.barycentrics.y, ALPHA_CUT_AT_HALF) {
            crossed(inst);
        }
    }
}
