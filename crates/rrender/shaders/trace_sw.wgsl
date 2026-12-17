fn trace(o: vec3f, d: vec3f, tmax: f32, any_hit: bool, rnd: f32) -> Hit {
    var hit = Hit(tmax, 0.0, 0.0, NONE, NONE);
    if P.num_instances == 0u {
        return hit;
    }
    let inv_d = safe_inverse(d);
    var stack: array<u32, BVH_STACK>;
    var sp = 0u;
    var node = 0u;
    loop {
        let n = tlas[node];
        var ta = box_entry(n.a_min, n.a_max, o, inv_d, hit.t);
        var tb = box_entry(n.b_min, n.b_max, o, inv_d, hit.t);
        if ta < INF && (n.a_count & LEAF_BIT) != 0u {
            for (var i = n.a_ref; i < n.a_ref + (n.a_count & ~LEAF_BIT); i++) {
                if traverse_blas(i, o, d, &hit, any_hit, rnd) && any_hit { return hit; }
            }
            ta = INF;
        }
        if tb < hit.t && (n.b_count & LEAF_BIT) != 0u {
            for (var i = n.b_ref; i < n.b_ref + (n.b_count & ~LEAF_BIT); i++) {
                if traverse_blas(i, o, d, &hit, any_hit, rnd) && any_hit { return hit; }
            }
            tb = INF;
        }
        if !next_node(n, ta, tb, hit.t, &node, &stack, &sp) { break; }
    }
    return hit;
}

fn trace_instance(o: vec3f, d: vec3f, tmax: f32, inst: u32, rnd: f32) -> Hit {
    var hit = Hit(tmax, 0.0, 0.0, NONE, NONE);
    traverse_blas(inst, o, d, &hit, false, rnd);
    return hit;
}

fn trace_through(o: vec3f, d: vec3f) {
    if P.num_instances == 0u {
        return;
    }
    let inv_d = safe_inverse(d);
    var stack: array<u32, BVH_STACK>;
    var sp = 0u;
    var node = 0u;
    loop {
        let n = tlas[node];
        var ta = box_entry(n.a_min, n.a_max, o, inv_d, INF);
        var tb = box_entry(n.b_min, n.b_max, o, inv_d, INF);
        if ta < INF && (n.a_count & LEAF_BIT) != 0u {
            for (var i = n.a_ref; i < n.a_ref + (n.a_count & ~LEAF_BIT); i++) {
                cross_instance(i, o, d);
            }
            ta = INF;
        }
        if tb < INF && (n.b_count & LEAF_BIT) != 0u {
            for (var i = n.b_ref; i < n.b_ref + (n.b_count & ~LEAF_BIT); i++) {
                cross_instance(i, o, d);
            }
            tb = INF;
        }
        if !next_node(n, ta, tb, INF, &node, &stack, &sp) { break; }
    }
}

fn cross_instance(inst: u32, o: vec3f, d: vec3f) {
    var hit = Hit(INF, 0.0, 0.0, NONE, NONE);
    if crossing_wanted(inst) && traverse_blas(inst, o, d, &hit, true, ALPHA_CUT_AT_HALF) {
        crossed(inst);
    }
}

fn traverse_blas(inst_index: u32, o_world: vec3f, d_world: vec3f, hit: ptr<function, Hit>,
                 any_hit: bool, rnd: f32) -> bool {
    let inst = instances[inst_index];
    let o = xform_point(inst.w2o0, inst.w2o1, inst.w2o2, o_world);
    let d = xform_vector(inst.w2o0, inst.w2o1, inst.w2o2, d_world);
    let inv_d = safe_inverse(d);
    let alpha_test = (inst.flags & INSTANCE_ALPHA_TEST) != 0u;

    var stack: array<u32, BVH_STACK>;
    var sp = 0u;
    var node = inst.blas_root;
    var found = false;
    loop {
        let n = blas[node];
        var ta = box_entry(n.a_min, n.a_max, o, inv_d, (*hit).t);
        var tb = box_entry(n.b_min, n.b_max, o, inv_d, (*hit).t);
        if ta < INF && (n.a_count & LEAF_BIT) != 0u {
            if intersect_leaf(n.a_ref, n.a_count & ~LEAF_BIT, inst_index, alpha_test, o, d, hit, rnd) {
                found = true;
                if any_hit { return true; }
            }
            ta = INF;
        }
        if tb < (*hit).t && (n.b_count & LEAF_BIT) != 0u {
            if intersect_leaf(n.b_ref, n.b_count & ~LEAF_BIT, inst_index, alpha_test, o, d, hit, rnd) {
                found = true;
                if any_hit { return true; }
            }
            tb = INF;
        }
        if !next_node(n, ta, tb, (*hit).t, &node, &stack, &sp) { break; }
    }
    return found;
}

fn next_node(n: Node, ta_in: f32, tb_in: f32, tmax: f32, node: ptr<function, u32>,
             stack: ptr<function, array<u32, BVH_STACK>>, sp: ptr<function, u32>) -> bool {
    let ta = select(INF, ta_in, ta_in < tmax);
    let tb = select(INF, tb_in, tb_in < tmax);
    if ta < INF && tb < INF {
        let near_a = ta <= tb;
        *node = select(n.b_ref, n.a_ref, near_a);
        if *sp < BVH_STACK {
            (*stack)[*sp] = select(n.a_ref, n.b_ref, near_a);
            *sp += 1u;
        }
    } else if ta < INF {
        *node = n.a_ref;
    } else if tb < INF {
        *node = n.b_ref;
    } else {
        if *sp == 0u { return false; }
        *sp -= 1u;
        *node = (*stack)[*sp];
    }
    return true;
}

fn intersect_leaf(first: u32, count: u32, inst_index: u32, alpha_test: bool, o: vec3f, d: vec3f,
                  hit: ptr<function, Hit>, rnd: f32) -> bool {
    var found = false;
    for (var i = first; i < first + count; i++) {
        let tri = tris[i];
        let pv = cross(d, tri.e2);
        let det = dot(tri.e1, pv);
        if det == 0.0 {
            continue;
        }
        let inv_det = 1.0 / det;
        let tv = o - tri.v0;
        let u = dot(tv, pv) * inv_det;
        if u < 0.0 || u > 1.0 {
            continue;
        }
        let qv = cross(tv, tri.e1);
        let v = dot(d, qv) * inv_det;
        if v < 0.0 || u + v > 1.0 {
            continue;
        }
        let t = dot(tri.e2, qv) * inv_det;
        if t <= 0.0 || t >= (*hit).t {
            continue;
        }
        if alpha_test && !alpha_accepts(inst_index, i, u, v, rnd) {
            continue;
        }
        *hit = Hit(t, u, v, inst_index, i);
        found = true;
    }
    return found;
}

fn safe_inverse(d: vec3f) -> vec3f {
    let eps = select(vec3f(1e-20), vec3f(-1e-20), d < vec3f(0.0));
    return 1.0 / select(d, eps, abs(d) < vec3f(1e-20));
}

fn box_entry(bmin: vec3f, bmax: vec3f, o: vec3f, inv_d: vec3f, tmax: f32) -> f32 {
    let t0 = (bmin - o) * inv_d;
    let t1 = (bmax - o) * inv_d;
    let lo = min(t0, t1);
    let hi = max(t0, t1);
    let tn = max(max(lo.x, lo.y), max(lo.z, 0.0));
    let tf = min(min(hi.x, hi.y), min(hi.z, tmax));
    return select(INF, tn, tn <= tf);
}
