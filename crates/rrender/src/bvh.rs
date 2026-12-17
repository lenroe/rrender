use bytemuck::{Pod, Zeroable};
use glam::Vec3;
use rrender_model::{Aabb, Mesh};

pub(crate) const LEAF_BIT: u32 = 0x8000_0000;

#[repr(C)]
#[derive(Clone, Copy, Debug, Pod, Zeroable)]
pub(crate) struct GpuNode {
    pub a_min: [f32; 3],
    pub a_ref: u32,
    pub a_max: [f32; 3],
    pub a_count: u32,
    pub b_min: [f32; 3],
    pub b_ref: u32,
    pub b_max: [f32; 3],
    pub b_count: u32,
}

#[derive(Clone, Debug, Default)]
pub(crate) struct Bvh {
    pub nodes: Vec<GpuNode>,
    pub prim_order: Vec<u32>,
    pub bounds: Aabb,
}

const BINS: usize = 16;
const MAX_LEAF: u32 = 4;
const MAX_DEPTH: u32 = 40;
pub(crate) const TRAVERSAL_STACK: u32 = MAX_DEPTH + 8;

struct BuildNode {
    bounds: Aabb,
    first: u32,
    count: u32,
    left: u32,
}

impl Bvh {
    pub fn of_mesh(mesh: &Mesh) -> Self {
        let boxes: Vec<Aabb> = mesh
            .indices
            .as_chunks::<3>()
            .0
            .iter()
            .map(|t| Aabb::from_points(&[t[0], t[1], t[2]].map(|i| mesh.positions[i as usize])))
            .collect();
        Self::build(&boxes)
    }

    pub fn build(prim_bounds: &[Aabb]) -> Self {
        let n = prim_bounds.len();
        if n == 0 {
            return Self::default();
        }
        let centers: Vec<Vec3> = prim_bounds.iter().map(Aabb::center).collect();
        let mut order: Vec<u32> = (0..n as u32).collect();
        let root_bounds = prim_bounds.iter().fold(Aabb::EMPTY, |a, b| a.union(*b));
        let mut nodes = vec![BuildNode { bounds: root_bounds, first: 0, count: n as u32, left: 0 }];

        let mut stack = vec![(0usize, 0u32)];
        while let Some((ni, depth)) = stack.pop() {
            let (first, count) = (nodes[ni].first as usize, nodes[ni].count);
            if count <= 1 || depth >= MAX_DEPTH {
                continue;
            }
            let prims = &mut order[first..first + count as usize];
            let Some(mid) = split(prims, prim_bounds, &centers, nodes[ni].bounds) else {
                continue;
            };
            let bounds_of = |s: &[u32]| s.iter().fold(Aabb::EMPTY, |a, &p| a.union(prim_bounds[p as usize]));
            let (lb, rb) = (bounds_of(&prims[..mid]), bounds_of(&prims[mid..]));
            let left = nodes.len();
            nodes.push(BuildNode { bounds: lb, first: first as u32, count: mid as u32, left: 0 });
            nodes.push(BuildNode { bounds: rb, first: (first + mid) as u32, count: count - mid as u32, left: 0 });
            nodes[ni].left = left as u32;
            stack.push((left, depth + 1));
            stack.push((left + 1, depth + 1));
        }

        Self { nodes: flatten(&nodes), prim_order: order, bounds: root_bounds }
    }
}

// Binned surface area heuristic (Wald 2007).
fn split(prims: &mut [u32], bounds: &[Aabb], centers: &[Vec3], node_bounds: Aabb) -> Option<usize> {
    let count = prims.len() as u32;
    let cb = prims.iter().fold(Aabb::EMPTY, |a, &p| a.grow(centers[p as usize]));
    let extent = cb.max - cb.min;
    let bin_of = |p: u32, axis: usize| (((centers[p as usize][axis] - cb.min[axis]) * (BINS as f32 / extent[axis])) as usize).min(BINS - 1);

    let mut best = (f32::INFINITY, 0usize, 0usize);
    for axis in 0..3 {
        if extent[axis] <= 1e-12 {
            continue;
        }
        let mut bin_bounds = [Aabb::EMPTY; BINS];
        let mut bin_count = [0u32; BINS];
        for &p in prims.iter() {
            let b = bin_of(p, axis);
            bin_bounds[b] = bin_bounds[b].union(bounds[p as usize]);
            bin_count[b] += 1;
        }
        let mut right_area = [0.0f32; BINS];
        let (mut acc, mut cnt) = (Aabb::EMPTY, 0);
        let mut right_count = [0u32; BINS];
        for i in (1..BINS).rev() {
            acc = acc.union(bin_bounds[i]);
            cnt += bin_count[i];
            right_area[i] = acc.half_area();
            right_count[i] = cnt;
        }
        let (mut acc, mut cnt) = (Aabb::EMPTY, 0);
        for i in 0..BINS - 1 {
            acc = acc.union(bin_bounds[i]);
            cnt += bin_count[i];
            let cost = acc.half_area() * cnt as f32 + right_area[i + 1] * right_count[i + 1] as f32;
            if cnt > 0 && right_count[i + 1] > 0 && cost < best.0 {
                best = (cost, axis, i);
            }
        }
    }

    let leaf_cost = node_bounds.half_area() * count as f32;
    let split_cost = best.0 + node_bounds.half_area();
    if best.0.is_finite() && (split_cost < leaf_cost || count > MAX_LEAF) {
        let (axis, bin) = (best.1, best.2);
        return Some(partition(prims, |p| bin_of(p, axis) <= bin));
    }
    if count > MAX_LEAF {
        return Some(prims.len() / 2);
    }
    None
}

fn partition(s: &mut [u32], pred: impl Fn(u32) -> bool) -> usize {
    let mut i = 0;
    for j in 0..s.len() {
        if pred(s[j]) {
            s.swap(i, j);
            i += 1;
        }
    }
    i
}

fn flatten(nodes: &[BuildNode]) -> Vec<GpuNode> {
    let mut gpu_index = vec![u32::MAX; nodes.len()];
    let mut next = 0;
    for (i, n) in nodes.iter().enumerate() {
        if n.left != 0 {
            gpu_index[i] = next;
            next += 1;
        }
    }
    let child = |i: usize| -> ([f32; 3], [f32; 3], u32, u32) {
        let n = &nodes[i];
        let (r, c) = if n.left != 0 { (gpu_index[i], 0) } else { (n.first, LEAF_BIT | n.count) };
        (n.bounds.min.to_array(), n.bounds.max.to_array(), r, c)
    };
    if nodes[0].left == 0 {
        let (a_min, a_max, a_ref, a_count) = child(0);
        return vec![GpuNode { a_min, a_ref, a_max, a_count, b_min: [0.0; 3], b_ref: 0, b_max: [0.0; 3], b_count: LEAF_BIT }];
    }
    nodes
        .iter()
        .filter(|n| n.left != 0)
        .map(|n| {
            let (a_min, a_max, a_ref, a_count) = child(n.left as usize);
            let (b_min, b_max, b_ref, b_count) = child(n.left as usize + 1);
            GpuNode { a_min, a_ref, a_max, a_count, b_min, b_ref, b_max, b_count }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn count_prims(bvh: &Bvh) -> u32 {
        bvh.nodes.iter().flat_map(|n| [n.a_count, n.b_count]).filter(|c| c & LEAF_BIT != 0).map(|c| c & !LEAF_BIT).sum()
    }

    #[test]
    fn every_primitive_lands_in_exactly_one_leaf() {
        let boxes: Vec<Aabb> = (0..1000)
            .map(|i| {
                let p = Vec3::new((i % 10) as f32, ((i / 10) % 10) as f32, (i / 100) as f32);
                Aabb { min: p, max: p + Vec3::splat(0.5) }
            })
            .collect();
        let bvh = Bvh::build(&boxes);
        assert_eq!(count_prims(&bvh), 1000);
        let mut seen = bvh.prim_order.clone();
        seen.sort();
        assert_eq!(seen, (0..1000).collect::<Vec<_>>());
    }

    #[test]
    fn single_primitive_and_degenerate_inputs() {
        let one = Bvh::build(&[Aabb { min: Vec3::ZERO, max: Vec3::ONE }]);
        assert_eq!(one.nodes.len(), 1);
        assert_eq!(count_prims(&one), 1);
        let same = vec![Aabb { min: Vec3::ZERO, max: Vec3::ONE }; 37];
        assert_eq!(count_prims(&Bvh::build(&same)), 37);
    }
}
