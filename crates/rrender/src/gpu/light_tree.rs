use bytemuck::{Pod, Zeroable};
use glam::{Quat, Vec3};
use std::f32::consts::{FRAC_PI_2, PI};

use crate::bvh::LEAF_BIT;
use rrender_model::Aabb;

// Importance sampling of many lights with an adaptive tree (Conty Estevez & Kulla 2018).
#[derive(Clone, Copy, Debug)]
pub(super) struct LightBounds {
    pub bounds: Aabb,
    pub phi: f32,
    pub w: Vec3,
    pub cos_o: f32,
    pub cos_e: f32,
    pub two_sided: bool,
}

impl LightBounds {
    pub fn triangle(a: Vec3, b: Vec3, c: Vec3, phi: f32) -> Self {
        let n = (b - a).cross(c - a).normalize_or(Vec3::Z);
        let bounds = Aabb::EMPTY.grow(a).grow(b).grow(c);
        Self { bounds, phi, w: n, cos_o: 1.0, cos_e: 0.0, two_sided: true }
    }

    pub fn point(p: Vec3, radius: f32, phi: f32) -> Self {
        let r = Vec3::splat(radius);
        Self { bounds: Aabb { min: p - r, max: p + r }, phi, w: Vec3::Z, cos_o: -1.0, cos_e: 0.0, two_sided: false }
    }

    pub fn spot(p: Vec3, radius: f32, direction: Vec3, inner: f32, outer: f32, phi: f32) -> Self {
        let inner = inner.min(outer);
        let spread = (outer - inner).max(1e-3);
        Self { w: direction.normalize(), cos_o: inner.cos(), cos_e: spread.cos(), ..Self::point(p, radius, phi) }
    }

    fn union(&self, o: &Self) -> Self {
        if self.phi <= 0.0 {
            return *o;
        }
        if o.phi <= 0.0 {
            return *self;
        }
        let (w, cos_o) = cone_union(self.w, self.cos_o, o.w, o.cos_o);
        Self {
            bounds: self.bounds.union(o.bounds),
            phi: self.phi + o.phi,
            w,
            cos_o,
            cos_e: self.cos_e.min(o.cos_e),
            two_sided: self.two_sided || o.two_sided,
        }
    }

    fn cost(&self, kr: f32) -> f32 {
        let theta_o = self.cos_o.clamp(-1.0, 1.0).acos();
        let theta_e = self.cos_e.clamp(-1.0, 1.0).acos();
        let theta_w = (theta_o + theta_e).min(PI);
        let sin_o = (1.0 - self.cos_o * self.cos_o).max(0.0).sqrt();
        let m_omega = 2.0 * PI * (1.0 - self.cos_o)
            + FRAC_PI_2 * (2.0 * theta_w * sin_o - (theta_o - 2.0 * theta_w).cos() - 2.0 * theta_o * sin_o + self.cos_o);
        let d = (self.bounds.max - self.bounds.min).max(Vec3::ZERO);
        let area = 2.0 * (d.x * d.y + d.y * d.z + d.z * d.x);
        self.phi * m_omega * kr * area.max(1e-12)
    }
}

fn merged(a: Option<LightBounds>, b: Option<LightBounds>) -> Option<LightBounds> {
    match (a, b) {
        (Some(a), Some(b)) => Some(a.union(&b)),
        (a, b) => a.or(b),
    }
}

fn cone_union(wa: Vec3, cos_a: f32, wb: Vec3, cos_b: f32) -> (Vec3, f32) {
    let theta_a = cos_a.clamp(-1.0, 1.0).acos();
    let theta_b = cos_b.clamp(-1.0, 1.0).acos();
    let theta_d = wa.dot(wb).clamp(-1.0, 1.0).acos();
    if (theta_d + theta_b).min(PI) <= theta_a {
        return (wa, cos_a);
    }
    if (theta_d + theta_a).min(PI) <= theta_b {
        return (wb, cos_b);
    }
    let theta_o = 0.5 * (theta_a + theta_d + theta_b);
    if theta_o >= PI {
        return (wa, -1.0);
    }
    let axis = wa.cross(wb);
    if axis.length_squared() < 1e-12 {
        return (wa, -1.0);
    }
    let w = Quat::from_axis_angle(axis.normalize(), theta_o - theta_a) * wa;
    (w.normalize(), theta_o.cos())
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Pod, Zeroable)]
pub(super) struct GpuLightNode {
    pub(super) min: [f32; 3],
    pub(super) phi: f32,
    pub(super) max: [f32; 3],
    pub(super) cos_o: f32,
    pub(super) w: [f32; 3],
    pub(super) cos_e: f32,
    pub(super) child: u32,
    pub(super) parent: u32,
    pub(super) two_sided: u32,
    pub(super) _pad: u32,
}

pub(crate) const LIGHT_TREE_DEPTH: u32 = 64;

const MEDIAN_SPLIT: usize = 4096;
const BINS: usize = 12;

pub(super) fn build(lights: &[LightBounds]) -> (Vec<GpuLightNode>, Vec<u32>) {
    let mut nodes = Vec::new();
    let mut leaf_of = vec![0; lights.len()];
    if lights.is_empty() {
        return (nodes, leaf_of);
    }
    let mut order: Vec<u32> = (0..lights.len() as u32).collect();
    nodes.push(GpuLightNode::zeroed());
    let mut stack = vec![(0usize, 0usize, lights.len(), u32::MAX, 0u32)];
    while let Some((node, first, end, parent, depth)) = stack.pop() {
        let range = &mut order[first..end];
        let b = range.iter().map(|&i| lights[i as usize]).reduce(|a, b| a.union(&b)).expect("non-empty range");
        let mut n = GpuLightNode {
            min: b.bounds.min.to_array(),
            phi: b.phi,
            max: b.bounds.max.to_array(),
            cos_o: b.cos_o,
            w: b.w.to_array(),
            cos_e: b.cos_e,
            child: 0,
            parent,
            two_sided: b.two_sided as u32,
            _pad: 0,
        };
        if range.len() == 1 {
            n.child = range[0] | LEAF_BIT;
            leaf_of[range[0] as usize] = node as u32;
        } else {
            let balance = depth + range.len().next_power_of_two().ilog2() + 2 >= LIGHT_TREE_DEPTH;
            let mid = first + split(lights, range, &b, balance);
            n.child = nodes.len() as u32;
            nodes.push(GpuLightNode::zeroed());
            nodes.push(GpuLightNode::zeroed());
            stack.push((n.child as usize, first, mid, node as u32, depth + 1));
            stack.push((n.child as usize + 1, mid, end, node as u32, depth + 1));
        }
        nodes[node] = n;
    }
    (nodes, leaf_of)
}

fn split(lights: &[LightBounds], range: &mut [u32], all: &LightBounds, balance: bool) -> usize {
    let centroid = |i: u32| lights[i as usize].bounds.center();
    let cb = range.iter().fold(Aabb::EMPTY, |b, &i| b.grow(centroid(i)));
    let extent = cb.max - cb.min;
    let half = range.len() / 2;
    let median = |range: &mut [u32], axis: usize| {
        range.select_nth_unstable_by(half, |&a, &b| centroid(a)[axis].total_cmp(&centroid(b)[axis]));
        half
    };
    if extent.max_element() <= 0.0 {
        return half;
    }
    let bin_of = |i: u32, axis: usize| (((centroid(i)[axis] - cb.min[axis]) / extent[axis] * BINS as f32) as usize).min(BINS - 1);
    if balance || range.len() >= MEDIAN_SPLIT {
        return median(range, extent.max_position());
    }
    let full = all.bounds.max - all.bounds.min;
    let mut best = (f32::INFINITY, 0, 0);
    for axis in 0..3 {
        if extent[axis] <= 0.0 {
            continue;
        }
        let mut bins: [Option<LightBounds>; BINS] = [None; BINS];
        for &i in range.iter() {
            let k = bin_of(i, axis);
            let l = lights[i as usize];
            bins[k] = Some(bins[k].map_or(l, |b| b.union(&l)));
        }
        let kr = full.max_element() / full[axis].max(1e-12);
        let mut left = [f32::INFINITY; BINS - 1];
        let mut acc: Option<LightBounds> = None;
        for k in 0..BINS - 1 {
            acc = merged(acc, bins[k]);
            left[k] = acc.map_or(0.0, |a| a.cost(kr));
        }
        let mut acc: Option<LightBounds> = None;
        for k in (1..BINS).rev() {
            acc = merged(acc, bins[k]);
            let cost = left[k - 1] + acc.map_or(0.0, |a| a.cost(kr));
            if cost < best.0 && bins[..k].iter().any(Option::is_some) && acc.is_some() {
                best = (cost, axis, k);
            }
        }
    }
    if !best.0.is_finite() {
        return median(range, extent.max_position());
    }
    let (_, axis, k) = best;
    let mut mid = 0;
    for j in 0..range.len() {
        if bin_of(range[j], axis) < k {
            range.swap(j, mid);
            mid += 1;
        }
    }
    mid
}

#[cfg(test)]
mod tests {
    use super::*;

    fn lights(n: usize) -> Vec<LightBounds> {
        let mut rng = rrender_model::Rng::new(3);
        (0..n)
            .map(|k| {
                let p = Vec3::new(rng.range(&(-10.0..10.0)), rng.range(&(0.0..4.0)), rng.range(&(-10.0..10.0)));
                match k % 3 {
                    0 => LightBounds::point(p, 0.0, rng.range(&(0.1..10.0))),
                    1 => LightBounds::spot(p, 0.05, -Vec3::Y, 0.3, 0.5, 1.0),
                    _ => LightBounds::triangle(p, p + Vec3::X * 0.1, p + Vec3::Z * 0.1, 0.5),
                }
            })
            .collect()
    }

    #[test]
    fn every_light_has_one_leaf_and_nodes_bound_their_lights() {
        for n in [1, 2, 3, 17, 5000] {
            let l = lights(n);
            let (nodes, leaf_of) = build(&l);
            assert_eq!(nodes.len(), 2 * n - 1);
            for (i, &leaf) in leaf_of.iter().enumerate() {
                assert_eq!(nodes[leaf as usize].child, i as u32 | LEAF_BIT);
                let mut k = leaf as usize;
                let mut depth = 0;
                loop {
                    let nd = &nodes[k];
                    assert!(Vec3::from(nd.min).cmple(l[i].bounds.min).all() && Vec3::from(nd.max).cmpge(l[i].bounds.max).all());
                    assert!(nd.phi >= l[i].phi * 0.999);
                    let theta = Vec3::from(nd.w).dot(l[i].w).clamp(-1.0, 1.0).acos();
                    assert!(theta <= nd.cos_o.clamp(-1.0, 1.0).acos() + 1e-3, "cone");
                    if nd.parent == u32::MAX {
                        assert_eq!(k, 0);
                        break;
                    }
                    let p = &nodes[nd.parent as usize];
                    assert!(p.child as usize == k || p.child as usize + 1 == k);
                    k = nd.parent as usize;
                    depth += 1;
                }
                assert!(depth + 2 <= LIGHT_TREE_DEPTH, "depth {depth}");
            }
        }
    }

    #[test]
    fn unbalanced_scenes_stay_within_the_shader_depth() {
        let l: Vec<_> = (0..300).map(|k| LightBounds::point(Vec3::X * 1.1f32.powi(k), 0.0, 1.0)).collect();
        let (nodes, leaf_of) = build(&l);
        for &leaf in &leaf_of {
            let (mut k, mut depth) = (leaf as usize, 0);
            while nodes[k].parent != u32::MAX {
                k = nodes[k].parent as usize;
                depth += 1;
            }
            assert!(depth + 2 <= LIGHT_TREE_DEPTH, "depth {depth}");
        }
    }

    #[test]
    fn cone_union_contains_both() {
        let a = (Vec3::X, 0.3f32.cos());
        let b = (Vec3::Y, 0.2f32.cos());
        let (w, c) = cone_union(a.0, a.1, b.0, b.1);
        let theta = c.acos();
        assert!(w.dot(a.0).acos() + 0.3 <= theta + 1e-4);
        assert!(w.dot(b.0).acos() + 0.2 <= theta + 1e-4);
    }
}
