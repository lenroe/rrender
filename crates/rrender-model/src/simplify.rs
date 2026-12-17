use std::cmp::Reverse;
use std::collections::{BinaryHeap, HashMap};
use std::hash::BuildHasherDefault;

use glam::{DVec3, Vec2, Vec3, Vec4};

use crate::Mesh;

// Quadric error metrics (Garland & Heckbert 1997) with half-edge collapses.
const NONE: u32 = u32::MAX;
const MANY: u32 = u32::MAX - 1;
const UNQUEUED: u64 = u64::MAX;
const EDGE_WEIGHT: f64 = 10.0;
const SMOOTH_COS: f32 = 0.866;
const COLOR_WEIGHT: f64 = 0.004;
const MAX_FAN: usize = 32;
const MIN_TURN_COS: f64 = 0.25;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum VertexKind {
    Manifold,
    Border,
    Seam,
    Locked,
}

impl Mesh {
    #[must_use]
    pub fn simplified(&self, target_triangles: usize, max_error: f32) -> Mesh {
        if self.triangle_count() <= target_triangles {
            return self.clone();
        }
        let mut s = Simplifier::new(self);
        s.run(target_triangles, f64::from(max_error).powi(2));
        s.output(self)
    }
}

#[derive(Default)]
struct WeldHasher(u64);

impl std::hash::Hasher for WeldHasher {
    fn finish(&self) -> u64 {
        self.0 ^ (self.0 >> 29)
    }

    fn write(&mut self, bytes: &[u8]) {
        for chunk in bytes.chunks(8) {
            let mut word = [0u8; 8];
            word[..chunk.len()].copy_from_slice(chunk);
            self.0 = (self.0.rotate_left(23) ^ u64::from_le_bytes(word)).wrapping_mul(0x9e37_79b9_7f4a_7c15);
        }
    }
}

type WeldMap<K> = HashMap<K, u32, BuildHasherDefault<WeldHasher>>;

fn bits<const N: usize>(v: [f32; N]) -> [u32; N] {
    v.map(|x| (x + 0.0).to_bits())
}

fn outer_product(v: DVec3) -> [f64; 6] {
    [v.x * v.x, v.x * v.y, v.x * v.z, v.y * v.y, v.y * v.z, v.z * v.z]
}

fn add_symmetric(a: &mut [f64; 6], b: [f64; 6]) {
    for (a, b) in a.iter_mut().zip(b) {
        *a += b;
    }
}

fn position_terms(a: [f64; 6], b: DVec3, p: DVec3) -> f64 {
    let [xx, xy, xz, yy, yz, zz] = a;
    p.x * (xx * p.x + 2.0 * (xy * p.y + xz * p.z + b.x)) + p.y * (yy * p.y + 2.0 * (yz * p.z + b.y)) + p.z * (zz * p.z + 2.0 * b.z)
}

fn per_weight(error: f64, w: f64) -> f64 {
    if w > 0.0 { error.max(0.0) / w + 0.0 } else { 0.0 }
}

#[derive(Clone, Copy, Default)]
struct Quadric {
    a: [f64; 6],
    b: DVec3,
    c: f64,
    w: f64,
}

impl Quadric {
    fn plane(n: DVec3, point: DVec3, w: f64) -> Self {
        let d = -n.dot(point);
        Self { a: outer_product(n).map(|v| v * w), b: n * (d * w), c: d * d * w, w }
    }

    fn add(&mut self, o: &Quadric) {
        add_symmetric(&mut self.a, o.a);
        self.b += o.b;
        self.c += o.c;
        self.w += o.w;
    }

    fn error(&self, p: DVec3) -> f64 {
        per_weight(position_terms(self.a, self.b, p) + self.c, self.w)
    }
}

// Hoppe 1999: over a triangle each color channel k is the linear function g_k·p + d_k.
#[derive(Clone, Copy, Default)]
struct ColorQuadric {
    a: [f64; 6],
    b: DVec3,
    g: [DVec3; 4],
    d: [f64; 4],
    dd: f64,
    w: f64,
}

impl ColorQuadric {
    fn triangle(p: [DVec3; 3], c: [[f64; 4]; 3], w: f64) -> Option<Self> {
        let (e1, e2) = (p[1] - p[0], p[2] - p[0]);
        let (m11, m12, m22) = (e1.dot(e1), e1.dot(e2), e2.dot(e2));
        let det = m11 * m22 - m12 * m12;
        if det <= 0.0 {
            return None;
        }
        let mut q = Self { w, ..Self::default() };
        for (k, (c1, c2)) in c[1].iter().zip(c[2]).enumerate() {
            let (r1, r2) = (c1 - c[0][k], c2 - c[0][k]);
            let g = e1 * ((m22 * r1 - m12 * r2) / det) + e2 * ((m11 * r2 - m12 * r1) / det);
            let d = c[0][k] - g.dot(p[0]);
            add_symmetric(&mut q.a, outer_product(g).map(|v| w * v));
            q.b += g * (w * d);
            q.g[k] = g * w;
            q.d[k] = d * w;
            q.dd += w * d * d;
        }
        Some(q)
    }

    fn add(&mut self, o: &ColorQuadric) {
        add_symmetric(&mut self.a, o.a);
        for k in 0..4 {
            self.g[k] += o.g[k];
            self.d[k] += o.d[k];
        }
        self.b += o.b;
        self.dd += o.dd;
        self.w += o.w;
    }

    fn error(&self, p: DVec3, c: [f64; 4]) -> f64 {
        let mut r = position_terms(self.a, self.b, p) + self.dd;
        for ((c, g), d) in c.into_iter().zip(self.g).zip(self.d) {
            r += c * (c * self.w - 2.0 * (g.dot(p) + d));
        }
        per_weight(r, self.w)
    }
}

struct Welded {
    canonical: Vec<u32>,
    position_of: Vec<u32>,
    next_wedge: Vec<u32>,
    normals: Vec<Vec3>,
}

impl Welded {
    fn new(mesh: &Mesh) -> Self {
        let n = mesh.positions.len();
        let attribute = |i: usize| {
            let mut key = [0u32; 9];
            key[..3].copy_from_slice(&bits(mesh.positions[i].to_array()));
            key[3..5].copy_from_slice(&bits(mesh.uvs.get(i).copied().unwrap_or(Vec2::ZERO).to_array()));
            key[5..].copy_from_slice(&bits(mesh.colors.get(i).copied().unwrap_or(Vec4::ZERO).to_array()));
            key
        };
        let has_normals = mesh.normals.len() == n;
        let normal = |i: usize| if has_normals { mesh.normals[i] } else { Vec3::ZERO };
        let mut used = vec![false; n];
        for &i in &mesh.indices {
            used[i as usize] = true;
        }
        let mut alike: WeldMap<[u32; 9]> = WeldMap::default();
        let mut next_alike = vec![NONE; n];
        let mut normals: Vec<Vec3> = if has_normals { vec![Vec3::ZERO; n] } else { Vec::new() };
        let mut at: WeldMap<[u32; 3]> = WeldMap::default();
        let (mut canonical, mut position_of, mut next_wedge) = (vec![NONE; n], vec![NONE; n], vec![NONE; n]);
        for i in (0..n).filter(|&i| used[i]) {
            let first = *alike.entry(attribute(i)).or_insert(i as u32);
            let (mut c, mut last) = (first, NONE);
            let smooth = |c: u32| normal(i) == normal(c as usize) || normal(i).dot(normal(c as usize)) >= SMOOTH_COS;
            while c != NONE && c != i as u32 && !smooth(c) {
                (last, c) = (c, next_alike[c as usize]);
            }
            if c == NONE {
                (c, next_alike[last as usize]) = (i as u32, i as u32);
            }
            canonical[i] = c;
            if has_normals {
                normals[c as usize] += normal(i);
            }
            if c == i as u32 {
                let p = *at.entry(bits(mesh.positions[i].to_array())).or_insert(c);
                position_of[i] = p;
                (next_wedge[i], next_wedge[p as usize]) = if p == c { (c, c) } else { (next_wedge[p as usize], c) };
            }
        }
        for n in &mut normals {
            *n = n.normalize_or_zero();
        }
        Self { canonical, position_of, next_wedge, normals }
    }
}

struct Simplifier {
    positions: Vec<DVec3>,
    normals: Vec<Vec3>,
    position_of: Vec<u32>,
    next_wedge: Vec<u32>,
    kind: Vec<VertexKind>,
    tris: Vec<[u32; 3]>,
    alive: Vec<bool>,
    live_triangles: usize,
    first_corner: Vec<u32>,
    next_corner: Vec<u32>,
    quadrics: Vec<Quadric>,
    colors: Vec<[f64; 4]>,
    color_quadrics: Vec<ColorQuadric>,
    open_next: Vec<u32>,
    open_prev: Vec<u32>,
    collapsed: Vec<bool>,
    queued: Vec<u64>,
    heap: BinaryHeap<Reverse<(u64, u32)>>,
}

impl Simplifier {
    fn new(mesh: &Mesh) -> Self {
        let n = mesh.positions.len();
        let Welded { canonical, position_of, next_wedge, normals } = Welded::new(mesh);
        let tris: Vec<[u32; 3]> = mesh
            .indices
            .as_chunks::<3>()
            .0
            .iter()
            .map(|t| t.map(|i| canonical[i as usize]))
            .filter(|t| {
                let p = t.map(|i| position_of[i as usize]);
                p[0] != p[1] && p[1] != p[2] && p[2] != p[0]
            })
            .collect();
        let mut first_corner = vec![NONE; n];
        let mut next_corner = vec![NONE; 3 * tris.len()];
        for (t, tri) in tris.iter().enumerate() {
            for (k, &w) in tri.iter().enumerate() {
                let (c, p) = (3 * t + k, position_of[w as usize] as usize);
                (next_corner[c], first_corner[p]) = (first_corner[p], c as u32);
            }
        }
        let positions: Vec<DVec3> = mesh.positions.iter().map(|p| p.as_dvec3()).collect();
        let colors = if mesh.colors.len() == n && mesh.colors.iter().any(|&c| c != mesh.colors[0]) {
            let b = mesh.bounds();
            let scale = f64::from((b.max - b.min).length()) * COLOR_WEIGHT;
            mesh.colors.iter().map(|c| c.as_dvec4().to_array().map(|x| x * scale)).collect()
        } else {
            Vec::new()
        };
        let live_triangles = tris.len();
        let mut s = Self {
            positions,
            normals,
            position_of,
            next_wedge,
            kind: vec![VertexKind::Locked; n],
            alive: vec![true; tris.len()],
            live_triangles,
            tris,
            first_corner,
            next_corner,
            quadrics: vec![Quadric::default(); n],
            colors,
            color_quadrics: Vec::new(),
            open_next: vec![NONE; n],
            open_prev: vec![NONE; n],
            collapsed: vec![false; n],
            queued: vec![UNQUEUED; n],
            heap: BinaryHeap::new(),
        };
        let open = s.find_open_edges();
        s.classify();
        s.add_quadrics(&open);
        s
    }

    fn position(&self, wedge: u32) -> DVec3 {
        self.positions[wedge as usize]
    }

    fn corner_position(&self, c: u32) -> u32 {
        self.position_of[self.tris[c as usize / 3][c as usize % 3] as usize]
    }

    fn find_open_edges(&mut self) -> Vec<bool> {
        let n = self.position_of.len();
        let mut start = vec![0u32; n + 1];
        for t in &self.tris {
            for &w in t {
                start[w as usize + 1] += 1;
            }
        }
        for i in 0..n {
            start[i + 1] += start[i];
        }
        let mut fill = start.clone();
        let mut ends = vec![0u32; 3 * self.tris.len()];
        for t in &self.tris {
            for k in 0..3 {
                let (a, b) = (t[k] as usize, t[(k + 1) % 3]);
                ends[fill[a] as usize] = b;
                fill[a] += 1;
            }
        }
        let link = |slot: &mut u32, to: u32| *slot = if *slot == NONE { to } else { MANY };
        let mut open = vec![false; 3 * self.tris.len()];
        for (t, tri) in self.tris.iter().enumerate() {
            for k in 0..3 {
                let (a, b) = (tri[k], tri[(k + 1) % 3]);
                let back = &ends[start[b as usize] as usize..start[b as usize + 1] as usize];
                if !back.contains(&a) {
                    link(&mut self.open_next[a as usize], b);
                    link(&mut self.open_prev[b as usize], a);
                    open[3 * t + k] = true;
                }
            }
        }
        open
    }

    fn fan(&mut self, p: u32, out: &mut Vec<u32>) {
        out.clear();
        let (mut prev, mut c) = (NONE, self.first_corner[p as usize]);
        while c != NONE {
            let next = self.next_corner[c as usize];
            if self.alive[c as usize / 3] {
                out.push(c);
                prev = c;
            } else if prev == NONE {
                self.first_corner[p as usize] = next;
            } else {
                self.next_corner[prev as usize] = next;
            }
            c = next;
        }
    }

    fn sides(&self, c: u32) -> (u32, u32) {
        let (t, k) = (c - c % 3, c % 3);
        (self.corner_position(t + (k + 1) % 3), self.corner_position(t + (k + 2) % 3))
    }

    fn wedges(&self, p: u32) -> impl Iterator<Item = u32> + '_ {
        let mut w = p;
        let mut first = true;
        std::iter::from_fn(move || {
            if !first && w == p {
                return None;
            }
            first = false;
            let this = w;
            w = self.next_wedge[w as usize];
            Some(this)
        })
    }

    fn on_one_open_chain(&self, w: u32) -> bool {
        self.open_next[w as usize] < MANY && self.open_prev[w as usize] < MANY
    }

    fn classify(&mut self) {
        let mut fan = Vec::new();
        let mut pairs: Vec<(u32, u32)> = Vec::new();
        for p in 0..self.position_of.len() as u32 {
            if self.position_of[p as usize] != p {
                continue;
            }
            self.fan(p, &mut fan);
            pairs.clear();
            pairs.extend(fan.iter().map(|&c| self.sides(c)));
            self.kind[p as usize] = self.kind_of(p, &pairs);
        }
    }

    fn kind_of(&self, p: u32, pairs: &[(u32, u32)]) -> VertexKind {
        let distinct = |f: fn(&(u32, u32)) -> u32| {
            let mut v: Vec<u32> = pairs.iter().map(f).collect();
            v.sort_unstable();
            v.windows(2).all(|w| w[0] != w[1])
        };
        if pairs.is_empty() || !distinct(|q| q.0) || !distinct(|q| q.1) {
            return VertexKind::Locked;
        }
        let open_out = pairs.iter().filter(|&&(a, _)| !pairs.iter().any(|&(_, b)| b == a)).count();
        let starts: Vec<usize> = (0..pairs.len()).filter(|&i| !pairs.iter().any(|&(a, _)| a == pairs[i].1)).collect();
        if open_out > 1 || starts.len() != open_out {
            return VertexKind::Locked;
        }
        let mut i = starts.first().copied().unwrap_or(0);
        let mut steps = 1;
        while let Some(j) = pairs.iter().position(|&(_, b)| b == pairs[i].0) {
            if j == starts.first().copied().unwrap_or(0) || steps > pairs.len() {
                break;
            }
            (i, steps) = (j, steps + 1);
        }
        if steps != pairs.len() {
            return VertexKind::Locked;
        }
        let wedges: Vec<u32> = self.wedges(p).collect();
        let pos = |w: u32| if w < MANY { self.position_of[w as usize] } else { w };
        match (wedges.as_slice(), open_out) {
            (&[w], 0) if self.open_next[w as usize] == NONE && self.open_prev[w as usize] == NONE => VertexKind::Manifold,
            (&[w], 1) if self.on_one_open_chain(w) => VertexKind::Border,
            (&[a, b], 0)
                if self.on_one_open_chain(a)
                    && self.on_one_open_chain(b)
                    && pos(self.open_next[a as usize]) == pos(self.open_prev[b as usize])
                    && pos(self.open_prev[a as usize]) == pos(self.open_next[b as usize]) =>
            {
                VertexKind::Seam
            }
            _ => VertexKind::Locked,
        }
    }

    fn add_quadrics(&mut self, open: &[bool]) {
        if !self.colors.is_empty() {
            self.color_quadrics = vec![ColorQuadric::default(); self.position_of.len()];
        }
        for t in 0..self.tris.len() {
            let tri = self.tris[t];
            let [a, b, c] = tri.map(|w| self.position(w));
            let cross = (b - a).cross(c - a);
            let area2 = cross.length();
            if area2 == 0.0 {
                continue;
            }
            let normal = cross / area2;
            let q = Quadric::plane(normal, a, 0.5 * area2);
            for w in tri {
                self.quadrics[self.position_of[w as usize] as usize].add(&q);
            }
            if !self.colors.is_empty() {
                let colors = tri.map(|w| self.colors[w as usize]);
                if let Some(q) = ColorQuadric::triangle([a, b, c], colors, 0.5 * area2) {
                    for w in tri {
                        self.color_quadrics[w as usize].add(&q);
                    }
                }
            }
            for k in 0..3 {
                let (from, to) = (tri[k], tri[(k + 1) % 3]);
                if open[3 * t + k] {
                    let edge = self.position(to) - self.position(from);
                    let Some(up) = edge.cross(normal).try_normalize() else { continue };
                    let q = Quadric::plane(up, self.position(from), edge.length_squared() * EDGE_WEIGHT);
                    self.quadrics[self.position_of[from as usize] as usize].add(&q);
                    self.quadrics[self.position_of[to as usize] as usize].add(&q);
                }
            }
        }
    }

    fn targets(&self, u: u32, neighbors: &[u32], out: &mut Vec<u32>) {
        out.clear();
        let pos = |w: u32| if w < MANY { self.position_of[w as usize] } else { NONE };
        let (a, b) = (u, self.next_wedge[u as usize]);
        match self.kind[u as usize] {
            VertexKind::Manifold => out.extend_from_slice(neighbors),
            VertexKind::Border => out.extend([pos(self.open_next[a as usize]), pos(self.open_prev[a as usize])]),
            VertexKind::Seam => {
                for (fwd, back) in
                    [(self.open_next[a as usize], self.open_prev[b as usize]), (self.open_prev[a as usize], self.open_next[b as usize])]
                {
                    if pos(fwd) == pos(back) {
                        out.push(pos(fwd));
                    }
                }
            }
            VertexKind::Locked => {}
        }
        out.retain(|&v| v != NONE && !self.collapsed[v as usize]);
    }

    fn neighbors(&self, fan: &[u32], out: &mut Vec<u32>) {
        out.clear();
        for &c in fan {
            let (a, b) = self.sides(c);
            out.extend([a, b]);
        }
        out.sort_unstable();
        out.dedup();
    }

    fn cost(&self, u: u32, v: u32, fan: &[u32]) -> f64 {
        let at = self.positions[v as usize];
        let mut cost = self.quadrics[u as usize].error(at);
        if !self.colors.is_empty() {
            let mut done = [NONE; 2];
            for &c in fan {
                let t = self.tris[c as usize / 3];
                let Some(&to) = t.iter().find(|&&w| self.position_of[w as usize] == v) else { continue };
                let from = t[c as usize % 3];
                if done.contains(&from) {
                    continue;
                }
                done[usize::from(done[0] != NONE)] = from;
                cost += self.color_quadrics[from as usize].error(at, self.colors[to as usize]);
            }
        }
        cost
    }

    fn push(&mut self, u: u32, scratch: &mut Scratch) {
        let best = if self.kind[u as usize] == VertexKind::Locked || self.collapsed[u as usize] {
            None
        } else {
            self.fan(u, &mut scratch.fan_u);
            if scratch.fan_u.len() > MAX_FAN {
                scratch.targets.clear();
            } else {
                self.neighbors(&scratch.fan_u, &mut scratch.near_u);
                self.targets(u, &scratch.near_u, &mut scratch.targets);
            }
            scratch.targets.iter().map(|&v| self.cost(u, v, &scratch.fan_u)).min_by(f64::total_cmp)
        };
        self.queue(u, best);
    }

    fn queue(&mut self, u: u32, cost: Option<f64>) {
        let bits = cost.map_or(UNQUEUED, f64::to_bits);
        if self.queued[u as usize] != bits {
            self.queued[u as usize] = bits;
            if cost.is_some() {
                self.heap.push(Reverse((bits, u)));
            }
        }
    }

    fn run(&mut self, target_triangles: usize, max_cost: f64) {
        let mut scratch = Scratch::default();
        for p in 0..self.position_of.len() as u32 {
            if self.position_of[p as usize] == p {
                self.push(p, &mut scratch);
            }
        }
        while self.live_triangles > target_triangles {
            let Some(Reverse((bits, u))) = self.heap.pop() else { break };
            if self.queued[u as usize] != bits {
                continue;
            }
            self.queued[u as usize] = UNQUEUED;
            let cost = f64::from_bits(bits);
            if cost > max_cost {
                break;
            }
            self.fan(u, &mut scratch.fan_u);
            if scratch.fan_u.len() > MAX_FAN {
                continue;
            }
            self.neighbors(&scratch.fan_u, &mut scratch.near_u);
            self.targets(u, &scratch.near_u, &mut scratch.targets);
            let mut options = std::mem::take(&mut scratch.options);
            options.clear();
            options.extend(scratch.targets.iter().map(|&v| (self.cost(u, v, &scratch.fan_u), v)));
            options.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
            for &(c, v) in &options {
                if c > cost {
                    self.queue(u, Some(c));
                    break;
                }
                if let Some(moves) = self.check(u, v, &mut scratch) {
                    self.collapse(u, v, moves, &mut scratch);
                    break;
                }
            }
            scratch.options = options;
        }
    }

    fn check(&mut self, u: u32, v: u32, scratch: &mut Scratch) -> Option<[(u32, u32); 2]> {
        let shared = scratch.fan_u.iter().filter(|&&c| self.has_position(c / 3, v)).count();
        if shared == scratch.fan_u.len() {
            return None;
        }
        self.fan(v, &mut scratch.fan_v);
        self.neighbors(&scratch.fan_v, &mut scratch.near_v);
        let common = scratch.near_u.iter().filter(|&&x| x != v && x != u && scratch.near_v.binary_search(&x).is_ok()).count();
        if common != shared {
            return None;
        }
        let to = self.positions[v as usize];
        for &c in &scratch.fan_u {
            let t = c as usize / 3;
            if self.has_position(t as u32, v) {
                continue;
            }
            let [a, b, d] = self.tris[t].map(|w| self.position(w));
            let before = (b - a).cross(d - a);
            let mut moved = [a, b, d];
            moved[c as usize % 3] = to;
            let after = (moved[1] - moved[0]).cross(moved[2] - moved[0]);
            if before.dot(after) <= MIN_TURN_COS * before.length() * after.length() {
                return None;
            }
        }
        let mut moves = [(NONE, NONE); 2];
        for (m, w) in moves.iter_mut().zip(self.wedges(u)) {
            let onto = scratch.fan_u.iter().find_map(|&c| {
                let t = self.tris[c as usize / 3];
                (t[c as usize % 3] == w).then(|| t.into_iter().find(|&x| self.position_of[x as usize] == v)).flatten()
            });
            *m = (w, onto?);
        }
        Some(moves)
    }

    fn has_position(&self, t: u32, p: u32) -> bool {
        self.tris[t as usize].iter().any(|&w| self.position_of[w as usize] == p)
    }

    fn collapse(&mut self, u: u32, v: u32, moves: [(u32, u32); 2], scratch: &mut Scratch) {
        for &c in &scratch.fan_u {
            let t = c as usize / 3;
            if self.has_position(t as u32, v) {
                self.alive[t] = false;
                self.live_triangles -= 1;
                continue;
            }
            let k = c as usize % 3;
            let w = self.tris[t][k];
            self.tris[t][k] = moves.iter().find(|m| m.0 == w).map_or(w, |m| m.1);
            (self.next_corner[c as usize], self.first_corner[v as usize]) = (self.first_corner[v as usize], c);
        }
        self.first_corner[u as usize] = NONE;
        self.collapsed[u as usize] = true;
        let q = self.quadrics[u as usize];
        self.quadrics[v as usize].add(&q);
        if !self.colors.is_empty() {
            for &(from, to) in moves.iter().filter(|m| m.0 != NONE) {
                let q = self.color_quadrics[from as usize];
                self.color_quadrics[to as usize].add(&q);
            }
        }
        for (from, to) in moves {
            if from == NONE || !self.on_one_open_chain(from) {
                continue;
            }
            let (next, prev) = (self.open_next[from as usize], self.open_prev[from as usize]);
            if next == to {
                self.open_next[prev as usize] = to;
                self.open_prev[to as usize] = prev;
            } else if prev == to {
                self.open_prev[next as usize] = to;
                self.open_next[to as usize] = next;
            }
        }
        let near = std::mem::take(&mut scratch.near_u);
        for &x in &near {
            self.push(x, scratch);
        }
        scratch.near_u = near;
    }

    fn output(&self, mesh: &Mesh) -> Mesh {
        let n = mesh.positions.len();
        let mut new_index = vec![NONE; n];
        for (t, tri) in self.tris.iter().enumerate() {
            if self.alive[t] {
                for &w in tri {
                    new_index[w as usize] = 0;
                }
            }
        }
        let kept: Vec<usize> = (0..n).filter(|&i| new_index[i] == 0).collect();
        for (k, &i) in kept.iter().enumerate() {
            new_index[i] = k as u32;
        }
        Mesh {
            positions: pick(&mesh.positions, &kept),
            normals: pick(&self.normals, &kept),
            uvs: pick(&mesh.uvs, &kept),
            colors: pick(&mesh.colors, &kept),
            indices: self.tris.iter().zip(&self.alive).filter(|(_, a)| **a).flat_map(|(t, _)| t.map(|w| new_index[w as usize])).collect(),
        }
    }
}

fn pick<T: Copy>(values: &[T], kept: &[usize]) -> Vec<T> {
    if kept.last().is_some_and(|&i| i < values.len()) { kept.iter().map(|&i| values[i]).collect() } else { Vec::new() }
}

#[derive(Default)]
struct Scratch {
    fan_u: Vec<u32>,
    fan_v: Vec<u32>,
    near_u: Vec<u32>,
    near_v: Vec<u32>,
    targets: Vec<u32>,
    options: Vec<(f64, u32)>,
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeMap;
    use std::f32::consts::{PI, TAU};

    fn edges(m: &Mesh) -> BTreeMap<([u32; 3], [u32; 3]), usize> {
        let mut e = BTreeMap::new();
        for t in m.indices.as_chunks::<3>().0 {
            for k in 0..3 {
                let [a, b] = [t[k], t[(k + 1) % 3]].map(|i| bits(m.positions[i as usize].to_array()));
                *e.entry((a, b)).or_insert(0) += 1;
            }
        }
        e
    }

    fn open_edges(m: &Mesh) -> Vec<(Vec3, Vec3)> {
        let e = edges(m);
        assert!(e.values().all(|&n| n == 1), "an edge used twice in one direction");
        let v = |b: [u32; 3]| Vec3::from_array(b.map(f32::from_bits));
        e.keys().filter(|(a, b)| !e.contains_key(&(*b, *a))).map(|&(a, b)| (v(a), v(b))).collect()
    }

    fn triangles(m: &Mesh) -> impl Iterator<Item = [usize; 3]> + '_ {
        m.indices.as_chunks::<3>().0.iter().map(|t| t.map(|i| i as usize))
    }

    fn face_normal(m: &Mesh, t: [usize; 3]) -> Vec3 {
        let [a, b, c] = t.map(|i| m.positions[i]);
        (b - a).cross(c - a)
    }

    fn grid(nu: u32, nv: u32, f: impl Fn(f32, f32) -> (Vec3, Vec3)) -> Mesh {
        let mut m = Mesh::default();
        for j in 0..=nv {
            for i in 0..=nu {
                let (u, v) = (i as f32 / nu as f32, j as f32 / nv as f32);
                let (p, n) = f(u, v);
                m.positions.push(p);
                m.normals.push(n);
                m.uvs.push(Vec2::new(u, v));
            }
        }
        let row = nu + 1;
        for j in 0..nv {
            for i in 0..nu {
                let (a, b) = (j * row + i, (j + 1) * row + i);
                m.indices.extend([a, a + 1, b, a + 1, b + 1, b]);
            }
        }
        m
    }

    fn cylinder(segments: u32, rings: u32) -> Mesh {
        let ring = |u: f32| {
            let a = TAU * u;
            if u == 1.0 { Vec3::X } else { Vec3::new(a.cos(), 0.0, -a.sin()) }
        };
        let mut m = grid(segments, rings, |u, v| (ring(u) * 0.5 + Vec3::Y * (v - 0.5), ring(u)));
        for (y, normal) in [(0.5, Vec3::Y), (-0.5, Vec3::NEG_Y)] {
            let cap = grid(segments, rings, |u, v| (ring(u) * 0.5 * (1.0 - v) + Vec3::Y * y, normal));
            let mut cap = Mesh { uvs: cap.positions.iter().map(|p| Vec2::new(p.x, p.z) + 0.5).collect(), ..cap };
            if y < 0.0 {
                for t in cap.indices.as_chunks_mut::<3>().0 {
                    t.swap(1, 2);
                }
            }
            m.append(&cap);
        }
        m
    }

    fn sphere(segments: u32, rings: u32) -> Mesh {
        let mut m = Mesh::uv_sphere(1.0, segments, rings);
        for i in 0..m.positions.len() {
            if m.uvs[i].y == 0.0 || m.uvs[i].y == 1.0 {
                m.positions[i] = Vec3::Y * (1.0 - 2.0 * m.uvs[i].y);
            } else if m.uvs[i].x == 1.0 {
                m.positions[i] = m.positions[i - segments as usize];
            }
        }
        m
    }

    #[test]
    fn spheres_keep_their_shape_seams_and_texture() {
        let sphere = sphere(256, 128);
        assert!(open_edges(&sphere).is_empty());
        let m = sphere.simplified(4000, 1.0);
        assert!(m.triangle_count() <= 4000 && m.triangle_count() > 3900, "{}", m.triangle_count());
        assert!(open_edges(&m).is_empty(), "still closed");
        let from_uv = |uv: Vec2| {
            let (theta, phi) = (uv.y * PI, uv.x * TAU);
            Vec3::new(theta.sin() * phi.cos(), theta.cos(), -theta.sin() * phi.sin())
        };
        let mut worst = 0.0f32;
        for t in triangles(&m) {
            let centroid = t.map(|i| m.positions[i]).iter().sum::<Vec3>() / 3.0;
            assert!(face_normal(&m, t).dot(centroid) > 0.0, "no flipped triangles");
            worst = worst.max(1.0 - centroid.length());
            let uv = t.map(|i| m.uvs[i]).iter().sum::<Vec2>() / 3.0;
            assert!(from_uv(uv).distance(centroid) < 0.1, "triangle {t:?} has its texture from elsewhere");
        }
        assert!(worst < 0.01, "{worst}");
    }

    #[test]
    fn planes_and_cubes_keep_their_borders_and_faces() {
        let plane = grid(64, 64, |u, v| (Vec3::new(u - 0.5, 0.0, 0.5 - v), Vec3::Y));
        let m = plane.simplified(0, 1e-6);
        assert!(m.triangle_count() <= 8, "{}", m.triangle_count());
        let area: f32 = triangles(&m).map(|t| face_normal(&m, t).y * 0.5).sum();
        assert!((area - 1.0).abs() < 1e-5, "covered and front-facing: {area}");
        let border = open_edges(&m);
        assert!(border.iter().all(|(a, b)| [a, b].iter().all(|p| p.x.abs() == 0.5 || p.z.abs() == 0.5)));
        assert!((border.iter().map(|(a, b)| a.distance(*b)).sum::<f32>() - 4.0).abs() < 1e-5);
        let mut pieces = plane.clone();
        pieces.append(&Mesh::new(vec![Vec3::new(2.0, 0.0, 0.0), Vec3::new(2.0, 0.0, -0.1), Vec3::new(2.1, 0.0, 0.0)], vec![0, 2, 1]));
        pieces.append(&Mesh::plane(0.1, 1.0).transformed(glam::Affine3A::from_translation(Vec3::X * 3.0)));
        let m = pieces.simplified(0, 1.0);
        for x in [2.0, 3.0] {
            assert!(triangles(&m).any(|t| (m.positions[t[0]].x - x).abs() < 0.1), "the piece at {x} is gone");
        }

        let mut cube = Mesh::default();
        for (n, u, v) in [(Vec3::X, Vec3::Y, Vec3::Z), (Vec3::Y, Vec3::Z, Vec3::X), (Vec3::Z, Vec3::X, Vec3::Y)] {
            for (n, u) in [(n, u), (-n, -u)] {
                cube.append(&grid(32, 32, |s, t| ((n + u * (2.0 * s - 1.0) + v * (2.0 * t - 1.0)) * 0.5, n)));
            }
        }
        let m = cube.simplified(0, 1e-6);
        assert!(m.triangle_count() <= 24, "{}", m.triangle_count());
        assert!(open_edges(&m).is_empty(), "still closed");
        let mut uv_area: BTreeMap<[u32; 3], f32> = BTreeMap::new();
        for t in triangles(&m) {
            let n = m.normals[t[0]];
            assert!(t.iter().all(|&i| m.normals[i] == n), "a triangle across an edge of the cube");
            assert!(face_normal(&m, t).dot(n) > 0.0);
            let [a, b, c] = t.map(|i| m.uvs[i]);
            *uv_area.entry(bits(n.to_array())).or_default() += 0.5 * (b - a).perp_dot(c - a).abs();
        }
        assert!(uv_area.len() == 6 && uv_area.values().all(|a| (a - 1.0).abs() < 1e-5), "{uv_area:?}");
    }

    #[test]
    fn vertex_colors_keep_their_detail() {
        let cell = 1.0 / 64.0;
        let mut plane = grid(64, 64, |u, v| (Vec3::new(u - 0.5, 0.0, 0.5 - v), Vec3::Y));
        let disk = |p: Vec3| if p.length() < 0.3 { Vec4::ONE } else { Vec4::new(0.0, 0.0, 0.0, 1.0) };
        plane.colors = plane.positions.iter().map(|&p| disk(p)).collect();
        let m = plane.simplified(0, 1e-4);
        assert!(m.triangle_count() < plane.triangle_count() / 3, "{}", m.triangle_count());
        for &p in &plane.positions {
            if (p.length() - 0.3).abs() < 2.0 * cell {
                continue;
            }
            let color = triangles(&m).find_map(|t| {
                let [a, b, c] = t.map(|i| Vec2::new(m.positions[i].x, m.positions[i].z));
                let q = Vec2::new(p.x, p.z);
                let area = (b - a).perp_dot(c - a);
                let (s, r) = ((q - a).perp_dot(c - a) / area, (b - a).perp_dot(q - a) / area);
                (s >= -1e-4 && r >= -1e-4 && s + r <= 1.0 + 1e-4)
                    .then(|| m.colors[t[0]] * (1.0 - s - r) + m.colors[t[1]] * s + m.colors[t[2]] * r)
            });
            assert!(color.is_some_and(|c| c.distance(disk(p)) < 0.1), "{p} {color:?}");
        }
    }

    #[test]
    fn cylinders_keep_their_hard_edges() {
        let c = cylinder(128, 64);
        let m = c.simplified(1000, 1.0);
        assert!(m.triangle_count() <= 1000, "{}", m.triangle_count());
        assert!(open_edges(&m).is_empty(), "still closed");
        for t in triangles(&m) {
            let ny = t.map(|i| m.normals[i].y);
            assert!(ny.iter().all(|&y| y == ny[0]), "a triangle across the rim");
            let centroid = t.map(|i| m.positions[i]).iter().sum::<Vec3>() / 3.0;
            let off = if ny[0] == 0.0 { 0.5 - Vec2::new(centroid.x, centroid.z).length() } else { 0.5 - centroid.y.abs() };
            assert!(off.abs() < 0.01, "{t:?} {off}");
            assert!(face_normal(&m, t).dot(m.normals[t[0]]) > 0.0);
        }
    }

    #[test]
    fn simplifying_stops_at_the_error_and_is_the_same_every_time() {
        let mut bumpy = sphere(200, 100);
        for p in &mut bumpy.positions {
            *p *= 1.0 + 0.05 * (7.0 * p.x).sin() * (5.0 * p.y).sin() * (6.0 * p.z).cos();
        }
        bumpy.compute_normals();
        let fine = bumpy.simplified(0, 0.001);
        let coarse = bumpy.simplified(0, 0.01);
        assert!(bumpy.triangle_count() > fine.triangle_count() && fine.triangle_count() > coarse.triangle_count());
        assert!(fine.triangle_count() > 2000, "{}", fine.triangle_count());
        for m in [&fine, &coarse] {
            assert!(open_edges(m).is_empty());
            for t in triangles(m) {
                let n = t.map(|i| m.normals[i]).iter().sum::<Vec3>();
                assert!(face_normal(m, t).dot(n) > 0.0, "no flipped triangles");
            }
        }
        let again = bumpy.simplified(0, 0.001);
        assert_eq!((again.indices, again.positions, again.uvs), (fine.indices.clone(), fine.positions.clone(), fine.uvs.clone()));
        let mut faceted = Mesh::default();
        for t in bumpy.indices.as_chunks::<3>().0 {
            let p = t.map(|i| bumpy.positions[i as usize]);
            let base = faceted.positions.len() as u32;
            faceted.positions.extend(p);
            faceted.uvs.extend(t.map(|i| bumpy.uvs[i as usize]));
            faceted.normals.extend([(p[1] - p[0]).cross(p[2] - p[0]).normalize_or_zero(); 3]);
            faceted.indices.extend([base, base + 1, base + 2]);
        }
        let m = faceted.simplified(0, 0.001);
        assert!(m.triangle_count() < fine.triangle_count() * 3 / 2, "{} against {}", m.triangle_count(), fine.triangle_count());
        assert!(open_edges(&m).is_empty());
        for t in triangles(&m) {
            let n = t.map(|i| m.normals[i]).iter().sum::<Vec3>();
            assert!(face_normal(&m, t).dot(n) > 0.0);
        }
        assert_eq!(fine.simplified(fine.triangle_count(), 0.0).indices, fine.indices);
    }

    #[test]
    fn nan_normals_do_not_stall_the_weld() {
        let mut plane = grid(16, 16, |u, v| (Vec3::new(u - 0.5, 0.0, 0.5 - v), Vec3::Y));
        let twin = plane.positions.len() as u32;
        plane.normals[0] = Vec3::NAN;
        plane.positions.push(plane.positions[0]);
        plane.normals.push(Vec3::NAN);
        plane.uvs.push(plane.uvs[0]);
        plane.indices.extend([twin, 18, 17]);
        let m = plane.simplified(8, 1.0);
        assert!(m.triangle_count() < plane.triangle_count(), "{}", m.triangle_count());
    }
}
