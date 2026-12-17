use std::collections::HashMap;
use std::f32::consts::{FRAC_PI_2, PI, TAU};

use glam::{Affine3A, IVec3, Quat, Vec2, Vec3, Vec3A};
use rrender_model::Aabb;
use rrender_model::Mesh;

pub const CREASE: f32 = 32.0;

#[derive(Clone, Debug, Default)]
pub struct Shape {
    pub positions: Vec<Vec3>,
    pub uvs: Vec<Vec2>,
    pub indices: Vec<u32>,
}

impl Shape {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn is_empty(&self) -> bool {
        self.indices.is_empty()
    }

    pub fn triangle_count(&self) -> usize {
        self.indices.len() / 3
    }

    pub fn vertex(&mut self, p: Vec3, uv: Vec2) -> u32 {
        self.positions.push(p);
        self.uvs.push(uv);
        self.positions.len() as u32 - 1
    }

    pub fn triangle(&mut self, a: u32, b: u32, c: u32) {
        self.indices.extend([a, b, c]);
    }

    pub fn quad(&mut self, a: u32, b: u32, c: u32, d: u32) {
        self.indices.extend([a, b, c, a, c, d]);
    }

    pub fn face(&mut self, vertices: impl IntoIterator<Item = (Vec3, Vec2)>, triangles: &[[u32; 3]], forward: bool) {
        let base = self.positions.len() as u32;
        for (p, uv) in vertices {
            self.vertex(p, uv);
        }
        for t in triangles {
            if forward {
                self.triangle(base + t[0], base + t[1], base + t[2]);
            } else {
                self.triangle(base + t[0], base + t[2], base + t[1]);
            }
        }
    }

    pub fn fan(&mut self, rim: &[Vec3], forward: bool) {
        let center = rim.iter().sum::<Vec3>() / rim.len() as f32;
        let c = self.vertex(center, Vec2::ZERO);
        let base = self.positions.len() as u32;
        for p in rim {
            self.vertex(*p, Vec2::new((*p - center).length(), 0.0));
        }
        let n = rim.len() as u32;
        for k in 0..n {
            let (a, b) = (base + k, base + (k + 1) % n);
            if forward { self.triangle(c, a, b) } else { self.triangle(c, b, a) }
        }
    }

    pub fn append(&mut self, other: &Shape) {
        self.append_at(other, Affine3A::IDENTITY);
    }

    pub fn append_at(&mut self, other: &Shape, t: Affine3A) {
        let base = self.positions.len() as u32;
        self.positions.extend(other.positions.iter().map(|&p| t.transform_point3(p)));
        self.uvs.extend_from_slice(&other.uvs);
        if t.matrix3.determinant() < 0.0 {
            for c in other.indices.as_chunks::<3>().0 {
                self.indices.extend([c[0] + base, c[2] + base, c[1] + base]);
            }
        } else {
            self.indices.extend(other.indices.iter().map(|&i| i + base));
        }
    }

    #[must_use]
    pub fn transformed(self, t: Affine3A) -> Self {
        let mut out = Shape::new();
        out.append_at(&self, t);
        out
    }

    #[must_use]
    pub fn flipped(mut self) -> Self {
        for c in self.indices.as_chunks_mut::<3>().0 {
            c.swap(1, 2);
        }
        self
    }

    #[must_use]
    pub fn deform(mut self, f: impl Fn(Vec3) -> Vec3) -> Self {
        for p in &mut self.positions {
            *p = f(*p);
        }
        self
    }

    pub fn bounds(&self) -> Aabb {
        Aabb::from_points(&self.positions)
    }

    pub fn signed_volume(&self) -> f32 {
        signed_volume(&self.positions, &self.indices)
    }

    #[must_use]
    pub fn outward(self) -> Self {
        if self.signed_volume() < 0.0 { self.flipped() } else { self }
    }

    pub fn mesh(&self, crease_degrees: f32) -> Mesh {
        smooth(self, crease_degrees.to_radians().cos())
    }
}

pub fn signed_volume(positions: &[Vec3], indices: &[u32]) -> f32 {
    indices
        .as_chunks::<3>()
        .0
        .iter()
        .map(|t| {
            let [a, b, c] = t.map(|i| positions[i as usize]);
            a.dot(b.cross(c)) / 6.0
        })
        .sum()
}

fn weld_key(p: Vec3) -> IVec3 {
    (p * 1.0e6).round().as_ivec3()
}

fn smooth(shape: &Shape, cos_crease: f32) -> Mesh {
    let tris: Vec<[u32; 3]> = shape
        .indices
        .as_chunks::<3>()
        .0
        .iter()
        .copied()
        .filter(|t| {
            let [a, b, c] = t.map(|i| shape.positions[i as usize]);
            let n = (b - a).cross(c - a);
            n.length_squared() > 1.0e-22 && n.is_finite()
        })
        .collect();
    let normals: Vec<Vec3> = tris
        .iter()
        .map(|t| {
            let [a, b, c] = t.map(|i| shape.positions[i as usize]);
            (b - a).cross(c - a).normalize()
        })
        .collect();
    let mut keys: HashMap<IVec3, u32> = HashMap::new();
    let welded: Vec<u32> = shape
        .positions
        .iter()
        .map(|&p| {
            let n = keys.len() as u32;
            *keys.entry(weld_key(p)).or_insert(n)
        })
        .collect();
    let mut star: Vec<Vec<(u32, f32)>> = vec![Vec::new(); keys.len()];
    for (k, t) in tris.iter().enumerate() {
        for c in 0..3 {
            let [p, q, r] = [t[c], t[(c + 1) % 3], t[(c + 2) % 3]].map(|i| shape.positions[i as usize]);
            let angle = (q - p).normalize_or_zero().dot((r - p).normalize_or_zero()).clamp(-1.0, 1.0).acos();
            star[welded[t[c] as usize] as usize].push((k as u32, angle));
        }
    }
    let mut out = Mesh::default();
    let mut index: HashMap<(u32, IVec3), u32> = HashMap::new();
    for (k, t) in tris.iter().enumerate() {
        for &v in t {
            let n = star[welded[v as usize] as usize]
                .iter()
                .filter(|&&(o, _)| normals[o as usize].dot(normals[k]) >= cos_crease)
                .map(|&(o, angle)| normals[o as usize] * angle)
                .sum::<Vec3>()
                .normalize_or(normals[k]);
            let key = (v, (n * 1.0e4).round().as_ivec3());
            let i = *index.entry(key).or_insert_with(|| {
                out.positions.push(shape.positions[v as usize]);
                out.normals.push(n);
                out.uvs.push(shape.uvs[v as usize]);
                out.positions.len() as u32 - 1
            });
            out.indices.push(i);
        }
    }
    out
}

pub fn radial(rings: usize, segments: u32, closed: bool, f: impl Fn(f32, usize) -> Vec2) -> Shape {
    let mut s = Shape::new();
    if rings < 2 || segments < 3 {
        return s;
    }
    let profile: Vec<Vec2> = (0..rings).map(|i| f(0.0, i)).collect();
    let around = TAU * profile.iter().map(|p| p.x).fold(0.0, f32::max);
    let mut v = vec![0.0f32; rings + 1];
    for i in 1..=rings {
        v[i] = v[i - 1] + profile[i % rings].distance(profile[i - 1]);
    }
    let cols = segments + 1;
    let ring_count = if closed { rings + 1 } else { rings };
    for (i, &v) in v.iter().enumerate().take(ring_count) {
        for j in 0..cols {
            let theta = TAU * j as f32 / segments as f32;
            let p = f(theta % TAU, i % rings);
            s.vertex(Vec3::new(p.x * theta.cos(), p.y, -p.x * theta.sin()), Vec2::new(around * j as f32 / segments as f32, v));
        }
    }
    for i in 0..ring_count as u32 - 1 {
        for j in 0..segments {
            let (a, b) = (i * cols + j, i * cols + j + 1);
            s.quad(a, b, b + cols, a + cols);
        }
    }
    s
}

pub fn revolve(profile: &[Vec2], segments: u32) -> Shape {
    radial(profile.len(), segments, false, |_, i| profile[i])
}

pub fn revolve_closed(section: &[Vec2], segments: u32) -> Shape {
    radial(section.len(), segments, true, |_, i| section[i])
}

pub fn helical(pitch: f32, y0: f32, y1: f32, rows_per_pitch: u32, segments: u32, inward: bool, r: impl Fn(f32, f32) -> f32) -> Shape {
    let mut s = Shape::new();
    let step = pitch.abs() / rows_per_pitch as f32;
    let start = y0 - pitch.abs();
    let rows = ((y1 - start) / step).ceil() as u32 + rows_per_pitch + 1;
    let cols = segments + 1;
    let around = TAU * r(0.0, 0.5 * (y0 + y1));
    for i in 0..rows {
        for j in 0..cols {
            let t = j as f32 / segments as f32;
            let theta = TAU * t;
            let lift = i as f32 * step;
            let y = (start + lift + pitch.abs() * t).clamp(y0, y1);
            let phase = (lift / pitch.abs()).fract();
            let rr = r(phase, y);
            let a = if pitch < 0.0 { -theta } else { theta };
            s.vertex(Vec3::new(rr * a.cos(), y, -rr * a.sin()), Vec2::new(around * t, lift));
        }
    }
    for i in 0..rows - 1 {
        for j in 0..segments {
            let (a, b) = (i * cols + j, i * cols + j + 1);
            if (pitch < 0.0) != inward {
                s.quad(a, a + cols, b + cols, b);
            } else {
                s.quad(a, b, b + cols, a + cols);
            }
        }
    }
    s
}

pub fn polygon_radius(n: u32, apothem: f32, phase: f32, theta: f32) -> f32 {
    let sector = TAU / n as f32;
    let a = (theta - phase).rem_euclid(sector) - 0.5 * sector;
    apothem / a.cos().max(1e-6)
}

pub fn grid(rows: &[Vec<Vec3>], wrap: bool) -> Shape {
    let mut s = Shape::new();
    let Some(n) = rows.first().map(Vec::len) else { return s };
    let cols = if wrap { n + 1 } else { n };
    let mut v = 0.0;
    for (i, row) in rows.iter().enumerate() {
        if i > 0 {
            v += (0..n).map(|j| row[j].distance(rows[i - 1][j])).sum::<f32>() / n as f32;
        }
        let mut u = 0.0;
        for j in 0..cols {
            if j > 0 {
                u += row[j % n].distance(row[(j - 1) % n]);
            }
            s.vertex(row[j % n], Vec2::new(u, v));
        }
    }
    let cols = cols as u32;
    for i in 0..rows.len() as u32 - 1 {
        for j in 0..cols - 1 {
            let (a, b) = (i * cols + j, i * cols + j + 1);
            s.quad(a, a + cols, b + cols, b);
        }
    }
    s
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Corner {
    Sharp,
    Chamfer(f32),
    Fillet(f32),
}

pub fn rounded(points: &[Vec2], corners: &[Corner], closed: bool) -> Vec<Vec2> {
    let n = points.len();
    let mut out = Vec::with_capacity(n * 2);
    for i in 0..n {
        let corner = corners.get(i).copied().unwrap_or(Corner::Sharp);
        let end = !closed && (i == 0 || i == n - 1);
        if end || corner == Corner::Sharp {
            out.push(points[i]);
            continue;
        }
        let (prev, p, next) = (points[(i + n - 1) % n], points[i], points[(i + 1) % n]);
        let (a, b) = ((prev - p).normalize_or_zero(), (next - p).normalize_or_zero());
        let limit = 0.5 * p.distance(prev).min(p.distance(next));
        match corner {
            Corner::Chamfer(d) => {
                let d = d.min(limit);
                out.extend([p + a * d, p + b * d]);
            }
            Corner::Fillet(r) => {
                let half = 0.5 * a.dot(b).clamp(-1.0, 1.0).acos();
                if half < 1e-3 || half > 0.5 * PI - 1e-3 {
                    out.push(p);
                    continue;
                }
                let along = (r / half.tan()).min(limit);
                let r = along * half.tan();
                let center = p + (a + b).normalize() * (r / half.sin());
                let (s, e) = (p + a * along, p + b * along);
                let (a0, mut a1) = ((s - center).to_angle(), (e - center).to_angle());
                let turn = PI - 2.0 * half;
                let mut d = a1 - a0;
                while d > PI {
                    d -= TAU;
                }
                while d < -PI {
                    d += TAU;
                }
                a1 = a0 + d;
                let steps = ((turn / (PI / 16.0)).ceil() as u32).clamp(2, 16);
                out.extend(arc(center, r, a0, a1, steps));
            }
            Corner::Sharp => unreachable!(),
        }
    }
    out
}

pub fn densify(points: &[Vec2], max_step: f32, closed: bool) -> Vec<Vec2> {
    let n = points.len();
    let edges = if closed { n } else { n.saturating_sub(1) };
    let mut out = Vec::with_capacity(n * 2);
    for i in 0..edges {
        let (a, b) = (points[i], points[(i + 1) % n]);
        let k = (a.distance(b) / max_step).ceil().max(1.0) as u32;
        out.extend((0..k).map(|j| a.lerp(b, j as f32 / k as f32)));
    }
    if !closed && let Some(&last) = points.last() {
        out.push(last);
    }
    out
}

pub fn arc(center: Vec2, radius: f32, a0: f32, a1: f32, steps: u32) -> Vec<Vec2> {
    (0..=steps).map(|k| center + Vec2::from_angle(a0 + (a1 - a0) * k as f32 / steps as f32) * radius).collect()
}

pub fn circle(radius: f32, n: u32) -> Vec<Vec2> {
    (0..n).map(|k| Vec2::from_angle(TAU * k as f32 / n as f32) * radius).collect()
}

pub fn rounded_rect(size: Vec2, radius: f32) -> Vec<Vec2> {
    let h = size * 0.5;
    let pts = [Vec2::new(-h.x, -h.y), Vec2::new(h.x, -h.y), Vec2::new(h.x, h.y), Vec2::new(-h.x, h.y)];
    if radius <= 0.0 { pts.to_vec() } else { rounded(&pts, &[Corner::Fillet(radius); 4], true) }
}

pub fn area2(outline: &[Vec2]) -> f32 {
    (0..outline.len()).map(|i| outline[i].perp_dot(outline[(i + 1) % outline.len()])).sum()
}

pub fn offset(outline: &[Vec2], distance: f32) -> Vec<Vec2> {
    let n = outline.len();
    let sign = if area2(outline) >= 0.0 { 1.0 } else { -1.0 };
    (0..n)
        .map(|i| {
            let (prev, p, next) = (outline[(i + n - 1) % n], outline[i], outline[(i + 1) % n]);
            let n0 = (p - prev).normalize_or_zero().perp() * -sign;
            let n1 = (next - p).normalize_or_zero().perp() * -sign;
            let m = (n0 + n1).normalize_or(n0);
            let cos = m.dot(n0).max(0.25);
            p + m * (distance / cos)
        })
        .collect()
}

pub fn prism(outline: &[Vec2], holes: &[Vec<Vec2>], z0: f32, z1: f32, chamfer: f32) -> Shape {
    let ccw = |o: &[Vec2], want_ccw: bool| -> Vec<Vec2> {
        let mut o = o.to_vec();
        if (area2(&o) > 0.0) != want_ccw {
            o.reverse();
        }
        o
    };
    let outer = ccw(outline, true);
    let holes: Vec<Vec<Vec2>> = holes.iter().map(|h| ccw(h, false)).collect();
    let c = chamfer.max(0.0).min(0.45 * (z1 - z0));
    let mut s = Shape::new();
    let mut wall = |lp: &[Vec2]| {
        let rings: Vec<(Vec<Vec2>, f32)> = if c > 0.0 {
            let inset = offset(lp, -c * area2(lp).signum());
            vec![(inset.clone(), z0), (lp.to_vec(), z0 + c), (lp.to_vec(), z1 - c), (inset, z1)]
        } else {
            vec![(lp.to_vec(), z0), (lp.to_vec(), z1)]
        };
        let rows: Vec<Vec<Vec3>> = rings.iter().map(|(l, z)| l.iter().map(|p| p.extend(*z)).collect()).collect();
        s.append(&grid(&rows, true).flipped());
    };
    wall(&outer);
    for h in &holes {
        wall(h);
    }
    let (face_outer, face_holes) = if c > 0.0 {
        (offset(&outer, -c), holes.iter().map(|h| offset(h, -c * area2(h).signum())).collect::<Vec<_>>())
    } else {
        (outer.clone(), holes.clone())
    };
    let (points, tris) = triangulate(&face_outer, &face_holes);
    for (z, up) in [(z1, true), (z0, false)] {
        s.face(points.iter().map(|p| (p.extend(z), *p)), &tris, up);
    }
    s
}

pub fn triangulate(outer: &[Vec2], holes: &[Vec<Vec2>]) -> (Vec<Vec2>, Vec<[u32; 3]>) {
    let mut points: Vec<Vec2> = outer.to_vec();
    let mut ring: Vec<u32> = (0..outer.len() as u32).collect();
    let mut order: Vec<usize> = (0..holes.len()).collect();
    let right = |h: &[Vec2]| h.iter().map(|p| p.x).fold(f32::MIN, f32::max);
    order.sort_by(|&a, &b| right(&holes[b]).total_cmp(&right(&holes[a])));
    for &h in &order {
        let hole = &holes[h];
        if hole.len() < 3 {
            continue;
        }
        let base = points.len() as u32;
        points.extend_from_slice(hole);
        let m = (0..hole.len()).max_by(|&a, &b| hole[a].x.total_cmp(&hole[b].x)).expect("non-empty");
        let mp = hole[m];
        let n = ring.len();
        let at = |k: usize| points[ring[k % n] as usize];
        let cross = |o: Vec2, a: Vec2, b: Vec2| (a - o).perp_dot(b - o);
        let in_cone = |k: usize| {
            let (a, q, b) = (at(k + n - 1), at(k), at(k + 1));
            if cross(a, q, b) >= 0.0 {
                cross(q, mp, a) > 0.0 && cross(mp, q, b) > 0.0
            } else {
                !(cross(q, mp, b) >= 0.0 && cross(mp, q, a) >= 0.0)
            }
        };
        let visible = |k: usize| {
            let q = at(k);
            q.x >= mp.x - 1e-9
                && in_cone(k)
                && (0..n).all(|e| {
                    let (a, b) = (at(e), at(e + 1));
                    a == q || b == q || !segments_cross(mp, q, a, b)
                })
        };
        let mut candidates: Vec<usize> = (0..n).collect();
        candidates.sort_by(|&a, &b| at(a).distance_squared(mp).total_cmp(&at(b).distance_squared(mp)));
        let Some(k) = candidates.iter().copied().find(|&k| visible(k)).or(candidates.first().copied()) else { continue };
        let mut spliced: Vec<u32> = ring[..=k].to_vec();
        for t in 0..=hole.len() {
            spliced.push(base + ((m + t) % hole.len()) as u32);
        }
        spliced.push(ring[k]);
        spliced.extend_from_slice(&ring[k + 1..]);
        ring = spliced;
    }
    let mut tris = Vec::with_capacity(ring.len());
    let mut cursor = 0;
    let mut misses = 0;
    while ring.len() > 3 {
        let n = ring.len();
        let i = cursor % n;
        let (ia, ib, ic) = (ring[(i + n - 1) % n], ring[i], ring[(i + 1) % n]);
        let (a, b, c) = (points[ia as usize], points[ib as usize], points[ic as usize]);
        let convex = (b - a).perp_dot(c - b) > 0.0;
        let ear = convex
            && !ring.iter().any(|&j| {
                let p = points[j as usize];
                j != ia && j != ib && j != ic && p != a && p != b && p != c && inside_triangle(p, a, b, c)
            });
        if ear {
            tris.push([ia, ib, ic]);
            ring.remove(i);
            cursor = i.saturating_sub(1);
            misses = 0;
        } else {
            cursor = i + 1;
            misses += 1;
            if misses > n {
                let turn = |i: usize| {
                    let (a, b, c) = (points[ring[(i + n - 1) % n] as usize], points[ring[i] as usize], points[ring[(i + 1) % n] as usize]);
                    (b - a).perp_dot(c - b).abs()
                };
                let flat = (0..n).min_by(|&x, &y| turn(x).total_cmp(&turn(y))).expect("non-empty");
                ring.remove(flat);
                misses = 0;
            }
        }
    }
    if ring.len() == 3 {
        tris.push([ring[0], ring[1], ring[2]]);
    }
    (points, tris)
}

fn inside_triangle(p: Vec2, a: Vec2, b: Vec2, c: Vec2) -> bool {
    let d1 = (b - a).perp_dot(p - a);
    let d2 = (c - b).perp_dot(p - b);
    let d3 = (a - c).perp_dot(p - c);
    d1 >= 0.0 && d2 >= 0.0 && d3 >= 0.0
}

fn segments_cross(p: Vec2, q: Vec2, a: Vec2, b: Vec2) -> bool {
    let d = |u: Vec2, v: Vec2, w: Vec2| (v - u).perp_dot(w - u);
    let (d1, d2, d3, d4) = (d(a, b, p), d(a, b, q), d(p, q, a), d(p, q, b));
    (d1 * d2 < 0.0) && (d3 * d4 < 0.0)
}

pub fn path_frames(path: &[Vec3], closed: bool, up: Vec3) -> Vec<(Vec3, Vec3)> {
    let n = path.len();
    if n < 2 {
        return path.iter().map(|_| (Vec3::Y, Vec3::X)).collect();
    }
    let tangent = |i: usize| {
        let (a, b) =
            if closed { (path[(i + n - 1) % n], path[(i + 1) % n]) } else { (path[i.saturating_sub(1)], path[(i + 1).min(n - 1)]) };
        (b - a).normalize_or(Vec3::Y)
    };
    let t0 = tangent(0);
    let off = up - t0 * up.dot(t0);
    let mut normal = if off.length() > 1e-3 * up.length() { off.normalize() } else { t0.any_orthonormal_vector() };
    let mut frames = vec![(t0, normal)];
    for i in 1..n {
        let (x0, x1, t_prev, t1) = (path[i - 1], path[i], frames[i - 1].0, tangent(i));
        let v1 = x1 - x0;
        let c1 = v1.length_squared();
        if c1 < 1e-20 {
            frames.push((t1, normal));
            continue;
        }
        let r_l = normal - v1 * (2.0 / c1 * v1.dot(normal));
        let t_l = t_prev - v1 * (2.0 / c1 * v1.dot(t_prev));
        let v2 = t1 - t_l;
        let c2 = v2.length_squared();
        normal = if c2 < 1e-20 { r_l } else { r_l - v2 * (2.0 / c2 * v2.dot(r_l)) };
        normal = (normal - t1 * normal.dot(t1)).normalize_or(t1.any_orthonormal_vector());
        frames.push((t1, normal));
    }
    frames
}

pub fn sweep(path: &[Vec3], section: &[Vec2], closed: bool, caps: bool, up: Vec3) -> Shape {
    sweep_twisted(path, section, closed, caps, up, 0.0)
}

pub fn sweep_twisted(path: &[Vec3], section: &[Vec2], closed: bool, caps: bool, up: Vec3, twist: f32) -> Shape {
    let n = path.len();
    if n < 2 || section.len() < 3 {
        return Shape::new();
    }
    let frames = path_frames(path, closed, up);
    let closing = if closed {
        let (t, last) = frames[n - 1];
        let first = frames[0].1;
        let carried = (last - t * last.dot(t)).normalize_or(first);
        let b = t.cross(carried);
        first.dot(b).atan2(first.dot(carried))
    } else {
        0.0
    };
    let twist = if closed { 0.0 } else { twist };
    let mut along = 0.0;
    let mut rows: Vec<Vec<Vec3>> = (0..n)
        .map(|i| {
            along += if i > 0 { path[i].distance(path[i - 1]) } else { 0.0 };
            let (t, nn) = frames[i];
            let nn = glam::Quat::from_axis_angle(t, closing * i as f32 / n as f32 + twist * along) * nn;
            let b = t.cross(nn);
            section.iter().map(|s| path[i] + nn * s.x + b * s.y).collect()
        })
        .collect();
    if closed {
        rows.push(rows[0].clone());
    }
    let mut s = grid(&rows, true).flipped();
    if caps && !closed {
        s.fan(&rows[0], false);
        s.fan(&rows[rows.len() - 1], true);
    }
    s
}

pub fn helix(radius: f32, pitch: f32, y0: f32, turns: f32, per_turn: u32) -> Vec<Vec3> {
    let steps = (turns * per_turn as f32).ceil().max(1.0) as u32;
    (0..=steps)
        .map(|k| {
            let t = turns * k as f32 / steps as f32;
            let a = TAU * t * pitch.signum();
            Vec3::new(radius * a.cos(), y0 + pitch.abs() * t, -radius * a.sin())
        })
        .collect()
}

pub fn cuboid(min: Vec3, max: Vec3) -> Shape {
    let outline = [Vec2::new(min.x, min.y), Vec2::new(max.x, min.y), Vec2::new(max.x, max.y), Vec2::new(min.x, max.y)];
    prism(&outline, &[], min.z, max.z, 0.0)
}

pub fn cylinder(radius: f32, y0: f32, y1: f32, chamfer: f32, segments: u32) -> Shape {
    let pts = [Vec2::new(0.0, y0), Vec2::new(radius, y0), Vec2::new(radius, y1), Vec2::new(0.0, y1)];
    let c = if chamfer > 0.0 { Corner::Chamfer(chamfer) } else { Corner::Sharp };
    revolve(&rounded(&pts, &[Corner::Sharp, c, c, Corner::Sharp], false), segments)
}

pub fn tube(inner: f32, outer: f32, y0: f32, y1: f32, chamfer: f32, segments: u32) -> Shape {
    let pts = [Vec2::new(inner, y0), Vec2::new(outer, y0), Vec2::new(outer, y1), Vec2::new(inner, y1)];
    let c = if chamfer > 0.0 { Corner::Chamfer(chamfer) } else { Corner::Sharp };
    revolve_closed(&rounded(&pts, &[c; 4], true), segments)
}

pub fn sphere(radius: f32, segments: u32) -> Shape {
    let rings = (segments / 2).max(3);
    let profile: Vec<Vec2> = (0..=rings).map(|k| Vec2::from_angle(-0.5 * PI + PI * k as f32 / rings as f32) * radius).collect();
    revolve(&profile, segments)
}

pub fn torus(major: f32, minor: f32, segments: u32, sides: u32) -> Shape {
    let section: Vec<Vec2> = circle(minor, sides).into_iter().map(|p| p + Vec2::new(major, 0.0)).collect();
    revolve_closed(&section, segments)
}

pub fn segments_for(radius: f32) -> u32 {
    ((radius * 1000.0).sqrt() * 14.0).clamp(24.0, 160.0) as u32 / 4 * 4
}

pub const LAY_FLAT: Affine3A = Affine3A::from_cols(Vec3A::X, Vec3A::NEG_Z, Vec3A::Y, Vec3A::ZERO);

pub fn plate(outline: &[Vec2], holes: &[Vec<Vec2>], y0: f32, y1: f32, chamfer: f32) -> Shape {
    prism(outline, holes, y0, y1, chamfer).transformed(LAY_FLAT)
}

pub fn plate_xz(outline: &[Vec2], holes: &[Vec<Vec2>], y0: f32, y1: f32, chamfer: f32) -> Shape {
    prism(outline, holes, y0, y1, chamfer).transformed(swap_axes(1, 2))
}

pub fn extrude_x(outline: &[Vec2], holes: &[Vec<Vec2>], x0: f32, x1: f32, chamfer: f32) -> Shape {
    prism(outline, holes, x0, x1, chamfer).transformed(swap_axes(0, 2))
}

fn swap_axes(a: usize, b: usize) -> Affine3A {
    let mut cols = [Vec3A::X, Vec3A::Y, Vec3A::Z];
    cols.swap(a, b);
    Affine3A::from_cols(cols[0], cols[1], cols[2], Vec3A::ZERO)
}

pub fn xz(p: Vec2, y: f32) -> Vec3 {
    Vec3::new(p.x, y, -p.y)
}

pub fn circle_at(center: Vec2, radius: f32, n: u32) -> Vec<Vec2> {
    circle(radius, n).into_iter().map(|p| p + center).collect()
}

pub fn rect(min: Vec2, max: Vec2) -> Vec<Vec2> {
    vec![min, Vec2::new(max.x, min.y), max, Vec2::new(min.x, max.y)]
}

pub fn slot(a: Vec2, b: Vec2, r: f32, n: u32) -> Vec<Vec2> {
    let d = (b - a).normalize_or(Vec2::X);
    let base = d.to_angle();
    let mut out = Vec::with_capacity(2 * n as usize + 2);
    for k in 0..=n {
        out.push(b + Vec2::from_angle(base - 0.5 * PI + PI * k as f32 / n as f32) * r);
    }
    for k in 0..=n {
        out.push(a + Vec2::from_angle(base + 0.5 * PI + PI * k as f32 / n as f32) * r);
    }
    out
}

pub fn convex_hull(points: &[Vec2]) -> Vec<Vec2> {
    let mut p = points.to_vec();
    p.sort_by(|a, b| a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)));
    p.dedup_by(|a, b| a.distance_squared(*b) < 1e-14);
    if p.len() < 3 {
        return p;
    }
    let mut hull: Vec<Vec2> = Vec::with_capacity(2 * p.len());
    for pass in 0..2 {
        let start = hull.len();
        for &q in &p {
            while hull.len() >= start + 2 && (hull[hull.len() - 1] - hull[hull.len() - 2]).perp_dot(q - hull[hull.len() - 2]) <= 0.0 {
                hull.pop();
            }
            hull.push(q);
        }
        hull.pop();
        if pass == 0 {
            p.reverse();
        }
    }
    hull
}

pub fn disc(radius: f32, y: f32, segments: u32) -> Shape {
    let mut s = Shape::new();
    let c = s.vertex(Vec3::new(0.0, y, 0.0), Vec2::splat(0.5));
    for k in 0..segments {
        let a = TAU * k as f32 / segments as f32;
        let p = Vec3::new(radius * a.cos(), y, -radius * a.sin());
        s.vertex(p, Vec2::new(0.5 + 0.5 * p.x / radius, 0.5 + 0.5 * p.z / radius));
    }
    for k in 0..segments {
        s.triangle(c, c + 1 + k, c + 1 + (k + 1) % segments);
    }
    s
}

pub fn face_axes(n: Vec3) -> (Vec3, Vec3) {
    let a = n.abs();
    if a.x > 0.5 {
        if n.x > 0.0 { (Vec3::Y, Vec3::Z) } else { (Vec3::Z, Vec3::Y) }
    } else if a.y > 0.5 {
        if n.y > 0.0 { (Vec3::Z, Vec3::X) } else { (Vec3::X, Vec3::Z) }
    } else if n.z > 0.0 {
        (Vec3::X, Vec3::Y)
    } else {
        (Vec3::Y, Vec3::X)
    }
}

pub fn rounded_box(min: Vec3, max: Vec3, radius: f32) -> Shape {
    let half = 0.5 * (max - min);
    let center = 0.5 * (max + min);
    let r = radius.clamp(0.0, 0.999 * half.min_element());
    let k = if r <= 0.0 {
        1
    } else if r < 0.0015 {
        2
    } else {
        4
    };
    let inner = half - Vec3::splat(r);
    let step = |i: u32| FRAC_PI_2 * i as f32 / k as f32;
    let around: Vec<(f32, Vec2)> = (0..4)
        .flat_map(|q| {
            let mid = FRAC_PI_2 * (q as f32 + 0.5);
            let sign = Vec2::new(mid.cos().signum(), -mid.sin().signum());
            (0..=k).map(move |i| (FRAC_PI_2 * q as f32 + step(i), sign))
        })
        .collect();
    let mut rows = vec![vec![center - Vec3::Y * half.y; around.len()]];
    for (lat, sy) in (0..=k).map(|i| (-FRAC_PI_2 + step(i), -1.0)).chain((0..=k).map(|i| (step(i), 1.0))) {
        rows.push(
            around
                .iter()
                .map(|&(lon, s)| {
                    let d = Vec3::new(lat.cos() * lon.cos(), lat.sin(), -lat.cos() * lon.sin());
                    center + Vec3::new(s.x * inner.x, sy * inner.y, s.y * inner.z) + r * d
                })
                .collect(),
        );
    }
    rows.push(vec![center + Vec3::Y * half.y; around.len()]);
    grid(&rows, true).flipped()
}

pub fn strip(path: &[Vec2], t: f32) -> Vec<Vec2> {
    let n = path.len();
    let normal = |i: usize| {
        let d0 = if i > 0 { (path[i] - path[i - 1]).normalize_or_zero() } else { Vec2::ZERO };
        let d1 = if i + 1 < n { (path[i + 1] - path[i]).normalize_or_zero() } else { Vec2::ZERO };
        let (n0, n1) = (d0.perp(), d1.perp());
        let m = (n0 + n1).normalize_or(n0 + n1);
        let cos = if i == 0 || i + 1 == n { 1.0 } else { m.dot(n0).max(0.3) };
        m * (0.5 * t / cos)
    };
    let left: Vec<Vec2> = (0..n).map(|i| path[i] + normal(i)).collect();
    let right = (0..n).rev().map(|i| path[i] - normal(i));
    left.into_iter().chain(right).collect()
}

pub fn bent(corners: &[Vec2], radius: f32) -> Vec<Vec2> {
    rounded(corners, &vec![Corner::Fillet(radius); corners.len()], false)
}

pub fn loft(rows: &[Vec<Vec3>]) -> Shape {
    let mut s = grid(rows, true);
    for (row, last) in [(&rows[0], false), (&rows[rows.len() - 1], true)] {
        let center = row.iter().copied().sum::<Vec3>() / row.len() as f32;
        let c = s.vertex(center, Vec2::ZERO);
        let start = s.positions.len() as u32;
        for p in row {
            s.vertex(*p, Vec2::ZERO);
        }
        let n = row.len() as u32;
        for k in 0..n {
            let (a, b) = (start + k, start + (k + 1) % n);
            if last { s.triangle(c, b, a) } else { s.triangle(c, a, b) }
        }
    }
    if s.signed_volume() < 0.0 { s.flipped() } else { s }
}

pub fn hollow_sweep(path: &[Vec3], outer: f32, inner: f32, segments: u32) -> Shape {
    hollow_sweep_with(path, |_| outer, inner, segments)
}

pub fn hollow_sweep_with(path: &[Vec3], mut outer: impl FnMut(usize) -> f32, inner: f32, segments: u32) -> Shape {
    let n = path.len();
    if n < 2 {
        return Shape::new();
    }
    let up = (path[1] - path[0]).normalize_or(Vec3::Y).any_orthonormal_vector();
    let frames = path_frames(path, false, up);
    let k = segments.max(3);
    let ring = |i: usize, r: f32| -> Vec<Vec3> {
        let (t, nn) = frames[i];
        let b = t.cross(nn);
        (0..k).map(|j| path[i] + r * (nn * (TAU * j as f32 / k as f32).cos() + b * (TAU * j as f32 / k as f32).sin())).collect()
    };
    let outside: Vec<Vec<Vec3>> = (0..n).map(|i| ring(i, outer(i))).collect();
    let inside: Vec<Vec<Vec3>> = (0..n).map(|i| ring(i, inner)).collect();
    let mut s = grid(&outside, true).flipped();
    s.append(&grid(&inside, true));
    for (i, start) in [(0, true), (n - 1, false)] {
        let base = s.positions.len() as u32;
        for p in outside[i].iter().chain(&inside[i]) {
            s.vertex(*p, Vec2::ZERO);
        }
        for j in 0..k {
            let (o0, o1, i0, i1) = (base + j, base + (j + 1) % k, base + k + j, base + k + (j + 1) % k);
            if start { s.quad(o0, i0, i1, o1) } else { s.quad(o0, o1, i1, i0) }
        }
    }
    s
}

pub fn along(at: Vec3, dir: Vec3) -> Affine3A {
    Affine3A::from_rotation_translation(Quat::from_rotation_arc(Vec3::Y, dir.normalize()), at)
}

pub fn screw_at(seat: Vec3, into: Vec3) -> Affine3A {
    Affine3A::from_rotation_translation(Quat::from_rotation_arc(Vec3::NEG_Y, into.normalize()), seat)
}

pub fn basis(x: Vec3, y: Vec3, at: Vec3) -> Affine3A {
    let (x, y) = (x.normalize(), y.normalize());
    Affine3A::from_cols(x.into(), y.into(), x.cross(y).into(), at.into())
}

pub fn gcd(a: u32, b: u32) -> u32 {
    if b == 0 { a } else { gcd(b, a % b) }
}

pub fn lerp(a: f32, b: f32, t: f32) -> f32 {
    a + (b - a) * t
}

pub fn ease(t: f32) -> f32 {
    let t = t.clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

pub fn smoothstep(edge0: f32, edge1: f32, x: f32) -> f32 {
    ease((x - edge0) / (edge1 - edge0))
}

pub fn bezier(a: Vec2, b: Vec2, c: Vec2, n: usize) -> Vec<Vec2> {
    (0..=n)
        .map(|k| {
            let t = k as f32 / n as f32;
            a * (1.0 - t) * (1.0 - t) + b * 2.0 * t * (1.0 - t) + c * t * t
        })
        .collect()
}

pub fn lathe(outline: &[Vec2], profile: &[Vec2]) -> Shape {
    let rows: Vec<Vec<Vec3>> = profile.iter().map(|p| offset(outline, p.x).into_iter().map(|q| xz(q, p.y)).collect()).collect();
    grid(&rows, true).flipped()
}

pub fn cap(outline: &[Vec2], inset: f32, y: f32, up: bool, holes: &[Vec<Vec2>]) -> Shape {
    let outer = offset(outline, inset);
    let holes: Vec<Vec<Vec2>> = holes
        .iter()
        .map(|h| {
            let mut h = h.clone();
            if area2(&h) > 0.0 {
                h.reverse();
            }
            h
        })
        .collect();
    let (points, tris) = triangulate(&outer, &holes);
    let mut s = Shape::new();
    for p in &points {
        s.vertex(xz(*p, y), *p);
    }
    for t in &tris {
        if up {
            s.triangle(t[0], t[1], t[2]);
        } else {
            s.triangle(t[0], t[2], t[1]);
        }
    }
    s
}

pub fn fillet_arc(from: Vec2, to: Vec2, inside: Vec2, n: u32) -> Vec<Vec2> {
    let c = if (Vec2::new(from.x, to.y) - inside).length_squared() < (Vec2::new(to.x, from.y) - inside).length_squared() {
        Vec2::new(from.x, to.y)
    } else {
        Vec2::new(to.x, from.y)
    };
    let (a0, a1) = ((from - c).to_angle(), (to - c).to_angle());
    let mut d = a1 - a0;
    if d > PI {
        d -= TAU;
    }
    if d < -PI {
        d += TAU;
    }
    let r = (from - c).length();
    (0..=n).map(|k| c + Vec2::from_angle(a0 + d * k as f32 / n as f32) * r).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn primitives_face_outward_with_their_volume() {
        let v = cylinder(0.01, 0.0, 0.02, 0.0, 128).signed_volume();
        assert!((v / (PI * 1e-4 * 0.02) - 1.0).abs() < 0.01, "{v}");
        let v = tube(0.005, 0.01, 0.0, 0.01, 0.0, 128).signed_volume();
        assert!((v / (PI * (1e-4 - 0.25e-4) * 0.01) - 1.0).abs() < 0.01, "{v}");
        let v = sphere(0.01, 96).signed_volume();
        assert!((v / (4.0 / 3.0 * PI * 1e-6) - 1.0).abs() < 0.01, "{v}");
        let v = torus(0.02, 0.003, 96, 32).signed_volume();
        assert!((v / (2.0 * PI * PI * 0.02 * 0.003 * 0.003) - 1.0).abs() < 0.01, "{v}");
        let v = cuboid(Vec3::ZERO, Vec3::new(0.01, 0.02, 0.03)).signed_volume();
        assert!((v / 6e-6 - 1.0).abs() < 1e-3, "{v}");
    }

    #[test]
    fn plates_with_holes_and_chamfers_keep_their_volume() {
        let outer = rounded_rect(Vec2::new(0.1, 0.06), 0.005);
        let hole = circle(0.01, 64);
        let flat = prism(&outer, std::slice::from_ref(&hole), 0.0, 0.01, 0.0).signed_volume();
        let expect = (0.5 * area2(&outer) - 0.5 * area2(&hole).abs()) * 0.01;
        assert!((flat / expect - 1.0).abs() < 1e-3, "{flat} vs {expect}");
        let chamfered = prism(&outer, &[hole], 0.0, 0.01, 0.001).signed_volume();
        assert!(chamfered < flat && chamfered > 0.95 * flat, "{chamfered} vs {flat}");
    }

    #[test]
    fn sweeps_and_helical_surfaces_face_outward() {
        let path: Vec<Vec3> = circle(0.02, 96).into_iter().map(|p| Vec3::new(p.x, 0.0, -p.y)).collect();
        let v = sweep(&path, &circle(0.003, 24), true, false, Vec3::Y).signed_volume();
        assert!((v / (2.0 * PI * PI * 0.02 * 0.003 * 0.003) - 1.0).abs() < 0.02, "{v}");
        let v = sweep(&[Vec3::ZERO, Vec3::new(0.0, 0.0, 0.05)], &circle(0.004, 48), false, true, Vec3::Y).signed_volume();
        assert!((v / (PI * 16e-6 * 0.05) - 1.0).abs() < 0.01, "{v}");
        let (y0, len) = (-0.04539672f32, 0.044690724f32);
        let v = sweep(&[Vec3::new(0.0, y0, 0.0), Vec3::new(0.0, y0 - len, 0.0)], &circle(0.004, 48), false, true, Vec3::Y).signed_volume();
        assert!((v / (PI * 16e-6 * len) - 1.0).abs() < 0.01, "{v}");
        let mut s = helical(0.002, 0.0, 0.02, 8, 64, false, |_, _| 0.005);
        s.append(&revolve(&[Vec2::new(0.0, 0.0), Vec2::new(0.005, 0.0)], 64));
        s.append(&revolve(&[Vec2::new(0.005, 0.02), Vec2::new(0.0, 0.02)], 64));
        let v = s.signed_volume();
        assert!((v / (PI * 25e-6 * 0.02) - 1.0).abs() < 0.01, "{v}");
        let mut left = helical(-0.002, 0.0, 0.02, 8, 64, false, |_, _| 0.005);
        left.append(&revolve(&[Vec2::new(0.0, 0.0), Vec2::new(0.005, 0.0)], 64));
        left.append(&revolve(&[Vec2::new(0.005, 0.02), Vec2::new(0.0, 0.02)], 64));
        assert!((left.signed_volume() / v - 1.0).abs() < 1e-3);
        let hole = helical(0.002, 0.0, 0.02, 8, 64, true, |_, _| 0.005);
        assert!(hole.signed_volume() < 0.0 || hole.signed_volume().abs() < 1e-12);
    }

    #[test]
    fn plates_with_hole_patterns_triangulate_fully() {
        let outer = rounded_rect(Vec2::new(0.09, 0.075), 0.01);
        let holes: Vec<Vec<Vec2>> = [(-1.0f32, -1.0f32), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]
            .iter()
            .map(|&(x, y)| circle(0.0045, 32).into_iter().map(|p| p + Vec2::new(x * 0.035, y * 0.027)).collect())
            .collect();
        let (points, tris) = triangulate(&outer, &holes.iter().map(|h| h.iter().rev().copied().collect()).collect::<Vec<_>>());
        let area: f32 = tris
            .iter()
            .map(|t| 0.5 * (points[t[1] as usize] - points[t[0] as usize]).perp_dot(points[t[2] as usize] - points[t[0] as usize]))
            .sum();
        let expect = 0.5 * area2(&outer) - holes.iter().map(|h| 0.5 * area2(h).abs()).sum::<f32>();
        assert!((area / expect - 1.0).abs() < 1e-3, "{area} vs {expect}");
    }

    #[test]
    fn rounded_corners_stay_on_the_outline() {
        let square = [Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0), Vec2::new(1.0, 1.0), Vec2::new(0.0, 1.0)];
        let r = rounded(&square, &[Corner::Fillet(0.2), Corner::Chamfer(0.1), Corner::Sharp, Corner::Fillet(0.5)], true);
        assert!(r.iter().all(|p| p.x >= -1e-6 && p.x <= 1.0 + 1e-6 && p.y >= -1e-6 && p.y <= 1.0 + 1e-6));
        let a = 0.5 * area2(&r);
        let expect = 1.0 - (0.04 - PI * 0.01) - 0.005 - (0.25 - PI * 0.0625);
        assert!((a - expect).abs() < 0.01, "{a} vs {expect}");
    }

    #[test]
    fn creases_keep_edges_sharp_and_rounds_smooth() {
        let m = cylinder(0.01, 0.0, 0.01, 0.0, 64).mesh(CREASE);
        assert!(m.normals.iter().all(|n| n.y.abs() > 0.999 || n.y.abs() < 1e-3));
    }

    #[test]
    fn plates_lie_flat_in_their_plans() {
        let tri = [Vec2::ZERO, Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0)];
        let p = plate(&tri, &[], 0.0, 0.1, 0.0);
        assert!(p.signed_volume() > 0.0 && p.positions.iter().all(|q| q.z <= 1e-6), "(x, -z) plan");
        let q = plate_xz(&tri, &[], 0.0, 0.1, 0.0);
        assert!(q.signed_volume() > 0.0 && q.positions.iter().all(|q| q.z >= -1e-6), "(x, z) plan");
        let r = extrude_x(&tri, &[], 0.0, 0.1, 0.0);
        assert!(r.signed_volume() > 0.0 && r.bounds().max.x <= 0.1 + 1e-6);
        assert!(LAY_FLAT.matrix3.abs_diff_eq(Affine3A::from_rotation_x(-FRAC_PI_2).matrix3, 1e-6));
        assert_eq!(xz(Vec2::new(1.0, 2.0), 3.0), LAY_FLAT.transform_point3(Vec3::new(1.0, 2.0, 3.0)));
    }

    #[test]
    fn convex_hulls_wrap_their_points_counter_clockwise() {
        let mut pts = circle_at(Vec2::new(1.0, 2.0), 0.5, 12);
        pts.extend([Vec2::new(1.0, 2.0), Vec2::new(1.1, 2.1), pts[3]]);
        let h = convex_hull(&pts);
        assert_eq!(h.len(), 12);
        assert!(area2(&h) > 0.0);
        assert_eq!(convex_hull(&[Vec2::ZERO, Vec2::ZERO]).len(), 1);
    }

    #[test]
    fn outlines_and_frames() {
        assert!(area2(&rect(Vec2::ZERO, Vec2::ONE)) > 0.0);
        let s = slot(Vec2::ZERO, Vec2::new(2.0, 0.0), 0.5, 8);
        assert!(area2(&s) > 0.0 && (0.5 * area2(&s) - (2.0 + 0.25 * PI)).abs() < 0.05);
        let f = along(Vec3::X, Vec3::Z);
        assert!(f.transform_vector3(Vec3::Y).abs_diff_eq(Vec3::Z, 1e-6) && f.transform_point3(Vec3::ZERO).abs_diff_eq(Vec3::X, 1e-6));
        assert!(screw_at(Vec3::ZERO, Vec3::NEG_Y).matrix3.abs_diff_eq(glam::Mat3A::IDENTITY, 1e-6));
        assert!(screw_at(Vec3::ZERO, Vec3::X).transform_vector3(Vec3::NEG_Y).abs_diff_eq(Vec3::X, 1e-6));
        let b = basis(Vec3::Z, Vec3::X, Vec3::ONE);
        assert!(b.transform_vector3(Vec3::Z).abs_diff_eq(Vec3::Y, 1e-6));
        assert_eq!((gcd(12, 18), gcd(7, 0)), (6, 7));
        let (u, v) = face_axes(Vec3::NEG_Z);
        assert!(u.cross(v).abs_diff_eq(Vec3::NEG_Z, 1e-6));
    }

    #[test]
    fn shared_solids_are_closed_and_face_outward() {
        let b = rounded_box(Vec3::ZERO, Vec3::new(0.02, 0.01, 0.03), 0.002);
        let full = 0.02 * 0.01 * 0.03;
        assert!(b.signed_volume() > 0.9 * full && b.signed_volume() < full);
        let path = crate::cabling::path::rounded(&[Vec3::ZERO, Vec3::new(0.1, 0.0, 0.0), Vec3::new(0.1, 0.1, 0.0)], 0.03);
        let tube = hollow_sweep(&path, 0.004, 0.003, 24);
        let ring = PI * (0.004f32.powi(2) - 0.003f32.powi(2));
        assert!((tube.signed_volume() / (ring * crate::cabling::path::length(&path)) - 1.0).abs() < 0.05);
        let rows: Vec<Vec<Vec3>> = [0.0, 0.1].iter().map(|&y| circle(0.05, 8).iter().map(|p| Vec3::new(p.x, y, -p.y)).collect()).collect();
        assert!(loft(&rows).signed_volume() > 0.0);
        let s = strip(&bent(&[Vec2::ZERO, Vec2::new(0.1, 0.0), Vec2::new(0.1, 0.1)], 0.01), 0.002);
        assert!(prism(&s, &[], 0.0, 0.01, 0.0).signed_volume() > 0.0);
        assert_eq!(disc(0.01, 0.0, 16).triangle_count(), 16);
    }
}
