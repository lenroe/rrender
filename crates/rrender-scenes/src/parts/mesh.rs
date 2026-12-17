use std::f32::consts::{PI, TAU};

use glam::{Affine3A, Vec2, Vec3};

use rrender_model::Mesh;

#[derive(Clone, Debug, Default)]
pub struct MeshBuilder {
    mesh: Mesh,
}

impl MeshBuilder {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn is_empty(&self) -> bool {
        self.mesh.indices.is_empty()
    }

    pub fn build(self) -> Mesh {
        self.mesh
    }

    pub fn add(&mut self, part: &Mesh, transform: Affine3A) -> &mut Self {
        let base = self.mesh.positions.len() as u32;
        let normal_matrix = transform.matrix3.inverse().transpose();
        let n = part.positions.len();
        self.mesh.positions.extend(part.positions.iter().map(|&p| transform.transform_point3(p)));
        if part.normals.len() == n {
            self.mesh.normals.extend(part.normals.iter().map(|&v| (normal_matrix * v).normalize_or(Vec3::Y)));
        } else {
            let mut p = part.clone();
            p.compute_normals();
            self.mesh.normals.extend(p.normals.iter().map(|&v| (normal_matrix * v).normalize_or(Vec3::Y)));
        }
        if part.uvs.len() == n {
            self.mesh.uvs.extend_from_slice(&part.uvs);
        } else {
            self.mesh.uvs.extend(std::iter::repeat_n(Vec2::ZERO, n));
        }
        let flip = transform.matrix3.determinant() < 0.0;
        for t in part.indices.as_chunks::<3>().0 {
            let t = if flip { [t[0], t[2], t[1]] } else { *t };
            self.mesh.indices.extend(t.map(|i| base + i));
        }
        self
    }

    pub fn cuboid(&mut self, min: Vec3, max: Vec3) -> &mut Self {
        self.add(&Mesh::cuboid(max - min), Affine3A::from_translation((min + max) * 0.5))
    }

    pub fn rounded_box(&mut self, size: Vec3, radius: f32, segments: u32, transform: Affine3A) -> &mut Self {
        self.add(&rounded_box(size, radius, segments), transform)
    }

    pub fn lathe(&mut self, profile: &[Vec2], segments: u32, transform: Affine3A) -> &mut Self {
        self.add(&lathe(profile, segments), transform)
    }

    pub fn extrude(&mut self, outline: &[Vec2], height: f32, transform: Affine3A) -> &mut Self {
        self.add(&extrude(outline, height), transform)
    }

    pub fn tube(&mut self, path: &[Vec3], radius: f32, segments: u32, closed: bool) -> &mut Self {
        self.add(&tube(path, radius, segments, closed), Affine3A::IDENTITY)
    }
}

pub fn world_box(min: Vec3, max: Vec3) -> Mesh {
    let mut m = Mesh::cuboid(max - min);
    let center = (min + max) * 0.5;
    for (p, (n, uv)) in m.positions.iter_mut().zip(m.normals.iter().zip(m.uvs.iter_mut())) {
        *p += center;
        let a = n.abs();
        *uv = if a.x > 0.5 {
            Vec2::new(-p.z * n.x.signum(), -p.y)
        } else if a.y > 0.5 {
            Vec2::new(p.x, -p.z * n.y.signum())
        } else {
            Vec2::new(p.x * n.z.signum(), -p.y)
        };
    }
    m
}

pub fn rounded_box(size: Vec3, radius: f32, segments: u32) -> Mesh {
    let h = size * 0.5;
    let r = radius.clamp(0.0, h.min_element());
    if r <= 0.0 {
        return Mesh::cuboid(size);
    }
    let seg = segments.max(1);
    let axis = |half: f32| -> Vec<f32> {
        let inner = half - r;
        let mut v: Vec<f32> = (0..=seg).map(|k| -half + r * k as f32 / seg as f32).collect();
        if inner > 1e-6 {
            v.extend((0..=seg).map(|k| inner + r * k as f32 / seg as f32));
        } else {
            v.extend((1..=seg).map(|k| r * k as f32 / seg as f32));
        }
        v
    };
    let samples = [axis(h.x), axis(h.y), axis(h.z)];
    box_surface(h, r, h - Vec3::splat(r), &samples, &|p, _| p)
}

pub fn box_surface(half: Vec3, radius: f32, inner: Vec3, samples: &[Vec<f32>; 3], deform: &dyn Fn(Vec3, Vec3) -> Vec3) -> Mesh {
    let mut mesh = Mesh::default();
    for (n, sign, a, b) in
        [(0usize, 1.0f32, 2usize, 1usize), (0, -1.0, 1, 2), (1, 1.0, 0, 2), (1, -1.0, 2, 0), (2, 1.0, 1, 0), (2, -1.0, 0, 1)]
    {
        let (sa, sb) = (&samples[a], &samples[b]);
        let base = mesh.positions.len() as u32;
        for &vb in sb {
            for &va in sa {
                let mut p = Vec3::ZERO;
                p[n] = sign * half[n];
                p[a] = va;
                p[b] = vb;
                let core = p.clamp(-inner, inner);
                let mut normal = (p - core).normalize_or(Vec3::ZERO);
                if normal == Vec3::ZERO {
                    normal[n] = sign;
                }
                mesh.positions.push(deform(core + normal * radius, normal));
                mesh.normals.push(normal);
                mesh.uvs.push(Vec2::new(va, vb));
            }
        }
        let quads = grid_quads(sa.len() as u32 - 1, sb.len() as u32 - 1);
        mesh.indices.extend(quads.into_iter().map(|i| base + i));
    }
    wind_to_normals(&mut mesh);
    mesh
}

pub fn grid_quads(columns: u32, rows: u32) -> Vec<u32> {
    let w = columns + 1;
    let mut indices = Vec::with_capacity((columns * rows * 6) as usize);
    for j in 0..rows {
        for i in 0..columns {
            let (a, b, c, d) = (j * w + i, j * w + i + 1, (j + 1) * w + i, (j + 1) * w + i + 1);
            indices.extend([a, c, d, a, d, b]);
        }
    }
    indices
}

pub fn wind_to_normals(mesh: &mut Mesh) {
    for t in mesh.indices.as_chunks_mut::<3>().0 {
        let [p0, p1, p2] = t.map(|i| mesh.positions[i as usize]);
        let n: Vec3 = t.iter().map(|&i| mesh.normals[i as usize]).sum();
        if (p1 - p0).cross(p2 - p0).dot(n) < 0.0 {
            t.swap(1, 2);
        }
    }
}

pub fn lathe(profile: &[Vec2], segments: u32) -> Mesh {
    let seg = segments.max(3);
    let mut arc = vec![0.0f32];
    for w in profile.windows(2) {
        arc.push(arc.last().unwrap() + w[0].distance(w[1]));
    }
    let mut positions = Vec::new();
    let mut uvs = Vec::new();
    for (k, p) in profile.iter().enumerate() {
        for s in 0..=seg {
            let a = TAU * s as f32 / seg as f32;
            positions.push(Vec3::new(p.x * a.cos(), p.y, -p.x * a.sin()));
            uvs.push(Vec2::new(s as f32 / seg as f32, arc[k]));
        }
    }
    let w = seg + 1;
    let mut indices = Vec::new();
    for k in 0..profile.len().saturating_sub(1) as u32 {
        for s in 0..seg {
            let (a, b, c, d) = (k * w + s, k * w + s + 1, (k + 1) * w + s, (k + 1) * w + s + 1);
            indices.extend([a, b, d, a, d, c]);
        }
    }
    let mut mesh = Mesh::new(positions, indices).with_uvs(uvs);
    for k in 0..profile.len() {
        let (i, j) = (k * w as usize, k * w as usize + seg as usize);
        let n = (mesh.normals[i] + mesh.normals[j]).normalize_or(mesh.normals[i]);
        (mesh.normals[i], mesh.normals[j]) = (n, n);
    }
    mesh
}

pub fn extrude(outline: &[Vec2], height: f32) -> Mesh {
    let mut pts = outline.to_vec();
    let area: f32 = pts.iter().zip(pts.iter().cycle().skip(1)).map(|(a, b)| a.x * -b.y - b.x * -a.y).sum();
    if area < 0.0 {
        pts.reverse();
    }
    let mut mesh = Mesh::default();
    let cap = triangulate(&pts.iter().map(|p| Vec2::new(p.x, -p.y)).collect::<Vec<_>>());
    for (y, up) in [(height, true), (0.0, false)] {
        let base = mesh.positions.len() as u32;
        for p in &pts {
            mesh.positions.push(Vec3::new(p.x, y, p.y));
            mesh.normals.push(if up { Vec3::Y } else { Vec3::NEG_Y });
            mesh.uvs.push(*p);
        }
        for t in cap.as_chunks::<3>().0 {
            let t = if up { *t } else { [t[0], t[2], t[1]] };
            mesh.indices.extend(t.map(|i| base + i));
        }
    }
    let mut u = 0.0;
    for (a, b) in pts.iter().zip(pts.iter().cycle().skip(1)) {
        let len = a.distance(*b);
        let edge = *b - *a;
        let normal = Vec3::new(edge.y, 0.0, -edge.x).normalize_or(Vec3::X);
        let base = mesh.positions.len() as u32;
        for (p, uu) in [(*a, u), (*b, u + len)] {
            for y in [0.0, height] {
                mesh.positions.push(Vec3::new(p.x, y, p.y));
                mesh.normals.push(normal);
                mesh.uvs.push(Vec2::new(uu, y));
            }
        }
        mesh.indices.extend([base, base + 2, base + 3, base, base + 3, base + 1]);
        u += len;
    }
    wind_to_normals(&mut mesh);
    mesh
}

fn triangulate(p: &[Vec2]) -> Vec<u32> {
    let cross = |o: Vec2, a: Vec2, b: Vec2| (a - o).perp_dot(b - o);
    let mut idx: Vec<u32> = (0..p.len() as u32).collect();
    let mut out = Vec::new();
    let mut guard = 0;
    while idx.len() > 3 && guard < 10 * p.len() * p.len() {
        guard += 1;
        let n = idx.len();
        let ear = (0..n).find(|&i| {
            let (a, b, c) = (p[idx[(i + n - 1) % n] as usize], p[idx[i] as usize], p[idx[(i + 1) % n] as usize]);
            if cross(a, b, c) <= 0.0 {
                return false;
            }
            idx.iter().all(|&j| {
                let q = p[j as usize];
                q == a || q == b || q == c || !(cross(a, b, q) >= 0.0 && cross(b, c, q) >= 0.0 && cross(c, a, q) >= 0.0)
            })
        });
        let Some(i) = ear else { break };
        out.extend([idx[(i + n - 1) % n], idx[i], idx[(i + 1) % n]]);
        idx.remove(i);
    }
    if idx.len() == 3 {
        out.extend([idx[0], idx[1], idx[2]]);
    }
    out
}

pub fn tube(path: &[Vec3], radius: f32, segments: u32, closed: bool) -> Mesh {
    let seg = segments.max(3);
    let mut pts = path.to_vec();
    if closed && pts.len() > 2 {
        pts.push(pts[0]);
    }
    let n = pts.len();
    if n < 2 {
        return Mesh::default();
    }
    let tangent = |i: usize| -> Vec3 {
        let (a, b) = (pts[i.saturating_sub(1)], pts[(i + 1).min(n - 1)]);
        (b - a).normalize_or(Vec3::Y)
    };
    let t0 = tangent(0);
    let mut normal = t0.any_orthonormal_vector();
    let (mut positions, mut normals, mut uvs) = (Vec::new(), Vec::new(), Vec::new());
    let mut along = 0.0;
    let mut prev_t = t0;
    for i in 0..n {
        let t = tangent(i);
        let axis = prev_t.cross(t);
        if axis.length_squared() > 1e-12 {
            let angle = prev_t.dot(t).clamp(-1.0, 1.0).acos();
            normal = glam::Quat::from_axis_angle(axis.normalize(), angle) * normal;
        }
        prev_t = t;
        let binormal = t.cross(normal);
        if i > 0 {
            along += pts[i].distance(pts[i - 1]);
        }
        for s in 0..=seg {
            let a = TAU * s as f32 / seg as f32;
            let d = normal * a.cos() + binormal * a.sin();
            positions.push(pts[i] + d * radius);
            normals.push(d);
            uvs.push(Vec2::new(along, s as f32 / seg as f32 * TAU * radius));
        }
    }
    let mut mesh = Mesh { positions, normals, uvs, indices: grid_quads(seg, n as u32 - 1), ..Default::default() };
    for t in mesh.indices.as_chunks_mut::<3>().0 {
        let [p0, p1, p2] = t.map(|i| mesh.positions[i as usize]);
        if (p1 - p0).cross(p2 - p0).dot(mesh.normals[t[0] as usize]) < 0.0 {
            t.swap(1, 2);
        }
    }
    mesh
}

pub fn heightfield(size: Vec2, cells: [u32; 2], height: impl Fn(f32, f32) -> f32) -> Mesh {
    let [nx, nz] = [cells[0].max(1), cells[1].max(1)];
    let mut positions = Vec::new();
    let mut uvs = Vec::new();
    for j in 0..=nz {
        for i in 0..=nx {
            let x = (i as f32 / nx as f32 - 0.5) * size.x;
            let z = (j as f32 / nz as f32 - 0.5) * size.y;
            positions.push(Vec3::new(x, height(x, z), z));
            uvs.push(Vec2::new(x, z));
        }
    }
    Mesh::new(positions, grid_quads(nx, nz)).with_uvs(uvs)
}

pub fn circle(radius: f32, segments: u32) -> Vec<Vec2> {
    (0..segments.max(3)).map(|k| Vec2::from_angle(TAU * k as f32 / segments.max(3) as f32) * radius).collect()
}

pub fn rounded_rect(size: Vec2, radius: f32, corner_segments: u32) -> Vec<Vec2> {
    let h = size * 0.5;
    let r = radius.clamp(0.0, h.min_element());
    let c = h - Vec2::splat(r);
    let mut out = Vec::new();
    for (k, center) in [Vec2::new(c.x, c.y), Vec2::new(-c.x, c.y), Vec2::new(-c.x, -c.y), Vec2::new(c.x, -c.y)].into_iter().enumerate() {
        for s in 0..=corner_segments.max(1) {
            let a = PI * 0.5 * (k as f32 + s as f32 / corner_segments.max(1) as f32);
            out.push(center + Vec2::from_angle(a) * r);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn check(mesh: &Mesh) {
        assert!(!mesh.indices.is_empty());
        assert_eq!(mesh.normals.len(), mesh.positions.len());
        assert_eq!(mesh.uvs.len(), mesh.positions.len());
        for t in mesh.indices.as_chunks::<3>().0 {
            let [a, b, c] = t.map(|i| mesh.positions[i as usize]);
            let face = (b - a).cross(c - a);
            if face.length() < 1e-9 {
                continue;
            }
            let n: Vec3 = t.iter().map(|&i| mesh.normals[i as usize]).sum();
            assert!(face.dot(n) > 0.0, "triangle faces away from its normals");
        }
        let mut scene = rrender::Scene::new();
        scene.add_mesh(mesh.clone()).unwrap();
    }

    #[test]
    fn primitives_are_consistent() {
        let b = rounded_box(Vec3::new(1.0, 0.5, 0.2), 0.05, 4);
        check(&b);
        let bounds = b.bounds();
        assert!((bounds.max - Vec3::new(0.5, 0.25, 0.1)).abs().max_element() < 1e-5, "{bounds:?}");
        check(&lathe(&[Vec2::new(0.0, 0.0), Vec2::new(0.3, 0.0), Vec2::new(0.35, 0.5), Vec2::new(0.0, 0.6)], 32));
        check(&extrude(&[Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0), Vec2::new(1.0, 1.0), Vec2::new(0.5, 0.4), Vec2::new(0.0, 1.0)], 0.2));
        check(&extrude(&rounded_rect(Vec2::new(1.0, 0.6), 0.1, 6), 0.05));
        check(&tube(&[Vec3::ZERO, Vec3::new(1.0, 0.0, 0.0), Vec3::new(1.0, 1.0, 0.5)], 0.05, 12, false));
        check(&heightfield(Vec2::splat(2.0), [16, 16], |x, z| 0.1 * (x * 3.0).sin() * z));
        let mut mb = MeshBuilder::new();
        mb.cuboid(Vec3::ZERO, Vec3::ONE).add(&Mesh::uv_sphere(0.5, 16, 8), Affine3A::from_scale(Vec3::new(-1.0, 1.0, 1.0)));
        check(&mb.build());
    }
}
