use std::collections::HashMap;
use std::f32::consts::{FRAC_PI_2, TAU};

use glam::{Affine3A, IVec3, Quat, Vec2, Vec3};
use rrender::Result;
use rrender::scene::{InstanceId, MaterialId, MeshId, Scene};
use rrender_model::Mesh;

use super::mesh::{MeshBuilder, box_surface, extrude, grid_quads, lathe, rounded_box, tube, wind_to_normals, world_box};
use super::noise::fbm2;
use super::place::at;

#[derive(Default)]
pub struct Kit {
    parts: Vec<(MaterialId, MeshBuilder)>,
}

impl Kit {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn of(&mut self, m: MaterialId) -> &mut MeshBuilder {
        let i = match self.parts.iter().position(|(k, _)| *k == m) {
            Some(i) => i,
            None => {
                self.parts.push((m, MeshBuilder::new()));
                self.parts.len() - 1
            }
        };
        &mut self.parts[i].1
    }

    pub fn add(&mut self, m: MaterialId, mesh: &Mesh, transform: Affine3A) {
        self.of(m).add(mesh, transform);
    }

    pub fn absorb(&mut self, other: Kit) {
        self.absorb_at(other, Affine3A::IDENTITY);
    }

    pub fn absorb_at(&mut self, other: Kit, transform: Affine3A) {
        for (m, builder) in other.parts {
            if !builder.is_empty() {
                self.add(m, &builder.build(), transform);
            }
        }
    }

    pub fn at(&mut self, pose: Affine3A) -> At<'_> {
        At { kit: self, pose }
    }

    pub fn build(self, scene: &mut Scene, name: &str) -> Result<usize> {
        Ok(self.instantiate(scene, Affine3A::IDENTITY, name)?.1)
    }

    pub fn instantiate(self, scene: &mut Scene, transform: Affine3A, name: &str) -> Result<(Vec<InstanceId>, usize)> {
        let (mut out, mut triangles) = (Vec::new(), 0);
        for (m, mesh) in self.meshes() {
            triangles += mesh.triangle_count();
            let id = scene.add_mesh(mesh)?;
            let i = scene.add_instance(id, m, transform);
            scene.instance_mut(i).name = name.into();
            out.push(i);
        }
        Ok((out, triangles))
    }

    pub fn meshes(self) -> impl Iterator<Item = (MaterialId, Mesh)> {
        self.parts.into_iter().filter(|(_, b)| !b.is_empty()).map(|(m, b)| (m, b.build()))
    }
}

pub struct At<'a> {
    pub kit: &'a mut Kit,
    pub pose: Affine3A,
}

impl At<'_> {
    pub fn then(&mut self, local: Affine3A) -> At<'_> {
        At { kit: self.kit, pose: self.pose * local }
    }

    pub fn mesh(&mut self, m: MaterialId, mesh: &Mesh, local: Affine3A) {
        self.kit.add(m, mesh, self.pose * local);
    }

    pub fn block(&mut self, m: MaterialId, min: Vec3, max: Vec3) {
        self.kit.add(m, &world_box(min.min(max), min.max(max)), self.pose);
    }

    pub fn rounded(&mut self, m: MaterialId, center: Vec3, size: Vec3, radius: f32) {
        self.kit.add(m, &rounded_box(size, radius.max(1e-4), 2), self.pose * at(center));
    }

    pub fn tube(&mut self, m: MaterialId, path: &[Vec3], radius: f32, segments: u32) {
        self.kit.add(m, &tube(path, radius, segments, false), self.pose);
    }

    pub fn lathe(&mut self, m: MaterialId, profile: &[Vec2], segments: u32, base: Vec3) {
        self.kit.add(m, &lathe(profile, segments), self.pose * at(base));
    }
}

pub fn weld_normals(mesh: &mut Mesh) {
    mesh.compute_normals();
    let key = |p: Vec3| (p * 2e4).round().as_ivec3();
    let mut acc: HashMap<IVec3, Vec3> = HashMap::new();
    for (p, n) in mesh.positions.iter().zip(&mesh.normals) {
        *acc.entry(key(*p)).or_default() += *n;
    }
    for (p, n) in mesh.positions.iter().zip(mesh.normals.iter_mut()) {
        *n = acc[&key(*p)].normalize_or(*n);
    }
}

pub fn soft_box(size: Vec3, radius: f32, seg: u32, mid: u32, deform: &dyn Fn(Vec3, Vec3) -> Vec3) -> Mesh {
    let h = size * 0.5;
    let r = radius.clamp(1e-4, h.min_element());
    let seg = seg.max(1);
    let axis = |half: f32| -> Vec<f32> {
        let inner = half - r;
        let mut v: Vec<f32> = (0..seg).map(|k| -half + r * k as f32 / seg as f32).collect();
        if inner > 1e-5 {
            v.extend((0..=mid.max(1)).map(|k| -inner + 2.0 * inner * k as f32 / mid.max(1) as f32));
        } else {
            v.push(0.0);
        }
        v.extend((1..=seg).map(|k| inner.max(0.0) + r * k as f32 / seg as f32));
        v
    };
    let samples = [axis(h.x), axis(h.y), axis(h.z)];
    let inner = (h - Vec3::splat(r)).max(Vec3::ZERO);
    let mut mesh = box_surface(h, r, inner, &samples, deform);
    weld_normals(&mut mesh);
    mesh
}

pub fn cushion(size: Vec3, seed: u32) -> Mesh {
    let h = size * 0.5;
    let bulge = |x: f32, hx: f32| (1.0 - (x / hx).powi(2)).max(0.0);
    soft_box(size, h.min_element() * 0.6, 3, 10, &|p, n| {
        let f = bulge(p.x, h.x) * bulge(p.z, h.z);
        let crease = fbm2(Vec2::new(p.x * 7.0, p.z * 7.0) + Vec2::splat(seed as f32 * 3.1), 3, seed) - 0.5;
        let mut q = p;
        q.y += p.y.signum() * h.y * 0.18 * f;
        q + n * 0.006 * crease
    })
}

pub fn grid_surface(nu: u32, nv: u32, f: impl Fn(f32, f32) -> Vec3) -> Mesh {
    let mut positions = Vec::new();
    let mut uvs = Vec::new();
    for j in 0..=nv {
        for i in 0..=nu {
            let (u, v) = (i as f32 / nu as f32, j as f32 / nv as f32);
            positions.push(f(u, v));
            uvs.push(Vec2::new(u, v));
        }
    }
    Mesh::new(positions, grid_quads(nu, nv)).with_uvs(uvs)
}

pub fn picture(size: Vec2) -> Mesh {
    let h = size * 0.5;
    Mesh {
        positions: vec![Vec3::new(-h.x, h.y, 0.0), Vec3::new(-h.x, -h.y, 0.0), Vec3::new(h.x, -h.y, 0.0), Vec3::new(h.x, h.y, 0.0)],
        normals: vec![Vec3::Z; 4],
        uvs: vec![Vec2::new(0.0, 0.0), Vec2::new(0.0, 1.0), Vec2::new(1.0, 1.0), Vec2::new(1.0, 0.0)],
        indices: vec![0, 1, 2, 0, 2, 3],
        ..Default::default()
    }
}

pub fn wire_panel(size: Vec2, cell: Vec2, wire: f32) -> Mesh {
    let h = size * 0.5;
    let n = (size / cell).round().max(Vec2::ONE);
    let mut b = MeshBuilder::new();
    for i in 0..=n.x as u32 {
        let x = -h.x + size.x * i as f32 / n.x;
        b.cuboid(Vec3::new(x - wire * 0.5, -h.y, 0.0), Vec3::new(x + wire * 0.5, h.y, wire));
    }
    for j in 0..=n.y as u32 {
        let y = -h.y + size.y * j as f32 / n.y;
        b.cuboid(Vec3::new(-h.x, y - wire * 0.5, -wire), Vec3::new(h.x, y + wire * 0.5, 0.0));
    }
    b.build()
}

pub fn disc(radius: f32, segments: u32) -> Mesh {
    let n = segments.max(3);
    let mut m = Mesh {
        positions: vec![Vec3::ZERO],
        normals: vec![Vec3::Z],
        uvs: vec![Vec2::splat(0.5)],
        indices: Vec::new(),
        ..Default::default()
    };
    for i in 0..n {
        let d = Vec2::from_angle(TAU * i as f32 / n as f32);
        m.positions.push((d * radius).extend(0.0));
        m.normals.push(Vec3::Z);
        m.uvs.push(Vec2::new(0.5 + 0.5 * d.x, 0.5 - 0.5 * d.y));
        m.indices.extend([0, 1 + i, 1 + (i + 1) % n]);
    }
    m
}

pub fn spline(pts: &[Vec3], steps: u32) -> Vec<Vec3> {
    if pts.len() < 3 {
        return pts.to_vec();
    }
    let mut out = Vec::new();
    for i in 0..pts.len() - 1 {
        let (p0, p1, p2, p3) = (pts[i.saturating_sub(1)], pts[i], pts[i + 1], pts[(i + 2).min(pts.len() - 1)]);
        for s in 0..steps {
            let t = s as f32 / steps as f32;
            let (t2, t3) = (t * t, t * t * t);
            out.push(0.5 * (2.0 * p1 + (p2 - p0) * t + (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * t2 + (3.0 * p1 - p0 - 3.0 * p2 + p3) * t3));
        }
    }
    out.push(*pts.last().unwrap());
    out
}

pub fn lathe_meters(profile: &[Vec2], segments: u32) -> Mesh {
    let mut m = lathe(profile, segments);
    let r = profile.iter().map(|p| p.x).fold(0.0f32, f32::max).max(1e-3);
    for uv in &mut m.uvs {
        uv.x *= TAU * r;
    }
    m
}

pub fn shell(profile: &[Vec2], wall: f32) -> Vec<Vec2> {
    let mut out = profile.to_vec();
    out.extend(profile.iter().rev().map(|p| Vec2::new((p.x - wall).max(0.0), p.y + if p.y <= profile[0].y { wall } else { 0.0 })));
    out
}

pub fn lumpy_sphere(radius: f32, amount: f32, seed: u32) -> Mesh {
    let mut m = Mesh::uv_sphere(radius, 14, 8);
    for p in &mut m.positions {
        let d = p.normalize_or(Vec3::Y);
        let n = fbm2(Vec2::new(d.x * 2.5 + d.y * 1.7, d.z * 2.5 - d.y * 1.3) + Vec2::splat(seed as f32 * 1.37), 3, seed);
        *p = d * radius * (1.0 + amount * (n - 0.5) * 2.0);
    }
    weld_normals(&mut m);
    m
}

pub fn tapered_tube(path: &[Vec3], r0: f32, r1: f32, segments: u32) -> Mesh {
    let mut mesh = tube(path, 1.0, segments, false);
    let ring = segments.max(3) as usize + 1;
    for (i, &c) in path.iter().enumerate() {
        let r = r0 + (r1 - r0) * i as f32 / (path.len() - 1).max(1) as f32;
        for p in &mut mesh.positions[i * ring..(i + 1) * ring] {
            *p = c + (*p - c) * r;
        }
    }
    mesh
}

pub fn sweep(path: &[Vec3], section: &[Vec2], scale: impl Fn(f32) -> Vec2, up: Vec3, caps: bool) -> Mesh {
    let n = path.len();
    let m = section.len();
    let mut mesh = Mesh::default();
    if n < 2 || m < 3 {
        return mesh;
    }
    let mut arc = vec![0.0f32];
    for w in path.windows(2) {
        arc.push(arc.last().unwrap() + w[0].distance(w[1]));
    }
    let total = arc[n - 1].max(1e-9);
    let mut perim = vec![0.0f32];
    for k in 0..m {
        perim.push(perim[k] + section[k].distance(section[(k + 1) % m]));
    }
    let area: f32 = (0..m).map(|k| section[k].perp_dot(section[(k + 1) % m])).sum();
    let sign = if area >= 0.0 { 1.0 } else { -1.0 };
    let n2: Vec<Vec2> = (0..m)
        .map(|k| {
            let d = section[(k + 1) % m] - section[(k + m - 1) % m];
            Vec2::new(d.y, -d.x).normalize_or(Vec2::X) * sign
        })
        .collect();
    let tangent = |i: usize| (path[(i + 1).min(n - 1)] - path[i.saturating_sub(1)]).normalize_or(Vec3::Y);
    let t0 = tangent(0);
    let mut normal = (up - t0 * t0.dot(up)).normalize_or(t0.any_orthonormal_vector());
    let mut prev = t0;
    let mut frames = Vec::with_capacity(n);
    for i in 0..n {
        let t = tangent(i);
        let axis = prev.cross(t);
        if axis.length_squared() > 1e-12 {
            normal = Quat::from_axis_angle(axis.normalize(), prev.dot(t).clamp(-1.0, 1.0).acos()) * normal;
        }
        normal = (normal - t * t.dot(normal)).normalize_or(t.any_orthonormal_vector());
        prev = t;
        let b = t.cross(normal);
        let sc = scale(arc[i] / total).max(Vec2::splat(1e-5));
        for k in 0..=m {
            let c = section[k % m];
            let nn = n2[k % m];
            mesh.positions.push(path[i] + normal * c.x * sc.x + b * c.y * sc.y);
            mesh.normals.push((normal * nn.x / sc.x + b * nn.y / sc.y).normalize_or(normal));
            mesh.uvs.push(Vec2::new(arc[i], perim[k]));
        }
        frames.push((t, normal, b, sc));
    }
    mesh.indices = grid_quads(m as u32, n as u32 - 1);
    if caps {
        for (i, s) in [(0usize, -1.0f32), (n - 1, 1.0)] {
            let (t, nrm, b, sc) = frames[i];
            let center = mesh.positions.len() as u32;
            mesh.positions.push(path[i]);
            mesh.normals.push(t * s);
            mesh.uvs.push(Vec2::ZERO);
            for c in section {
                mesh.positions.push(path[i] + nrm * c.x * sc.x + b * c.y * sc.y);
                mesh.normals.push(t * s);
                mesh.uvs.push(*c);
            }
            for k in 0..m as u32 {
                mesh.indices.extend([center, center + 1 + k, center + 1 + (k + 1) % m as u32]);
            }
        }
    }
    wind_to_normals(&mut mesh);
    mesh
}

pub fn edge_profile(zb: f32, depth: f32, y0: f32, y1: f32, rt: f32, rb: f32) -> Vec<Vec2> {
    let mut p = vec![Vec2::new(zb, y1)];
    let arc = |p: &mut Vec<Vec2>, c: Vec2, r: f32, a0: f32, a1: f32| {
        let n = if r > 0.003 { 6 } else { 2 };
        for k in 0..=n {
            let a = a0 + (a1 - a0) * k as f32 / n as f32;
            p.push(c + Vec2::new(a.cos(), a.sin()) * r);
        }
    };
    arc(&mut p, Vec2::new(depth - rt, y1 - rt), rt, FRAC_PI_2, 0.0);
    arc(&mut p, Vec2::new(depth - rb, y0 + rb), rb, 0.0, -FRAC_PI_2);
    p.push(Vec2::new(zb, y0));
    p
}

pub fn sweep_x(profile: &[Vec2], x0: f32, x1: f32) -> Mesh {
    let n = profile.len();
    let area: f32 = (0..n).map(|i| profile[i].perp_dot(profile[(i + 1) % n])).sum();
    let sign = if area < 0.0 { 1.0 } else { -1.0 };
    let normal = |i: usize| {
        let d = profile[(i + 1) % n] - profile[i];
        Vec2::new(-d.y, d.x).normalize_or(Vec2::X) * sign
    };
    let smooth = |own: Vec2, other: Vec2| if own.dot(other) > 0.82 { (own + other).normalize() } else { own };
    let mut mesh = Mesh::default();
    let mut s = 0.0;
    let v0 = -profile[0].x;
    for i in 0..n {
        let (a, b) = (profile[i], profile[(i + 1) % n]);
        let ni = normal(i);
        let (na, nb) = (smooth(ni, normal((i + n - 1) % n)), smooth(ni, normal((i + 1) % n)));
        let len = a.distance(b);
        let base = mesh.positions.len() as u32;
        for (p, nn, s) in [(a, na, s), (b, nb, s + len)] {
            for x in [x0, x1] {
                mesh.positions.push(Vec3::new(x, p.y, p.x));
                mesh.normals.push(Vec3::new(0.0, nn.y, nn.x));
                mesh.uvs.push(Vec2::new(x, v0 - s));
            }
        }
        mesh.indices.extend([base, base + 2, base + 3, base, base + 3, base + 1]);
        s += len;
    }
    let c = profile.iter().sum::<Vec2>() / n as f32;
    for (x, nx) in [(x0, -1.0f32), (x1, 1.0)] {
        let base = mesh.positions.len() as u32;
        for p in std::iter::once(c).chain(profile.iter().copied()) {
            mesh.positions.push(Vec3::new(x, p.y, p.x));
            mesh.normals.push(Vec3::X * nx);
            mesh.uvs.push(Vec2::new(-p.x * nx, -p.y));
        }
        for i in 0..n as u32 {
            mesh.indices.extend([base, base + 1 + i, base + 1 + (i + 1) % n as u32]);
        }
    }
    wind_to_normals(&mut mesh);
    mesh
}

pub fn prism_x(zy: &[Vec2], x0: f32, x1: f32) -> Mesh {
    let mut m = extrude(zy, x1 - x0);
    let t = Affine3A::from_cols(Vec3::Z.into(), Vec3::X.into(), Vec3::Y.into(), Vec3::new(x0, 0.0, 0.0).into());
    for p in &mut m.positions {
        *p = t.transform_point3(*p);
    }
    for n in &mut m.normals {
        *n = t.transform_vector3(*n);
    }
    m
}

pub fn put(scene: &mut Scene, mesh: MeshId, m: MaterialId, transform: Affine3A, name: impl Into<String>, semantic: u32) -> InstanceId {
    let id = scene.add_instance(mesh, m, transform);
    let inst = scene.instance_mut(id);
    inst.name = name.into();
    inst.semantic = semantic;
    id
}

#[allow(clippy::too_many_arguments)]
pub fn band(r: &dyn Fn(f32) -> f32, y0: f32, y1: f32, a0: f32, a1: f32, rows: u32, cols: u32, inward: bool) -> Mesh {
    let mut positions = Vec::new();
    let mut uvs = Vec::new();
    for j in 0..=rows {
        let v = j as f32 / rows as f32;
        let y = y1 + (y0 - y1) * v;
        for i in 0..=cols {
            let u = i as f32 / cols as f32;
            let a = a0 + (a1 - a0) * u;
            let rr = r(y);
            positions.push(Vec3::new(rr * a.cos(), y, -rr * a.sin()));
            uvs.push(Vec2::new(u, v));
        }
    }
    let w = cols + 1;
    let mut indices = Vec::new();
    for j in 0..rows {
        for i in 0..cols {
            let (a, b, c, d) = ((j + 1) * w + i, (j + 1) * w + i + 1, j * w + i, j * w + i + 1);
            if inward {
                indices.extend([a, d, b, a, c, d]);
            } else {
                indices.extend([a, b, d, a, d, c]);
            }
        }
    }
    Mesh::new(positions, indices).with_uvs(uvs)
}
