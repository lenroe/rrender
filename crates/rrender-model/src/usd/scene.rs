use std::collections::{HashMap, HashSet};
use std::path::{Path, PathBuf};
use std::sync::Arc;

use glam::{Affine3A, Mat4, Quat, Vec2, Vec3};

use super::Value;
use super::stage::{Location, Prim, Stage, Track, TrackKey};
use crate::import::{Camera, Light, LightKind};
use crate::{AlphaMode, Error, Material, Mesh, Model, Piece, Result, Texture, TextureId};

const MAX_PRIM_DEPTH: usize = 1024;
const MAX_PRIMS: usize = 4_000_000;

pub struct UsdScene {
    pub model: Model,
    pub names: Vec<String>,
    pub cameras: Vec<NamedCamera>,
    pub lights: Vec<Light>,
    pub dome: Option<Dome>,
    pub animation: Animation,
    pub warnings: Vec<String>,
}

#[derive(Clone, Debug)]
pub struct NamedCamera {
    pub name: String,
    pub camera: Camera,
}

#[derive(Clone, Debug)]
pub struct Dome {
    pub texture: Option<PathBuf>,
    pub color: Vec3,
    pub intensity: f32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Interpolation {
    Constant,
    Uniform,
    Vertex,
    FaceVarying,
}

#[derive(Clone, Debug)]
struct Primvar {
    values: Arc<Track>,
    indices: Option<Arc<Track>>,
    interpolation: Interpolation,
}

#[derive(Clone, Debug)]
enum Geometry {
    Mesh {
        counts: Arc<Track>,
        indices: Arc<Track>,
        points: Arc<Track>,
        normals: Option<Primvar>,
        st: Option<Primvar>,
        colors: Option<Primvar>,
        left_handed: bool,
    },
    Sphere {
        radius: Arc<Track>,
    },
    Cube {
        size: Arc<Track>,
    },
    Cylinder {
        radius: Arc<Track>,
        height: Arc<Track>,
        axis: usize,
    },
    Capsule {
        radius: Arc<Track>,
        height: Arc<Track>,
        axis: usize,
    },
    Cone {
        radius: Arc<Track>,
        height: Arc<Track>,
        axis: usize,
    },
    Plane {
        width: Arc<Track>,
        length: Arc<Track>,
        axis: usize,
    },
}

impl Geometry {
    fn tracks(&self) -> Vec<&Arc<Track>> {
        match self {
            Geometry::Mesh { counts, indices, points, normals, st, colors, .. } => {
                let mut v = vec![counts, indices, points];
                for p in [normals, st, colors].into_iter().flatten() {
                    v.push(&p.values);
                    v.extend(p.indices.iter());
                }
                v
            }
            Geometry::Sphere { radius } => vec![radius],
            Geometry::Cube { size } => vec![size],
            Geometry::Cylinder { radius, height, .. }
            | Geometry::Capsule { radius, height, .. }
            | Geometry::Cone { radius, height, .. } => vec![radius, height],
            Geometry::Plane { width, length, .. } => vec![width, length],
        }
    }

    fn is_varying(&self) -> bool {
        self.tracks().iter().any(|t| t.is_varying())
    }

    fn build(&self, time: f64) -> Mesh {
        let float = |t: &Arc<Track>, fallback: f64| t.at(time).and_then(|v| v.as_f64()).unwrap_or(fallback) as f32;
        match self {
            Geometry::Mesh { counts, indices, points, normals, st, colors, left_handed } => {
                polygon_mesh(time, counts, indices, points, normals.as_ref(), st.as_ref(), colors.as_ref(), *left_handed)
            }
            Geometry::Sphere { radius } => Mesh::uv_sphere(float(radius, 1.0), 32, 16),
            Geometry::Cube { size } => Mesh::cuboid(Vec3::splat(float(size, 2.0))),
            Geometry::Cylinder { radius, height, axis } => along(Mesh::cylinder(float(radius, 1.0), float(height, 2.0), 32), *axis),
            Geometry::Capsule { radius, height, axis } => along(capsule(float(radius, 0.5), float(height, 1.0), 32, 8), *axis),
            Geometry::Cone { radius, height, axis } => along(cone(float(radius, 1.0), float(height, 2.0), 32), *axis),
            Geometry::Plane { width, length, axis } => {
                let (w, l) = (float(width, 2.0), float(length, 2.0));
                let mut m = Mesh::plane(1.0, 1.0).transformed(Affine3A::from_scale(Vec3::new(w, 1.0, l)));
                m = match axis {
                    0 => m.transformed(Affine3A::from_rotation_z(-std::f32::consts::FRAC_PI_2)),
                    2 => m.transformed(Affine3A::from_rotation_x(std::f32::consts::FRAC_PI_2)),
                    _ => m,
                };
                m
            }
        }
    }
}

fn along(mesh: Mesh, axis: usize) -> Mesh {
    match axis {
        0 => mesh.transformed(Affine3A::from_rotation_z(-std::f32::consts::FRAC_PI_2)),
        2 => mesh.transformed(Affine3A::from_rotation_x(std::f32::consts::FRAC_PI_2)),
        _ => mesh,
    }
}

fn capsule(radius: f32, height: f32, segments: u32, rings: u32) -> Mesh {
    let mut positions = Vec::new();
    let mut normals = Vec::new();
    let half = 0.5 * height;
    let rows = 2 * rings + 2;
    for row in 0..rows {
        let (phi, offset) = if row <= rings {
            (std::f32::consts::FRAC_PI_2 * (1.0 - row as f32 / rings as f32), half)
        } else {
            (-std::f32::consts::FRAC_PI_2 * ((row - rings - 1) as f32 / rings as f32), -half)
        };
        for s in 0..=segments {
            let theta = std::f32::consts::TAU * s as f32 / segments as f32;
            let n = Vec3::new(phi.cos() * theta.cos(), phi.sin(), phi.cos() * theta.sin());
            normals.push(n);
            positions.push(n * radius + Vec3::Y * offset);
        }
    }
    let mut indices = Vec::new();
    let w = segments + 1;
    for row in 0..rows - 1 {
        for s in 0..segments {
            let (a, b) = (row * w + s, (row + 1) * w + s);
            indices.extend([a, a + 1, b, a + 1, b + 1, b]);
        }
    }
    Mesh::new(positions, indices).with_normals(normals)
}

fn cone(radius: f32, height: f32, segments: u32) -> Mesh {
    let half = 0.5 * height;
    let slope = radius / height;
    let mut positions = Vec::new();
    let mut normals = Vec::new();
    let mut indices = Vec::new();
    for s in 0..=segments {
        let theta = std::f32::consts::TAU * s as f32 / segments as f32;
        let (c, sn) = (theta.cos(), theta.sin());
        let n = Vec3::new(c, slope, sn).normalize();
        positions.extend([Vec3::new(radius * c, -half, radius * sn), Vec3::new(0.0, half, 0.0)]);
        normals.extend([n, n]);
    }
    for s in 0..segments {
        let (a, b) = (2 * s, 2 * s + 2);
        indices.extend([a, a + 1, b]);
    }
    let base = positions.len() as u32;
    positions.push(Vec3::new(0.0, -half, 0.0));
    normals.push(Vec3::NEG_Y);
    for s in 0..=segments {
        let theta = std::f32::consts::TAU * s as f32 / segments as f32;
        positions.push(Vec3::new(radius * theta.cos(), -half, radius * theta.sin()));
        normals.push(Vec3::NEG_Y);
    }
    for s in 0..segments {
        indices.extend([base, base + 1 + s, base + 2 + s]);
    }
    Mesh::new(positions, indices).with_normals(normals)
}

fn vec3s(value: Option<Value>) -> Vec<Vec3> {
    match value {
        Some(Value::Vectors { width: 3, data }) => data.as_chunks::<3>().0.iter().map(|c| Vec3::from_array(*c)).collect(),
        Some(Value::Vectors { width: 4, data }) => data.as_chunks::<4>().0.iter().map(|c| Vec3::new(c[0], c[1], c[2])).collect(),
        Some(Value::Vector(v)) if v.len() >= 3 => vec![Vec3::new(v[0] as f32, v[1] as f32, v[2] as f32)],
        _ => Vec::new(),
    }
}

fn vec2s(value: Option<Value>) -> Vec<Vec2> {
    match value {
        Some(Value::Vectors { width, data }) if width >= 2 => data.chunks_exact(width).map(|c| Vec2::new(c[0], c[1])).collect(),
        _ => Vec::new(),
    }
}

fn ints(value: Option<Value>) -> Vec<i64> {
    match value {
        Some(Value::Ints(v)) => v,
        _ => Vec::new(),
    }
}

fn floats(value: Option<Value>) -> Vec<f32> {
    match value {
        Some(Value::Floats(v)) => v,
        Some(Value::Floats64(v)) => v.into_iter().map(|x| x as f32).collect(),
        Some(Value::Float(x)) => vec![x as f32],
        _ => Vec::new(),
    }
}

fn per_corner<T>(e: &Option<Expanded<T>>) -> bool {
    e.as_ref().is_some_and(|e| matches!(e.interpolation, Interpolation::FaceVarying | Interpolation::Uniform))
}

fn pick<T: Copy>(e: &Expanded<T>, face: usize, corner: usize, point: usize) -> Option<T> {
    match e.interpolation {
        Interpolation::Constant => e.values.first().copied(),
        Interpolation::Uniform => e.values.get(face).copied(),
        Interpolation::Vertex => e.values.get(point).copied(),
        Interpolation::FaceVarying => e.values.get(corner).copied(),
    }
}

struct Expanded<T> {
    values: Vec<T>,
    interpolation: Interpolation,
}

fn expand<T: Copy>(values: Vec<T>, indices: Vec<i64>, interpolation: Interpolation) -> Expanded<T> {
    let values = if indices.is_empty() {
        values
    } else {
        indices.iter().filter_map(|&i| usize::try_from(i).ok().and_then(|i| values.get(i).copied())).collect()
    };
    Expanded { values, interpolation }
}

#[allow(clippy::too_many_arguments)]
fn polygon_mesh(
    time: f64,
    counts: &Track,
    indices: &Track,
    points: &Track,
    normals: Option<&Primvar>,
    st: Option<&Primvar>,
    colors: Option<&Primvar>,
    left_handed: bool,
) -> Mesh {
    let counts = ints(counts.at(time));
    let face_indices = ints(indices.at(time));
    let points = vec3s(points.at(time));
    let read = |p: Option<&Primvar>| {
        p.map(|p| (p.values.at(time), p.indices.as_ref().map(|i| ints(i.at(time))).unwrap_or_default(), p.interpolation))
    };
    let normals = read(normals).map(|(v, i, interp)| expand(vec3s(v), i, interp));
    let st = read(st).map(|(v, i, interp)| expand(vec2s(v), i, interp));
    let colors = read(colors).map(|(v, i, interp)| expand(vec3s(v), i, interp));

    let corners = counts.iter().try_fold(0usize, |sum, &c| sum.checked_add(usize::try_from(c.max(0)).ok()?));
    let Some(corners) = corners.filter(|&c| c <= face_indices.len()) else { return Mesh::default() };
    if face_indices.iter().any(|&i| i < 0 || i as usize >= points.len()) {
        return Mesh::default();
    }
    let split = per_corner(&normals) || per_corner(&st) || per_corner(&colors);

    let mut mesh = Mesh::default();
    let mut triangles: Vec<u32> = Vec::new();
    let mut corner = 0usize;
    let mut corner_vertex: Vec<u32> = Vec::with_capacity(corners);
    if !split {
        mesh.positions = points.clone();
    }
    for (face, &count) in counts.iter().enumerate() {
        let count = count.max(0) as usize;
        let first = corner_vertex.len();
        for k in 0..count {
            let point = face_indices[corner + k] as usize;
            let vertex = if split {
                let c = corner + k;
                mesh.positions.push(points[point]);
                if let Some(n) = &normals {
                    mesh.normals.push(pick(n, face, c, point).unwrap_or(Vec3::Y));
                }
                if let Some(t) = &st {
                    mesh.uvs.push(pick(t, face, c, point).unwrap_or(Vec2::ZERO));
                }
                if let Some(col) = &colors {
                    mesh.colors.push(pick(col, face, c, point).unwrap_or(Vec3::ONE).extend(1.0));
                }
                (mesh.positions.len() - 1) as u32
            } else {
                point as u32
            };
            corner_vertex.push(vertex);
        }
        for k in 1..count.saturating_sub(1) {
            let (a, b, c) = (corner_vertex[first], corner_vertex[first + k], corner_vertex[first + k + 1]);
            if left_handed {
                triangles.extend([a, c, b]);
            } else {
                triangles.extend([a, b, c]);
            }
        }
        corner += count;
    }
    if !split {
        let n = points.len();
        if let Some(e) = &normals {
            mesh.normals = (0..n).map(|p| pick(e, 0, 0, p).unwrap_or(Vec3::Y)).collect();
        }
        if let Some(e) = &st {
            mesh.uvs = (0..n).map(|p| pick(e, 0, 0, p).unwrap_or(Vec2::ZERO)).collect();
        }
        if let Some(e) = &colors {
            mesh.colors = (0..n).map(|p| pick(e, 0, 0, p).unwrap_or(Vec3::ONE).extend(1.0)).collect();
        }
    }
    mesh.indices = triangles;
    if mesh.normals.len() != mesh.positions.len() || mesh.normals.iter().any(|n| !n.is_finite() || n.length_squared() < 1e-12) {
        mesh.normals.clear();
        mesh.compute_normals();
    } else {
        for n in &mut mesh.normals {
            *n = n.normalize();
        }
    }
    mesh
}

#[derive(Clone, Copy, Debug)]
enum OpKind {
    Translate,
    Scale,
    Rotate(usize),
    RotateEuler([usize; 3]),
    Orient,
    Transform,
}

#[derive(Clone, Debug)]
struct Op {
    kind: OpKind,
    inverse: bool,
    track: Arc<Track>,
}

#[derive(Clone, Debug)]
struct Node {
    parent: Option<usize>,
    reset: bool,
    ops: Vec<Op>,
    visibility: Option<Arc<Track>>,
}

#[derive(Clone, Debug)]
struct Instancer {
    node: usize,
    positions: Option<Arc<Track>>,
    orientations: Option<Arc<Track>>,
    scales: Option<Arc<Track>>,
    proto_indices: Option<Arc<Track>>,
    ids: Option<Arc<Track>>,
    invisible_ids: Option<Arc<Track>>,
}

#[derive(Clone, Copy, Debug)]
enum Placement {
    Node { node: usize, local: Affine3A },
    Instance { instancer: usize, index: usize, prototype: usize, local: Affine3A },
}

#[derive(Clone, Debug)]
struct MeshSlot {
    geometry: Geometry,
    pieces: Vec<usize>,
}

pub struct Animation {
    pub start: f64,
    pub end: f64,
    pub time_codes_per_second: f64,
    root: Affine3A,
    nodes: Vec<Node>,
    instancers: Vec<Instancer>,
    placements: Vec<Placement>,
    meshes: Vec<MeshSlot>,
    cameras: Vec<usize>,
    varying: bool,
}

pub struct Pose {
    pub transforms: Vec<Affine3A>,
    pub visible: Vec<bool>,
    pub meshes: Vec<(Vec<usize>, Mesh)>,
    pub cameras: Vec<Affine3A>,
}

struct Evaluated {
    world: Vec<Affine3A>,
    visible: Vec<bool>,
}

struct Instances {
    transforms: Vec<Affine3A>,
    prototypes: Vec<i64>,
    hidden: Vec<bool>,
}

impl Animation {
    pub fn is_animated(&self) -> bool {
        self.varying && self.end > self.start
    }

    pub fn frames(&self) -> impl Iterator<Item = f64> + '_ {
        let n = (self.end - self.start).max(0.0).round() as usize;
        (0..=n).map(move |k| self.start + k as f64)
    }

    pub fn seconds(&self, time: f64) -> f64 {
        (time - self.start) / self.time_codes_per_second
    }

    pub fn has_deforming_meshes(&self) -> bool {
        self.meshes.iter().any(|m| m.geometry.is_varying())
    }

    fn evaluate_nodes(&self, time: f64) -> Evaluated {
        let mut world = Vec::with_capacity(self.nodes.len());
        let mut visible = Vec::with_capacity(self.nodes.len());
        for node in &self.nodes {
            let local = local_transform(&node.ops, time);
            let (parent_world, parent_visible) = match node.parent {
                Some(p) => (world[p], visible[p]),
                None => (Affine3A::IDENTITY, true),
            };
            let own = node.visibility.as_ref().and_then(|v| v.at(time)).is_none_or(|v| v.as_str() != Some("invisible"));
            world.push(if node.reset { local } else { parent_world * local });
            visible.push(parent_visible && own);
        }
        Evaluated { world, visible }
    }

    fn evaluate_instances(&self, instancer: &Instancer, time: f64) -> Instances {
        let positions = vec3s(instancer.positions.as_ref().and_then(|t| t.at(time)));
        let n = positions.len();
        let orientations: Vec<Quat> = match instancer.orientations.as_ref().and_then(|t| t.at(time)) {
            Some(Value::Quats(q)) => q.iter().map(|q| Quat::from_array(*q).normalize()).collect(),
            _ => Vec::new(),
        };
        let scales = vec3s(instancer.scales.as_ref().and_then(|t| t.at(time)));
        let prototypes = ints(instancer.proto_indices.as_ref().and_then(|t| t.at(time)));
        let ids = ints(instancer.ids.as_ref().and_then(|t| t.at(time)));
        let invisible = ints(instancer.invisible_ids.as_ref().and_then(|t| t.at(time)));
        let transforms = (0..n)
            .map(|i| {
                let rotation = orientations.get(i).copied().filter(|q| q.is_finite()).unwrap_or(Quat::IDENTITY);
                let scale = scales.get(i).copied().unwrap_or(Vec3::ONE);
                Affine3A::from_scale_rotation_translation(scale, rotation, positions[i])
            })
            .collect();
        let hidden = (0..n)
            .map(|i| {
                let id = ids.get(i).copied().unwrap_or(i as i64);
                !invisible.is_empty() && invisible.contains(&id)
            })
            .collect();
        Instances { transforms, prototypes, hidden }
    }

    pub fn pose(&self, time: f64, with_meshes: bool) -> Pose {
        let nodes = self.evaluate_nodes(time);
        let instances: Vec<Instances> = self.instancers.iter().map(|i| self.evaluate_instances(i, time)).collect();
        let mut transforms = Vec::with_capacity(self.placements.len());
        let mut visible = Vec::with_capacity(self.placements.len());
        for placement in &self.placements {
            let (t, v) = match *placement {
                Placement::Node { node, local } => (nodes.world[node] * local, nodes.visible[node]),
                Placement::Instance { instancer, index, prototype, local } => {
                    let inst = &self.instancers[instancer];
                    let found = &instances[instancer];
                    match found.transforms.get(index) {
                        Some(t) => {
                            let proto = found.prototypes.get(index).copied().unwrap_or(0);
                            let shown = proto == prototype as i64 && !found.hidden[index];
                            (nodes.world[inst.node] * *t * local, nodes.visible[inst.node] && shown)
                        }
                        None => (Affine3A::IDENTITY, false),
                    }
                }
            };
            transforms.push(self.root * t);
            visible.push(v);
        }
        let meshes = if with_meshes {
            self.meshes.iter().filter(|m| m.geometry.is_varying()).map(|m| (m.pieces.clone(), m.geometry.build(time))).collect()
        } else {
            Vec::new()
        };
        let cameras = self.cameras.iter().map(|&n| unscaled(self.root * nodes.world[n])).collect();
        Pose { transforms, visible, meshes, cameras }
    }
}

impl Animation {
    pub fn camera_poses(&self, time: f64) -> Vec<Affine3A> {
        if self.cameras.is_empty() {
            return Vec::new();
        }
        let nodes = self.evaluate_nodes(time);
        self.cameras.iter().map(|&n| unscaled(self.root * nodes.world[n])).collect()
    }
}

fn unscaled(t: Affine3A) -> Affine3A {
    let (_, r, p) = t.to_scale_rotation_translation();
    Affine3A::from_rotation_translation(r, p)
}

fn local_transform(ops: &[Op], time: f64) -> Affine3A {
    let mut m = Affine3A::IDENTITY;
    for op in ops {
        let Some(value) = op.track.at(time) else { continue };
        let t = op_transform(op.kind, &value);
        m *= if op.inverse { t.inverse() } else { t };
    }
    m
}

fn op_transform(kind: OpKind, value: &Value) -> Affine3A {
    let v3 = |v: &Value| match v {
        Value::Vector(x) if x.len() >= 3 => Vec3::new(x[0] as f32, x[1] as f32, x[2] as f32),
        Value::Float(x) => Vec3::splat(*x as f32),
        _ => Vec3::ZERO,
    };
    let axis = [Vec3::X, Vec3::Y, Vec3::Z];
    match kind {
        OpKind::Translate => Affine3A::from_translation(v3(value)),
        OpKind::Scale => {
            let s = match value {
                Value::Vector(_) => v3(value),
                Value::Float(x) => Vec3::splat(*x as f32),
                _ => Vec3::ONE,
            };
            Affine3A::from_scale(s)
        }
        OpKind::Rotate(a) => Affine3A::from_axis_angle(axis[a], value.as_f64().unwrap_or(0.0).to_radians() as f32),
        OpKind::RotateEuler(order) => {
            let angles = v3(value);
            let mut m = Affine3A::IDENTITY;
            for &a in order.iter().rev() {
                m *= Affine3A::from_axis_angle(axis[a], angles[a].to_radians());
            }
            m
        }
        OpKind::Orient => match value {
            Value::Quat(q) => Affine3A::from_quat(Quat::from_xyzw(q[0] as f32, q[1] as f32, q[2] as f32, q[3] as f32).normalize()),
            _ => Affine3A::IDENTITY,
        },
        OpKind::Transform => match value {
            Value::Matrix(m) if m.len() == 16 => {
                let a: [f32; 16] = std::array::from_fn(|i| m[i] as f32);
                Affine3A::from_mat4(Mat4::from_cols_array(&a))
            }
            _ => Affine3A::IDENTITY,
        },
    }
}

fn op_kind(name: &str) -> Option<OpKind> {
    let base = name.strip_prefix("xformOp:")?;
    let kind = base.split(':').next()?;
    let index = |c: char| "XYZ".find(c);
    Some(match kind {
        "translate" => OpKind::Translate,
        "scale" => OpKind::Scale,
        "orient" => OpKind::Orient,
        "transform" => OpKind::Transform,
        "rotateX" => OpKind::Rotate(0),
        "rotateY" => OpKind::Rotate(1),
        "rotateZ" => OpKind::Rotate(2),
        r if r.len() == 9 && r.starts_with("rotate") => {
            let c: Vec<usize> = r[6..].chars().filter_map(index).collect();
            OpKind::RotateEuler([*c.first()?, *c.get(1)?, *c.get(2)?])
        }
        _ => return None,
    })
}

const GPRIMS: [&str; 7] = ["Mesh", "Sphere", "Cube", "Cylinder", "Capsule", "Cone", "Plane"];
const LIGHTS: [&str; 6] = ["DistantLight", "SphereLight", "DiskLight", "RectLight", "CylinderLight", "DomeLight"];

struct Builder {
    stage: Stage,
    root: Affine3A,
    tracks: HashMap<TrackKey, Arc<Track>>,
    nodes: Vec<Node>,
    instancers: Vec<Instancer>,
    placements: Vec<Placement>,
    meshes: Vec<MeshSlot>,
    mesh_arcs: Vec<Arc<Mesh>>,
    mesh_keys: HashMap<Vec<u64>, usize>,
    model: Model,
    names: Vec<String>,
    materials: HashMap<String, usize>,
    textures: HashMap<String, Option<TextureId>>,
    packed_textures: HashMap<String, Option<Packed>>,
    cameras: Vec<NamedCamera>,
    camera_nodes: Vec<usize>,
    lights: Vec<Light>,
    dome: Option<Dome>,
    times: Vec<f64>,
    warnings: Vec<String>,
    visited: usize,
    max_prims: usize,
}

struct Visit {
    prim: Prim,
    parent: Option<usize>,
    binding: Option<String>,
    depth: usize,
}

struct Part {
    slot: usize,
    material: usize,
    local: Affine3A,
    name: String,
}

pub fn load(path: impl AsRef<Path>) -> Result<UsdScene> {
    load_within(path.as_ref(), MAX_PRIMS)
}

fn load_within(path: &Path, max_prims: usize) -> Result<UsdScene> {
    let stage = Stage::open(path)?;
    let up = stage.metadata("upAxis").and_then(Value::as_str).unwrap_or("Y").to_string();
    let meters = stage.metadata("metersPerUnit").and_then(Value::as_f64).filter(|m| m.is_finite() && *m > 0.0).unwrap_or(0.01);
    let rotation = if up == "Z" { Affine3A::from_rotation_x(-std::f32::consts::FRAC_PI_2) } else { Affine3A::IDENTITY };
    let root = Affine3A::from_scale(Vec3::splat(meters as f32)) * rotation;
    let mut b = Builder {
        stage,
        root,
        tracks: HashMap::new(),
        nodes: Vec::new(),
        instancers: Vec::new(),
        placements: Vec::new(),
        meshes: Vec::new(),
        mesh_arcs: Vec::new(),
        mesh_keys: HashMap::new(),
        model: Model::default(),
        names: Vec::new(),
        materials: HashMap::new(),
        textures: HashMap::new(),
        packed_textures: HashMap::new(),
        cameras: Vec::new(),
        camera_nodes: Vec::new(),
        lights: Vec::new(),
        dome: None,
        times: Vec::new(),
        warnings: Vec::new(),
        visited: 0,
        max_prims,
    };
    b.walk()?;
    b.finish()
}

fn always_invisible(node: &Node) -> bool {
    node.visibility.as_ref().is_some_and(|v| v.values().all(|s| s.as_str() == Some("invisible")))
}

fn has_orientations(track: &Track) -> bool {
    track.values().any(|v| matches!(v, Value::Quats(q) if !q.is_empty()))
}

impl Builder {
    fn attr_track(&mut self, prim: &Prim, name: &str) -> Option<Arc<Track>> {
        let (key, track) = {
            let attribute = self.stage.attribute(prim, name);
            let key = attribute.identity()?;
            if let Some(t) = self.tracks.get(&key) {
                return Some(t.clone());
            }
            (key, Arc::new(attribute.track()?))
        };
        if track.len() > 1 {
            self.times.extend(track.times().next());
            self.times.extend(track.times().last());
        }
        self.tracks.insert(key, track.clone());
        Some(track)
    }

    fn attr_or(&mut self, prim: &Prim, name: &str, fallback: Value) -> Arc<Track> {
        self.attr_track(prim, name).unwrap_or_else(|| Arc::new(Track::constant(fallback)))
    }

    fn uniform(&self, prim: &Prim, name: &str) -> Option<Value> {
        self.stage.attribute(prim, name).get_default()
    }

    fn start_time(&self) -> f64 {
        self.stage.metadata("startTimeCode").and_then(Value::as_f64).filter(|t| t.is_finite()).unwrap_or(0.0)
    }

    fn token(&self, prim: &Prim, name: &str) -> Option<String> {
        self.uniform(prim, name).and_then(|v| v.as_str().map(str::to_string))
    }

    fn node(&mut self, prim: &Prim, parent: Option<usize>) -> Node {
        let order = match self.uniform(prim, "xformOpOrder") {
            Some(Value::Tokens(t)) => t,
            _ => Vec::new(),
        };
        let mut ops = Vec::new();
        let mut reset = false;
        for entry in &order {
            if entry == "!resetXformStack!" {
                reset = true;
                ops.clear();
                continue;
            }
            let (inverse, name) = match entry.strip_prefix("!invert!") {
                Some(n) => (true, n),
                None => (false, entry.as_str()),
            };
            let Some(kind) = op_kind(name) else {
                self.warnings.push(format!("{}: unknown transform op {entry}", prim.path));
                continue;
            };
            let Some(track) = self.attr_track(prim, name) else { continue };
            ops.push(Op { kind, inverse, track });
        }
        let visibility = self.attr_track(prim, "visibility");
        Node { parent, reset, ops, visibility }
    }

    fn is_active(&self, prim: &Prim) -> bool {
        self.stage.is_defined(prim) && self.stage.prim_field(prim, "active").and_then(Value::as_bool) != Some(false)
    }

    fn count_prims(&mut self, prims: usize) -> Result<()> {
        self.visited = self.visited.saturating_add(prims);
        if self.visited > self.max_prims {
            return Err(Error::Usd(format!("the stage composes more than {} prims", self.max_prims)));
        }
        Ok(())
    }

    fn count_visit(&mut self, prim: &Prim, depth: usize) -> Result<()> {
        if depth > MAX_PRIM_DEPTH {
            return Err(Error::Usd(format!("{}: prims nest deeper than {MAX_PRIM_DEPTH} levels", prim.path)));
        }
        self.count_prims(1)
    }

    fn walk(&mut self) -> Result<()> {
        let pseudo_root = self.stage.pseudo_root();
        let roots = self.stage.children(&pseudo_root);
        let mut pending: Vec<Visit> = roots.into_iter().rev().map(|prim| Visit { prim, parent: None, binding: None, depth: 1 }).collect();
        while let Some(Visit { prim, parent, binding, depth }) = pending.pop() {
            self.count_visit(&prim, depth)?;
            if !self.is_active(&prim) || matches!(self.token(&prim, "purpose").as_deref(), Some("guide" | "proxy")) {
                continue;
            }
            let node = self.node(&prim, parent);
            if always_invisible(&node) {
                continue;
            }
            self.nodes.push(node);
            let node = self.nodes.len() - 1;
            let binding = self.binding(&prim).or(binding);
            match self.stage.type_name(&prim).as_str() {
                t if GPRIMS.contains(&t) => {
                    if let Some(slot) = self.geometry(&prim, t) {
                        let material = self.material_for(&prim, binding.as_deref());
                        self.add_piece(slot, material, Placement::Node { node, local: Affine3A::IDENTITY }, prim.path.clone());
                    }
                }
                "PointInstancer" => {
                    self.instancer(&prim, node, binding.as_deref())?;
                    continue;
                }
                "Camera" => self.camera(&prim, node),
                t if LIGHTS.contains(&t) => self.light(&prim, node, t),
                _ => {}
            }
            let children = self.stage.children(&prim);
            pending.extend(children.into_iter().rev().map(|prim| Visit {
                prim,
                parent: Some(node),
                binding: binding.clone(),
                depth: depth + 1,
            }));
        }
        Ok(())
    }

    fn add_piece(&mut self, slot: usize, material: usize, placement: Placement, name: String) {
        let piece = self.placements.len();
        self.placements.push(placement);
        self.meshes[slot].pieces.push(piece);
        self.model.pieces.push(Piece { mesh: self.mesh_arcs[slot].clone(), local: Affine3A::IDENTITY, material, link: 0, dressing: false });
        self.names.push(name);
    }

    fn primvar(&mut self, prim: &Prim, names: &[&str]) -> Option<Primvar> {
        for name in names {
            let attribute = self.stage.attribute(prim, name);
            if !attribute.exists() {
                continue;
            }
            let interpolation = match attribute.field("interpolation").and_then(Value::as_str) {
                Some("constant") => Interpolation::Constant,
                Some("uniform") => Interpolation::Uniform,
                Some("faceVarying") => Interpolation::FaceVarying,
                Some(_) => Interpolation::Vertex,
                None if name.starts_with("primvars:displayColor") => Interpolation::Constant,
                None => Interpolation::Vertex,
            };
            drop(attribute);
            let values = self.attr_track(prim, name)?;
            let indices = self.attr_track(prim, &format!("{name}:indices"));
            return Some(Primvar { values, indices, interpolation });
        }
        None
    }

    fn geometry(&mut self, prim: &Prim, type_name: &str) -> Option<usize> {
        let axis = match self.token(prim, "axis").as_deref() {
            Some("X") => 0,
            Some("Y") => 1,
            _ => 2,
        };
        let geometry = match type_name {
            "Mesh" => {
                let points = self.attr_track(prim, "points")?;
                let counts = self.attr_track(prim, "faceVertexCounts")?;
                let indices = self.attr_track(prim, "faceVertexIndices")?;
                let normals = self.primvar(prim, &["primvars:normals", "normals"]);
                let st = self.primvar(prim, &["primvars:st", "primvars:st0", "primvars:UVMap", "primvars:uv"]);
                let colors = match self.binding(prim) {
                    None => self.primvar(prim, &["primvars:displayColor"]).filter(|p| p.interpolation != Interpolation::Constant),
                    Some(_) => None,
                };
                let left_handed = self.token(prim, "orientation").as_deref() == Some("leftHanded");
                Geometry::Mesh { counts, indices, points, normals, st, colors, left_handed }
            }
            "Sphere" => Geometry::Sphere { radius: self.attr_or(prim, "radius", Value::Float(1.0)) },
            "Cube" => Geometry::Cube { size: self.attr_or(prim, "size", Value::Float(2.0)) },
            "Cylinder" => Geometry::Cylinder {
                radius: self.attr_or(prim, "radius", Value::Float(1.0)),
                height: self.attr_or(prim, "height", Value::Float(2.0)),
                axis,
            },
            "Capsule" => Geometry::Capsule {
                radius: self.attr_or(prim, "radius", Value::Float(0.5)),
                height: self.attr_or(prim, "height", Value::Float(1.0)),
                axis,
            },
            "Cone" => Geometry::Cone {
                radius: self.attr_or(prim, "radius", Value::Float(1.0)),
                height: self.attr_or(prim, "height", Value::Float(2.0)),
                axis,
            },
            "Plane" => Geometry::Plane {
                width: self.attr_or(prim, "width", Value::Float(2.0)),
                length: self.attr_or(prim, "length", Value::Float(2.0)),
                axis,
            },
            _ => return None,
        };
        let key = geometry_key(type_name, &geometry, axis);
        if let Some(&slot) = self.mesh_keys.get(&key) {
            return Some(slot);
        }
        let mesh = geometry.build(self.start_time());
        if mesh.indices.is_empty() {
            self.warnings.push(format!("{}: no triangles", prim.path));
            return None;
        }
        self.meshes.push(MeshSlot { geometry, pieces: Vec::new() });
        self.mesh_arcs.push(Arc::new(mesh));
        let slot = self.meshes.len() - 1;
        self.mesh_keys.insert(key, slot);
        Some(slot)
    }

    fn instancer(&mut self, prim: &Prim, node: usize, binding: Option<&str>) -> Result<()> {
        let prototypes = self.stage.targets(prim, "prototypes", "targetPaths");
        let index = self.instancers.len();
        let instancer = Instancer {
            node,
            positions: self.attr_track(prim, "positions"),
            orientations: self
                .attr_track(prim, "orientationsf")
                .filter(|t| has_orientations(t))
                .or_else(|| self.attr_track(prim, "orientations")),
            scales: self.attr_track(prim, "scales"),
            proto_indices: self.attr_track(prim, "protoIndices"),
            ids: self.attr_track(prim, "ids"),
            invisible_ids: self.attr_track(prim, "invisibleIds"),
        };
        let mut used: Vec<Vec<usize>> = Vec::new();
        let mut count = 0usize;
        for track in instancer.positions.iter() {
            for v in track.values() {
                if let Value::Vectors { data, .. } = v {
                    count = count.max(data.len() / 3);
                }
            }
        }
        used.resize(count, Vec::new());
        match &instancer.proto_indices {
            Some(track) => {
                for v in track.values() {
                    if let Value::Ints(ix) = v {
                        for (i, &p) in ix.iter().enumerate().take(count) {
                            if p >= 0 && !used[i].contains(&(p as usize)) {
                                used[i].push(p as usize);
                            }
                        }
                    }
                }
            }
            None => used.iter_mut().for_each(|u| u.push(0)),
        }
        self.instancers.push(instancer);
        let mut parts: Vec<Vec<Part>> = Vec::new();
        for path in &prototypes {
            let Some(proto) = self.stage.prim_at(path) else {
                self.warnings.push(format!("{}: missing prototype {path}", prim.path));
                parts.push(Vec::new());
                continue;
            };
            parts.push(self.prototype_parts(proto, binding.map(str::to_string))?);
        }
        self.count_prims(used.iter().flatten().map(|&p| parts.get(p).map_or(0, Vec::len)).sum())?;
        for (i, protos) in used.iter().enumerate() {
            for &p in protos {
                for part in parts.get(p).map_or(&[][..], |v| &v[..]) {
                    self.add_piece(
                        part.slot,
                        part.material,
                        Placement::Instance { instancer: index, index: i, prototype: p, local: part.local },
                        format!("{}[{i}]", part.name),
                    );
                }
            }
        }
        Ok(())
    }

    fn prototype_parts(&mut self, root: Prim, binding: Option<String>) -> Result<Vec<Part>> {
        let start = self.start_time();
        let mut parts = Vec::new();
        let mut pending = vec![(root, Affine3A::IDENTITY, binding, 1usize)];
        while let Some((prim, parent, binding, depth)) = pending.pop() {
            self.count_visit(&prim, depth)?;
            let is_root = depth == 1;
            if !is_root && !self.is_active(&prim) {
                continue;
            }
            let node = self.node(&prim, None);
            if !is_root && always_invisible(&node) {
                continue;
            }
            let local = parent * local_transform(&node.ops, start);
            let binding = self.binding(&prim).or(binding);
            let type_name = self.stage.type_name(&prim);
            if type_name == "PointInstancer" {
                self.warnings.push(format!("{}: a point instancer inside a prototype is not drawn", prim.path));
                continue;
            }
            if GPRIMS.contains(&type_name.as_str())
                && let Some(slot) = self.geometry(&prim, &type_name)
            {
                let material = self.material_for(&prim, binding.as_deref());
                parts.push(Part { slot, material, local, name: prim.path.clone() });
            }
            let children = self.stage.children(&prim);
            pending.extend(children.into_iter().rev().map(|child| (child, local, binding.clone(), depth + 1)));
        }
        Ok(parts)
    }

    fn binding(&self, prim: &Prim) -> Option<String> {
        for name in ["material:binding", "material:binding:preview", "material:binding:full"] {
            if let Some(target) = self.stage.targets(prim, name, "targetPaths").into_iter().next() {
                return Some(target);
            }
        }
        None
    }

    fn display_color(&self, prim: &Prim) -> Option<(Vec3, f32)> {
        let color = vec3s(self.uniform(prim, "primvars:displayColor")).first().copied()?;
        let opacity = floats(self.uniform(prim, "primvars:displayOpacity")).first().copied().unwrap_or(1.0);
        Some((color, opacity))
    }

    fn material_for(&mut self, prim: &Prim, binding: Option<&str>) -> usize {
        if let Some(path) = binding {
            if let Some(&i) = self.materials.get(path) {
                return i;
            }
            if let Some(material) = self.stage.prim_at(path).and_then(|m| self.surface(&m)) {
                self.model.materials.push(material);
                let i = self.model.materials.len() - 1;
                self.materials.insert(path.to_string(), i);
                return i;
            }
            self.warnings.push(format!("{}: material {path} is not a UsdPreviewSurface", prim.path));
        }
        let (color, opacity) = self.display_color(prim).unwrap_or((Vec3::splat(0.5), 1.0));
        let key = format!("#display {:?} {opacity}", color.to_array());
        if let Some(&i) = self.materials.get(&key) {
            return i;
        }
        let mut material = Material::plastic(color, 0.5);
        if opacity < 1.0 {
            material.alpha = opacity;
            material.alpha_mode = AlphaMode::Blend;
        }
        self.model.materials.push(material);
        let i = self.model.materials.len() - 1;
        self.materials.insert(key, i);
        i
    }

    fn connection(&mut self, prim: &Prim, name: &str) -> Option<(Prim, String)> {
        let target = self.stage.targets(prim, name, "connectionPaths").into_iter().next()?;
        let (prim_path, output) = target.split_once('.')?;
        let source = self.stage.prim_at(prim_path)?;
        Some((source, output.to_string()))
    }

    fn surface(&mut self, material: &Prim) -> Option<Material> {
        let mut shader = None;
        for output in ["outputs:surface", "outputs:ri:surface", "outputs:mdl:surface"] {
            if let Some((s, _)) = self.connection(material, output) {
                shader = Some(s);
                break;
            }
        }
        let shader = shader?;
        let id = self.token(&shader, "info:id").unwrap_or_default();
        if id != "UsdPreviewSurface" {
            return Some(self.mdl_fallback(&shader));
        }
        let mut m = Material { roughness: 0.5, metallic: 0.0, ..Material::default() };
        match self.input(&shader, "diffuseColor") {
            Input::Value(v) => m.base_color = vec3s(Some(v)).first().copied().unwrap_or(Vec3::splat(0.18)),
            Input::Texture(t) => {
                m.base_color = Vec3::ONE;
                m.base_color_texture = self.texture(&t);
            }
            Input::None => m.base_color = Vec3::splat(0.18),
        }
        let roughness = self.input(&shader, "roughness");
        let metallic = self.input(&shader, "metallic");
        if let Input::Value(v) = &roughness {
            m.roughness = v.as_f64().unwrap_or(0.5) as f32;
        }
        if let Input::Value(v) = &metallic {
            m.metallic = v.as_f64().unwrap_or(0.0) as f32;
        }
        if let Some(packed) = self.packed_texture(roughness.texture(), metallic.texture()) {
            m.metallic_roughness_texture = Some(packed.texture);
            if packed.roughness {
                m.roughness = 1.0;
            }
            if packed.metallic {
                m.metallic = 1.0;
            }
        }
        if let Input::Value(v) = self.input(&shader, "emissiveColor") {
            m.emission = vec3s(Some(v)).first().copied().unwrap_or(Vec3::ZERO);
        } else if let Input::Texture(t) = self.input(&shader, "emissiveColor") {
            m.emission = Vec3::ONE;
            m.emission_texture = self.texture(&t);
        }
        if let Input::Texture(t) = self.input(&shader, "normal") {
            m.normal_texture = self.texture(&t);
        }
        if let Input::Value(v) = self.input(&shader, "ior") {
            m.ior = v.as_f64().unwrap_or(1.5) as f32;
        }
        if let Input::Value(v) = self.input(&shader, "clearcoat") {
            m.clearcoat = v.as_f64().unwrap_or(0.0) as f32;
        }
        if let Input::Value(v) = self.input(&shader, "clearcoatRoughness") {
            m.clearcoat_roughness = v.as_f64().unwrap_or(0.01) as f32;
        }
        let threshold = match self.input(&shader, "opacityThreshold") {
            Input::Value(v) => v.as_f64().unwrap_or(0.0) as f32,
            _ => 0.0,
        };
        if let Input::Value(v) = self.input(&shader, "opacity") {
            let opacity = v.as_f64().unwrap_or(1.0) as f32;
            if opacity < 1.0 {
                m.alpha = opacity;
                m.alpha_mode = if threshold > 0.0 { AlphaMode::Mask(threshold) } else { AlphaMode::Blend };
            }
        }
        Some(m)
    }

    fn mdl_fallback(&mut self, shader: &Prim) -> Material {
        let color = ["inputs:diffuse_color_constant", "inputs:diffuse_tint", "inputs:base_color"]
            .iter()
            .find_map(|n| vec3s(self.uniform(shader, n)).first().copied())
            .unwrap_or(Vec3::splat(0.5));
        let roughness = self.uniform(shader, "inputs:reflection_roughness_constant").and_then(|v| v.as_f64()).unwrap_or(0.5) as f32;
        let metallic = self.uniform(shader, "inputs:metallic_constant").and_then(|v| v.as_f64()).unwrap_or(0.0) as f32;
        Material { base_color: color, roughness, metallic, ..Material::default() }
    }

    fn input(&mut self, shader: &Prim, name: &str) -> Input {
        let attr = format!("inputs:{name}");
        let mut prim = shader.clone();
        let mut attr_name = attr.clone();
        for _ in 0..8 {
            if let Some((source, output)) = self.connection(&prim, &attr_name) {
                let id = self.token(&source, "info:id").unwrap_or_default();
                if id == "UsdUVTexture" {
                    return match self.texture_source(&source, &output) {
                        Some(t) => Input::Texture(t),
                        None => Input::None,
                    };
                }
                if output.starts_with("inputs:") {
                    prim = source;
                    attr_name = output;
                    continue;
                }
                return Input::None;
            }
            return match self.uniform(&prim, &attr_name) {
                Some(v) => Input::Value(v),
                None => Input::None,
            };
        }
        Input::None
    }

    fn texture_source(&mut self, texture: &Prim, output: &str) -> Option<TextureSource> {
        let attribute = self.stage.attribute(texture, "inputs:file");
        let asset = attribute.get_default()?;
        let layer = attribute.layer()?;
        let asset = asset.as_str()?.to_string();
        let Some(location) = self.stage.resolve(layer, &asset) else {
            self.warnings.push(format!("{}: cannot load texture {asset}", texture.path));
            return None;
        };
        let channel = match output.strip_prefix("outputs:") {
            Some("g") => 1,
            Some("b") => 2,
            Some("a") => 3,
            _ => 0,
        };
        Some(TextureSource { location, channel })
    }

    fn image(&mut self, source: &TextureSource) -> Option<image::RgbaImage> {
        let decoded = source.location.read().and_then(|bytes| Ok(image::load_from_memory(&bytes)?));
        match decoded {
            Ok(image) => Some(image.to_rgba8()),
            Err(e) => {
                self.warnings.push(format!("texture {}: {e}", source.location.name()));
                None
            }
        }
    }

    fn add_texture(&mut self, width: u32, height: u32, rgba: Vec<u8>) -> Option<TextureId> {
        let texture = Texture::from_rgba8(width, height, rgba).ok()?;
        self.model.textures.push(Arc::new(texture));
        Some(TextureId(self.model.textures.len() as u32 - 1))
    }

    fn texture(&mut self, source: &TextureSource) -> Option<TextureId> {
        let key = source.location.name();
        if let Some(t) = self.textures.get(&key) {
            return *t;
        }
        let id = self.image(source).and_then(|image| self.add_texture(image.width(), image.height(), image.into_raw()));
        self.textures.insert(key, id);
        id
    }

    fn packed_texture(&mut self, roughness: Option<&TextureSource>, metallic: Option<&TextureSource>) -> Option<Packed> {
        if roughness.is_none() && metallic.is_none() {
            return None;
        }
        let key = format!("{:?} {:?}", roughness.map(TextureSource::key), metallic.map(TextureSource::key));
        if let Some(packed) = self.packed_textures.get(&key) {
            return *packed;
        }
        let shared = roughness.zip(metallic).is_some_and(|(r, m)| r.location.name() == m.location.name());
        let roughness_image = roughness.and_then(|source| self.image(source));
        let metallic_image = if shared { roughness_image.clone() } else { metallic.and_then(|source| self.image(source)) };
        let packed = self.pack(
            roughness_image.zip(roughness).map(|(image, source)| channel(&image, source.channel)),
            metallic_image.zip(metallic).map(|(image, source)| channel(&image, source.channel)),
        );
        self.packed_textures.insert(key, packed);
        packed
    }

    fn pack(&mut self, roughness: Option<image::GrayImage>, metallic: Option<image::GrayImage>) -> Option<Packed> {
        let (width, height) = roughness.as_ref().or(metallic.as_ref())?.dimensions();
        let fit = |image: image::GrayImage| {
            if image.dimensions() == (width, height) {
                image
            } else {
                image::imageops::resize(&image, width, height, image::imageops::FilterType::Triangle)
            }
        };
        let metallic = metallic.map(fit);
        let level = |image: &Option<image::GrayImage>, pixel: usize| image.as_ref().map_or(255, |image| image.as_raw()[pixel]);
        let rgba =
            (0..width as usize * height as usize).flat_map(|pixel| [0, level(&roughness, pixel), level(&metallic, pixel), 255]).collect();
        let texture = self.add_texture(width, height, rgba)?;
        Some(Packed { texture, roughness: roughness.is_some(), metallic: metallic.is_some() })
    }

    fn camera(&mut self, prim: &Prim, node: usize) {
        let get = |b: &Self, n: &str, d: f64| b.uniform(prim, n).and_then(|v| v.as_f64()).unwrap_or(d);
        let focal = get(self, "focalLength", 50.0);
        let horizontal = get(self, "horizontalAperture", 20.955);
        let vertical = get(self, "verticalAperture", 15.2908);
        let yfov = 2.0 * (0.5 * vertical / focal).atan();
        let camera = Camera { pose: Affine3A::IDENTITY, yfov: yfov as f32, aspect: Some((horizontal / vertical) as f32) };
        self.cameras.push(NamedCamera { name: prim.path.clone(), camera });
        self.camera_nodes.push(node);
    }

    fn light(&mut self, prim: &Prim, node: usize, kind: &str) {
        let get = |b: &Self, names: &[&str], d: f64| names.iter().find_map(|n| b.uniform(prim, n).and_then(|v| v.as_f64())).unwrap_or(d);
        let intensity = get(self, &["inputs:intensity", "intensity"], 1.0) * 2f64.powf(get(self, &["inputs:exposure", "exposure"], 0.0));
        let color = ["inputs:color", "color"].iter().find_map(|n| vec3s(self.uniform(prim, n)).first().copied()).unwrap_or(Vec3::ONE);
        let start = self.start_time();
        let mut world = Affine3A::IDENTITY;
        let mut at = Some(node);
        while let Some(n) = at {
            world = local_transform(&self.nodes[n].ops, start) * world;
            at = if self.nodes[n].reset { None } else { self.nodes[n].parent };
        }
        let world = self.root * world;
        let position = world.translation.into();
        let direction = world.transform_vector3(Vec3::NEG_Z).normalize_or(Vec3::NEG_Y);
        let scale = world.transform_vector3(Vec3::X).length();
        let intensity = intensity as f32;
        let light = match kind {
            "DistantLight" => {
                let angle = get(self, &["inputs:angle", "angle"], 0.53) as f32;
                Light { kind: LightKind::Directional, position, direction, color, intensity, radius: 0.5 * angle.to_radians() }
            }
            "SphereLight" => {
                let radius = get(self, &["inputs:radius", "radius"], 0.5) as f32 * scale;
                let normalized = self.uniform(prim, "inputs:normalize").and_then(|v| v.as_bool()).unwrap_or(false);
                let power = if normalized { intensity } else { intensity * std::f32::consts::PI * radius * radius };
                let cone = self.uniform(prim, "inputs:shaping:cone:angle").and_then(|v| v.as_f64());
                match cone {
                    Some(c) if c < 90.0 => {
                        let outer = (c as f32).to_radians();
                        let softness = self.uniform(prim, "inputs:shaping:cone:softness").and_then(|v| v.as_f64()).unwrap_or(0.0) as f32;
                        Light {
                            kind: LightKind::Spot { inner_angle: outer * (1.0 - softness.clamp(0.0, 1.0)), outer_angle: outer },
                            position,
                            direction,
                            color,
                            intensity: power,
                            radius,
                        }
                    }
                    _ => Light { kind: LightKind::Point, position, direction, color, intensity: power, radius },
                }
            }
            "RectLight" | "DiskLight" | "CylinderLight" => {
                let area = match kind {
                    "RectLight" => get(self, &["inputs:width", "width"], 1.0) * get(self, &["inputs:height", "height"], 1.0),
                    "DiskLight" => std::f64::consts::PI * get(self, &["inputs:radius", "radius"], 0.5).powi(2),
                    _ => {
                        std::f64::consts::TAU * get(self, &["inputs:radius", "radius"], 0.5) * get(self, &["inputs:length", "length"], 1.0)
                    }
                } as f32
                    * scale
                    * scale;
                let normalized = self.uniform(prim, "inputs:normalize").and_then(|v| v.as_bool()).unwrap_or(false);
                let power = if normalized { intensity } else { intensity * area };
                let radius = (area / std::f32::consts::PI).sqrt();
                let kind = if kind == "CylinderLight" {
                    LightKind::Point
                } else {
                    LightKind::Spot { inner_angle: 0.0, outer_angle: std::f32::consts::FRAC_PI_2 }
                };
                self.warnings.push(format!("{}: {kind:?} approximates a USD area light", prim.path));
                Light { kind, position, direction, color, intensity: power, radius }
            }
            _ => {
                let texture = self.stage.attribute(prim, "inputs:texture:file");
                let path = texture.get_default().and_then(|v| v.as_str().map(str::to_string)).zip(texture.layer()).and_then(|(a, l)| {
                    match self.stage.resolve(l, &a)? {
                        Location::File(p) => Some(p),
                        Location::Packaged { .. } => None,
                    }
                });
                self.dome = Some(Dome { texture: path, color, intensity });
                return;
            }
        };
        self.lights.push(light);
    }

    fn finish(mut self) -> Result<UsdScene> {
        let meta = |name: &str| self.stage.metadata(name).and_then(Value::as_f64).filter(|v| v.is_finite());
        let tcps = meta("timeCodesPerSecond").or(meta("framesPerSecond")).unwrap_or(24.0);
        let sampled = || self.times.iter().copied().filter(|t| t.is_finite());
        let start = meta("startTimeCode").or(sampled().reduce(f64::min)).unwrap_or(0.0);
        let end = meta("endTimeCode").or(sampled().reduce(f64::max)).unwrap_or(start);
        let varying =
            self.nodes.iter().any(|n| n.ops.iter().any(|o| o.track.is_varying()) || n.visibility.as_ref().is_some_and(|v| v.is_varying()))
                || self.instancers.iter().any(|i| {
                    [&i.positions, &i.orientations, &i.scales, &i.proto_indices, &i.ids, &i.invisible_ids]
                        .iter()
                        .any(|t| t.as_ref().is_some_and(|t| t.is_varying()))
                })
                || self.meshes.iter().any(|m| m.geometry.is_varying());
        let animation = Animation {
            start,
            end: end.max(start),
            time_codes_per_second: if tcps > 0.0 { tcps } else { 24.0 },
            root: self.root,
            nodes: self.nodes,
            instancers: self.instancers,
            placements: self.placements,
            meshes: self.meshes,
            cameras: self.camera_nodes,
            varying,
        };
        let pose = animation.pose(start, false);
        for (piece, t) in self.model.pieces.iter_mut().zip(&pose.transforms) {
            piece.local = *t;
        }
        for (camera, pose) in self.cameras.iter_mut().zip(&pose.cameras) {
            camera.camera.pose = *pose;
        }
        if self.model.materials.is_empty() {
            self.model.materials.push(Material::default());
        }
        let mut warnings = std::mem::take(&mut self.stage.warnings);
        warnings.append(&mut self.warnings);
        let mut seen = HashSet::new();
        warnings.retain(|warning| seen.insert(warning.clone()));
        if self.model.pieces.is_empty() {
            return Err(Error::Usd("the stage has no renderable geometry".into()));
        }
        Ok(UsdScene {
            model: self.model,
            names: self.names,
            cameras: self.cameras,
            lights: self.lights,
            dome: self.dome,
            animation,
            warnings,
        })
    }
}

fn geometry_key(type_name: &str, geometry: &Geometry, axis: usize) -> Vec<u64> {
    let mut key = vec![GPRIMS.iter().position(|g| *g == type_name).unwrap_or(99) as u64, axis as u64];
    match geometry {
        Geometry::Mesh { .. } => key.extend(geometry.tracks().iter().map(|t| Arc::as_ptr(t) as u64)),
        _ => {
            for t in geometry.tracks() {
                if t.is_varying() {
                    key.push(Arc::as_ptr(t) as u64);
                } else {
                    key.push(t.first().and_then(Value::as_f64).unwrap_or(f64::NAN).to_bits());
                }
            }
        }
    }
    key
}

enum Input {
    Value(Value),
    Texture(TextureSource),
    None,
}

impl Input {
    fn texture(&self) -> Option<&TextureSource> {
        match self {
            Input::Texture(source) => Some(source),
            _ => None,
        }
    }
}

struct TextureSource {
    location: Location,
    channel: usize,
}

impl TextureSource {
    fn key(&self) -> String {
        format!("{}#{}", self.location.name(), self.channel)
    }
}

#[derive(Clone, Copy)]
struct Packed {
    texture: TextureId,
    roughness: bool,
    metallic: bool,
}

fn channel(image: &image::RgbaImage, channel: usize) -> image::GrayImage {
    image::GrayImage::from_fn(image.width(), image.height(), |x, y| image::Luma([image.get_pixel(x, y)[channel]]))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stops_at_the_prim_limit() {
        let path = std::env::temp_dir().join(format!("rrender-usd-prim-limit-{}.usda", std::process::id()));
        let mut text = String::from("#usda 1.0\n");
        for level in 0..12 {
            let next = level + 1;
            text += &format!(
                "def \"L{level}\" {{\n    def \"a\" (references = </L{next}>) {{}}\n    def \"b\" (references = </L{next}>) {{}}\n}}\n"
            );
        }
        text += "def Sphere \"L12\" {}\n";
        text += "def PointInstancer \"points\" {\n    point3f[] positions = [(0, 0, 0), (1, 0, 0), (2, 0, 0), (3, 0, 0)]\n    rel prototypes = </L0>\n}\n";
        std::fs::write(&path, text).unwrap();
        let pieces = |max_prims: usize| load_within(&path, max_prims).map(|scene| scene.model.pieces.len());
        let (loaded, stopped_walking, stopped_instancing) = (pieces(100_000), pieces(1000), pieces(30_000));
        std::fs::remove_file(&path).unwrap();
        let spheres = (1 << 13) - 1;
        assert_eq!(loaded.unwrap(), spheres + 4 * (1 << 12));
        for (stopped, limit) in [(stopped_walking, 1000), (stopped_instancing, 30_000)] {
            let error = stopped.unwrap_err().to_string();
            assert!(error.contains(&format!("more than {limit} prims")), "{error}");
        }
    }
}
