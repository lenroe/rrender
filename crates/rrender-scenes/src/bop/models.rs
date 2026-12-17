use std::collections::HashMap;
use std::fmt::Write as _;
use std::fs;
use std::io::{BufWriter, Write};
use std::path::Path;

use glam::{Affine3A, Vec2, Vec3};
use rrender::scene::ModelPart;
use rrender::{Result, Scene};
use rrender_model::Symmetry;
use rrender_model::articulation::{Articulation, JointKind, Links};

use super::json::{matrix4, mm, num, plain, rotation};
use super::{Assembly, ModelInfo};

pub fn write_models(dir: impl AsRef<Path>, scene: &Scene, models: &[(u32, &[ModelPart])]) -> Result<Vec<ModelInfo>> {
    let infos = write_model_files(&dir, scene, models)?;
    write_models_info(dir, &infos)?;
    Ok(infos)
}

pub fn write_model_files(dir: impl AsRef<Path>, scene: &Scene, models: &[(u32, &[ModelPart])]) -> Result<Vec<ModelInfo>> {
    models_info(Some(dir.as_ref()), scene, models)
}

pub fn measure_models(scene: &Scene, models: &[(u32, &[ModelPart])]) -> Result<Vec<ModelInfo>> {
    models_info(None, scene, models)
}

fn models_info(dir: Option<&Path>, scene: &Scene, models: &[(u32, &[ModelPart])]) -> Result<Vec<ModelInfo>> {
    if let Some(dir) = dir {
        fs::create_dir_all(dir)?;
    }
    let written = rrender_model::par_map(models, |&(obj_id, parts)| -> Result<Measure> {
        let parts: Vec<ModelPart> = parts.iter().filter(|p| !p.dressing).copied().collect();
        let parts = &parts[..];
        if parts.iter().all(|p| scene.mesh(p.mesh).positions.is_empty()) {
            return Err(rrender::Error::InvalidInput(format!("model {obj_id} has no geometry to annotate")));
        }
        let name = format!("obj_{obj_id:06}");
        let texture = shared_texture(scene, parts);
        if let (Some(t), Some(dir)) = (texture, dir) {
            let tint = scene.material(parts[0].material).base_color;
            let t = &scene.textures()[t.0 as usize];
            image::save_buffer(dir.join(format!("{name}.png")), &tinted(&t.data, tint), t.width, t.height, image::ColorType::Rgba8)?;
        }
        let path = dir.map(|d| d.join(format!("{name}.ply")));
        write_ply(path.as_deref(), scene, parts, Vec3::ZERO, texture.map(|_| format!("{name}.png")))
    });
    let mut infos = Vec::with_capacity(models.len());
    for (&(obj_id, _), measure) in models.iter().zip(written) {
        let Measure { min, max, points } = measure?;
        infos.push(ModelInfo {
            obj_id,
            diameter: diameter(&points),
            min,
            size: max - min,
            symmetry: Symmetry::none(),
            links: None,
            assembly: None,
        });
    }
    Ok(infos)
}

fn shared_texture(scene: &Scene, parts: &[ModelPart]) -> Option<rrender_model::TextureId> {
    let first = scene.material(parts.first()?.material);
    let texture = first.base_color_texture?;
    let plain = |p: &ModelPart| {
        let (material, mesh) = (scene.material(p.material), scene.mesh(p.mesh));
        material.base_color_texture == Some(texture)
            && material.base_color == first.base_color
            && material.uv_scale == Vec2::ONE
            && mesh.colors.is_empty()
            && mesh.uvs.len() == mesh.positions.len()
    };
    parts.iter().all(plain).then_some(texture)
}

fn tinted(rgba: &[u8], tint: Vec3) -> Vec<u8> {
    if tint == Vec3::ONE {
        return rgba.to_vec();
    }
    let linear = rrender_model::color::srgb8_to_linear;
    let texel = |p: &[u8; 4]| {
        let [r, g, b] = rrender_model::color::linear_to_srgb8(Vec3::new(linear(p[0]), linear(p[1]), linear(p[2])) * tint);
        [r, g, b, p[3]]
    };
    rgba.as_chunks::<4>().0.iter().flat_map(texel).collect()
}

pub fn write_articulation(dir: impl AsRef<Path>, obj_id: u32, scene: &Scene, parts: &[ModelPart], links: &Links) -> Result<()> {
    let dir = dir.as_ref();
    let name = format!("obj_{obj_id:06}");
    fs::create_dir_all(dir.join(&name))?;
    let frames = links.articulation.link_frames();
    for (l, frame) in frames.iter().enumerate() {
        let own: Vec<ModelPart> = parts.iter().zip(&links.of_part).filter(|(p, pl)| **pl == l && !p.dressing).map(|(p, _)| *p).collect();
        write_ply(Some(&dir.join(&name).join(format!("link_{l}.ply"))), scene, &own, -*frame, None)?;
    }
    write_urdf(dir, obj_id, &links.articulation)
}

pub fn write_urdf(dir: impl AsRef<Path>, obj_id: u32, articulation: &Articulation) -> Result<()> {
    let name = format!("obj_{obj_id:06}");
    fs::write(dir.as_ref().join(format!("{name}.urdf")), articulation.urdf(&name, |l| format!("{name}/link_{l}.ply")))?;
    Ok(())
}

struct Measure {
    min: Vec3,
    max: Vec3,
    points: Vec<Vec3>,
}

pub(super) const PLY_FORMAT: &str = "ply\nformat binary_little_endian 1.0\n";
pub(super) const PLY_COLORS: &str = "property uchar red\nproperty uchar green\nproperty uchar blue\n";
pub(super) const PLY_UVS: &str = "property float texture_u\nproperty float texture_v\n";
pub(super) const PLY_TEXTURE: &str = "comment TextureFile ";

pub(super) fn ply_header(vertices: usize, triangles: usize, texture: Option<&str>) -> String {
    let mut header = String::from(PLY_FORMAT);
    if let Some(t) = texture {
        let _ = writeln!(header, "{PLY_TEXTURE}{t}");
    }
    let _ = writeln!(header, "element vertex {vertices}");
    for p in ["x", "y", "z", "nx", "ny", "nz"] {
        let _ = writeln!(header, "property float {p}");
    }
    header.push_str(if texture.is_some() { PLY_UVS } else { PLY_COLORS });
    let _ = write!(header, "element face {triangles}\nproperty list uchar int vertex_indices\nend_header\n");
    header
}

pub(super) fn ply_face(indices: [u32; 3]) -> [u8; 13] {
    let mut face = [3u8; 13];
    for (k, i) in indices.into_iter().enumerate() {
        face[1 + 4 * k..5 + 4 * k].copy_from_slice(&i.to_le_bytes());
    }
    face
}

fn write_ply(path: Option<&Path>, scene: &Scene, parts: &[ModelPart], offset: Vec3, texture: Option<String>) -> Result<Measure> {
    let vertices: usize = parts.iter().map(|p| scene.mesh(p.mesh).positions.len()).sum();
    let triangles: usize = parts.iter().map(|p| scene.mesh(p.mesh).triangle_count()).sum();
    let mut out: Box<dyn Write> = match path {
        Some(path) => Box::new(BufWriter::with_capacity(1 << 20, fs::File::create(path)?)),
        None => Box::new(std::io::sink()),
    };
    out.write_all(ply_header(vertices, triangles, texture.as_deref()).as_bytes())?;

    let mut points = Vec::with_capacity(vertices);
    let (mut min, mut max) = (Vec3::INFINITY, Vec3::NEG_INFINITY);
    let mut vertex = Vec::with_capacity(32);
    let mut baked: HashMap<rrender_model::TextureId, Mips> = HashMap::new();
    for part in parts {
        let m = scene.mesh(part.mesh);
        let colors = if texture.is_none() && path.is_some() { vertex_colors(scene, part, &mut baked) } else { Vec::new() };
        let placed = part.local != Affine3A::IDENTITY;
        let normal_matrix = part.local.matrix3.inverse().transpose();
        let mm = |p: Vec3| (if placed { part.local.transform_point3(p) } else { p } + offset) * 1000.0;
        for (i, &p) in m.positions.iter().enumerate() {
            let (p, n) = (mm(p), if placed { (normal_matrix * m.normals[i]).normalize_or(Vec3::Y) } else { m.normals[i] });
            (min, max) = (min.min(p), max.max(p));
            points.push(p);
            vertex.clear();
            for x in p.to_array().into_iter().chain(n.to_array()) {
                vertex.extend_from_slice(&x.to_le_bytes());
            }
            if texture.is_some() {
                vertex.extend_from_slice(&m.uvs[i].x.to_le_bytes());
                vertex.extend_from_slice(&(1.0 - m.uvs[i].y).to_le_bytes());
            } else {
                vertex.extend_from_slice(colors.get(i).unwrap_or(&[0; 3]));
            }
            out.write_all(&vertex)?;
        }
    }
    let mut base = 0u32;
    for part in parts {
        let m = scene.mesh(part.mesh);
        let flip = part.local.matrix3.determinant() < 0.0;
        for t in m.indices.as_chunks::<3>().0 {
            let t = if flip { [t[0], t[2], t[1]] } else { *t };
            out.write_all(&ply_face(t.map(|i| base + i)))?;
        }
        base += m.positions.len() as u32;
    }
    out.flush()?;
    Ok(Measure { min, max, points })
}

fn vertex_colors(scene: &Scene, part: &ModelPart, baked: &mut HashMap<rrender_model::TextureId, Mips>) -> Vec<[u8; 3]> {
    let m = scene.mesh(part.mesh);
    let material = scene.material(part.material);
    let mut colors = vec![material.base_color; m.positions.len()];
    if m.colors.len() == colors.len() {
        for (c, v) in colors.iter_mut().zip(&m.colors) {
            *c *= v.truncate();
        }
    }
    if let Some(t) = material.base_color_texture
        && m.uvs.len() == colors.len()
    {
        let mips = baked.entry(t).or_insert_with(|| Mips::new(&scene.textures()[t.0 as usize]));
        let uv = |i: u32| m.uvs[i as usize] * material.uv_scale;
        let (mut length, mut edges) = (vec![0.0f32; colors.len()], vec![0u32; colors.len()]);
        for t in m.indices.as_chunks::<3>().0 {
            for (a, b) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
                let l = (uv(a) - uv(b)).length();
                for v in [a, b] {
                    (length[v as usize], edges[v as usize]) = (length[v as usize] + l, edges[v as usize] + 1);
                }
            }
        }
        for (i, c) in colors.iter_mut().enumerate() {
            *c *= mips.sample(uv(i as u32), length[i] / edges[i].max(1) as f32);
        }
    }
    colors.into_iter().map(rrender_model::color::linear_to_srgb8).collect()
}

struct Mips(Vec<(u32, u32, Vec<Vec3>)>);

impl Mips {
    fn new(t: &rrender_model::Texture) -> Self {
        let linear = rrender_model::color::srgb8_to_linear;
        let full: Vec<Vec3> = t.data.as_chunks::<4>().0.iter().map(|p| Vec3::new(linear(p[0]), linear(p[1]), linear(p[2]))).collect();
        let mut levels = vec![(t.width, t.height, full)];
        loop {
            let (w, h, last) = levels.last().expect("one level");
            if *w == 1 && *h == 1 {
                break;
            }
            let (nw, nh) = ((w / 2).max(1), (h / 2).max(1));
            let at = |x: u32, y: u32| last[(y.min(h - 1) * w + x.min(w - 1)) as usize];
            let next = (0..nh)
                .flat_map(|y| (0..nw).map(move |x| (x, y)))
                .map(|(x, y)| (at(2 * x, 2 * y) + at(2 * x + 1, 2 * y) + at(2 * x, 2 * y + 1) + at(2 * x + 1, 2 * y + 1)) * 0.25)
                .collect();
            levels.push((nw, nh, next));
        }
        Self(levels)
    }

    fn sample(&self, uv: Vec2, footprint: f32) -> Vec3 {
        let texels = footprint * self.0[0].0.max(self.0[0].1) as f32;
        let level = if texels > 1.0 { (texels.log2() as usize).min(self.0.len() - 1) } else { 0 };
        let (w, h, data) = &self.0[level];
        let p = (uv - uv.floor()) * Vec2::new(*w as f32, *h as f32) - 0.5;
        let (x0, y0) = (p.x.floor(), p.y.floor());
        let (fx, fy) = (p.x - x0, p.y - y0);
        let at = |x: f32, y: f32| data[((y as i64).rem_euclid(*h as i64) * *w as i64 + (x as i64).rem_euclid(*w as i64)) as usize];
        let top = at(x0, y0).lerp(at(x0 + 1.0, y0), fx);
        let bottom = at(x0, y0 + 1.0).lerp(at(x0 + 1.0, y0 + 1.0), fx);
        top.lerp(bottom, fy)
    }
}

pub fn write_models_info(dir: impl AsRef<Path>, infos: &[ModelInfo]) -> Result<()> {
    let mut sorted = infos.to_vec();
    sorted.sort_by_key(|i| i.obj_id);
    let entries: Vec<String> = sorted
        .iter()
        .map(|i| {
            let mut symmetries = String::new();
            if !i.symmetry.continuous.is_empty() {
                let axes: Vec<String> =
                    i.symmetry.continuous.iter().map(|&(axis, at)| format!("{{\"axis\": {}, \"offset\": {}}}", plain(axis), mm(at))).collect();
                let _ = write!(symmetries, ", \"symmetries_continuous\": [{}]", axes.join(", "));
            }
            if !i.symmetry.discrete.is_empty() {
                let transforms: Vec<String> = i.symmetry.discrete.iter().map(matrix4).collect();
                let _ = write!(symmetries, ", \"symmetries_discrete\": [{}]", transforms.join(", "));
            }
            if let Some(a) = &i.links {
                let _ = write!(symmetries, ", {}", articulation_json(i.obj_id, a));
            }
            if let Some(a) = &i.assembly {
                let _ = write!(symmetries, ", {}", assembly_json(a, i.links.as_ref()));
            }
            format!(
                "  \"{}\": {{\"diameter\": {}, \"min_x\": {}, \"min_y\": {}, \"min_z\": {}, \"size_x\": {}, \"size_y\": {}, \"size_z\": {}{symmetries}}}",
                i.obj_id,
                num(i.diameter),
                num(i.min.x),
                num(i.min.y),
                num(i.min.z),
                num(i.size.x),
                num(i.size.y),
                num(i.size.z)
            )
        })
        .collect();
    fs::create_dir_all(dir.as_ref())?;
    super::write_whole(&dir.as_ref().join("models_info.json"), &format!("{{\n{}\n}}\n", entries.join(",\n")))
}

fn articulation_json(obj_id: u32, a: &Articulation) -> String {
    let links: Vec<String> = a.links.iter().map(|l| format!("\"{l}\"")).collect();
    let joints: Vec<String> = a
        .joints
        .iter()
        .map(|j| {
            let (kind, scale, pitch) = match j.kind {
                _ if j.continuous() => ("continuous", 1.0, String::new()),
                JointKind::Revolute => ("revolute", 1.0, String::new()),
                JointKind::Prismatic => ("prismatic", 1000.0, String::new()),
                JointKind::Screw { pitch } => ("screw", 1.0, format!(", \"pitch\": {}", num(pitch * 1000.0))),
            };
            let limits = if j.continuous() { "null".to_string() } else { format!("[{}, {}]", num(j.limits.start * scale), num(j.limits.end * scale)) };
            let mimic = j.mimic.map_or_else(String::new, |m| {
                let (own, driver) = (unit(j.kind), unit(a.joints[m.joint].kind));
                format!(
                    ", \"mimic\": {{\"joint\": {}, \"multiplier\": {}, \"offset\": {}}}",
                    m.joint,
                    num(m.multiplier * own / driver),
                    num(m.offset * own)
                )
            });
            format!(
                "{{\"name\": \"{}\", \"type\": \"{kind}\"{pitch}, \"parent\": {}, \"child\": {}, \"axis\": {}, \"origin\": {}, \"limits\": {limits}{mimic}}}",
                j.name,
                j.parent,
                j.child,
                plain(j.axis),
                mm(j.origin)
            )
        })
        .collect();
    format!("\"urdf\": \"obj_{obj_id:06}.urdf\", \"links\": [{}], \"joints\": [{}]", links.join(", "), joints.join(", "))
}

fn unit(kind: JointKind) -> f32 {
    if kind == JointKind::Prismatic { 1000.0 } else { 1.0 }
}

fn assembly_json(a: &Assembly, links: Option<&Articulation>) -> String {
    let members: Vec<String> = a
        .members
        .iter()
        .map(|m| {
            let link = links.and_then(|l| l.links.get(m.link)).map_or("base", String::as_str);
            let joints = if m.joints.is_empty() {
                String::new()
            } else {
                let names: Vec<String> =
                    m.joints.iter().map(|(_, k)| format!("\"{}\"", links.map_or("", |l| l.joints[*k].name.as_str()))).collect();
                format!(", \"joints\": [{}]", names.join(", "))
            };
            format!(
                "{{\"member\": {}, \"obj_id\": {}, \"link\": \"{link}\", \"R_p2m\": {}, \"t_p2m\": {}{joints}}}",
                m.index,
                m.obj_id,
                rotation(&m.at),
                mm(m.at.translation.into())
            )
        })
        .collect();
    format!("\"assembly\": {{\"kind\": \"{}\", \"complete\": {}, \"members\": [{}]}}", a.kind, a.complete, members.join(", "))
}

const LEAF: usize = 16;

struct Cluster {
    min: Vec3,
    max: Vec3,
    points: std::ops::Range<usize>,
    halves: Option<(usize, usize)>,
}

fn cluster(points: &mut [Vec3], range: std::ops::Range<usize>, clusters: &mut Vec<Cluster>) -> usize {
    let own = &mut points[range.clone()];
    let (min, max) = own.iter().fold((Vec3::INFINITY, Vec3::NEG_INFINITY), |(lo, hi), &p| (lo.min(p), hi.max(p)));
    let id = clusters.len();
    clusters.push(Cluster { min, max, points: range.clone(), halves: None });
    if own.len() > LEAF {
        let axis = (max - min).max_position();
        let half = own.len() / 2;
        own.select_nth_unstable_by(half, |a, b| a[axis].total_cmp(&b[axis]));
        let mid = range.start + half;
        let halves = (cluster(points, range.start..mid, clusters), cluster(points, mid..range.end, clusters));
        clusters[id].halves = Some(halves);
    }
    id
}

fn farthest_possible(a: &Cluster, b: &Cluster) -> f32 {
    (a.max - b.min).max(b.max - a.min).length_squared()
}

fn farthest_pair(points: &[Vec3], clusters: &[Cluster], a: usize, b: usize, best: &mut f32) {
    let (ca, cb) = (&clusters[a], &clusters[b]);
    if farthest_possible(ca, cb) <= *best {
        return;
    }
    let mut pairs = match (ca.halves, cb.halves) {
        (None, None) => {
            for p in &points[ca.points.clone()] {
                for q in &points[cb.points.clone()] {
                    *best = best.max(p.distance_squared(*q));
                }
            }
            return;
        }
        (Some((l, r)), _) if a == b => vec![(l, r), (l, l), (r, r)],
        (Some((l, r)), other) if other.is_none() || ca.points.len() >= cb.points.len() => vec![(l, b), (r, b)],
        (_, Some((l, r))) => vec![(a, l), (a, r)],
        (Some(_), None) => unreachable!("handled by the arm above"),
    };
    pairs.sort_by(|x, y| farthest_possible(&clusters[y.0], &clusters[y.1]).total_cmp(&farthest_possible(&clusters[x.0], &clusters[x.1])));
    for (x, y) in pairs {
        farthest_pair(points, clusters, x, y, best);
    }
}

fn diameter(points: &[Vec3]) -> f32 {
    let Some(&first) = points.first() else { return 0.0 };
    let farthest_from =
        |from: Vec3| points.iter().copied().max_by(|a, b| a.distance_squared(from).total_cmp(&b.distance_squared(from))).unwrap_or(from);
    let end = farthest_from(first);
    let mut best = end.distance_squared(farthest_from(end));
    let mut sorted = points.to_vec();
    let mut clusters = Vec::new();
    let root = cluster(&mut sorted, 0..points.len(), &mut clusters);
    farthest_pair(&sorted, &clusters, root, root, &mut best);
    best.sqrt()
}

#[cfg(test)]
mod tests {
    use super::*;
    use rrender_model::Rng;
    use rrender_model::articulation::Joint;

    fn by_every_pair(points: &[Vec3]) -> f32 {
        let mut best = 0.0f32;
        for (i, a) in points.iter().enumerate() {
            for b in &points[i + 1..] {
                best = best.max(a.distance_squared(*b));
            }
        }
        best.sqrt()
    }

    #[test]
    fn the_diameter_is_the_largest_distance_between_two_points() {
        let mut rng = Rng::new(11);
        let mut signed = |scale: f32| (rng.f32() * 2.0 - 1.0) * scale;
        let slab: Vec<Vec3> = (0..6000).map(|_| Vec3::new(signed(120.0), signed(4.0), signed(60.0))).collect();
        let ball: Vec<Vec3> = (0..5000).map(|_| Vec3::new(signed(1.0), signed(1.0), signed(1.0)).normalize_or(Vec3::X) * 75.0).collect();
        let ring: Vec<Vec3> = (0..4096)
            .map(|i| (i as f32 * std::f32::consts::TAU / 4096.0).sin_cos())
            .map(|(s, c)| Vec3::new(50.0 * c, 0.0, 50.0 * s))
            .collect();
        let same = vec![Vec3::splat(3.0); 100];
        for points in [&slab, &ball, &ring, &same, &slab[..1].to_vec(), &slab[..17].to_vec()] {
            assert_eq!(diameter(points), by_every_pair(points), "{} points", points.len());
        }
        assert_eq!(diameter(&[]), 0.0);
        assert!((diameter(&ball) - 150.0).abs() < 0.5);
    }

    #[test]
    fn mimic_joints_are_written_in_millimetres_and_radians() {
        let slide = |name: &str, parent| Joint::prismatic(name, parent, parent + 1, Vec3::X, 0.0..0.1);
        let hinge = |name: &str, parent| Joint::revolute(name, parent, parent + 1, Vec3::Y, Vec3::ZERO, 0.0..1.0);
        let a = Articulation {
            links: (0..7).map(|l| format!("link{l}")).collect(),
            joints: vec![
                hinge("turn", 0),
                slide("push", 1),
                slide("push_by_turn", 2).mimic(0, 0.02, 0.005),
                hinge("turn_by_push", 3).mimic(1, 4.0, 0.25),
                slide("push_by_push", 4).mimic(1, -1.0, 0.005),
                hinge("turn_by_turn", 5).mimic(0, -1.0, 0.25),
            ],
        };
        let json: serde_json::Value = serde_json::from_str(&format!("{{{}}}", articulation_json(1, &a))).unwrap();
        let mimic = |j: usize| {
            let m = &json["joints"][j]["mimic"];
            (m["joint"].as_u64().unwrap(), m["multiplier"].as_f64().unwrap() as f32, m["offset"].as_f64().unwrap() as f32)
        };
        let expect = |j: usize, driver: u64, multiplier: f32, offset: f32, units: &str| {
            let (d, m, o) = mimic(j);
            assert!(d == driver && (m - multiplier).abs() < 1e-5 * multiplier.abs() && (o - offset).abs() < 1e-5, "{units}: {m}, {o}");
        };
        expect(2, 0, 20.0, 5.0, "mm per radian, mm");
        expect(3, 1, 0.004, 0.25, "radians per mm, radians");
        expect(4, 1, -1.0, 5.0, "mm per mm, mm");
        expect(5, 0, -1.0, 0.25, "radians per radian, radians");
        assert!(json["joints"][0].get("mimic").is_none());
    }
}
