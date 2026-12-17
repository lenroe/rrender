use std::collections::HashMap;

use glam::{Vec2, Vec3, Vec4};
use rrender_industrial::mesh::convex_hull;
use rrender_model::{Aabb, AlphaMode, Model, Rng, Texture, TextureId, color};

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Shape {
    pub size: Vec3,
    pub triangles: usize,
    pub components: usize,
    pub islands: Vec<f32>,
    pub plane: bool,
    pub flatness: f32,
    pub open_edges: f32,
    pub degenerate: f32,
    pub surface: Surface,
    pub upright: bool,
    pub textures: usize,
    pub texture_size: u32,
}

impl Shape {
    pub fn measure(model: &Model) -> Self {
        let tri: Vec<[Vec3; 3]> = model
            .pieces
            .iter()
            .flat_map(|p| {
                p.mesh.indices.as_chunks::<3>().0.iter().map(|t| t.map(|i| p.local.transform_point3(p.mesh.positions[i as usize])))
            })
            .collect();
        let bounds = tri.iter().flatten().fold(Aabb::EMPTY, |b, &p| b.grow(p));
        let size = bounds.max - bounds.min;
        let extent = size.max_element().max(1e-9);
        let area: Vec<f32> = tri.iter().map(|t| 0.5 * (t[1] - t[0]).cross(t[2] - t[0]).length()).collect();
        let total = area.iter().sum::<f32>().max(1e-12);

        let cell = extent * 1e-4;
        let mut ids: HashMap<[i64; 3], u32> = HashMap::new();
        let welded: Vec<[u32; 3]> = tri
            .iter()
            .map(|t| {
                t.map(|p| {
                    let key = (p / cell).round().as_i64vec3().to_array();
                    let n = ids.len() as u32;
                    *ids.entry(key).or_insert(n)
                })
            })
            .collect();
        let mut sets = Sets::new(ids.len());
        let mut edges: HashMap<(u32, u32), u32> = HashMap::new();
        let mut degenerate = 0;
        for (t, &a) in welded.iter().zip(&area) {
            if a <= (extent * 1e-5).powi(2) || t[0] == t[1] || t[1] == t[2] || t[0] == t[2] {
                degenerate += 1;
                continue;
            }
            sets.join(t[0], t[1]);
            sets.join(t[1], t[2]);
            for (a, b) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
                *edges.entry((a.min(b), a.max(b))).or_default() += 1;
            }
        }
        let open_edges = edges.values().filter(|&&n| n == 1).count() as f32 / edges.len().max(1) as f32;

        let mut component: HashMap<u32, (f32, Aabb)> = HashMap::new();
        let mut of_triangle = Vec::with_capacity(tri.len());
        for ((t, w), &a) in tri.iter().zip(&welded).zip(&area) {
            let root = sets.root(w[0]);
            let c = component.entry(root).or_insert((0.0, Aabb::EMPTY));
            c.0 += a;
            c.1 = t.iter().fold(c.1, |b, &p| b.grow(p));
            of_triangle.push(root);
        }
        let parts: Vec<(f32, Aabb)> = component.values().copied().collect();
        let islands = islands(&parts, 0.02 * extent, total);
        let plane = parts.iter().enumerate().any(|(k, &(_, b))| {
            let rest = parts.iter().enumerate().filter(|&(j, _)| j != k).fold(Aabb::EMPTY, |r, (_, p)| r.union(p.1));
            is_plane(b, rest, bounds)
        }) || face_plane(&tri, &area, bounds);

        let mut textures: Vec<u32> = model.materials.iter().filter_map(|m| m.base_color_texture.map(|t| t.0)).collect();
        textures.sort_unstable();
        textures.dedup();
        let texture_size = textures.iter().map(|&t| model.textures[t as usize].width.max(model.textures[t as usize].height)).max();
        let mut sorted = size.to_array();
        sorted.sort_by(f32::total_cmp);
        Shape {
            size,
            triangles: tri.len(),
            components: parts.len(),
            islands,
            plane,
            flatness: sorted[0] / extent,
            open_edges,
            degenerate: degenerate as f32 / tri.len().max(1) as f32,
            surface: Surface::measure(model),
            upright: stands(&tri, &area, bounds),
            textures: textures.len(),
            texture_size: texture_size.unwrap_or(0),
        }
    }
}

struct Sets(Vec<u32>);

impl Sets {
    fn new(n: usize) -> Self {
        Self((0..n as u32).collect())
    }

    fn root(&mut self, mut i: u32) -> u32 {
        while self.0[i as usize] != i {
            let up = self.0[self.0[i as usize] as usize];
            self.0[i as usize] = up;
            i = up;
        }
        i
    }

    fn join(&mut self, a: u32, b: u32) {
        let (a, b) = (self.root(a), self.root(b));
        if a != b {
            self.0[a as usize] = b;
        }
    }
}

fn islands(parts: &[(f32, Aabb)], gap: f32, total: f32) -> Vec<f32> {
    let mut order: Vec<usize> = (0..parts.len()).collect();
    order.sort_by(|&a, &b| parts[a].1.min.x.total_cmp(&parts[b].1.min.x));
    let mut sets = Sets::new(parts.len());
    for (k, &a) in order.iter().enumerate() {
        let ba = parts[a].1;
        for &b in &order[k + 1..] {
            let bb = parts[b].1;
            if bb.min.x > ba.max.x + gap {
                break;
            }
            let near = (bb.min - gap).cmple(ba.max).all() && (ba.min - gap).cmple(bb.max).all();
            if near {
                sets.join(a as u32, b as u32);
            }
        }
    }
    let mut area: HashMap<u32, f32> = HashMap::new();
    for (i, p) in parts.iter().enumerate() {
        *area.entry(sets.root(i as u32)).or_default() += p.0;
    }
    let mut shares: Vec<f32> = area.into_values().map(|a| a / total).collect();
    shares.sort_by(|a, b| b.total_cmp(a));
    shares
}

fn is_plane(b: Aabb, rest: Aabb, all: Aabb) -> bool {
    if rest.is_empty() {
        return false;
    }
    let (d, r) = (b.max - b.min, rest.max - rest.min);
    let thin = (0..3).min_by(|&i, &j| d[i].total_cmp(&d[j])).expect("three axes");
    let (i, j) = ((thin + 1) % 3, (thin + 2) % 3);
    let eps = 0.01 * (all.max - all.min).max_element();
    let at_boundary = b.min[thin] <= all.min[thin] + eps || b.max[thin] >= all.max[thin] - eps;
    d[thin] < 0.1 * d[i].min(d[j]) && at_boundary && d[i] >= 1.3 * r[i] && d[j] >= 1.3 * r[j]
}

fn face_plane(tri: &[[Vec3; 3]], area: &[f32], bounds: Aabb) -> bool {
    let eps = 0.002 * (bounds.max - bounds.min).max_element();
    (0..6).any(|face| {
        let (axis, at) = (face % 3, if face < 3 { bounds.min[face % 3] } else { bounds.max[face % 3] });
        let (mut on, mut rest, mut covered) = (Aabb::EMPTY, Aabb::EMPTY, 0.0);
        for (t, &a) in tri.iter().zip(area) {
            if t.iter().all(|p| (p[axis] - at).abs() < eps) {
                on = t.iter().fold(on, |b, &p| b.grow(p));
                covered += a;
            } else {
                rest = t.iter().fold(rest, |b, &p| b.grow(p));
            }
        }
        if on.is_empty() || rest.is_empty() {
            return false;
        }
        let (i, j) = ((axis + 1) % 3, (axis + 2) % 3);
        let (d, r) = (on.max - on.min, rest.max - rest.min);
        covered > 0.5 * d[i] * d[j] && d[i] >= 1.3 * r[i] && d[j] >= 1.3 * r[j]
    })
}

fn stands(tri: &[[Vec3; 3]], area: &[f32], bounds: Aabb) -> bool {
    let extent = (bounds.max - bounds.min).max_element();
    let total: f32 = area.iter().sum();
    if total <= 0.0 {
        return false;
    }
    let center = tri.iter().zip(area).fold(Vec3::ZERO, |c, (t, &a)| c + (t[0] + t[1] + t[2]) / 3.0 * a) / total;
    let feet: Vec<Vec2> = tri.iter().flatten().filter(|p| p.y < bounds.min.y + 0.01 * extent).map(|p| Vec2::new(p.x, p.z)).collect();
    let hull = convex_hull(&feet);
    if hull.len() < 3 {
        return false;
    }
    let c = Vec2::new(center.x, center.z);
    hull.iter().zip(hull.iter().cycle().skip(1)).all(|(&a, &b)| (b - a).perp_dot(c - a) / (b - a).length().max(1e-12) > 0.02 * extent)
}

const SAMPLES: usize = 4096;

#[derive(Clone, Copy, Debug, Default)]
struct Seen {
    area: f32,
    opaque: f32,
    emissive: f32,
    textured: f32,
    luminance: f32,
    squares: f32,
}

#[derive(Clone, Copy, Debug, Default)]
struct Spread {
    area: f32,
    sum: Vec3,
    squares: Vec3,
}

impl Spread {
    fn add(&mut self, w: f32, linear: Vec3) {
        let c = linear.clamp(Vec3::ZERO, Vec3::ONE).map(color::linear_to_srgb);
        (self.area, self.sum, self.squares) = (self.area + w, self.sum + w * c, self.squares + w * c * c);
    }

    fn deviation(&self) -> f32 {
        if self.area <= 0.0 {
            return 0.0;
        }
        let mean = self.sum / self.area;
        (self.squares / self.area - mean * mean).max(Vec3::ZERO).element_sum().sqrt()
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Surface {
    pub textured: f32,
    pub transparent: f32,
    pub emissive: f32,
    pub color_spread: f32,
    pub vertex_colored: f32,
    pub vertex_color_spread: f32,
}

impl Surface {
    pub fn measure(model: &Model) -> Self {
        let mut tri: Vec<[Vec3; 3]> = Vec::new();
        let mut uvs: Vec<Option<[Vec2; 3]>> = Vec::new();
        let mut colors: Vec<Option<[Vec4; 3]>> = Vec::new();
        let mut material = Vec::new();
        for p in &model.pieces {
            let m = &p.mesh;
            let (has_uvs, has_colors) = (m.uvs.len() == m.positions.len(), m.colors.len() == m.positions.len());
            for t in m.indices.as_chunks::<3>().0 {
                tri.push(t.map(|i| p.local.transform_point3(m.positions[i as usize])));
                uvs.push(has_uvs.then(|| t.map(|i| m.uvs[i as usize])));
                colors.push(has_colors.then(|| t.map(|i| m.colors[i as usize])));
                material.push(p.material);
            }
        }
        let area: Vec<f32> = tri.iter().map(|t| 0.5 * (t[1] - t[0]).cross(t[2] - t[0]).length()).collect();
        let total = area.iter().sum::<f32>().max(1e-12);
        let mut seen = vec![Seen::default(); model.materials.len()];
        let (mut color, mut vertex) = (Spread::default(), Spread::default());
        let mut rng = Rng::new(1);
        for (((&m, &a), uv), vc) in material.iter().zip(&area).zip(&uvs).zip(&colors) {
            let mat = &model.materials[m];
            let s = &mut seen[m];
            s.area += a;
            let texture = |t: Option<TextureId>| t.zip(*uv).map(|(t, uv)| (&model.textures[t.0 as usize], uv));
            let (base, emission) = (texture(mat.base_color_texture), texture(mat.emission_texture));
            let glow = (mat.emission * mat.emission_strength).max_element();
            let samples = ((SAMPLES as f32 * a / total).round() as usize).clamp(1, SAMPLES);
            for _ in 0..samples {
                let w = a / samples as f32;
                let (r1, r2) = (rng.f32().sqrt(), rng.f32());
                let (b0, b1, b2) = (1.0 - r1, r1 * (1.0 - r2), r1 * r2);
                let at = |uv: [Vec2; 3]| uv[0] * b0 + uv[1] * b1 + uv[2] * b2;
                let luminance = |p: [u8; 4]| (0.2126 * p[0] as f32 + 0.7152 * p[1] as f32 + 0.0722 * p[2] as f32) / 255.0;
                let (seen_luminance, alpha, rgb) = match base {
                    Some((t, uv)) => {
                        let p = texel(t, at(uv));
                        (Some(luminance(p)), p[3] as f32 / 255.0, Vec3::new(p[0] as f32, p[1] as f32, p[2] as f32) / 255.0)
                    }
                    None => (None, 1.0, Vec3::ONE),
                };
                let painted = vc.map(|c| c[0] * b0 + c[1] * b1 + c[2] * b2);
                if let Some(c) = painted {
                    vertex.add(w, c.truncate());
                }
                color.add(w, mat.base_color * rgb.map(color::srgb_to_linear) * painted.map_or(Vec3::ONE, Vec4::truncate));
                if glow * emission.map_or(1.0, |(t, uv)| luminance(texel(t, at(uv)))) > 0.05 {
                    s.emissive += w;
                }
                let alpha = alpha * painted.map_or(1.0, |c| c.w);
                let opaque = match mat.alpha_mode {
                    AlphaMode::Opaque => f32::from(u8::from(mat.transmission <= 0.5)),
                    AlphaMode::Mask(cutoff) => f32::from(u8::from(mat.alpha * alpha >= cutoff)),
                    AlphaMode::Blend => mat.alpha * alpha,
                };
                s.opaque += w * opaque;
                if let Some(l) = seen_luminance {
                    (s.textured, s.luminance, s.squares) = (s.textured + w, s.luminance + w * l, s.squares + w * l * l);
                }
            }
        }
        let textured = model
            .materials
            .iter()
            .zip(&seen)
            .filter(|(m, s)| {
                let varies = s.textured > 0.0 && (s.squares / s.textured - (s.luminance / s.textured).powi(2)).max(0.0).sqrt() >= 0.02;
                varies || m.normal_texture.is_some() || m.metallic_roughness_texture.is_some()
            })
            .map(|(_, s)| s.area)
            .sum::<f32>()
            / total;
        Self {
            textured,
            transparent: seen.iter().map(|s| s.area - s.opaque).sum::<f32>() / total,
            emissive: seen.iter().map(|s| s.emissive).sum::<f32>() / total,
            color_spread: color.deviation(),
            vertex_colored: vertex.area / total,
            vertex_color_spread: vertex.deviation(),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Appearance {
    Textured,
    VertexColored,
    MultiColored,
    Bare,
}

pub const TEXTURED: f32 = 0.1;
const VERTEX_COLORED: f32 = 0.1;
const VERTEX_COLOR_SPREAD: f32 = 0.03;
const COLOR_SPREAD: f32 = 0.06;

impl Appearance {
    pub fn of(s: &Surface) -> Self {
        if s.textured >= TEXTURED {
            Self::Textured
        } else if s.vertex_colored >= VERTEX_COLORED && s.vertex_color_spread >= VERTEX_COLOR_SPREAD {
            Self::VertexColored
        } else if s.color_spread >= COLOR_SPREAD {
            Self::MultiColored
        } else {
            Self::Bare
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Textured => "textured",
            Self::VertexColored => "vertex-colored",
            Self::MultiColored => "multi-colored",
            Self::Bare => "bare",
        }
    }
}

pub(super) fn texel(t: &Texture, uv: Vec2) -> [u8; 4] {
    let f = uv - uv.floor();
    let (x, y) = (((f.x * t.width as f32) as u32).min(t.width - 1), ((f.y * t.height as f32) as u32).min(t.height - 1));
    let i = ((y * t.width + x) * 4) as usize;
    [t.data[i], t.data[i + 1], t.data[i + 2], t.data[i + 3]]
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::Affine3A;
    use rrender_model::{Material, Mesh, Piece};
    use std::sync::Arc;

    fn model(meshes: Vec<(Mesh, Affine3A)>) -> Model {
        let mut m = Model::default();
        m.materials.push(Material::default());
        m.pieces = meshes.into_iter().map(|(mesh, at)| Piece { local: at, ..Piece::new(mesh, 0) }).collect();
        m
    }

    #[test]
    fn shapes_tell_packs_and_planes_from_objects() {
        let cube = |at: Vec3| (Mesh::cuboid(Vec3::splat(0.1)), Affine3A::from_translation(at));
        let one = Shape::measure(&model(vec![cube(Vec3::ZERO)]));
        assert_eq!((one.components, one.islands.len(), one.plane), (1, 1, false));
        assert!(one.upright && one.open_edges < 0.01 && (one.flatness - 1.0).abs() < 1e-5, "{one:?}");

        let pack = Shape::measure(&model(vec![cube(Vec3::ZERO), cube(Vec3::new(0.3, 0.0, 0.0)), cube(Vec3::new(0.6, 0.0, 0.0))]));
        assert_eq!(pack.islands.len(), 3, "{pack:?}");

        let floor = (Mesh::cuboid(Vec3::new(0.4, 0.002, 0.4)), Affine3A::from_translation(Vec3::new(0.0, -0.051, 0.0)));
        assert!(Shape::measure(&model(vec![cube(Vec3::ZERO), floor.clone()])).plane);
        let mut joined = Mesh::default();
        joined.append_transformed(&Mesh::cuboid(Vec3::splat(0.1)), Affine3A::IDENTITY);
        joined.append_transformed(&Mesh::plane(0.4, 1.0), Affine3A::from_translation(Vec3::new(0.0, -0.05, 0.0)));
        assert!(Shape::measure(&model(vec![(joined, Affine3A::IDENTITY)])).plane);
        let base = (Mesh::cuboid(Vec3::new(0.12, 0.01, 0.12)), Affine3A::from_translation(Vec3::new(0.0, -0.055, 0.0)));
        assert!(!Shape::measure(&model(vec![cube(Vec3::ZERO), base])).plane);

        let sheet = Shape::measure(&model(vec![(Mesh::plane(0.2, 1.0), Affine3A::IDENTITY)]));
        assert!(sheet.flatness < 0.01 && sheet.open_edges > 0.7, "{sheet:?}");
        let edge = Shape::measure(&model(vec![(Mesh::cuboid(Vec3::splat(0.1)), Affine3A::from_rotation_z(std::f32::consts::FRAC_PI_4))]));
        assert!(!edge.upright);
    }

    #[test]
    fn appearances_tell_colors_of_their_own_from_bare_ones() {
        let cube = || Mesh::cuboid(Vec3::splat(0.1));
        let of = |m: &Model| Appearance::of(&Surface::measure(m));
        let mut plain = model(vec![(cube(), Affine3A::IDENTITY)]);
        assert_eq!(of(&plain), Appearance::Bare);
        plain.materials.push(Material::diffuse(Vec3::splat(0.75)));
        plain.pieces.push(Piece { local: Affine3A::from_translation(Vec3::X * 0.1), ..Piece::new(cube(), 1) });
        assert_eq!(of(&plain), Appearance::Bare);
        plain.materials[1].base_color = Vec3::new(0.6, 0.05, 0.05);
        assert_eq!(of(&plain), Appearance::MultiColored);
        let gradient: Vec<Vec4> = cube().positions.iter().map(|p| (*p * 5.0 + 0.5).extend(1.0)).collect();
        assert_eq!(of(&model(vec![(cube().with_colors(gradient), Affine3A::IDENTITY)])), Appearance::VertexColored);
        let one = vec![Vec4::new(0.2, 0.4, 0.8, 1.0); 24];
        assert_eq!(of(&model(vec![(cube().with_colors(one), Affine3A::IDENTITY)])), Appearance::Bare);
        let mut textured = model(vec![(cube(), Affine3A::IDENTITY)]);
        let noise: Vec<u8> = (0..64u32).flat_map(|i| [(i * 37 % 256) as u8, 90, 40, 255]).collect();
        textured.textures.push(Arc::new(Texture { width: 8, height: 8, data: noise }));
        textured.materials[0].base_color_texture = Some(TextureId(0));
        assert_eq!(of(&textured), Appearance::Textured);
    }

    #[test]
    fn hulls_are_counter_clockwise() {
        let h = convex_hull(&[Vec2::ZERO, Vec2::X, Vec2::ONE, Vec2::Y, Vec2::splat(0.5)]);
        assert_eq!(h.len(), 4);
        let area: f32 = h.iter().zip(h.iter().cycle().skip(1)).map(|(a, b)| a.perp_dot(*b)).sum::<f32>() * 0.5;
        assert!((area - 1.0).abs() < 1e-6);
    }
}
