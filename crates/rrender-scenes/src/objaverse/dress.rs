use std::collections::HashMap;
use std::path::Path;
use std::sync::Arc;

use glam::{Affine3A, Vec2, Vec3};
use serde_json::Value;

use rrender_model::{Aabb, FinishLayer, Material, Mesh, Model, Rng, Texture, TextureId, color};

use super::measure::Appearance;
use super::seed;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Stuff {
    Wood,
    Fabric,
    Metal,
    Stone,
}

const DRESSES: &[(&str, Stuff)] = &[
    ("black_walnut_veneer_02", Stuff::Wood),
    ("cherry_veneer", Stuff::Wood),
    ("flamed_black_veneer", Stuff::Wood),
    ("japanese_sycamore", Stuff::Wood),
    ("silver_oak_veneer_01", Stuff::Wood),
    ("stained_pine", Stuff::Wood),
    ("walnut_veneer", Stuff::Wood),
    ("white_oak_veneer", Stuff::Wood),
    ("wood_table_001", Stuff::Wood),
    ("floral_jacquard", Stuff::Fabric),
    ("scuba_suede", Stuff::Fabric),
    ("velour_velvet", Stuff::Fabric),
    ("green_metal_rust", Stuff::Metal),
    ("brushed_concrete", Stuff::Stone),
    ("white_plaster_02", Stuff::Stone),
];
const STUFF_WEIGHTS: [(Stuff, f32); 4] = [(Stuff::Wood, 0.5), (Stuff::Fabric, 0.3), (Stuff::Metal, 0.1), (Stuff::Stone, 0.1)];

const TEXTURE_PROBABILITY: f32 = 0.35;
const METAL_PROBABILITY: f32 = 0.12;

const PALETTE: &[([f32; 3], f32)] = &[
    ([0.93, 0.93, 0.91], 3.0),
    ([0.88, 0.84, 0.74], 1.0),
    ([0.68, 0.68, 0.67], 1.5),
    ([0.42, 0.42, 0.42], 1.5),
    ([0.18, 0.18, 0.19], 1.5),
    ([0.05, 0.05, 0.05], 2.0),
    ([0.72, 0.13, 0.11], 1.0),
    ([0.45, 0.08, 0.09], 0.5),
    ([0.90, 0.45, 0.12], 0.6),
    ([0.93, 0.78, 0.22], 0.6),
    ([0.22, 0.50, 0.27], 0.7),
    ([0.40, 0.42, 0.22], 0.4),
    ([0.10, 0.45, 0.50], 0.5),
    ([0.16, 0.32, 0.66], 0.9),
    ([0.10, 0.14, 0.30], 0.6),
    ([0.58, 0.72, 0.86], 0.5),
    ([0.40, 0.26, 0.52], 0.4),
    ([0.90, 0.62, 0.68], 0.5),
    ([0.40, 0.26, 0.16], 0.8),
    ([0.76, 0.62, 0.44], 0.7),
];

const METALS: &[[f32; 3]] = &[[0.56, 0.57, 0.58], [0.91, 0.92, 0.92], [0.91, 0.78, 0.42], [0.95, 0.64, 0.54]];

const DENSITY: std::ops::Range<f32> = 1.0..8.0;

pub fn dressed(mut model: Model, appearance: Appearance, uid: &str, assets: &Path) -> Model {
    if appearance != Appearance::Bare {
        return model;
    }
    let mut rng = Rng::new(seed(uid));
    let bounds = model.bounds();
    model.textures.clear();
    let root = assets.join("polyhaven/textures");
    let sets: Vec<(&str, Stuff)> = DRESSES.iter().copied().filter(|(set, _)| root.join(set).join("diff.jpg").exists()).collect();
    let mut loaded: HashMap<&str, [Option<TextureId>; 3]> = HashMap::new();
    for k in 0..model.materials.len() {
        let stuff = rng.weighted(&STUFF_WEIGHTS);
        let candidates: Vec<&str> = sets.iter().filter(|s| s.1 == stuff).map(|s| s.0).collect();
        let picked = if rng.chance(TEXTURE_PROBABILITY) && !candidates.is_empty() {
            let set = *rng.choose(&candidates);
            let maps = *loaded.entry(set).or_insert_with(|| {
                ["diff", "arm", "nor_gl"].map(|name| {
                    let texture = crate::assets::shared_texture(&root.join(set).join(format!("{name}.jpg"))).ok()?;
                    model.textures.push(texture);
                    Some(TextureId(model.textures.len() as u32 - 1))
                })
            });
            maps[0].is_some().then_some((set, maps))
        } else {
            None
        };
        let textured = picked.is_some();
        let mut m = if let Some((set, maps)) = picked {
            texture_set_material(&mut model, k, stuff, (&root.join(set), maps), bounds, &mut rng)
        } else if rng.chance(METAL_PROBABILITY) {
            Material::metal(Vec3::from(*rng.choose(METALS)), rng.range(&(0.15..0.5)))
        } else {
            painted_material(&mut rng)
        };
        if !textured {
            for piece in model.pieces.iter_mut().filter(|p| p.material == k && !p.mesh.colors.is_empty()) {
                Arc::make_mut(&mut piece.mesh).colors.clear();
            }
        }
        if rng.chance(0.25) {
            m.finish.push(FinishLayer::scratches(rng.range(&(0.2..0.6))).scale(rng.log_range(&(0.01..0.04))));
        }
        if rng.chance(0.2) {
            m.finish.push(FinishLayer::smudges(rng.range(&(0.2..0.6))).scale(rng.log_range(&(0.06..0.2))));
        }
        model.materials[k] = m;
    }
    model
}

fn texture_set_material(
    model: &mut Model,
    k: usize,
    stuff: Stuff,
    (set, maps): (&Path, [Option<TextureId>; 3]),
    bounds: Aabb,
    rng: &mut Rng,
) -> Material {
    let base = maps[0].expect("a set with a base color");
    let texture = &model.textures[base.0 as usize];
    let span = set_span(set, texture);
    let scale = if stuff == Stuff::Fabric { rng.range(&(0.7..1.2)) } else { rng.range(&(0.5..1.0)) };
    let density = (texture.width as f32 / (span.x * scale)).clamp(DENSITY.start * 1000.0, DENSITY.end * 1000.0);
    let repeat = span * texture.width as f32 / (span.x * density);
    let room = (Vec2::ONE - Vec2::splat((bounds.max - bounds.min).max_element()) / repeat).max(Vec2::ZERO);
    let offset = Vec2::new(rng.f32(), rng.f32()) * room;
    for piece in model.pieces.iter_mut().filter(|p| p.material == k) {
        piece.mesh = Arc::new(box_projected(&piece.mesh, piece.local, bounds, repeat, offset));
    }
    let mut m = Material {
        base_color: Vec3::ONE,
        base_color_texture: Some(base),
        metallic_roughness_texture: maps[1],
        normal_texture: maps[2],
        ..Material::default()
    };
    (m.roughness, m.metallic) = if maps[1].is_some() { (1.0, 1.0) } else { (0.6, 0.0) };
    match stuff {
        Stuff::Wood if rng.chance(0.4) => (m.clearcoat, m.clearcoat_roughness) = (rng.range(&(0.5..1.0)), rng.range(&(0.02..0.15))),
        Stuff::Fabric => {
            (m.sheen_color, m.sheen_roughness) = (Vec3::splat(rng.range(&(0.2..0.6))), rng.range(&(0.4..0.9)));
            if rng.chance(0.5) {
                m.sheen_color_texture = Some(base);
            }
        }
        _ => {}
    }
    m
}

fn painted_material(rng: &mut Rng) -> Material {
    let srgb = Vec3::from(rng.weighted(PALETTE)) * rng.range(&(0.9..1.1));
    let tone = Vec3::new(rng.range(&(0.97..1.03)), rng.range(&(0.97..1.03)), rng.range(&(0.97..1.03)));
    let color = (srgb * tone).clamp(Vec3::ZERO, Vec3::ONE).map(color::srgb_to_linear);
    let roughness = if rng.chance(0.5) { rng.range(&(0.2..0.45)) } else { rng.range(&(0.5..0.85)) };
    let mut m = Material::plastic(color, roughness);
    if rng.chance(0.2) {
        (m.clearcoat, m.clearcoat_roughness) = (rng.range(&(0.5..1.0)), rng.range(&(0.02..0.1)));
    }
    m
}

fn set_span(dir: &Path, texture: &Texture) -> Vec2 {
    let mm = std::fs::read_to_string(dir.join("info.json"))
        .ok()
        .and_then(|s| serde_json::from_str::<Value>(&s).ok())
        .and_then(|v| Some(Vec2::new(v["dimensions_mm"][0].as_f64()? as f32, v["dimensions_mm"][1].as_f64()? as f32)))
        .filter(|d| d.min_element() > 0.0);
    mm.map_or(Vec2::new(1.0, texture.height as f32 / texture.width as f32), |d| d / 1000.0)
}

fn box_projected(mesh: &Mesh, local: Affine3A, bounds: Aabb, repeat: Vec2, offset: Vec2) -> Mesh {
    let size = bounds.max - bounds.min;
    let mut out = Mesh::default();
    let mut split: HashMap<(u32, usize), u32> = HashMap::new();
    let has_normals = mesh.normals.len() == mesh.positions.len();
    for t in mesh.indices.as_chunks::<3>().0 {
        let [a, b, c] = t.map(|i| local.transform_point3(mesh.positions[i as usize]));
        let n = local.matrix3.mul_vec3((b - a).cross(c - a)).abs();
        let axis = if n.x >= n.y && n.x >= n.z {
            0
        } else if n.y >= n.z {
            1
        } else {
            2
        };
        for &i in t {
            let k = *split.entry((i, axis)).or_insert_with(|| {
                let q = local.transform_point3(mesh.positions[i as usize]) - bounds.min;
                let flat = match axis {
                    0 => Vec2::new(q.z, size.y - q.y),
                    1 => Vec2::new(q.x, q.z),
                    _ => Vec2::new(q.x, size.y - q.y),
                };
                out.positions.push(mesh.positions[i as usize]);
                if has_normals {
                    out.normals.push(mesh.normals[i as usize]);
                }
                out.uvs.push(flat / repeat + offset);
                out.positions.len() as u32 - 1
            });
            out.indices.push(k);
        }
    }
    if !has_normals {
        out.compute_normals();
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::Vec4;
    use rrender_model::{AlphaMode, Piece};

    fn model(meshes: Vec<(Mesh, Affine3A)>) -> Model {
        let mut m = Model::default();
        m.materials.push(Material::default());
        m.pieces = meshes.into_iter().map(|(mesh, at)| Piece { local: at, ..Piece::new(mesh, 0) }).collect();
        m
    }

    #[test]
    fn bare_objects_are_dressed_the_same_every_time() {
        let scratch = crate::tools::ScratchDir::new("objaverse-dress").unwrap();
        let assets = scratch.path();
        let set = assets.join("polyhaven/textures/wood_table_001");
        std::fs::create_dir_all(&set).unwrap();
        image::RgbImage::from_fn(1024, 4, |x, y| image::Rgb([(x / 4) as u8, (y * 60) as u8, 80])).save(set.join("diff.jpg")).unwrap();
        std::fs::write(set.join("info.json"), r#"{"dimensions_mm": [1500, 1500]}"#).unwrap();
        let bare = || {
            let mut m = model(vec![(Mesh::cuboid(Vec3::splat(0.1)).with_colors(vec![Vec4::splat(0.5); 24]), Affine3A::IDENTITY)]);
            m.materials[0] = Material { emission: Vec3::ONE, transmission: 1.0, ..Material::default() };
            m
        };
        let mut textured = 0;
        for k in 0..60 {
            let uid = format!("{k:032x}");
            let a = dressed(bare(), Appearance::Bare, &uid, assets);
            assert_eq!(format!("{a:?}"), format!("{:?}", dressed(bare(), Appearance::Bare, &uid, assets)), "drawn from the uid");
            let (m, mesh) = (&a.materials[0], &a.pieces[0].mesh);
            assert!(m.emission == Vec3::ZERO && m.transmission == 0.0 && m.alpha_mode == AlphaMode::Opaque && m.alpha == 1.0);
            assert!(mesh.colors.is_empty(), "vertex colors go");
            if m.base_color_texture.is_some() {
                textured += 1;
                assert!(mesh.uvs.iter().all(|uv| uv.cmpge(Vec2::ZERO).all() && uv.cmple(Vec2::ONE).all()), "{:?}", mesh.uvs);
                let spread = mesh.uvs.iter().fold(Vec2::ZERO, |s, uv| s.max(*uv)) - mesh.uvs.iter().fold(Vec2::ONE, |s, uv| s.min(*uv));
                assert!(spread.x > 0.09 && spread.x < 0.8, "{spread}");
            }
        }
        assert!((8..40).contains(&textured), "{textured} of 60 in a texture set");
        let kept = model(vec![(Mesh::cuboid(Vec3::ONE), Affine3A::IDENTITY)]);
        assert_eq!(format!("{:?}", dressed(kept.clone(), Appearance::MultiColored, "a", assets)), format!("{kept:?}"));
    }

    #[test]
    fn box_projection_splits_vertices_between_sides() {
        let sphere = Mesh::uv_sphere(0.5, 16, 8);
        let bounds = sphere.bounds();
        let m = box_projected(&sphere, Affine3A::IDENTITY, bounds, Vec2::splat(2.0), Vec2::splat(0.1));
        assert_eq!(m.triangle_count(), sphere.triangle_count());
        assert!(m.positions.len() > sphere.positions.len() && m.normals.len() == m.positions.len());
        assert!(m.uvs.iter().all(|uv| uv.cmpge(Vec2::splat(0.1 - 1e-6)).all() && uv.cmple(Vec2::splat(0.6 + 1e-6)).all()));
    }
}
