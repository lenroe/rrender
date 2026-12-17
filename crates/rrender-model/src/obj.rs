use glam::{Affine3A, Vec2, Vec3, Vec4};
use std::collections::HashMap;
use std::path::Path;
use std::sync::Arc;

use crate::{AlphaMode, Error, Material, Mesh, Model, Piece, Result, Texture, TextureId};

pub fn load(path: impl AsRef<Path>, transform: Affine3A) -> Result<Model> {
    read(path.as_ref(), transform, None, None)
}

pub fn load_many<P: AsRef<Path> + Sync>(paths: &[P], transform: Affine3A) -> Result<Vec<Model>> {
    load_many_with(paths, transform, None, None)
}

pub fn load_many_with<P: AsRef<Path> + Sync>(
    paths: &[P],
    transform: Affine3A,
    max_texture_size: Option<u32>,
    cache_dir: Option<&Path>,
) -> Result<Vec<Model>> {
    crate::par_map(paths, |p| read(p.as_ref(), transform, max_texture_size, cache_dir)).into_iter().collect()
}

fn read(path: &Path, transform: Affine3A, max_texture_size: Option<u32>, cache_dir: Option<&Path>) -> Result<Model> {
    let options = tobj::LoadOptions { single_index: true, triangulate: true, ..Default::default() };
    let (models, mtl) = tobj::load_obj(path, &options).map_err(|e| Error::Obj(format!("{}: {e}", path.display())))?;
    let materials = mtl.unwrap_or_default();
    let dir = path.parent().unwrap_or(Path::new("."));
    let mut model = Model::default();
    let mut ids: HashMap<String, Option<TextureId>> = HashMap::new();
    let mut texture = |model: &mut Model, file: &Option<String>| -> Option<TextureId> {
        let file = file.as_ref()?;
        *ids.entry(file.clone()).or_insert_with(|| {
            let source = dir.join(file.trim().replace('\\', "/"));
            let loaded = match max_texture_size {
                Some(m) => shrunk_texture(&source, m, cache_dir),
                None => Texture::load(source),
            };
            model.textures.push(Arc::new(loaded.ok()?));
            Some(TextureId(model.textures.len() as u32 - 1))
        })
    };
    for m in &materials {
        let (base, normal) = (texture(&mut model, &m.diffuse_texture), texture(&mut model, &m.normal_texture));
        model.materials.push(to_material(m, base, normal));
    }

    let mut default_material = None;
    for m in models.into_iter().filter(|m| !m.mesh.indices.is_empty()) {
        let material = match m.mesh.material_id.filter(|&i| i < materials.len()) {
            Some(i) => i,
            None => *default_material.get_or_insert_with(|| {
                model.materials.push(Material::default());
                model.materials.len() - 1
            }),
        };
        model.pieces.push(Piece::new(to_mesh(m.mesh, transform), material));
    }
    Ok(model)
}

fn to_mesh(tm: tobj::Mesh, transform: Affine3A) -> Mesh {
    let normal_matrix = transform.matrix3.inverse().transpose();
    let positions: Vec<Vec3> = tm.positions.as_chunks::<3>().0.iter().map(|&p| transform.transform_point3(Vec3::from(p))).collect();
    let mut mesh = if tm.normals.len() == tm.positions.len() {
        let normals = tm.normals.as_chunks::<3>().0.iter();
        Mesh { positions, indices: tm.indices, ..Default::default() }
            .with_normals(normals.map(|&n| (normal_matrix * Vec3::from(n)).normalize_or(Vec3::Y)).collect())
    } else {
        Mesh::new(positions, tm.indices)
    };
    if tm.texcoords.len() / 2 == mesh.positions.len() {
        mesh.uvs = tm.texcoords.as_chunks::<2>().0.iter().map(|&[u, v]| Vec2::new(u, 1.0 - v)).collect();
    }
    if tm.vertex_color.len() / 3 == mesh.positions.len() {
        let linear = |c: f32| crate::color::srgb_to_linear(c.clamp(0.0, 1.0));
        mesh.colors = tm.vertex_color.as_chunks::<3>().0.iter().map(|&[r, g, b]| Vec4::new(linear(r), linear(g), linear(b), 1.0)).collect();
    }
    mesh
}

fn shrunk_texture(path: &Path, max_size: u32, cache_dir: Option<&Path>) -> Result<Texture> {
    let fits = image::image_dimensions(path).is_ok_and(|(w, h)| w.max(h) <= max_size);
    crate::texture::shrunk_cached(path, None, max_size, cache_dir.filter(|_| !fits), || Texture::load(path))
}

fn to_material(m: &tobj::Material, base: Option<TextureId>, normal: Option<TextureId>) -> Material {
    let base_color = match (base, m.diffuse) {
        (None, Some(kd)) => Vec3::from(kd),
        _ => Vec3::ONE,
    };
    let roughness = m.shininess.map_or(0.5, |ns| (2.0 / (ns.max(0.0) + 2.0)).sqrt().sqrt());
    let alpha = m.dissolve.unwrap_or(1.0);
    Material {
        base_color,
        base_color_texture: base,
        normal_texture: normal,
        roughness,
        alpha,
        alpha_mode: if alpha < 1.0 { AlphaMode::Blend } else { AlphaMode::Opaque },
        emission: m.emissive.map_or(Vec3::ZERO, Vec3::from),
        ior: m.optical_density.filter(|&n| n >= 1.0).unwrap_or(1.5),
        ..Default::default()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn loads_geometry_materials_and_textures() {
        let dir = std::env::temp_dir().join(format!("rrender-obj-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        image::RgbaImage::from_pixel(4, 4, image::Rgba([255, 0, 0, 255])).save(dir.join("red.png")).unwrap();
        std::fs::write(dir.join("m.mtl"), "newmtl tex\nmap_Kd red.png\nnewmtl gray\nKd 0.5 0.5 0.5\nNs 98\n").unwrap();
        let obj = "mtllib m.mtl\n\
            v 0 0 0\nv 1 0 0\nv 1 0 1\nv 0 0 1\nvt 0 0\nvt 1 0\nvt 1 1\nvt 0 1\nvn 0 0 1\n\
            o quad\nusemtl tex\nf 1/1/1 2/2/1 3/3/1 4/4/1\n\
            o tri\nusemtl gray\nf 1 2 3\n";
        std::fs::write(dir.join("a.obj"), obj).unwrap();
        std::fs::copy(dir.join("a.obj"), dir.join("b.obj")).unwrap();

        let z_up = Affine3A::from_rotation_x(-std::f32::consts::FRAC_PI_2);
        let models = load_many(&[dir.join("a.obj"), dir.join("b.obj")], z_up).unwrap();
        assert_eq!(models.len(), 2);
        let model = &models[0];
        assert_eq!((model.pieces.len(), model.materials.len(), model.textures.len()), (2, 2, 1));

        let mesh = &model.pieces[0].mesh;
        assert_eq!(mesh.triangle_count(), 2);
        assert!(mesh.positions[2].abs_diff_eq(Vec3::new(1.0, 1.0, 0.0), 1e-6));
        assert!(mesh.normals[0].abs_diff_eq(Vec3::Y, 1e-6), "{:?}", mesh.normals[0]);
        assert_eq!(mesh.uvs[0], Vec2::new(0.0, 1.0));
        assert!(model.bounds().max.abs_diff_eq(Vec3::new(1.0, 1.0, 0.0), 1e-6));
        assert_eq!(model.materials[model.pieces[0].material].base_color_texture, Some(TextureId(0)));

        let gray = &model.materials[model.pieces[1].material];
        assert_eq!(gray.base_color, Vec3::splat(0.5));
        assert!((gray.roughness - 0.3761).abs() < 1e-3, "{}", gray.roughness);
        assert!(model.pieces[1].mesh.normals[0].z.abs() > 0.99);
        assert!(load(dir.join("missing.obj"), Affine3A::IDENTITY).is_err());
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn falls_back_to_the_diffuse_colour_when_a_texture_cannot_be_read() {
        let dir = std::env::temp_dir().join(format!("rrender-obj-textures-{}", std::process::id()));
        std::fs::create_dir_all(dir.join("maps")).unwrap();
        image::RgbaImage::from_pixel(2, 2, image::Rgba([0, 255, 0, 255])).save(dir.join("maps/green.png")).unwrap();
        let mtl = "newmtl lost\nKd 0.2 0.4 0.6\nmap_Kd gone.png\nnewmtl windows\nmap_Kd maps\\green.png\n";
        std::fs::write(dir.join("m.mtl"), mtl).unwrap();
        let obj = "mtllib m.mtl\nv 0 0 0\nv 1 0 0\nv 0 1 0\nvt 0 0\nvt 1 0\nvt 0 1\n\
            o a\nusemtl lost\nf 1/1 2/2 3/3\no b\nusemtl windows\nf 1/1 2/2 3/3\n";
        std::fs::write(dir.join("a.obj"), obj).unwrap();
        let model = load(dir.join("a.obj"), Affine3A::IDENTITY).unwrap();
        assert_eq!(model.textures.len(), 1);
        let (lost, windows) = (&model.materials[0], &model.materials[1]);
        assert_eq!((lost.base_color_texture, lost.base_color), (None, Vec3::new(0.2, 0.4, 0.6)));
        assert_eq!(windows.base_color_texture, Some(TextureId(0)), "a backslash separates folders");
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn rejects_a_face_beyond_the_vertices() {
        let dir = std::env::temp_dir().join(format!("rrender-obj-faces-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(dir.join("a.obj"), "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 99\n").unwrap();
        assert!(load(dir.join("a.obj"), Affine3A::IDENTITY).is_err());
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn reads_vertex_colors_as_srgb() {
        let dir = std::env::temp_dir().join(format!("rrender-obj-colors-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(dir.join("c.obj"), "v 0 0 0 1 0 0\nv 1 0 0 0 0.5 0\nv 0 1 0 0 0 1\nf 1 2 3\n").unwrap();
        std::fs::write(dir.join("plain.obj"), "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n").unwrap();
        let model = load(dir.join("c.obj"), Affine3A::IDENTITY).unwrap();
        let c = &model.pieces[0].mesh.colors;
        assert_eq!(c.len(), 3);
        assert_eq!((c[0], c[2]), (Vec4::new(1.0, 0.0, 0.0, 1.0), Vec4::new(0.0, 0.0, 1.0, 1.0)));
        assert!((c[1].y - 0.214).abs() < 1e-3, "{:?}", c[1]);
        assert!(load(dir.join("plain.obj"), Affine3A::IDENTITY).unwrap().pieces[0].mesh.colors.is_empty());
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn shrunk_textures_come_from_the_cache_unchanged() {
        let dir = std::env::temp_dir().join(format!("rrender-obj-cache-{}", std::process::id()));
        let cache = dir.join("cache");
        std::fs::create_dir_all(&dir).unwrap();
        let noise =
            image::RgbaImage::from_fn(64, 32, |x, y| image::Rgba([((x * 37) ^ (y * 11)) as u8, (x * y) as u8, (x + 3 * y) as u8, 255]));
        noise.save(dir.join("big.png")).unwrap();
        image::RgbaImage::from_pixel(8, 8, image::Rgba([0, 0, 255, 255])).save(dir.join("small.png")).unwrap();

        let fresh = shrunk_texture(&dir.join("big.png"), 16, Some(&cache)).unwrap();
        assert_eq!((fresh.width, fresh.height), (16, 8));
        assert_eq!(std::fs::read_dir(&cache).unwrap().count(), 1, "the shrunk copy is cached");
        let cached = shrunk_texture(&dir.join("big.png"), 16, Some(&cache)).unwrap();
        assert_eq!(cached.data, fresh.data);
        shrunk_texture(&dir.join("big.png"), 32, Some(&cache)).unwrap();
        shrunk_texture(&dir.join("small.png"), 16, Some(&cache)).unwrap();
        assert_eq!(std::fs::read_dir(&cache).unwrap().count(), 2);
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
