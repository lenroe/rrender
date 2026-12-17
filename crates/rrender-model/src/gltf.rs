use glam::{Affine2, Affine3A, Mat4, Quat, Vec2, Vec3, Vec4};
use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use crate::{AlphaMode, Error, Material, Mesh, Model, Piece, Result, Texture, TextureId};

#[derive(Debug, Default)]
pub struct Import {
    pub model: Model,
    pub names: Vec<String>,
    pub cameras: Vec<Camera>,
    pub lights: Vec<Light>,
}

pub use crate::import::{Camera, Light, LightKind};

const LUMENS_PER_WATT: f32 = 683.0;

pub fn load(path: impl AsRef<Path>, transform: Affine3A) -> Result<Import> {
    load_with(path, transform, None, None)
}

pub fn load_with(path: impl AsRef<Path>, transform: Affine3A, max_texture_size: Option<u32>, cache_dir: Option<&Path>) -> Result<Import> {
    let path = path.as_ref();
    let gltf_error = |e: gltf::Error| Error::Gltf(format!("{}: {e}", path.display()));
    let gltf::Gltf { document: doc, blob } = gltf::Gltf::open(path).map_err(gltf_error)?;
    let base = path.parent().unwrap_or(Path::new("."));
    let buffers = gltf::import_buffers(&doc, Some(base), blob).map_err(gltf_error)?;

    let mut import = Import::default();
    let model = &mut import.model;
    for img in doc.images() {
        let decode = || to_texture(&gltf::image::Data::from_source(img.source(), Some(base), &buffers).map_err(gltf_error)?);
        let texture = match (max_texture_size, image_file(&img, base)) {
            (Some(m), Some(file)) => crate::texture::shrunk_cached(&file, None, m, cache_dir, decode)?,
            (Some(m), None) => crate::texture::shrunk_cached(path, Some(img.index() as u32), m, cache_dir, decode)?,
            (None, _) => decode()?,
        };
        model.textures.push(Arc::new(texture));
    }
    let images = model.textures.len();
    let textures: Vec<Option<TextureId>> =
        doc.textures().map(|t| (t.source().index() < images).then(|| TextureId(t.source().index() as u32))).collect();
    let texture_id = |t: gltf::Texture| textures[t.index()];

    model.materials = doc.materials().map(|m| to_material(&m, &texture_id, &textures)).collect();
    let mut default_material = None;
    let mut meshes: HashMap<(usize, usize), Arc<Mesh>> = HashMap::new();

    let Some(gscene) = doc.default_scene().or_else(|| doc.scenes().next()) else {
        return Ok(import);
    };
    let mut stack: Vec<(gltf::Node, Mat4)> = gscene.nodes().map(|n| (n, Mat4::from(transform))).collect();
    let mut visited = vec![false; doc.nodes().len()];
    while let Some((node, parent)) = stack.pop() {
        if std::mem::replace(&mut visited[node.index()], true) {
            return Err(Error::Gltf(format!(
                "{}: node {} has more than one parent, so the nodes are not a tree",
                path.display(),
                node.index()
            )));
        }
        let world = parent * Mat4::from_cols_array_2d(&node.transform().matrix());
        let affine = Affine3A::from_mat4(world);

        if let Some(mesh) = node.mesh() {
            for prim in mesh.primitives() {
                let key = (mesh.index(), prim.index());
                let shared = match meshes.get(&key) {
                    Some(m) => m.clone(),
                    None => {
                        let read =
                            to_mesh(&prim, &buffers).map_err(|e| Error::Gltf(format!("{}: mesh {}: {e}", path.display(), mesh.index())));
                        let Some(m) = read? else { continue };
                        let m = Arc::new(m);
                        meshes.insert(key, m.clone());
                        m
                    }
                };
                let material = match prim.material().index() {
                    Some(i) => i,
                    None => *default_material.get_or_insert_with(|| {
                        model.materials.push(Material::default());
                        model.materials.len() - 1
                    }),
                };
                model.pieces.push(Piece { mesh: shared, local: affine, material, link: 0, dressing: false });
                import.names.push(node.name().or(mesh.name()).unwrap_or_default().to_string());
            }
        }

        let (_, rot, pos) = world.to_scale_rotation_translation();
        if let Some(cam) = node.camera()
            && let gltf::camera::Projection::Perspective(p) = cam.projection()
        {
            import.cameras.push(Camera { pose: Affine3A::from_rotation_translation(rot, pos), yfov: p.yfov(), aspect: p.aspect_ratio() });
        }

        if let Some(light) = node.light() {
            import.lights.push(to_light(&light, rot, pos));
        }

        stack.extend(node.children().map(|c| (c, world)));
    }
    Ok(import)
}

fn to_light(light: &gltf::khr_lights_punctual::Light, rot: Quat, position: Vec3) -> Light {
    let kind = match light.kind() {
        gltf::khr_lights_punctual::Kind::Directional => LightKind::Directional,
        gltf::khr_lights_punctual::Kind::Point => LightKind::Point,
        gltf::khr_lights_punctual::Kind::Spot { inner_cone_angle, outer_cone_angle } => {
            LightKind::Spot { inner_angle: inner_cone_angle, outer_angle: outer_cone_angle }
        }
    };
    Light {
        kind,
        position,
        direction: (rot * Vec3::NEG_Z).normalize(),
        color: Vec3::from(light.color()),
        intensity: light.intensity() / LUMENS_PER_WATT,
        radius: 0.0,
    }
}

fn image_file(image: &gltf::Image, base: &Path) -> Option<PathBuf> {
    let gltf::image::Source::Uri { uri, .. } = image.source() else { return None };
    if uri.starts_with("data:") {
        return None;
    }
    let file = base.join(percent_decoded(uri.strip_prefix("file://").unwrap_or(uri)));
    file.is_file().then_some(file)
}

fn percent_decoded(uri: &str) -> String {
    let bytes = uri.as_bytes();
    let mut decoded = Vec::with_capacity(bytes.len());
    let mut at = 0;
    while at < bytes.len() {
        let escaped = bytes.get(at + 1..at + 3).and_then(|hex| u8::from_str_radix(std::str::from_utf8(hex).ok()?, 16).ok());
        match escaped.filter(|_| bytes[at] == b'%') {
            Some(byte) => {
                decoded.push(byte);
                at += 3;
            }
            None => {
                decoded.push(bytes[at]);
                at += 1;
            }
        }
    }
    String::from_utf8_lossy(&decoded).into_owned()
}

fn triangles(mode: gltf::mesh::Mode, indices: Vec<u32>) -> Option<Vec<u32>> {
    use gltf::mesh::Mode;
    match mode {
        Mode::Triangles => Some(indices),
        Mode::TriangleStrip => Some(
            indices.windows(3).enumerate().flat_map(|(i, w)| if i % 2 == 0 { [w[0], w[1], w[2]] } else { [w[0], w[2], w[1]] }).collect(),
        ),
        Mode::TriangleFan => Some(indices.windows(2).skip(1).flat_map(|w| [indices[0], w[0], w[1]]).collect()),
        _ => None,
    }
}

fn uv_mapping(material: &gltf::Material) -> (u32, Affine2) {
    let pbr = material.pbr_metallic_roughness();
    let info = pbr
        .base_color_texture()
        .or_else(|| material.pbr_specular_glossiness().and_then(|sg| sg.diffuse_texture()))
        .or_else(|| pbr.metallic_roughness_texture())
        .or_else(|| material.emissive_texture());
    let Some(info) = info else {
        return (material.normal_texture().map_or(0, |n| n.tex_coord()), Affine2::IDENTITY);
    };
    match info.texture_transform() {
        Some(t) => (
            t.tex_coord().unwrap_or(info.tex_coord()),
            Affine2::from_scale_angle_translation(t.scale().into(), t.rotation(), t.offset().into()),
        ),
        None => (info.tex_coord(), Affine2::IDENTITY),
    }
}

fn to_mesh(prim: &gltf::Primitive, buffers: &[gltf::buffer::Data]) -> std::result::Result<Option<Mesh>, String> {
    let reader = prim.reader(|b| buffers.get(b.index()).map(|d| &d.0[..]));
    let Some(positions) = reader.read_positions() else { return Ok(None) };
    let positions: Vec<Vec3> = positions.map(Vec3::from).collect();
    let indices: Vec<u32> = match reader.read_indices() {
        Some(i) => i.into_u32().collect(),
        None => (0..positions.len() as u32).collect(),
    };
    let Some(mut indices) = triangles(prim.mode(), indices) else { return Ok(None) };
    indices.truncate(indices.len() / 3 * 3);
    if let Some(index) = indices.iter().find(|&&i| i as usize >= positions.len()) {
        return Err(format!("index {index} is beyond its {} vertices", positions.len()));
    }
    let vertices = positions.len();
    let per_vertex = |values: usize| values == vertices;
    let (uv_set, uv_transform) = uv_mapping(&prim.material());
    let mut mesh = Mesh { positions, indices, ..Mesh::default() };
    if let Some(n) = reader.read_normals() {
        mesh.normals = n.map(Vec3::from).collect();
    }
    if !per_vertex(mesh.normals.len()) {
        mesh.compute_normals();
    }
    if let Some(uv) = reader.read_tex_coords(uv_set) {
        mesh.uvs = uv.into_f32().map(|uv| uv_transform.transform_point2(Vec2::from(uv))).collect();
    }
    if let Some(c) = reader.read_colors(0) {
        mesh.colors = c.into_rgba_f32().map(Vec4::from).collect();
    }
    if !per_vertex(mesh.uvs.len()) {
        mesh.uvs.clear();
    }
    if !per_vertex(mesh.colors.len()) {
        mesh.colors.clear();
    }
    Ok(Some(mesh))
}

fn to_material(m: &gltf::Material, texture_id: &impl Fn(gltf::Texture) -> Option<TextureId>, textures: &[Option<TextureId>]) -> Material {
    let pbr = m.pbr_metallic_roughness();
    let base = pbr.base_color_factor();
    let tex = |info: Option<gltf::texture::Info>| info.and_then(|i| texture_id(i.texture()));
    let mut out = Material {
        base_color: Vec3::new(base[0], base[1], base[2]),
        alpha: base[3],
        alpha_mode: match m.alpha_mode() {
            gltf::material::AlphaMode::Opaque => AlphaMode::Opaque,
            gltf::material::AlphaMode::Mask => AlphaMode::Mask(m.alpha_cutoff().unwrap_or(0.5)),
            gltf::material::AlphaMode::Blend => AlphaMode::Blend,
        },
        base_color_texture: tex(pbr.base_color_texture()),
        metallic: pbr.metallic_factor(),
        roughness: pbr.roughness_factor(),
        metallic_roughness_texture: tex(pbr.metallic_roughness_texture()),
        normal_texture: m.normal_texture().and_then(|n| texture_id(n.texture())),
        normal_scale: m.normal_texture().map_or(1.0, |n| n.scale()),
        emission: Vec3::from(m.emissive_factor()),
        emission_strength: m.emissive_strength().unwrap_or(1.0),
        emission_texture: tex(m.emissive_texture()),
        ior: m.ior().unwrap_or(1.5),
        ..Default::default()
    };
    if let Some(t) = m.transmission() {
        out.transmission = t.transmission_factor();
        out.transmission_texture = tex(t.transmission_texture());
        out.thin_walled = m.volume().is_none_or(|v| v.thickness_factor() == 0.0);
    }
    if let Some(v) = m.volume() {
        out.attenuation_color = Vec3::from(v.attenuation_color());
        out.attenuation_distance = v.attenuation_distance();
    }
    if let Some(sg) = m.pbr_specular_glossiness() {
        let [r, g, b, a] = sg.diffuse_factor();
        (out.base_color, out.alpha) = (Vec3::new(r, g, b), a);
        out.base_color_texture = tex(sg.diffuse_texture());
        (out.metallic, out.roughness, out.metallic_roughness_texture) = (0.0, 1.0 - sg.glossiness_factor(), None);
    }
    if let Some(sheen) = m.extension_value("KHR_materials_sheen") {
        let number = |key: &str| sheen.get(key).and_then(|v| v.as_f64()).map(|v| v as f32);
        let texture = |key: &str| sheen.get(key)?.get("index")?.as_u64().and_then(|i| textures.get(i as usize).copied().flatten());
        if let Some(c) = sheen.get("sheenColorFactor").and_then(|v| v.as_array()).filter(|c| c.len() == 3) {
            out.sheen_color = Vec3::from_array(std::array::from_fn(|i| c[i].as_f64().unwrap_or(0.0) as f32));
        }
        out.sheen_roughness = number("sheenRoughnessFactor").unwrap_or(0.0);
        out.sheen_color_texture = texture("sheenColorTexture");
        out.sheen_roughness_texture = texture("sheenRoughnessTexture");
    }
    out
}

fn to_texture(img: &gltf::image::Data) -> Result<Texture> {
    use gltf::image::Format::*;
    let (w, h) = (img.width, img.height);
    let px = &img.pixels;
    let n = (w * h) as usize;
    let mut rgba = Vec::with_capacity(n * 4);
    let (channels, bytes): (usize, usize) = match img.format {
        R8 => (1, 1),
        R8G8 => (2, 1),
        R8G8B8 => (3, 1),
        R8G8B8A8 => (4, 1),
        R16 => (1, 2),
        R16G16 => (2, 2),
        R16G16B16 => (3, 2),
        R16G16B16A16 => (4, 2),
        R32G32B32FLOAT => (3, 4),
        R32G32B32A32FLOAT => (4, 4),
    };
    let read = |i: usize, c: usize| -> u8 {
        let o = (i * channels + c) * bytes;
        match bytes {
            1 => px[o],
            2 => px[o + 1],
            _ => {
                let v = f32::from_le_bytes([px[o], px[o + 1], px[o + 2], px[o + 3]]);
                (v.clamp(0.0, 1.0) * 255.0 + 0.5) as u8
            }
        }
    };
    for i in 0..n {
        let r = read(i, 0);
        let (g, b) = match channels {
            1 => (r, r),
            _ => (read(i, 1), if channels >= 3 { read(i, 2) } else { 0 }),
        };
        let a = if channels == 4 { read(i, 3) } else { 255 };
        rgba.extend([r, g, b, a]);
    }
    Texture::from_rgba8(w, h, rgba)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn colored_triangle(dir: &Path, name: &str, component: u32, kind: &str, colors: &[u8]) -> Import {
        let mut data: Vec<u8> = [0f32, 0., 0., 1., 0., 0., 0., 1., 0.].iter().flat_map(|v| v.to_le_bytes()).collect();
        data.extend_from_slice(colors);
        let bin = format!("{name}.bin");
        std::fs::write(dir.join(&bin), &data).unwrap();
        let json = format!(
            r#"{{"asset": {{"version": "2.0"}}, "scene": 0, "scenes": [{{"nodes": [0]}}], "nodes": [{{"mesh": 0}}],
            "meshes": [{{"primitives": [{{"attributes": {{"POSITION": 0, "COLOR_0": 1}}}}]}}],
            "buffers": [{{"byteLength": {len}, "uri": "{bin}"}}],
            "bufferViews": [{{"buffer": 0, "byteLength": 36}}, {{"buffer": 0, "byteOffset": 36, "byteLength": {n}}}],
            "accessors": [{{"bufferView": 0, "componentType": 5126, "count": 3, "type": "VEC3", "min": [0, 0, 0], "max": [1, 1, 0]}},
                {{"bufferView": 1, "componentType": {component}, "normalized": {normalized}, "count": 3, "type": "{kind}"}}]}}"#,
            len = data.len(),
            n = colors.len(),
            normalized = component != 5126,
        );
        std::fs::write(dir.join(name), json).unwrap();
        load(dir.join(name), Affine3A::IDENTITY).unwrap()
    }

    #[test]
    fn reads_vertex_colors_of_any_accessor_type() {
        let dir = std::env::temp_dir().join(format!("rrender-gltf-colors-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let bytes = colored_triangle(&dir, "u8.gltf", 5121, "VEC4", &[255, 0, 0, 255, 0, 255, 0, 128, 0, 0, 255, 0]);
        let c = &bytes.model.pieces[0].mesh.colors;
        assert_eq!((c[0], c[2]), (Vec4::new(1.0, 0.0, 0.0, 1.0), Vec4::new(0.0, 0.0, 1.0, 0.0)));
        assert!((c[1].w - 128.0 / 255.0).abs() < 1e-6, "linear as stored, alpha kept");
        let floats: Vec<u8> = [0.5f32, 0.25, 1.0, 1., 1., 1., 0., 0., 0.].iter().flat_map(|v| v.to_le_bytes()).collect();
        let rgb = colored_triangle(&dir, "f32.gltf", 5126, "VEC3", &floats);
        assert_eq!(rgb.model.pieces[0].mesh.colors[0], Vec4::new(0.5, 0.25, 1.0, 1.0), "RGB has an opaque alpha");
        let shorts: Vec<u8> =
            [65535u16, 0, 0, 65535, 0, 65535, 0, 65535, 0, 0, 65535, 65535].iter().flat_map(|v| v.to_le_bytes()).collect();
        let u16 = colored_triangle(&dir, "u16.gltf", 5123, "VEC4", &shorts);
        assert_eq!(u16.model.pieces[0].mesh.colors[1], Vec4::new(0.0, 1.0, 0.0, 1.0));
        std::fs::remove_dir_all(&dir).unwrap();
    }

    struct Scratch(PathBuf);

    impl Scratch {
        fn new(name: &str) -> Self {
            let dir = std::env::temp_dir().join(format!("rrender-gltf-{name}-{}", std::process::id()));
            std::fs::create_dir_all(&dir).unwrap();
            Self(dir)
        }

        fn quad(&self, indices: &[u16], rest: &str) -> PathBuf {
            let corners = [[0f32, 0.0], [1.0, 0.0], [0.0, 1.0], [1.0, 1.0]];
            let mut data: Vec<u8> = corners.iter().flat_map(|c| [c[0], c[1], 0.0]).flat_map(f32::to_le_bytes).collect();
            data.extend(corners.iter().flatten().flat_map(|v| v.to_le_bytes()));
            data.extend([0.25f32; 8].iter().flat_map(|v| v.to_le_bytes()));
            data.extend(indices.iter().flat_map(|i| i.to_le_bytes()));
            std::fs::write(self.0.join("quad.bin"), &data).unwrap();
            let json = format!(
                r#"{{"asset": {{"version": "2.0"}}, "scene": 0, "scenes": [{{"nodes": [0]}}],
                "buffers": [{{"byteLength": {len}, "uri": "quad.bin"}}],
                "bufferViews": [{{"buffer": 0, "byteLength": 48}}, {{"buffer": 0, "byteOffset": 48, "byteLength": 32}},
                    {{"buffer": 0, "byteOffset": 80, "byteLength": 32}}, {{"buffer": 0, "byteOffset": 112, "byteLength": {index_bytes}}}],
                "accessors": [{{"bufferView": 0, "componentType": 5126, "count": 4, "type": "VEC3", "min": [0, 0, 0], "max": [1, 1, 0]}},
                    {{"bufferView": 1, "componentType": 5126, "count": 4, "type": "VEC2"}},
                    {{"bufferView": 2, "componentType": 5126, "count": 4, "type": "VEC2"}},
                    {{"bufferView": 3, "componentType": 5123, "count": {index_count}, "type": "SCALAR"}}],
                {rest}}}"#,
                len = data.len(),
                index_bytes = 2 * indices.len().max(1),
                index_count = indices.len().max(1),
            );
            std::fs::write(self.0.join("quad.gltf"), json).unwrap();
            self.0.join("quad.gltf")
        }
    }

    impl Drop for Scratch {
        fn drop(&mut self) {
            let _ = std::fs::remove_dir_all(&self.0);
        }
    }

    const ONE_NODE: &str = r#""nodes": [{"mesh": 0}]"#;

    #[test]
    fn rejects_indices_beyond_the_vertices() {
        let scratch = Scratch::new("indices");
        let mesh = r#""meshes": [{"primitives": [{"attributes": {"POSITION": 0}, "indices": 3}]}]"#;
        let good = scratch.quad(&[0, 1, 2, 1, 3, 2], &format!("{ONE_NODE}, {mesh}"));
        assert_eq!(load(good, Affine3A::IDENTITY).unwrap().model.pieces[0].mesh.triangle_count(), 2);
        let bad = scratch.quad(&[0, 1, 2, 1, 3, 4], &format!("{ONE_NODE}, {mesh}"));
        let error = load(bad, Affine3A::IDENTITY).unwrap_err().to_string();
        assert!(error.contains("index 4 is beyond its 4 vertices"), "{error}");
    }

    #[test]
    fn rejects_nodes_that_are_not_a_tree() {
        let scratch = Scratch::new("cycle");
        let mesh = r#""meshes": [{"primitives": [{"attributes": {"POSITION": 0}}]}]"#;
        let cycle = scratch.quad(&[], &format!(r#""nodes": [{{"children": [1]}}, {{"mesh": 0, "children": [0]}}], {mesh}"#));
        let error = load(cycle, Affine3A::IDENTITY).unwrap_err().to_string();
        assert!(error.contains("more than one parent"), "{error}");
    }

    #[test]
    fn reads_triangle_strips_and_fans() {
        let scratch = Scratch::new("strips");
        let faces_up = |mode: u32, indices: &[u16]| {
            let mesh = format!(r#""meshes": [{{"primitives": [{{"attributes": {{"POSITION": 0}}, "indices": 3, "mode": {mode}}}]}}]"#);
            let import = load(scratch.quad(indices, &format!("{ONE_NODE}, {mesh}")), Affine3A::IDENTITY).unwrap();
            let mesh = &import.model.pieces[0].mesh;
            let up = |t: &[u32; 3]| {
                let [a, b, c] = t.map(|i| mesh.positions[i as usize]);
                (b - a).cross(c - a).z > 0.0
            };
            (mesh.triangle_count(), mesh.indices.as_chunks::<3>().0.iter().all(up))
        };
        assert_eq!(faces_up(5, &[0, 1, 2, 3]), (2, true));
        assert_eq!(faces_up(6, &[0, 1, 3, 2]), (2, true));
        assert!(
            load(
                scratch.quad(
                    &[0, 1, 2, 3],
                    &format!(r#"{ONE_NODE}, "meshes": [{{"primitives": [{{"attributes": {{"POSITION": 0}}, "indices": 3, "mode": 1}}]}}]"#)
                ),
                Affine3A::IDENTITY
            )
            .unwrap()
            .model
            .pieces
            .is_empty()
        );
    }

    const TEXTURED: &str = r#""nodes": [{"mesh": 0}],
        "meshes": [{"primitives": [{"attributes": {"POSITION": 0, "TEXCOORD_0": 2, "TEXCOORD_1": 1}, "indices": 3, "material": 0}]}],
        "images": [{"uri": "base%20colour.png"}], "textures": [{"source": 0}], "extensionsUsed": ["KHR_texture_transform"],
        "materials": [{"pbrMetallicRoughness": {"baseColorTexture": {"index": 0, "texCoord": 1, "extensions":
            {"KHR_texture_transform": {"offset": [0.5, 0], "rotation": 1.5707964, "scale": [2, 1]}}}}}]"#;

    #[test]
    fn follows_the_texture_coordinate_set_and_transform_of_the_base_colour() {
        let scratch = Scratch::new("transform");
        image::RgbaImage::from_pixel(2, 2, image::Rgba([255, 0, 0, 255])).save(scratch.0.join("base colour.png")).unwrap();
        let import = load(scratch.quad(&[0, 1, 2, 1, 3, 2], TEXTURED), Affine3A::IDENTITY).unwrap();
        let uvs = &import.model.pieces[0].mesh.uvs;
        for (uv, expected) in uvs.iter().zip([[0.5, 0.0], [0.5, 2.0], [-0.5, 0.0], [-0.5, 2.0]]) {
            assert!(uv.abs_diff_eq(Vec2::from(expected), 1e-5), "{uvs:?}");
        }
    }

    #[test]
    fn a_changed_image_file_replaces_its_cached_shrunk_copy() {
        let scratch = Scratch::new("cache");
        let cache = scratch.0.join("cache");
        let gltf = scratch.quad(&[0, 1, 2, 1, 3, 2], TEXTURED);
        let first_pixel = |size: u32, colour: [u8; 4]| {
            image::RgbaImage::from_pixel(size, size, image::Rgba(colour)).save(scratch.0.join("base colour.png")).unwrap();
            let import = load_with(&gltf, Affine3A::IDENTITY, Some(4), Some(&cache)).unwrap();
            let texture = &import.model.textures[0];
            (texture.width, texture.data[..4].to_vec())
        };
        assert_eq!(first_pixel(8, [255, 0, 0, 255]), (4, vec![255, 0, 0, 255]));
        assert_eq!(first_pixel(16, [0, 0, 255, 255]), (4, vec![0, 0, 255, 255]));
    }

    #[test]
    fn reads_sheen() {
        let json = r#"{"asset": {"version": "2.0"}, "extensionsUsed": ["KHR_materials_sheen"], "materials": [
            {"extensions": {"KHR_materials_sheen": {"sheenColorFactor": [0.9, 0.5, 0.2], "sheenRoughnessFactor": 0.7,
                "sheenRoughnessTexture": {"index": 1}}}},
            {}]}"#;
        let doc = gltf::Gltf::from_slice(json.as_bytes()).unwrap();
        let textures = [Some(TextureId(3)), Some(TextureId(5))];
        let m: Vec<Material> = doc.materials().map(|m| to_material(&m, &|_| None, &textures)).collect();
        assert_eq!(m[0].sheen_color, Vec3::new(0.9, 0.5, 0.2));
        assert_eq!((m[0].sheen_roughness, m[0].sheen_roughness_texture, m[0].sheen_color_texture), (0.7, Some(TextureId(5)), None));
        assert_eq!(m[1].sheen_color, Vec3::ZERO, "no sheen without the extension");
    }
}
