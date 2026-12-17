use std::sync::Arc;

use glam::Vec2;
use rrender_model::{Mesh, Model, Piece, Texture, TextureId};

use super::MAX_TEXTURE_SIZE;

pub fn atlased(model: Model) -> Model {
    let mut tiles: Vec<[Option<TextureId>; 4]> = Vec::new();
    let mut tile_of = vec![usize::MAX; model.materials.len()];
    for (k, m) in model.materials.iter().enumerate() {
        let used = [m.base_color_texture, m.normal_texture, m.metallic_roughness_texture, m.emission_texture];
        if used.iter().all(Option::is_none) {
            continue;
        }
        tile_of[k] = tiles.iter().position(|t| *t == used).unwrap_or_else(|| {
            tiles.push(used);
            tiles.len() - 1
        });
    }
    let mut bases: Vec<TextureId> = tiles.iter().filter_map(|t| t[0]).collect();
    bases.sort_unstable();
    bases.dedup();
    let other_kinds = model
        .materials
        .iter()
        .any(|m| m.transmission_texture.is_some() || m.sheen_color_texture.is_some() || m.sheen_roughness_texture.is_some());
    let in_square = model.pieces.iter().filter(|p| tile_of[p.material] != usize::MAX).all(|p| {
        p.mesh.uvs.len() == p.mesh.positions.len()
            && p.mesh.uvs.iter().all(|uv| uv.cmpge(Vec2::splat(-0.01)).all() && uv.cmple(Vec2::splat(1.01)).all())
    });
    if bases.len() <= 1 || other_kinds || !in_square {
        return model;
    }
    let grid = (tiles.len() as f32).sqrt().ceil() as u32;
    let tile = MAX_TEXTURE_SIZE / grid;
    let side = grid * tile;
    let mut atlases: [Option<TextureId>; 4] = [None; 4];
    let mut textures: Vec<Arc<Texture>> = Vec::new();
    for kind in 0..4 {
        if tiles.iter().all(|t| t[kind].is_none()) {
            continue;
        }
        atlases[kind] = Some(TextureId(textures.len() as u32));
        textures.push(Arc::new(paint_atlas(&model, &tiles, kind, grid, tile)));
    }
    let pad = 2.0 / side as f32;
    let span = tile as f32 / side as f32 - 2.0 * pad;
    let pieces = model
        .pieces
        .iter()
        .map(|p| {
            let t = tile_of[p.material];
            if t == usize::MAX {
                return p.clone();
            }
            let corner = Vec2::new((t as u32 % grid) as f32, (t as u32 / grid) as f32) * (tile as f32 / side as f32) + pad;
            let mut mesh = Mesh::clone(&p.mesh);
            for uv in &mut mesh.uvs {
                *uv = corner + uv.clamp(Vec2::ZERO, Vec2::ONE) * span;
            }
            Piece { mesh: Arc::new(mesh), ..p.clone() }
        })
        .collect();
    let materials = model
        .materials
        .iter()
        .zip(&tile_of)
        .map(|(m, &t)| {
            let mut m = m.clone();
            if t != usize::MAX {
                (m.base_color_texture, m.normal_texture, m.metallic_roughness_texture, m.emission_texture) =
                    (atlases[0], atlases[1], atlases[2], atlases[3]);
            }
            m
        })
        .collect();
    Model { pieces, materials, textures, ..model }
}

fn paint_atlas(model: &Model, tiles: &[[Option<TextureId>; 4]], kind: usize, grid: u32, tile: u32) -> Texture {
    const NEUTRAL: [[u8; 4]; 4] = [[255; 4], [128, 128, 255, 255], [255; 4], [255; 4]];
    let side = grid * tile;
    let mut atlas = image::RgbaImage::from_pixel(side, side, image::Rgba(NEUTRAL[kind]));
    for (i, t) in tiles.iter().enumerate() {
        let Some(id) = t[kind] else { continue };
        let src = &model.textures[id.0 as usize];
        let Some(img) = image::RgbaImage::from_raw(src.width, src.height, src.data.clone()) else { continue };
        let resized = image::imageops::resize(&img, tile, tile, image::imageops::FilterType::Triangle);
        image::imageops::replace(&mut atlas, &resized, i64::from(i as u32 % grid * tile), i64::from(i as u32 / grid * tile));
    }
    Texture { width: side, height: side, data: atlas.into_raw() }
}

#[cfg(test)]
mod tests {
    use super::super::measure::texel;
    use super::*;
    use rrender_model::Material;

    #[test]
    fn textures_are_packed_into_one_atlas() {
        let mut m = Model::default();
        for (k, color) in [[200u8, 0, 0, 255], [0, 0, 200, 255]].into_iter().enumerate() {
            m.textures.push(Arc::new(Texture { width: 4, height: 4, data: color.repeat(16) }));
            m.materials.push(Material { base_color_texture: Some(TextureId(k as u32)), ..Material::default() });
            m.pieces.push(Piece::new(Mesh::plane(1.0, 1.0), k));
        }
        let packed = atlased(m);
        assert_eq!(packed.textures.len(), 1);
        assert!(packed.materials.iter().all(|m| m.base_color_texture == Some(TextureId(0))));
        for (k, color) in [[200u8, 0, 0, 255], [0, 0, 200, 255]].into_iter().enumerate() {
            let uvs = &packed.pieces[k].mesh.uvs;
            let center = uvs.iter().copied().sum::<Vec2>() / uvs.len() as f32;
            assert_eq!(texel(&packed.textures[0], center), color, "piece {k} samples its own tile");
            assert!(uvs.iter().all(|uv| uv.y < 0.5 && (uv.x < 0.5) == (k == 0)), "{uvs:?}");
        }
        let mut tiled = packed.clone();
        tiled.textures.push(tiled.textures[0].clone());
        tiled.materials[1].base_color_texture = Some(TextureId(1));
        Arc::make_mut(&mut tiled.pieces[0].mesh).uvs[0] = Vec2::splat(3.0);
        assert_eq!(atlased(tiled).textures.len(), 2);
    }
}
