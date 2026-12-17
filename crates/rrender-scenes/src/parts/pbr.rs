use std::path::Path;

use glam::{Vec2, Vec3};
use rrender::Result;
use rrender::scene::Scene;
use rrender_model::{Material, Texture, TextureId};

use super::noise::{pfbm, pnoise, smooth};

pub struct Texel {
    pub height: f32,
    pub color: Vec3,
    pub rough: f32,
    pub metal: f32,
}

pub fn pbr_maps(size: u32, span: f32, f: impl Fn(f32, f32) -> Texel + Sync) -> [Texture; 3] {
    let rows: Vec<u32> = (0..size).collect();
    let texels: Vec<Vec<Texel>> =
        rrender_model::par_map(&rows, |&y| (0..size).map(|x| f((x as f32 + 0.5) / size as f32, (y as f32 + 0.5) / size as f32)).collect());
    let mut color = Vec::with_capacity((size * size * 4) as usize);
    let mut mr = Vec::with_capacity((size * size * 4) as usize);
    for t in texels.iter().flatten() {
        color.extend(t.color.extend(1.0).to_array().map(|v| (v.clamp(0.0, 1.0) * 255.0 + 0.5) as u8));
        mr.extend([255, (t.rough.clamp(0.0, 1.0) * 255.0 + 0.5) as u8, (t.metal.clamp(0.0, 1.0) * 255.0 + 0.5) as u8, 255]);
    }
    let s = size as i32;
    let texel = span / size as f32;
    let h = |x: i32, y: i32| texels[y.rem_euclid(s) as usize][x.rem_euclid(s) as usize].height;
    let normal: Vec<u8> = rrender_model::par_map(&rows, |&y| {
        let y = y as i32;
        let mut row = Vec::with_capacity(size as usize * 4);
        for x in 0..s {
            let dx = (h(x + 1, y) - h(x - 1, y)) / (2.0 * texel);
            let dy = (h(x, y + 1) - h(x, y - 1)) / (2.0 * texel);
            let n = Vec3::new(-dx, dy, 1.0).normalize();
            row.extend([n.x, n.y, n.z, 1.0].map(|v| ((v * 0.5 + 0.5).clamp(0.0, 1.0) * 255.0 + 0.5) as u8));
        }
        row
    })
    .concat();
    [
        Texture { width: size, height: size, data: color },
        Texture { width: size, height: size, data: mr },
        Texture { width: size, height: size, data: normal },
    ]
}

pub fn add_maps(scene: &mut Scene, maps: [Texture; 3]) -> Result<[TextureId; 3]> {
    let [a, b, c] = maps;
    Ok([scene.add_texture(a)?, scene.add_texture(b)?, scene.add_texture(c)?])
}

pub fn polyhaven_map(assets: &Path, set: &str, stem: &str, max_size: u32) -> Option<Texture> {
    let dir = assets.join("polyhaven/textures").join(set);
    ["jpg", "png"].iter().find_map(|ext| Texture::load(dir.join(format!("{stem}.{ext}"))).ok()).map(|t| t.downscaled(max_size))
}

pub fn ambientcg_mask(assets: &Path, name: &str) -> Option<Texture> {
    Texture::load(assets.join("ambientcg").join(name).join("mask.jpg")).ok().map(|t| t.downscaled(1024))
}

pub fn polyhaven(scene: &mut Scene, assets: &Path, set: &str) -> Result<Option<[TextureId; 3]>> {
    let map = |stem: &str| polyhaven_map(assets, set, stem, 2048);
    let (Some(d), Some(a), Some(n)) = (map("diff"), map("arm"), map("nor_gl")) else {
        return Ok(None);
    };
    Ok(Some([scene.add_texture(d)?, scene.add_texture(a)?, scene.add_texture(n)?]))
}

pub fn texture_set(
    scene: &mut Scene,
    assets: &Path,
    set: &str,
    span: f32,
    fallback: impl FnOnce() -> [Texture; 3],
    fallback_span: f32,
) -> Result<([TextureId; 3], f32)> {
    Ok(match polyhaven(scene, assets, set)? {
        Some(t) => (t, span),
        None => (add_maps(scene, fallback())?, fallback_span),
    })
}

pub fn textured(t: [TextureId; 3], tint: Vec3, span: f32) -> Material {
    Material {
        base_color: tint,
        base_color_texture: Some(t[0]),
        metallic_roughness_texture: Some(t[1]),
        normal_texture: Some(t[2]),
        roughness: 1.0,
        metallic: 1.0,
        uv_scale: Vec2::splat(1.0 / span),
        ..Default::default()
    }
}

pub fn asphalt_maps(size: u32) -> [Texture; 3] {
    pbr_maps(size, 2.5, |u, v| {
        let uv = Vec2::new(u, v);
        let stones = pnoise(uv * 700.0, [700, 700], 31);
        let big = pnoise(uv * 220.0, [220, 220], 32);
        let agg = (smooth(0.66, 0.76, stones) + 0.8 * smooth(0.7, 0.82, big)).min(1.0);
        let base = 0.08 + 0.04 * pfbm(uv, [20, 20], 3, 33);
        let c = Vec3::splat(base) * Vec3::new(1.0, 0.98, 0.95) + Vec3::new(0.36, 0.35, 0.33) * agg;
        Texel { height: 0.0012 * agg + 0.0006 * stones, color: c, rough: 0.9 - 0.15 * agg, metal: 0.0 }
    })
}
