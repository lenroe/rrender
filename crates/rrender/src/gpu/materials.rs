use std::borrow::Cow;

use bytemuck::{Pod, Zeroable};
use glam::Vec3;

use super::NONE;
use super::tables::diffuse_scale;
use rrender_model::color::{srgb_to_linear, srgb8_to_linear};
use rrender_model::{AlphaMode, Material, Texture};

const TEX_BUCKETS: [u32; 5] = [256, 512, 1024, 2048, 4096];

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub(super) struct GpuMaterial {
    pub(super) base_color: [f32; 4],
    pub(super) emission: [f32; 4],
    pub(super) absorption: [f32; 4],
    pub(super) params: [f32; 4],
    pub(super) params2: [f32; 4],
    pub(super) tex: [u32; 4],
    pub(super) tex2: [u32; 4],
    pub(super) coat_aniso: [f32; 4],
    pub(super) sheen: [f32; 4],
    pub(super) sheen_tex: [u32; 4],
    pub(super) subsurface: [f32; 4],
    pub(super) film_uv: [f32; 4],
}

const FINISH_TEXTURE: u32 = 0;
pub(crate) const FINISH_NOISE: u32 = 1;
pub(crate) const FINISH_SCRATCHES: u32 = 2;
pub(crate) const FINISH_CELLS: u32 = 3;
pub(crate) const FINISH_GROOVES: u32 = 4;
pub(crate) const FINISH_COLOR: u32 = 1;
pub(crate) const FINISH_ROUGHNESS: u32 = 2;
pub(crate) const FINISH_METALLIC: u32 = 4;
pub(crate) const FINISH_CLEARCOAT: u32 = 8;
pub(crate) const FINISH_THIN_FILM: u32 = 16;

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub(super) struct GpuFinishLayer {
    pub(super) kind: [u32; 4],
    pub(super) mask: [f32; 4],
    pub(super) targets: [f32; 4],
    pub(super) color: [f32; 4],
    pub(super) film: [f32; 4],
}

fn pack_finish(l: &rrender_model::FinishLayer, refs: &[u32]) -> GpuFinishLayer {
    use rrender_model::Mask;
    let (kind, texture) = match l.mask {
        Mask::Texture(t) => (FINISH_TEXTURE, tex_ref(refs, Some(t))),
        Mask::Noise => (FINISH_NOISE, NONE),
        Mask::Scratches => (FINISH_SCRATCHES, NONE),
        Mask::Cells => (FINISH_CELLS, NONE),
        Mask::Grooves => (FINISH_GROOVES, NONE),
    };
    let flag = |set: bool, f: u32| if set { f } else { 0 };
    let flags = flag(l.color.is_some(), FINISH_COLOR)
        | flag(l.roughness.is_some(), FINISH_ROUGHNESS)
        | flag(l.metallic.is_some(), FINISH_METALLIC)
        | flag(l.clearcoat.is_some(), FINISH_CLEARCOAT)
        | flag(l.thin_film.is_some(), FINISH_THIN_FILM);
    GpuFinishLayer {
        kind: [kind, texture, flags, 0],
        mask: [l.scale.max(1e-4), l.threshold, l.softness.max(1e-4), l.strength.clamp(0.0, 1.0)],
        targets: [l.upward.clamp(0.0, 1.0), l.bump, l.roughness.unwrap_or(0.0).clamp(0.0, 1.0), l.metallic.unwrap_or(0.0).clamp(0.0, 1.0)],
        color: l.color.unwrap_or(Vec3::ZERO).extend(l.clearcoat.unwrap_or(0.0).clamp(0.0, 1.0)).to_array(),
        film: [l.thin_film.unwrap_or(0.0).clamp(0.0, MAX_THIN_FILM), 0.0, 0.0, 0.0],
    }
}

const MAX_THIN_FILM: f32 = 1500.0;

pub(crate) const MAT_THIN: u32 = 1;
pub(crate) const MAT_ALPHA_MASK: u32 = 2;

pub(super) fn tex_ref(refs: &[u32], t: Option<rrender_model::TextureId>) -> u32 {
    t.and_then(|t| refs.get(t.0 as usize).copied()).unwrap_or(NONE)
}

pub(super) fn pack_material(m: &Material, refs: &[u32], layers: &mut Vec<GpuFinishLayer>) -> GpuMaterial {
    let first = layers.len() as u32;
    layers.extend(m.finish.iter().take(rrender_model::MAX_FINISH_LAYERS).map(|l| pack_finish(l, refs)));
    let count = layers.len() as u32 - first;
    let mut flags = if m.thin_walled { MAT_THIN } else { 0 };
    let cutoff = match m.alpha_mode {
        AlphaMode::Opaque => 0.0,
        AlphaMode::Mask(c) => {
            flags |= MAT_ALPHA_MASK;
            c
        }
        AlphaMode::Blend => 0.0,
    };
    let absorbs = m.attenuation_distance.is_finite() && m.attenuation_distance > 0.0;
    let sigma =
        if absorbs { -m.attenuation_color.max(Vec3::splat(1e-6)).min(Vec3::ONE).map(f32::ln) / m.attenuation_distance } else { Vec3::ZERO };
    GpuMaterial {
        base_color: m.base_color.extend(m.alpha).to_array(),
        emission: m.radiance().extend(0.0).to_array(),
        absorption: sigma.extend(if absorbs { 1.0 } else { 0.0 }).to_array(),
        params: [m.metallic.clamp(0.0, 1.0), m.roughness.clamp(0.0, 1.0), m.ior.max(1.0001), m.transmission.clamp(0.0, 1.0)],
        params2: [m.normal_scale, cutoff, diffuse_scale(m.ior.max(1.0001)), m.subsurface_anisotropy.clamp(-0.9, 0.9)],
        tex: [
            tex_ref(refs, m.base_color_texture),
            tex_ref(refs, m.metallic_roughness_texture),
            tex_ref(refs, m.normal_texture),
            tex_ref(refs, m.emission_texture),
        ],
        tex2: [tex_ref(refs, m.transmission_texture), flags, first, count],
        coat_aniso: [
            m.clearcoat.clamp(0.0, 1.0),
            m.clearcoat_roughness.clamp(0.0, 1.0),
            m.anisotropy.clamp(0.0, 1.0),
            m.anisotropic_rotation,
        ],
        sheen: m.sheen_color.clamp(Vec3::ZERO, Vec3::ONE).extend(m.sheen_roughness.clamp(0.0, 1.0)).to_array(),
        sheen_tex: [tex_ref(refs, m.sheen_color_texture), tex_ref(refs, m.sheen_roughness_texture), 0, 0],
        subsurface: (m.subsurface_radius * m.subsurface_scale).max(Vec3::ZERO).extend(m.subsurface.clamp(0.0, 1.0)).to_array(),
        film_uv: [m.thin_film_thickness.clamp(0.0, MAX_THIN_FILM), m.thin_film_ior.max(1.0), m.uv_scale.x, m.uv_scale.y],
    }
}

pub(super) fn has_subsurface(m: &Material) -> bool {
    m.subsurface > 0.0 && (m.subsurface_radius * m.subsurface_scale).min_element() > 0.0
}

pub(super) fn needs_alpha_test(m: &Material) -> bool {
    m.alpha_mode != AlphaMode::Opaque && (m.alpha < 1.0 || m.base_color_texture.is_some())
}

pub(super) fn color_textures(materials: &[Material], count: usize) -> Vec<bool> {
    let mut color = vec![false; count];
    for m in materials {
        for t in [m.base_color_texture, m.emission_texture, m.sheen_color_texture].into_iter().flatten() {
            if let Some(c) = color.get_mut(t.0 as usize) {
                *c = true;
            }
        }
    }
    color
}

pub(super) struct TextureArrays {
    buckets: Vec<Bucket>,
    pub(super) refs: Vec<u32>,
    uploaded: Vec<(u64, bool)>,
    scene: u64,
}

struct Bucket {
    size: u32,
    used: u32,
    capacity: u32,
    texture: wgpu::Texture,
    view: wgpu::TextureView,
    srgb_view: wgpu::TextureView,
}

struct Array {
    texture: wgpu::Texture,
    view: wgpu::TextureView,
    srgb_view: wgpu::TextureView,
}

fn create_array(ctx: &crate::Context, size: u32, layers: u32) -> Array {
    let texture = ctx.device.create_texture(&wgpu::TextureDescriptor {
        label: Some("material textures"),
        size: wgpu::Extent3d { width: size, height: size, depth_or_array_layers: layers },
        mip_level_count: size.ilog2() + 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: wgpu::TextureFormat::Rgba8Unorm,
        usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST | wgpu::TextureUsages::COPY_SRC,
        view_formats: &[wgpu::TextureFormat::Rgba8UnormSrgb],
    });
    let view_as = |format| {
        texture.create_view(&wgpu::TextureViewDescriptor {
            format: Some(format),
            dimension: Some(wgpu::TextureViewDimension::D2Array),
            ..Default::default()
        })
    };
    let (view, srgb_view) = (view_as(wgpu::TextureFormat::Rgba8Unorm), view_as(wgpu::TextureFormat::Rgba8UnormSrgb));
    Array { texture, view, srgb_view }
}

impl TextureArrays {
    pub fn new(ctx: &crate::Context) -> Self {
        let buckets = TEX_BUCKETS
            .iter()
            .map(|_| {
                let Array { texture, view, srgb_view } = create_array(ctx, 1, 1);
                Bucket { size: 1, used: 0, capacity: 0, texture, view, srgb_view }
            })
            .collect();
        Self { buckets, refs: Vec::new(), uploaded: Vec::new(), scene: 0 }
    }

    pub fn views(&self) -> impl Iterator<Item = &wgpu::TextureView> {
        self.buckets.iter().map(|b| &b.view)
    }

    pub fn srgb_views(&self) -> impl Iterator<Item = &wgpu::TextureView> {
        self.buckets.iter().map(|b| &b.srgb_view)
    }

    pub fn sync(&mut self, ctx: &crate::Context, scene: u64, textures: &[Texture], stamps: &[u64], color: &[bool]) -> bool {
        let mut recreated = false;
        if scene != self.scene {
            *self = Self::new(ctx);
            self.scene = scene;
            recreated = true;
        }
        let wanted = || stamps.iter().copied().zip(color.iter().copied());
        let same = self.uploaded.iter().zip(wanted()).take_while(|(a, b)| *a == b).count();
        if same < self.refs.len() {
            self.refs.truncate(same);
            self.uploaded.truncate(same);
            for (b, bucket) in self.buckets.iter_mut().enumerate() {
                bucket.used = self.refs.iter().filter(|&&r| (r >> 24) as usize == b).count() as u32;
            }
        }
        let max_dim = ctx.device.limits().max_texture_dimension_2d;
        let max_layers = ctx.device.limits().max_texture_array_layers;
        let usable = TEX_BUCKETS.iter().filter(|&&b| b <= max_dim).count();
        let mut used: Vec<u32> = self.buckets.iter().map(|b| b.used).collect();
        let mut jobs = Vec::new();
        for (t, state) in textures.iter().zip(wanted()).skip(self.refs.len()) {
            let size = t.width.max(t.height);
            let mut b = TEX_BUCKETS[..usable].iter().position(|&s| s >= size).unwrap_or(usable - 1);
            while used[b] >= max_layers && b + 1 < usable {
                b += 1;
            }
            self.refs.push(((b as u32) << 24) | used[b]);
            self.uploaded.push(state);
            jobs.push((b, used[b], t, state.1));
            used[b] += 1;
        }
        for (b, (bucket, &n)) in self.buckets.iter_mut().zip(&used).enumerate() {
            if n > bucket.capacity {
                bucket.grow(ctx, TEX_BUCKETS[b], n.max(2 * bucket.capacity).clamp(4, max_layers));
                recreated = true;
            }
            bucket.used = n;
        }
        rrender_model::par_map(&jobs, |&(b, layer, t, color)| {
            write_layer(ctx, &self.buckets[b].texture, self.buckets[b].size, layer, t, color);
        });
        recreated
    }
}

impl Bucket {
    fn grow(&mut self, ctx: &crate::Context, size: u32, capacity: u32) {
        let Array { texture, view, srgb_view } = create_array(ctx, size, capacity);
        if self.used > 0 {
            let mut enc = ctx.device.create_command_encoder(&Default::default());
            for mip in 0..size.ilog2() + 1 {
                let s = (size >> mip).max(1);
                enc.copy_texture_to_texture(
                    wgpu::TexelCopyTextureInfo {
                        texture: &self.texture,
                        mip_level: mip,
                        origin: wgpu::Origin3d::ZERO,
                        aspect: wgpu::TextureAspect::All,
                    },
                    wgpu::TexelCopyTextureInfo {
                        texture: &texture,
                        mip_level: mip,
                        origin: wgpu::Origin3d::ZERO,
                        aspect: wgpu::TextureAspect::All,
                    },
                    wgpu::Extent3d { width: s, height: s, depth_or_array_layers: self.used },
                );
            }
            ctx.queue.submit([enc.finish()]);
        }
        (self.size, self.capacity, self.texture, self.view, self.srgb_view) = (size, capacity, texture, view, srgb_view);
    }
}

struct SrgbCodec {
    decode: [f32; 256],
    code_upper_bounds: [f32; 255],
}

impl SrgbCodec {
    fn new() -> Self {
        Self {
            decode: std::array::from_fn(|v| srgb8_to_linear(v as u8)),
            code_upper_bounds: std::array::from_fn(|v| srgb_to_linear((v as f32 + 0.5) / 255.0)),
        }
    }

    fn encode(&self, linear: f32) -> u8 {
        self.code_upper_bounds.partition_point(|&bound| bound <= linear) as u8
    }
}

fn resized(t: &Texture, size: u32, srgb: Option<&SrgbCodec>) -> Vec<u8> {
    let filter = image::imageops::FilterType::Triangle;
    let Some(codec) = srgb else {
        let img = image::RgbaImage::from_raw(t.width, t.height, t.data.clone()).expect("validated by Scene::add_texture");
        return image::imageops::resize(&img, size, size, filter).into_raw();
    };
    let linear: Vec<f32> = t
        .data
        .as_chunks::<4>()
        .0
        .iter()
        .flat_map(|p| [codec.decode[p[0] as usize], codec.decode[p[1] as usize], codec.decode[p[2] as usize], p[3] as f32 / 255.0])
        .collect();
    let img = image::Rgba32FImage::from_raw(t.width, t.height, linear).expect("validated by Scene::add_texture");
    let out = image::imageops::resize(&img, size, size, filter);
    out.pixels()
        .flat_map(|p| [codec.encode(p[0]), codec.encode(p[1]), codec.encode(p[2]), (p[3].clamp(0.0, 1.0) * 255.0).round() as u8])
        .collect()
}

fn write_layer(ctx: &crate::Context, array: &wgpu::Texture, size: u32, layer: u32, t: &Texture, color: bool) {
    let codec = color.then(SrgbCodec::new);
    let mut level =
        if t.width == size && t.height == size { Cow::Borrowed(&t.data[..]) } else { Cow::Owned(resized(t, size, codec.as_ref())) };
    for mip in 0..size.ilog2() + 1 {
        let s = (size >> mip).max(1);
        if mip > 0 {
            level = Cow::Owned(half_size(&level, 2 * s as usize, codec.as_ref()));
        }
        ctx.queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: array,
                mip_level: mip,
                origin: wgpu::Origin3d { x: 0, y: 0, z: layer },
                aspect: wgpu::TextureAspect::All,
            },
            &level,
            wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(s * 4), rows_per_image: Some(s) },
            wgpu::Extent3d { width: s, height: s, depth_or_array_layers: 1 },
        );
    }
}

fn half_size(src: &[u8], s: usize, srgb: Option<&SrgbCodec>) -> Vec<u8> {
    let h = s / 2;
    let mut out = Vec::with_capacity(h * h * 4);
    let mean = |a: &[u8; 8], b: &[u8; 8], c: usize| ((a[c] as u16 + a[c + 4] as u16 + b[c] as u16 + b[c + 4] as u16 + 2) / 4) as u8;
    for rows in src.chunks_exact(2 * s * 4) {
        let (r0, r1) = rows.split_at(s * 4);
        for (a, b) in r0.as_chunks::<8>().0.iter().zip(r1.as_chunks::<8>().0) {
            match srgb {
                None => out.extend((0..4).map(|c| mean(a, b, c))),
                Some(codec) => {
                    let linear_mean =
                        |c: usize| 0.25 * [a[c], a[c + 4], b[c], b[c + 4]].iter().map(|&v| codec.decode[v as usize]).sum::<f32>();
                    out.extend((0..3).map(|c| codec.encode(linear_mean(c))));
                    out.push(mean(a, b, 3));
                }
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn half_size_averages_2x2_blocks() {
        let src = [0, 0, 0, 255, 4, 8, 12, 255, 8, 16, 24, 255, 12, 24, 36, 255];
        assert_eq!(half_size(&src, 2, None), [6, 12, 18, 255]);
        let big = vec![7u8; 16 * 16 * 4];
        assert_eq!(half_size(&big, 16, None), vec![7u8; 8 * 8 * 4]);
    }

    #[test]
    fn color_textures_are_averaged_as_light_not_as_code_values() {
        let codec = SrgbCodec::new();
        for v in 0..=255u8 {
            assert_eq!(codec.encode(codec.decode[v as usize]), v);
        }
        let checker = [200, 200, 200, 255, 60, 60, 60, 0, 60, 60, 60, 0, 200, 200, 200, 255];
        assert_eq!(half_size(&checker, 2, None), [130, 130, 130, 128]);
        assert_eq!(half_size(&checker, 2, Some(&codec)), [151, 151, 151, 128]);

        let stripes = Texture::from_rgba8(2, 1, vec![200, 200, 200, 255, 60, 60, 60, 255]).unwrap();
        let middle = |srgb: Option<&SrgbCodec>| resized(&stripes, 4, srgb)[4];
        assert!(middle(Some(&codec)) > middle(None), "linear {} against encoded {}", middle(Some(&codec)), middle(None));
    }

    #[test]
    fn only_textures_used_as_color_are_treated_as_srgb() {
        use rrender_model::TextureId;
        let base = Material::default().base_texture(TextureId(2));
        let data = Material { metallic_roughness_texture: Some(TextureId(0)), normal_texture: Some(TextureId(1)), ..Material::default() };
        let glow = Material { emission_texture: Some(TextureId(3)), sheen_color_texture: Some(TextureId(9)), ..Material::default() };
        assert_eq!(color_textures(&[base, data, glow], 5), [false, false, true, true, false]);
    }
}
