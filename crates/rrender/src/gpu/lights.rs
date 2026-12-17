use bytemuck::{Pod, Zeroable};
use glam::Vec3;
use std::f32::consts::{PI, TAU};
use std::sync::Arc;

use super::light_tree::LightBounds;
use super::{SceneGpu, luminance, upload};
use crate::scene::{Environment, Light};

pub(crate) const LIGHT_TRIANGLE: u32 = 0;
pub(crate) const LIGHT_POINT: u32 = 1;
pub(crate) const LIGHT_SPOT: u32 = 2;
const LIGHT_DIRECTIONAL: u32 = 3;

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub(super) struct GpuLight {
    pub(super) a: [f32; 4],
    pub(super) b: [f32; 4],
    pub(super) c: [f32; 4],
    pub(super) emission: [f32; 4],
    pub(super) kind: u32,
    pub(super) node: u32,
    pub(super) _pad: f32,
    pub(super) area: f32,
}

const ENV_CDF_TOTAL: f64 = (1u32 << 31) as f64;

fn cdf_starts(weights: &[f32]) -> impl Iterator<Item = u32> + '_ {
    let sum: f64 = weights.iter().map(|&w| w as f64).sum();
    let n = weights.len();
    let mut before = 0.0;
    (0..=n).map(move |i| {
        let share = if i == n {
            1.0
        } else if sum > 0.0 {
            before / sum
        } else {
            i as f64 / n as f64
        };
        before += weights.get(i).map_or(0.0, |&w| w as f64);
        (share.min(1.0) * ENV_CDF_TOTAL).round() as u32
    })
}

fn env_cdf(weights: &[f32], width: usize) -> Vec<u32> {
    let rows: Vec<f32> = weights.chunks_exact(width).map(|row| row.iter().sum()).collect();
    cdf_starts(&rows).chain(weights.chunks_exact(width).flat_map(cdf_starts)).collect()
}

pub(super) fn analytic_light(l: &Light) -> (GpuLight, Option<LightBounds>) {
    let mut g = GpuLight::zeroed();
    let bounds = match *l {
        Light::Point { position, color, intensity, radius } => {
            g.kind = LIGHT_POINT;
            g.a = position.extend(radius.max(0.0)).to_array();
            g.emission = (color * intensity).extend(0.0).to_array();
            Some(LightBounds::point(position, radius.max(0.0), luminance(color * intensity) * 4.0 * PI))
        }
        Light::Spot { position, direction, color, intensity, inner_angle, outer_angle, radius } => {
            g.kind = LIGHT_SPOT;
            g.a = position.extend(radius.max(0.0)).to_array();
            g.b = direction.normalize().extend(outer_angle.cos()).to_array();
            g.c = [0.0, 0.0, 0.0, inner_angle.min(outer_angle).cos()];
            g.emission = (color * intensity).extend(0.0).to_array();
            let phi = luminance(color * intensity) * TAU * (1.0 - outer_angle.cos()).max(1e-3);
            Some(LightBounds::spot(position, radius.max(0.0), direction, inner_angle, outer_angle, phi))
        }
        Light::Directional { direction, color, irradiance, angular_radius } => {
            g.kind = LIGHT_DIRECTIONAL;
            g.a = direction.normalize().extend(angular_radius.cos()).to_array();
            g.emission = (color * irradiance).extend(0.0).to_array();
            None
        }
    };
    (g, bounds)
}

struct EnvTexels {
    texels: Vec<[half::f16; 4]>,
    scale: f32,
}

fn env_texels(data: &[Vec3]) -> EnvTexels {
    let radiance = |c: Vec3| c.map(|v| if v.is_finite() { v.max(0.0) } else { 0.0 });
    let brightest = data.iter().map(|&c| radiance(c).max_element()).fold(0.0, f32::max);
    let scale = (brightest / half::f16::MAX.to_f32()).max(1.0);
    let texels = data
        .iter()
        .map(|&c| {
            let c = radiance(c) / scale;
            [c.x, c.y, c.z, 1.0].map(half::f16::from_f32)
        })
        .collect();
    EnvTexels { texels, scale }
}

fn filtered_texel_means(values: &[f32], w: u32, h: u32) -> Vec<f32> {
    const BILINEAR_SHARE: [f32; 3] = [0.125, 0.75, 0.125];
    let texel = |x: u32, y: u32| values[(y * w + x % w) as usize];
    let mut means = Vec::with_capacity(values.len());
    for y in 0..h {
        let rows = [y.saturating_sub(1), y, (y + 1).min(h - 1)];
        for x in 0..w {
            let row_mean = |y: u32| (0..3).map(|k| BILINEAR_SHARE[k as usize] * texel(x + w - 1 + k, y)).sum::<f32>();
            means.push(rows.iter().zip(BILINEAR_SHARE).map(|(&y, share)| share * row_mean(y)).sum());
        }
    }
    means
}

pub(super) fn env_texture(ctx: &crate::Context, w: u32, h: u32, texels: &[[half::f16; 4]]) -> wgpu::TextureView {
    let tex = ctx.device.create_texture(&wgpu::TextureDescriptor {
        label: Some("environment"),
        size: wgpu::Extent3d { width: w, height: h, depth_or_array_layers: 1 },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: wgpu::TextureFormat::Rgba16Float,
        usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
        view_formats: &[],
    });
    ctx.queue.write_texture(
        tex.as_image_copy(),
        bytemuck::cast_slice(texels),
        wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(w * 8), rows_per_image: Some(h) },
        tex.size(),
    );
    tex.create_view(&Default::default())
}

impl SceneGpu {
    pub(super) fn upload_environment(&mut self, ctx: &crate::Context, env: &Environment) -> bool {
        match env {
            Environment::Color(c) => {
                self.env_mode = 0;
                self.env_color = *c;
                self.env_rotation = 0.0;
                false
            }
            Environment::Hdri { image, intensity, rotation } => {
                let (w, h) = (image.width, image.height);
                self.env_mode = 1;
                self.env_rotation = *rotation;
                self.env_size = [w, h];
                let cached = self.env_image.as_ref().is_some_and(|i| Arc::ptr_eq(i, image));
                let uploaded = (!cached).then(|| env_texels(&image.data));
                if let Some(env) = &uploaded {
                    self.env_scale = env.scale;
                }
                self.env_color = Vec3::splat(*intensity * self.env_scale);
                let Some(env) = uploaded else { return false };
                self.env_image = Some(image.clone());
                self.env_view = env_texture(ctx, w, h, &env.texels);
                let lum: Vec<f32> = env.texels.iter().map(|t| luminance(Vec3::new(t[0].to_f32(), t[1].to_f32(), t[2].to_f32()))).collect();
                let mut weights = filtered_texel_means(&lum, w, h);
                for (y, row) in weights.chunks_exact_mut(w as usize).enumerate() {
                    let sin_theta = ((y as f32 + 0.5) / h as f32 * PI).sin();
                    row.iter_mut().for_each(|m| *m *= sin_theta);
                }
                let mean = weights.iter().sum::<f32>() / weights.len() as f32;
                weights.iter_mut().for_each(|w| *w += mean * 1e-3);
                upload(ctx, &mut self.env_cdf, bytemuck::cast_slice(&env_cdf(&weights, w as usize)));
                true
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn environment_texels_keep_radiance_above_the_half_float_range() {
        let sun = 4.0e6;
        let env = env_texels(&[Vec3::splat(0.5), Vec3::new(sun, 0.5 * sun, 0.0), Vec3::new(f32::NAN, -1.0, f32::INFINITY)]);
        let stored = |i: usize| Vec3::new(env.texels[i][0].to_f32(), env.texels[i][1].to_f32(), env.texels[i][2].to_f32()) * env.scale;
        assert!((stored(1) / sun - Vec3::new(1.0, 0.5, 0.0)).abs().max_element() < 1e-3, "{}", stored(1));
        assert!((stored(0) - Vec3::splat(0.5)).abs().max_element() < 1e-3, "{}", stored(0));
        assert_eq!(stored(2), Vec3::ZERO);
        assert_eq!(env_texels(&[Vec3::ONE]).scale, 1.0);
    }

    fn shares(starts: &[u32]) -> Vec<f64> {
        starts.windows(2).map(|s| (s[1] - s[0]) as f64 / ENV_CDF_TOTAL).collect()
    }

    #[test]
    fn env_cdf_holds_the_share_of_each_row_and_of_each_texel_in_its_row() {
        let cdf = env_cdf(&[1.0, 3.0, 0.0, 12.0, 0.0, 0.0], 2);
        assert_eq!(shares(&cdf[..4]), [0.25, 0.75, 0.0]);
        assert_eq!(shares(&cdf[4..7]), [0.25, 0.75]);
        assert_eq!(shares(&cdf[7..10]), [0.0, 1.0]);
        assert_eq!(shares(&cdf[10..]), [0.5, 0.5]);
    }

    #[test]
    fn texel_means_are_those_of_the_bilinear_lookup() {
        let means = filtered_texel_means(&[0.0, 0.0, 0.0, 0.0, 64.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], 4, 3);
        assert_eq!(means, [6.0, 1.0, 0.0, 1.0, 36.0, 6.0, 0.0, 6.0, 6.0, 1.0, 0.0, 1.0]);
    }
}
