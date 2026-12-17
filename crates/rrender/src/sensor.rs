use glam::Vec3;

use crate::{Camera, Error, Frame, Result};
use rrender_model::Rng;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum SensorResponse {
    Surface = 0,
    Follow = 1,
    Invalid = 2,
}

#[derive(Clone, Debug, PartialEq)]
pub struct DepthSensor {
    pub emitter_offset: Vec3,
    pub transparent: SensorResponse,
    pub mirror: SensorResponse,
    pub mirror_roughness: f32,
    pub min_reflectance: f32,
}

impl DepthSensor {
    pub fn active_stereo() -> Self {
        Self {
            emitter_offset: Vec3::new(0.05, 0.0, 0.0),
            transparent: SensorResponse::Follow,
            mirror: SensorResponse::Follow,
            mirror_roughness: 0.1,
            min_reflectance: 0.02,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct DepthNoise {
    pub sigma_at_1m: f32,
    pub min_depth: f32,
    pub max_depth: f32,
    pub max_incidence: f32,
    pub edge_threshold: f32,
    pub edge_dropout: u32,
    pub dropout: f32,
    pub seed: u64,
}

impl DepthNoise {
    pub const NONE: Self = Self {
        sigma_at_1m: 0.0,
        min_depth: 0.0,
        max_depth: f32::INFINITY,
        max_incidence: std::f32::consts::FRAC_PI_2,
        edge_threshold: 0.05,
        edge_dropout: 0,
        dropout: 0.0,
        seed: 0,
    };

    pub fn active_stereo() -> Self {
        Self {
            sigma_at_1m: 0.003,
            min_depth: 0.2,
            max_depth: 10.0,
            max_incidence: 80f32.to_radians(),
            edge_threshold: 0.05,
            edge_dropout: 2,
            dropout: 0.002,
            seed: 0,
        }
    }

    pub fn apply(&self, frame: &Frame, camera: &Camera) -> Result<Vec<f32>> {
        let depth = if frame.sensor_depth.is_empty() { &frame.depth } else { &frame.sensor_depth };
        if depth.is_empty() {
            return Err(Error::MissingOutput("depth"));
        }
        let check_incidence = self.max_incidence < std::f32::consts::FRAC_PI_2;
        if check_incidence && frame.normal.is_empty() {
            return Err(Error::MissingOutput("normal"));
        }
        let (w, h) = (frame.width as usize, frame.height as usize);
        let mut out = depth.clone();

        if self.edge_dropout > 0 {
            self.drop_at_edges(depth, w, h, &mut out);
        }

        let cos_max = self.max_incidence.cos();
        let mut rng = Rng::new(self.seed ^ frame.index.wrapping_mul(0x9e37_79b9_7f4a_7c15));
        for y in 0..h {
            for x in 0..w {
                let i = y * w + x;
                let z = out[i];
                if z <= 0.0 {
                    continue;
                }
                if check_incidence {
                    let d = camera.pixel_ray(glam::Vec2::new(x as f32 + 0.5, y as f32 + 0.5));
                    if Vec3::from(frame.normal[i]).dot(d).abs() < cos_max {
                        out[i] = 0.0;
                        continue;
                    }
                }
                let noisy = z + self.sigma_at_1m * z * z * rng.normal();
                let dropped = self.dropout > 0.0 && rng.f32() < self.dropout;
                out[i] = if dropped || noisy < self.min_depth || noisy > self.max_depth { 0.0 } else { noisy };
            }
        }
        Ok(out)
    }

    fn drop_at_edges(&self, depth: &[f32], w: usize, h: usize, out: &mut [f32]) {
        let mut edge = vec![false; w * h];
        for y in 0..h {
            for x in 0..w {
                let i = y * w + x;
                for j in [(x + 1 < w).then(|| i + 1), (y + 1 < h).then(|| i + w)].into_iter().flatten() {
                    let (a, b) = (depth[i], depth[j]);
                    if a > 0.0 && b > 0.0 && (a - b).abs() > self.edge_threshold * a.min(b) {
                        edge[if a > b { i } else { j }] = true;
                    }
                }
            }
        }
        let r = self.edge_dropout as usize - 1;
        for y in 0..h {
            for x in 0..w {
                if !edge[y * w + x] {
                    continue;
                }
                for yy in y.saturating_sub(r)..(y + r + 1).min(h) {
                    for xx in x.saturating_sub(r)..(x + r + 1).min(w) {
                        if depth[yy * w + xx] >= depth[y * w + x] * (1.0 - self.edge_threshold) {
                            out[yy * w + xx] = 0.0;
                        }
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame(depth: Vec<f32>, w: u32, h: u32, normal: [f32; 3]) -> Frame {
        let n = depth.len();
        Frame { depth, normal: vec![normal; n], ..Frame::empty(0, w, h, 0) }
    }

    fn camera(w: u32, h: u32) -> Camera {
        Camera::look_at(Vec3::ZERO, Vec3::NEG_Z, Vec3::Y, 0.5, w, h)
    }

    #[test]
    fn none_is_identity() {
        let f = frame((0..64).map(|i| i as f32 * 0.1).collect(), 8, 8, [0.0, 0.0, 1.0]);
        assert_eq!(DepthNoise::NONE.apply(&f, &camera(8, 8)).unwrap(), f.depth);
    }

    #[test]
    fn edge_holes_fall_on_the_background_side() {
        let (w, h) = (10u32, 4u32);
        let depth = (0..w * h).map(|i| if i % w < 5 { 1.0 } else { 2.0 }).collect();
        let f = frame(depth, w, h, [0.0, 0.0, 1.0]);
        let noise = DepthNoise { edge_dropout: 2, ..DepthNoise::NONE };
        let out = noise.apply(&f, &camera(w, h)).unwrap();
        for y in 0..h as usize {
            let row = &out[y * w as usize..(y + 1) * w as usize];
            assert_eq!(row, &[1.0, 1.0, 1.0, 1.0, 1.0, 0.0, 0.0, 2.0, 2.0, 2.0]);
        }
    }

    #[test]
    fn grazing_surfaces_are_dropped() {
        let f = frame(vec![1.0; 16], 4, 4, [1.0, 0.0, 0.0]);
        let noise = DepthNoise { max_incidence: 1.0, ..DepthNoise::NONE };
        assert!(noise.apply(&f, &camera(4, 4)).unwrap().iter().all(|&d| d == 0.0));
    }

    #[test]
    fn noise_grows_with_depth_squared_and_is_reproducible() {
        let f = frame(vec![2.0; 100_000], 1000, 100, [0.0, 0.0, 1.0]);
        let noise = DepthNoise { sigma_at_1m: 0.01, ..DepthNoise::NONE };
        let out = noise.apply(&f, &camera(1000, 100)).unwrap();
        let mean = out.iter().sum::<f32>() / out.len() as f32;
        let std = (out.iter().map(|d| (d - mean).powi(2)).sum::<f32>() / out.len() as f32).sqrt();
        assert!((mean - 2.0).abs() < 1e-3, "mean {mean}");
        assert!((std - 0.04).abs() < 0.002, "std {std}");
        assert_eq!(out, noise.apply(&f, &camera(1000, 100)).unwrap());
    }
}
