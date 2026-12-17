use glam::Vec3;
use std::f32::consts::PI;
use std::sync::Arc;

use crate::scene::{Environment, HdrImage};

mod sphere_test;

pub use sphere_test::sphere_test;

pub fn default_sky() -> Environment {
    Environment::Hdri { image: Arc::new(sky(1024, Vec3::new(0.5, 0.6, -0.4), 2000.0)), intensity: 1.0, rotation: 0.0 }
}

pub fn sky(width: u32, sun_dir: Vec3, sun_radiance: f32) -> HdrImage {
    let height = width / 2;
    let sun = sun_dir.normalize();
    let cos_sun = (0.03f32).cos();
    let mut data = Vec::with_capacity((width * height) as usize);
    for y in 0..height {
        for x in 0..width {
            let (u, v) = ((x as f32 + 0.5) / width as f32, (y as f32 + 0.5) / height as f32);
            let (phi, theta) = ((u - 0.5) * 2.0 * PI, v * PI);
            let d = Vec3::new(theta.sin() * phi.sin(), theta.cos(), -theta.sin() * phi.cos());
            let c = if d.y > 0.0 {
                let t = d.y.powf(0.4);
                Vec3::new(0.9, 0.95, 1.0).lerp(Vec3::new(0.25, 0.45, 0.9), t)
            } else {
                Vec3::splat(0.25)
            };
            let s = if d.dot(sun) > cos_sun { sun_radiance } else { 0.0 };
            data.push(c + Vec3::splat(s));
        }
    }
    HdrImage { width, height, data }
}
