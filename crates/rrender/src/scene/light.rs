use glam::Vec3;
use std::path::Path;

use crate::{Error, Result};

#[derive(Clone, Debug)]
pub enum Light {
    Point { position: Vec3, color: Vec3, intensity: f32, radius: f32 },
    Spot { position: Vec3, direction: Vec3, color: Vec3, intensity: f32, inner_angle: f32, outer_angle: f32, radius: f32 },
    Directional { direction: Vec3, color: Vec3, irradiance: f32, angular_radius: f32 },
}

#[derive(Clone, Debug)]
pub enum Environment {
    Color(Vec3),
    Hdri { image: std::sync::Arc<HdrImage>, intensity: f32, rotation: f32 },
}

impl Default for Environment {
    fn default() -> Self {
        Self::Color(Vec3::splat(0.0))
    }
}

impl Environment {
    pub fn upward_irradiance(&self) -> f32 {
        match self {
            Self::Color(c) => std::f32::consts::PI * rrender_model::color::luminance(*c),
            Self::Hdri { image, intensity, .. } => image.upward_irradiance() * intensity,
        }
    }
}

#[derive(Clone, Debug)]
pub struct HdrImage {
    pub width: u32,
    pub height: u32,
    pub data: Vec<Vec3>,
}

impl HdrImage {
    pub fn validate(&self) -> Result<()> {
        let texels = self.width as u64 * self.height as u64;
        if texels == 0 || texels != self.data.len() as u64 {
            return Err(Error::InvalidInput(format!(
                "environment image is {}x{} but holds {} texels",
                self.width,
                self.height,
                self.data.len()
            )));
        }
        Ok(())
    }

    pub fn upward_irradiance(&self) -> f32 {
        let (w, h) = (self.width as usize, self.height as usize);
        let mut e = 0.0f64;
        for (y, row) in self.data.chunks_exact(w.max(1)).take(h / 2).enumerate() {
            let theta = (y as f64 + 0.5) / h as f64 * std::f64::consts::PI;
            let solid_angle = (std::f64::consts::TAU / w as f64) * (std::f64::consts::PI / h as f64) * theta.sin();
            let row: f64 = row.iter().map(|&c| rrender_model::color::luminance(c) as f64).sum();
            e += row * theta.cos() * solid_angle;
        }
        e as f32
    }

    pub fn load(path: impl AsRef<Path>) -> Result<Self> {
        #[cfg(feature = "exr")]
        if path.as_ref().extension().is_some_and(|e| e.eq_ignore_ascii_case("exr")) {
            return Self::load_exr(path.as_ref());
        }
        let img = image::open(path)?;
        let scene_referred = matches!(img, image::DynamicImage::ImageRgb32F(_) | image::DynamicImage::ImageRgba32F(_));
        let img = img.into_rgb32f();
        let (width, height) = img.dimensions();
        let radiance = |p: &image::Rgb<f32>| {
            let c = Vec3::from(p.0);
            if scene_referred { c } else { rrender_model::color::srgb_to_linear_rgb(c) }
        };
        let data = img.pixels().map(radiance).collect();
        Ok(Self { width, height, data })
    }

    #[cfg(feature = "exr")]
    fn load_exr(path: &Path) -> Result<Self> {
        let image = exr::prelude::read_first_rgba_layer_from_file(
            path,
            |size, _| (size.width(), vec![Vec3::ZERO; size.area()]),
            |(width, data): &mut (usize, Vec<Vec3>), at, (r, g, b, _): (f32, f32, f32, f32)| {
                data[at.y() * *width + at.x()] = Vec3::new(r, g, b)
            },
        )
        .map_err(|e| Error::Exr(e.to_string()))?;
        let size = image.layer_data.size;
        let (_, data) = image.layer_data.channel_data.pixels;
        Ok(Self { width: size.width() as u32, height: size.height() as u32, data })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn loaded(name: &str, save: impl FnOnce(&Path)) -> HdrImage {
        let path = std::env::temp_dir().join(format!("rrender-{}-{name}", std::process::id()));
        save(&path);
        let image = HdrImage::load(&path);
        std::fs::remove_file(&path).unwrap();
        image.unwrap()
    }

    #[test]
    fn display_referred_files_are_decoded_and_float_files_are_taken_as_radiance() {
        let png = loaded("grey.png", |path| image::RgbImage::from_pixel(2, 1, image::Rgb([188, 188, 188])).save(path).unwrap());
        assert_eq!((png.width, png.height), (2, 1));
        assert!((png.data[0] - Vec3::splat(0.5)).abs().max_element() < 0.005, "{}", png.data[0]);

        let bright = Vec3::new(188.0, 0.5, 0.0);
        let matches_bright = |image: HdrImage| {
            assert_eq!((image.width, image.height, image.data.len()), (2, 1, 2));
            assert!((image.data[1] - bright).abs().max_element() < 0.01 * bright.x, "{}", image.data[1]);
        };
        matches_bright(loaded("sun.hdr", |path| image::Rgb32FImage::from_pixel(2, 1, image::Rgb(bright.to_array())).save(path).unwrap()));
        #[cfg(feature = "exr")]
        matches_bright(loaded("sun.exr", |path| exr::prelude::write_rgb_file(path, 2, 1, |_, _| (bright.x, bright.y, bright.z)).unwrap()));
    }

    #[test]
    fn upward_irradiance_of_a_uniform_sky_is_pi() {
        let sky = HdrImage { width: 256, height: 128, data: vec![Vec3::ONE; 256 * 128] };
        assert!((sky.upward_irradiance() - std::f32::consts::PI).abs() < 1e-3, "{}", sky.upward_irradiance());
    }
}
