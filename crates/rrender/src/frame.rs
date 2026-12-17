use std::path::Path;

use crate::{Error, Result};

#[derive(Clone, Debug)]
pub struct Frame {
    pub index: u64,
    pub width: u32,
    pub height: u32,
    pub samples: u32,
    pub color: Vec<[f32; 4]>,
    pub depth: Vec<f32>,
    pub sensor_depth: Vec<f32>,
    pub distance: Vec<f32>,
    pub normal: Vec<[f32; 3]>,
    pub albedo: Vec<[f32; 3]>,
    pub instance_id: Vec<u32>,
    pub semantic_id: Vec<u32>,
    pub material_id: Vec<u32>,
}

fn require<T>(data: &[T], name: &'static str) -> Result<()> {
    if data.is_empty() { Err(Error::MissingOutput(name)) } else { Ok(()) }
}

impl Frame {
    pub fn empty(index: u64, width: u32, height: u32, samples: u32) -> Self {
        Self {
            index,
            width,
            height,
            samples,
            color: Vec::new(),
            depth: Vec::new(),
            sensor_depth: Vec::new(),
            distance: Vec::new(),
            normal: Vec::new(),
            albedo: Vec::new(),
            instance_id: Vec::new(),
            semantic_id: Vec::new(),
            material_id: Vec::new(),
        }
    }

    pub fn color_rgba8(&self, exposure: f32) -> Vec<u8> {
        self.color
            .iter()
            .flat_map(|c| {
                let straight = if c[3] > 0.0 { exposure / c[3].min(1.0) } else { exposure };
                let [r, g, b] = camera_encode([c[0] * straight, c[1] * straight, c[2] * straight]);
                [r, g, b, c[3]].map(|v| (v.clamp(0.0, 1.0) * 255.0 + 0.5) as u8)
            })
            .collect()
    }

    pub fn save_png(&self, path: impl AsRef<Path>) -> Result<()> {
        self.save_png_with_exposure(path, 1.0)
    }

    pub fn save_png_with_exposure(&self, path: impl AsRef<Path>, exposure: f32) -> Result<()> {
        require(&self.color, "color")?;
        image::save_buffer(path, &self.color_rgba8(exposure), self.width, self.height, image::ColorType::Rgba8)?;
        Ok(())
    }

    pub fn save_depth_png16(&self, path: impl AsRef<Path>, scale: f32) -> Result<()> {
        require(&self.depth, "depth")?;
        save_luma16(path, self.width, self.height, self.depth.iter().map(|&d| (d * scale).round().clamp(0.0, 65535.0) as u16).collect())
    }

    pub fn save_instance_png16(&self, path: impl AsRef<Path>) -> Result<()> {
        require(&self.instance_id, "ids")?;
        let ids: Option<Vec<u16>> = self.instance_id.iter().map(|&i| u16::try_from(i).ok()).collect();
        let ids = ids.ok_or_else(|| Error::InvalidInput(format!("an instance id above {} does not fit a 16-bit PNG", u16::MAX)))?;
        save_luma16(path, self.width, self.height, ids)
    }

    #[cfg(feature = "exr")]
    pub fn save_exr(&self, path: impl AsRef<Path>) -> Result<()> {
        use exr::prelude::*;
        let size = (self.width as usize, self.height as usize);
        let mut channels = Vec::new();
        let mut f = |name: &str, v: Vec<f32>| channels.push(AnyChannel::new(name, FlatSamples::F32(v)));
        if !self.color.is_empty() {
            for (i, name) in ["R", "G", "B", "A"].into_iter().enumerate() {
                f(name, column(&self.color, i));
            }
        }
        if !self.depth.is_empty() {
            f("Z", self.depth.clone());
        }
        if !self.distance.is_empty() {
            f("distance", self.distance.clone());
        }
        if !self.sensor_depth.is_empty() {
            f("sensor_depth", self.sensor_depth.clone());
        }
        if !self.normal.is_empty() {
            for (i, name) in ["normal.X", "normal.Y", "normal.Z"].into_iter().enumerate() {
                f(name, column(&self.normal, i));
            }
        }
        if !self.albedo.is_empty() {
            for (i, name) in ["albedo.R", "albedo.G", "albedo.B"].into_iter().enumerate() {
                f(name, column(&self.albedo, i));
            }
        }
        if !self.instance_id.is_empty() {
            channels.push(AnyChannel::new("instance", FlatSamples::U32(self.instance_id.clone())));
            channels.push(AnyChannel::new("semantic", FlatSamples::U32(self.semantic_id.clone())));
            channels.push(AnyChannel::new("material", FlatSamples::U32(self.material_id.clone())));
        }
        if channels.is_empty() {
            return Err(crate::Error::MissingOutput("any"));
        }
        let channels = AnyChannels::sort(SmallVec::from_vec(channels));
        Image::from_channels(size, channels).write().to_file(path).map_err(|e| crate::Error::Exr(e.to_string()))
    }
}

#[cfg(feature = "exr")]
fn column<const N: usize>(rows: &[[f32; N]], i: usize) -> Vec<f32> {
    rows.iter().map(|r| r[i]).collect()
}

fn save_luma16(path: impl AsRef<Path>, width: u32, height: u32, data: Vec<u16>) -> Result<()> {
    let img = image::ImageBuffer::<image::Luma<u16>, _>::from_raw(width, height, data)
        .ok_or_else(|| Error::InvalidInput(format!("frame data does not match {width}x{height}")))?;
    img.save(path)?;
    Ok(())
}

pub fn camera_encode(c: [f32; 3]) -> [f32; 3] {
    c.map(|v| rrender_model::color::linear_to_srgb(v.clamp(0.0, 1.0)))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn png_color_is_straight_alpha() {
        let mut frame = Frame::empty(0, 3, 1, 1);
        frame.color = vec![[0.25, 0.25, 0.25, 0.5], [0.0, 0.0, 0.0, 0.0], [0.5, 0.5, 0.5, 1.0]];
        let rgba = frame.color_rgba8(1.0);
        let half = camera_encode([0.5; 3]).map(|v| (v * 255.0 + 0.5) as u8);
        assert_eq!(rgba[..4], [half[0], half[1], half[2], 128]);
        assert_eq!(rgba[4..8], [0, 0, 0, 0]);
        assert_eq!(rgba[8..], [half[0], half[1], half[2], 255]);
    }

    #[test]
    fn instance_ids_that_do_not_fit_16_bits_are_an_error() {
        let mut frame = Frame::empty(0, 2, 1, 0);
        frame.instance_id = vec![7, 70_000];
        let path = std::env::temp_dir().join(format!("rrender-{}-ids.png", std::process::id()));
        assert!(matches!(frame.save_instance_png16(&path), Err(Error::InvalidInput(_))));
        assert!(!path.exists());
        frame.instance_id = vec![7, 65_535];
        frame.save_instance_png16(&path).unwrap();
        let saved = image::open(&path).unwrap().into_luma16();
        std::fs::remove_file(&path).unwrap();
        assert_eq!(saved.into_raw(), [7, 65_535]);
    }
}
