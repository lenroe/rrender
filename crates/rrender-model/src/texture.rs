use std::path::Path;

use crate::Result;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct TextureId(pub u32);

#[derive(Clone, Debug)]
pub struct Texture {
    pub width: u32,
    pub height: u32,
    pub data: Vec<u8>,
}

impl Texture {
    pub fn from_rgba8(width: u32, height: u32, data: Vec<u8>) -> Result<Self> {
        let texture = Self { width, height, data };
        texture.validate()?;
        Ok(texture)
    }

    pub fn validate(&self) -> Result<()> {
        let expected = self.width as usize * self.height as usize * 4;
        if self.width == 0 || self.height == 0 || self.data.len() != expected {
            return Err(crate::Error::InvalidInput(format!(
                "texture {}x{} needs {expected} RGBA8 bytes, got {}",
                self.width,
                self.height,
                self.data.len()
            )));
        }
        Ok(())
    }

    pub fn load(path: impl AsRef<Path>) -> Result<Self> {
        Ok(Self::from_image(image::open(path)?))
    }

    #[must_use]
    pub fn downscaled(self, max_size: u32) -> Self {
        let size = self.width.max(self.height);
        if size <= max_size || max_size == 0 {
            return self;
        }
        let (w, h) = ((self.width * max_size / size).max(1), (self.height * max_size / size).max(1));
        let img = image::RgbaImage::from_raw(self.width, self.height, self.data).expect("validated size");
        let small = image::imageops::resize(&img, w, h, image::imageops::FilterType::Triangle);
        Self { width: w, height: h, data: small.into_raw() }
    }

    pub fn from_image(img: image::DynamicImage) -> Self {
        let img = img.into_rgba8();
        Self { width: img.width(), height: img.height(), data: img.into_raw() }
    }

    pub fn checker(size: u32, n: u32, a: [u8; 3], b: [u8; 3]) -> Self {
        let mut data = Vec::with_capacity((size * size * 4) as usize);
        for y in 0..size {
            for x in 0..size {
                let c = if ((x * n / size) + (y * n / size)).is_multiple_of(2) { a } else { b };
                data.extend([c[0], c[1], c[2], 255]);
            }
        }
        Self { width: size, height: size, data }
    }
}

#[cfg(any(feature = "gltf", feature = "obj"))]
pub(crate) fn shrunk_cached(
    source: &Path,
    image: Option<u32>,
    max_size: u32,
    cache_dir: Option<&Path>,
    decode: impl FnOnce() -> Result<Texture>,
) -> Result<Texture> {
    let cached = cache_dir.and_then(|dir| Some(dir.join(format!("{:016x}.png", texture_key(source, image, max_size)?))));
    if let Some(t) = cached.as_ref().and_then(|c| Texture::load(c).ok()) {
        return Ok(t);
    }
    let t = decode()?;
    if t.width.max(t.height) <= max_size {
        return Ok(t);
    }
    let t = t.downscaled(max_size);
    if let Some(c) = cached {
        let partial = c.with_extension(format!("{}.partial", std::process::id()));
        let written = c.parent().map_or(Ok(()), std::fs::create_dir_all).is_ok()
            && image::save_buffer_with_format(&partial, &t.data, t.width, t.height, image::ColorType::Rgba8, image::ImageFormat::Png)
                .is_ok();
        if !written || std::fs::rename(&partial, &c).is_err() {
            let _ = std::fs::remove_file(&partial);
        }
    }
    Ok(t)
}

#[cfg(any(feature = "gltf", feature = "obj"))]
fn texture_key(path: &Path, image: Option<u32>, max_size: u32) -> Option<u64> {
    let meta = std::fs::metadata(path).ok()?;
    let modified = meta.modified().ok()?.duration_since(std::time::UNIX_EPOCH).ok()?.as_nanos();
    let absolute = std::fs::canonicalize(path).ok()?;
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    let index = image.map(u32::to_le_bytes);
    let bytes = [
        absolute.as_os_str().as_encoded_bytes(),
        &meta.len().to_le_bytes(),
        &modified.to_le_bytes(),
        index.as_ref().map_or(&[][..], |i| &i[..]),
        &max_size.to_le_bytes(),
    ];
    for &b in bytes.iter().flat_map(|b| b.iter()) {
        h = (h ^ b as u64).wrapping_mul(0x100_0000_01b3);
    }
    Some(h)
}
