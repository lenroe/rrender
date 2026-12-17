use glam::Vec3;

pub fn luminance(c: Vec3) -> f32 {
    c.dot(Vec3::new(0.2126, 0.7152, 0.0722))
}

pub fn srgb_to_linear(c: f32) -> f32 {
    if c <= 0.04045 { c / 12.92 } else { ((c + 0.055) / 1.055).powf(2.4) }
}

pub fn linear_to_srgb(c: f32) -> f32 {
    if c <= 0.003_130_8 { c * 12.92 } else { 1.055 * c.powf(1.0 / 2.4) - 0.055 }
}

pub fn linear_to_srgb8(c: Vec3) -> [u8; 3] {
    let f = |x: f32| (linear_to_srgb(x.clamp(0.0, 1.0)) * 255.0).round() as u8;
    [f(c.x), f(c.y), f(c.z)]
}

pub fn srgb8_to_linear(v: u8) -> f32 {
    srgb_to_linear(v as f32 / 255.0)
}

pub fn srgb_to_linear_rgb(c: Vec3) -> Vec3 {
    c.map(srgb_to_linear)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn srgb_round_trips() {
        for k in 0..=255u8 {
            let lin = srgb8_to_linear(k);
            assert_eq!(linear_to_srgb8(Vec3::splat(lin)), [k; 3]);
        }
        assert_eq!(linear_to_srgb8(Vec3::new(-1.0, 0.5, 2.0)), [0, 188, 255]);
        assert!((srgb_to_linear_rgb(Vec3::splat(0.5)).x - 0.214).abs() < 1e-3);
    }
}
