use glam::{Vec2, Vec3};

use crate::TextureId;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum AlphaMode {
    #[default]
    Opaque,
    Mask(f32),
    Blend,
}

#[derive(Clone, Debug)]
pub struct Material {
    pub base_color: Vec3,
    pub alpha: f32,
    pub alpha_mode: AlphaMode,
    pub base_color_texture: Option<TextureId>,

    pub metallic: f32,
    pub roughness: f32,
    pub anisotropy: f32,
    pub anisotropic_rotation: f32,
    pub metallic_roughness_texture: Option<TextureId>,

    pub normal_texture: Option<TextureId>,
    pub normal_scale: f32,

    pub emission: Vec3,
    pub emission_strength: f32,
    pub emission_texture: Option<TextureId>,

    pub ior: f32,
    pub transmission: f32,
    pub transmission_texture: Option<TextureId>,
    pub thin_walled: bool,
    pub attenuation_color: Vec3,
    pub attenuation_distance: f32,
    pub uv_scale: Vec2,
    pub clearcoat: f32,
    pub clearcoat_roughness: f32,
    pub sheen_color: Vec3,
    pub sheen_roughness: f32,
    pub sheen_color_texture: Option<TextureId>,
    pub sheen_roughness_texture: Option<TextureId>,
    pub subsurface: f32,
    pub subsurface_radius: Vec3,
    pub subsurface_scale: f32,
    pub subsurface_anisotropy: f32,
    pub thin_film_thickness: f32,
    pub thin_film_ior: f32,
    pub finish: Vec<FinishLayer>,
}

pub const MAX_FINISH_LAYERS: usize = 4;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Mask {
    Texture(TextureId),
    Noise,
    Scratches,
    Cells,
    Grooves,
}

#[derive(Clone, Debug, PartialEq)]
pub struct FinishLayer {
    pub mask: Mask,
    pub scale: f32,
    pub threshold: f32,
    pub softness: f32,
    pub strength: f32,
    pub upward: f32,
    pub color: Option<Vec3>,
    pub roughness: Option<f32>,
    pub metallic: Option<f32>,
    pub clearcoat: Option<f32>,
    pub thin_film: Option<f32>,
    pub bump: f32,
}

impl FinishLayer {
    pub fn new(mask: Mask, scale: f32) -> Self {
        Self {
            mask,
            scale,
            threshold: 0.0,
            softness: 1.0,
            strength: 1.0,
            upward: 0.0,
            color: None,
            roughness: None,
            metallic: None,
            clearcoat: None,
            thin_film: None,
            bump: 0.0,
        }
    }

    pub fn scratches(density: f32) -> Self {
        Self { strength: density, bump: 0.5, roughness: Some(0.2), ..Self::new(Mask::Scratches, 0.02) }
    }

    pub fn smudges(amount: f32) -> Self {
        Self { threshold: 0.5, softness: 0.18, strength: amount, roughness: Some(0.4), ..Self::new(Mask::Noise, 0.12) }
    }

    pub fn dust(amount: f32) -> Self {
        Self {
            threshold: 0.2,
            softness: 0.5,
            strength: 0.7 * amount,
            upward: 1.0,
            color: Some(Vec3::new(0.42, 0.40, 0.37)),
            roughness: Some(0.95),
            metallic: Some(0.0),
            ..Self::new(Mask::Noise, 0.04)
        }
    }

    pub fn prints(mask: TextureId, amount: f32) -> Self {
        Self { threshold: 0.1, softness: 0.5, strength: amount, roughness: Some(0.45), ..Self::new(Mask::Texture(mask), 0.1) }
    }

    pub fn grime(mask: TextureId, amount: f32) -> Self {
        Self {
            threshold: 0.3,
            softness: 0.4,
            strength: amount,
            color: Some(Vec3::new(0.10, 0.09, 0.08)),
            roughness: Some(0.75),
            ..Self::new(Mask::Texture(mask), 0.25)
        }
    }

    #[must_use]
    pub fn scale(mut self, meters: f32) -> Self {
        self.scale = meters;
        self
    }

    #[must_use]
    pub fn strength(mut self, strength: f32) -> Self {
        self.strength = strength;
        self
    }
}

impl Default for Material {
    fn default() -> Self {
        Self {
            base_color: Vec3::splat(0.8),
            alpha: 1.0,
            alpha_mode: AlphaMode::Opaque,
            base_color_texture: None,
            metallic: 0.0,
            roughness: 0.5,
            anisotropy: 0.0,
            anisotropic_rotation: 0.0,
            metallic_roughness_texture: None,
            normal_texture: None,
            normal_scale: 1.0,
            emission: Vec3::ZERO,
            emission_strength: 1.0,
            emission_texture: None,
            ior: 1.5,
            transmission: 0.0,
            transmission_texture: None,
            thin_walled: false,
            attenuation_color: Vec3::ONE,
            attenuation_distance: f32::INFINITY,
            uv_scale: Vec2::ONE,
            clearcoat: 0.0,
            clearcoat_roughness: 0.03,
            sheen_color: Vec3::ZERO,
            sheen_roughness: 0.5,
            sheen_color_texture: None,
            sheen_roughness_texture: None,
            subsurface: 0.0,
            subsurface_radius: Vec3::new(1.0, 0.2, 0.1),
            subsurface_scale: 0.05,
            subsurface_anisotropy: 0.0,
            thin_film_thickness: 0.0,
            thin_film_ior: 1.5,
            finish: Vec::new(),
        }
    }
}

impl Material {
    fn texture_slots(&mut self) -> [&mut Option<TextureId>; 7] {
        [
            &mut self.base_color_texture,
            &mut self.metallic_roughness_texture,
            &mut self.normal_texture,
            &mut self.emission_texture,
            &mut self.transmission_texture,
            &mut self.sheen_color_texture,
            &mut self.sheen_roughness_texture,
        ]
    }

    pub fn retain_textures(&mut self, keep: impl Fn(TextureId) -> bool) {
        for slot in self.texture_slots() {
            *slot = slot.filter(|&t| keep(t));
        }
        self.finish.retain(|l| !matches!(l.mask, Mask::Texture(t) if !keep(t)));
    }

    pub fn map_textures(&mut self, map: impl Fn(TextureId) -> TextureId) {
        for slot in self.texture_slots() {
            *slot = slot.map(&map);
        }
        for layer in &mut self.finish {
            if let Mask::Texture(t) = layer.mask {
                layer.mask = Mask::Texture(map(t));
            }
        }
    }

    pub fn diffuse(color: Vec3) -> Self {
        Self { base_color: color, roughness: 1.0, ..Default::default() }
    }

    pub fn plastic(color: Vec3, roughness: f32) -> Self {
        Self { base_color: color, roughness, ..Default::default() }
    }

    pub fn metal(color: Vec3, roughness: f32) -> Self {
        Self { base_color: color, metallic: 1.0, roughness, ..Default::default() }
    }

    pub fn glass(ior: f32) -> Self {
        Self { base_color: Vec3::ONE, transmission: 1.0, roughness: 0.0, ior, ..Default::default() }
    }

    pub fn thin_glass(tint: Vec3) -> Self {
        Self { base_color: tint, transmission: 1.0, roughness: 0.0, thin_walled: true, ..Default::default() }
    }

    pub fn is_thin_glass(&self) -> bool {
        self.thin_walled
            && self.transmission >= 1.0
            && self.transmission_texture.is_none()
            && self.metallic <= 0.0
            && self.roughness * self.roughness < 1e-3
            && self.metallic_roughness_texture.is_none()
            && self.clearcoat <= 0.0
            && self.sheen_color == Vec3::ZERO
            && self.radiance() == Vec3::ZERO
    }

    pub fn emissive(color: Vec3, strength: f32) -> Self {
        Self { base_color: Vec3::ZERO, emission: color, emission_strength: strength, roughness: 1.0, ..Default::default() }
    }

    #[must_use]
    pub fn roughness(mut self, r: f32) -> Self {
        self.roughness = r;
        self
    }

    #[must_use]
    pub fn tint(mut self, c: Vec3) -> Self {
        self.base_color = c;
        self
    }

    #[must_use]
    pub fn absorption(mut self, color: Vec3, distance: f32) -> Self {
        self.attenuation_color = color;
        self.attenuation_distance = distance;
        self
    }

    #[must_use]
    pub fn thin(mut self) -> Self {
        self.thin_walled = true;
        self
    }

    #[must_use]
    pub fn base_texture(mut self, t: TextureId) -> Self {
        self.base_color_texture = Some(t);
        self
    }

    #[must_use]
    pub fn clearcoat(mut self, weight: f32, roughness: f32) -> Self {
        (self.clearcoat, self.clearcoat_roughness) = (weight, roughness);
        self
    }

    #[must_use]
    pub fn anisotropic(mut self, anisotropy: f32, rotation: f32) -> Self {
        (self.anisotropy, self.anisotropic_rotation) = (anisotropy, rotation);
        self
    }

    #[must_use]
    pub fn sheen(mut self, color: Vec3, roughness: f32) -> Self {
        (self.sheen_color, self.sheen_roughness) = (color, roughness);
        self
    }

    #[must_use]
    pub fn thin_film(mut self, thickness: f32, ior: f32) -> Self {
        (self.thin_film_thickness, self.thin_film_ior) = (thickness, ior);
        self
    }

    #[must_use]
    pub fn subsurface(mut self, weight: f32, radius: Vec3) -> Self {
        (self.subsurface, self.subsurface_radius, self.subsurface_scale) = (weight, radius, 1.0);
        self
    }

    #[must_use]
    pub fn worn(mut self, scratches: f32, smudges: f32, dust: f32) -> Self {
        for (amount, layer) in
            [(scratches, FinishLayer::scratches as fn(f32) -> FinishLayer), (smudges, FinishLayer::smudges), (dust, FinishLayer::dust)]
        {
            if amount > 0.0 {
                self.finish.push(layer(amount));
            }
        }
        self
    }

    #[must_use]
    pub fn with_finish(mut self, layer: FinishLayer) -> Self {
        self.finish.push(layer);
        self
    }

    #[must_use]
    pub fn uv_scale(mut self, scale: Vec2) -> Self {
        self.uv_scale = scale;
        self
    }

    #[must_use]
    pub fn normal_map(mut self, t: TextureId) -> Self {
        self.normal_texture = Some(t);
        self
    }

    pub fn radiance(&self) -> Vec3 {
        self.emission * self.emission_strength
    }
}
