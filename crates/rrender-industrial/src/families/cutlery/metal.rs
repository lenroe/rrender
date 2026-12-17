use glam::Vec3;
use rrender_model::{FinishLayer, Mask, Material, Rng};

use crate::finish::{self, Grain, f0};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Plating {
    MirrorStainless,
    SatinStainless,
    SilverPlate,
    AgedSilver,
    GoldTone,
    BlackTone,
    CopperTone,
    Pewter,
}

impl Plating {
    pub fn name(self) -> &'static str {
        match self {
            Self::MirrorStainless => "polished stainless",
            Self::SatinStainless => "satin stainless",
            Self::SilverPlate => "silver plate",
            Self::AgedSilver => "tarnished silver plate",
            Self::GoldTone => "gold-tone PVD",
            Self::BlackTone => "black PVD",
            Self::CopperTone => "copper-tone PVD",
            Self::Pewter => "pewter",
        }
    }

    pub fn stamp(self) -> &'static str {
        match self {
            Self::SilverPlate | Self::AgedSilver => "EPNS",
            Self::Pewter => "PEWTER",
            _ => "18/10",
        }
    }
}

fn scratches(rng: &mut Rng, amount: std::ops::Range<f32>) -> FinishLayer {
    FinishLayer {
        roughness: Some(rng.range(&(0.2..0.35))),
        ..FinishLayer::scratches(rng.range(&amount)).scale(rng.log_range(&(0.01..0.03)))
    }
}

fn smudges(rng: &mut Rng, amount: std::ops::Range<f32>) -> FinishLayer {
    FinishLayer::smudges(rng.range(&amount)).scale(rng.log_range(&(0.03..0.12)))
}

fn tarnish(rng: &mut Rng, amount: f32, color: Vec3) -> FinishLayer {
    FinishLayer {
        color: Some(color),
        roughness: Some(rng.range(&(0.2..0.4))),
        threshold: rng.range(&(0.35..0.55)),
        softness: rng.range(&(0.3..0.6)),
        strength: amount,
        ..FinishLayer::new(Mask::Noise, rng.log_range(&(0.008..0.03)))
    }
}

fn patina_film(rng: &mut Rng, amount: f32) -> FinishLayer {
    FinishLayer {
        thin_film: Some(rng.range(&(35.0..110.0))),
        threshold: rng.range(&(0.4..0.6)),
        softness: rng.range(&(0.3..0.5)),
        strength: amount,
        ..FinishLayer::new(Mask::Noise, rng.log_range(&(0.01..0.04)))
    }
}

pub fn plating(rng: &mut Rng, kind: Plating, grain: Grain) -> Material {
    match kind {
        Plating::MirrorStainless => {
            let r = rng.range(&(0.035..0.09));
            Material::metal(f0::STAINLESS * rng.range(&(1.0..1.06)), r)
                .with_finish(FinishLayer {
                    roughness: Some(r * 2.2),
                    ..finish::blotches(rng.log_range(&(0.006..0.02)), rng.range(&(0.15..0.4)), None, None)
                })
                .with_finish(scratches(rng, 0.08..0.3))
                .with_finish(smudges(rng, 0.15..0.45))
        }
        Plating::SatinStainless => {
            let m = Material::metal(f0::STAINLESS * rng.range(&(0.95..1.02)), rng.range(&(0.2..0.34)));
            finish::tool_marks(
                m,
                grain,
                rng.range(&(0.6..0.9)),
                rng.log_range(&(0.00004..0.00016)),
                rng.range(&(0.008..0.022)),
                rng.range(&(0.3..0.7)),
            )
            .with_finish(scratches(rng, 0.05..0.25))
            .with_finish(smudges(rng, 0.1..0.3))
        }
        Plating::SilverPlate => {
            let c = Vec3::new(0.97, 0.95, 0.91) * rng.range(&(0.95..1.0));
            let amount = rng.f32();
            Material::metal(c, rng.range(&(0.07..0.16)))
                .with_finish(patina_film(rng, 0.08 + 0.17 * amount))
                .with_finish(scratches(rng, 0.25..0.6))
                .with_finish(smudges(rng, 0.25..0.55))
        }
        Plating::AgedSilver => {
            let c = Vec3::new(0.92, 0.88, 0.8) * rng.range(&(0.9..0.98));
            let dark = c * Vec3::new(0.33, 0.29, 0.25);
            let tarnished = rng.f32();
            Material::metal(c, rng.range(&(0.14..0.26)))
                .with_finish(tarnish(rng, 0.4 + 0.4 * tarnished, dark))
                .with_finish(patina_film(rng, 0.3 + 0.4 * tarnished))
                .with_finish(scratches(rng, 0.4..0.8))
                .with_finish(smudges(rng, 0.2..0.5))
        }
        Plating::GoldTone => {
            let c = Vec3::new(1.0, rng.range(&(0.72..0.8)), rng.range(&(0.36..0.5)));
            let m = Material::metal(c, rng.range(&(0.1..0.26)));
            let brushed = rng.chance(0.5);
            let m = if brushed {
                finish::tool_marks(m, grain, rng.range(&(0.5..0.8)), rng.log_range(&(0.00005..0.00015)), 0.012, 0.4)
            } else {
                m
            };
            m.with_finish(scratches(rng, 0.1..0.3)).with_finish(smudges(rng, 0.15..0.35))
        }
        Plating::BlackTone => {
            let shade = rng.range(&(0.025..0.05));
            let m = Material::metal(Vec3::new(shade, shade, shade * 1.1), rng.range(&(0.18..0.34)));
            finish::tool_marks(m, grain, rng.range(&(0.4..0.7)), rng.log_range(&(0.00006..0.00015)), 0.012, 0.3)
                .with_finish(scratches(rng, 0.1..0.3))
                .with_finish(smudges(rng, 0.2..0.4))
        }
        Plating::CopperTone => {
            let c = Vec3::new(0.95, rng.range(&(0.58..0.66)), rng.range(&(0.44..0.52)));
            finish::tool_marks(Material::metal(c, rng.range(&(0.14..0.28))), grain, 0.7, rng.log_range(&(0.00005..0.00015)), 0.012, 0.4)
                .with_finish(smudges(rng, 0.15..0.35))
        }
        Plating::Pewter => {
            let c = Vec3::new(0.56, 0.56, 0.54) * rng.range(&(0.92..1.05));
            let dulled = rng.f32();
            Material::metal(c, rng.range(&(0.34..0.5)))
                .with_finish(FinishLayer {
                    bump: rng.range(&(0.02..0.06)),
                    ..FinishLayer::new(Mask::Noise, rng.log_range(&(0.0008..0.002)))
                })
                .with_finish(tarnish(rng, 0.25 + 0.25 * dulled, c * 0.55))
                .with_finish(scratches(rng, 0.3..0.6))
        }
    }
}

pub fn stamp_ink() -> Material {
    Material::metal(Vec3::splat(0.28), 0.5)
}

pub fn bone(rng: &mut Rng) -> Material {
    let c = Vec3::new(0.82, 0.74, 0.56) * rng.range(&(0.9..1.05));
    let lines = FinishLayer {
        color: Some(c * rng.range(&(0.72..0.86))),
        threshold: rng.range(&(0.55..0.75)),
        softness: 0.3,
        ..FinishLayer::new(Mask::Grooves, rng.log_range(&(0.0004..0.0012)))
    };
    let stain = FinishLayer {
        color: Some(c * Vec3::new(0.62, 0.52, 0.36)),
        threshold: rng.range(&(0.45..0.6)),
        softness: 0.4,
        strength: rng.range(&(0.3..0.7)),
        ..FinishLayer::new(Mask::Noise, rng.log_range(&(0.008..0.03)))
    };
    Material::plastic(c.min(Vec3::ONE), rng.range(&(0.3..0.45)))
        .clearcoat(rng.range(&(0.15..0.5)), rng.range(&(0.12..0.3)))
        .anisotropic(0.05, 0.0)
        .with_finish(lines)
        .with_finish(stain)
}

pub fn horn(rng: &mut Rng) -> Material {
    let dark = Vec3::new(0.06, 0.05, 0.05) * rng.range(&(0.7..1.3));
    let light = Vec3::new(0.32, 0.22, 0.13) * rng.range(&(0.7..1.3));
    Material::plastic(dark, rng.range(&(0.18..0.34)))
        .clearcoat(rng.range(&(0.4..0.8)), rng.range(&(0.05..0.15)))
        .with_finish(FinishLayer {
            color: Some(light),
            threshold: rng.range(&(0.45..0.6)),
            softness: 0.3,
            strength: rng.range(&(0.5..0.9)),
            ..FinishLayer::new(Mask::Grooves, rng.log_range(&(0.0012..0.004)))
        })
        .with_finish(FinishLayer {
            color: Some(light * 0.6),
            threshold: 0.5,
            softness: 0.4,
            ..FinishLayer::new(Mask::Noise, rng.log_range(&(0.01..0.03)))
        })
}

pub fn pearl(rng: &mut Rng) -> Material {
    let c = Vec3::new(0.92, 0.9, 0.86) * rng.range(&(0.95..1.02));
    Material::plastic(c.min(Vec3::ONE), rng.range(&(0.1..0.2)))
        .clearcoat(1.0, rng.range(&(0.02..0.08)))
        .thin_film(rng.range(&(200.0..340.0)), 1.5)
        .with_finish(FinishLayer {
            thin_film: Some(rng.range(&(360.0..520.0))),
            threshold: 0.45,
            softness: 0.35,
            strength: rng.range(&(0.5..0.9)),
            ..FinishLayer::new(Mask::Grooves, rng.log_range(&(0.002..0.006)))
        })
}

pub fn resin(rng: &mut Rng, color: Vec3) -> Material {
    let m = Material::plastic(color, rng.range(&(0.08..0.25))).clearcoat(rng.range(&(0.5..1.0)), rng.range(&(0.02..0.1)));
    if rng.chance(0.4) { m.with_finish(smudges(rng, 0.2..0.5)) } else { m }
}

pub fn acrylic_color(rng: &mut Rng) -> (&'static str, Vec3) {
    *rng.choose(&[
        ("black", Vec3::splat(0.02)),
        ("ivory", Vec3::new(0.78, 0.72, 0.58)),
        ("navy", Vec3::new(0.04, 0.06, 0.22)),
        ("ox blood", Vec3::new(0.26, 0.03, 0.04)),
        ("forest green", Vec3::new(0.05, 0.18, 0.09)),
        ("slate", Vec3::new(0.18, 0.2, 0.22)),
        ("turquoise", Vec3::new(0.12, 0.42, 0.42)),
    ])
}

pub fn pale_wood(rng: &mut Rng, grain: Grain) -> (&'static str, Material) {
    let (name, color) = *rng.choose(&[
        ("birch", Vec3::new(0.78, 0.62, 0.42)),
        ("maple", Vec3::new(0.76, 0.58, 0.36)),
        ("beech", Vec3::new(0.66, 0.44, 0.24)),
    ]);
    let color = (color * rng.range(&(0.88..1.08))).min(Vec3::ONE);
    let m = Material::plastic(color, rng.range(&(0.48..0.68)));
    let lines = FinishLayer {
        color: Some(color * rng.range(&(0.55..0.75))),
        threshold: rng.range(&(0.48..0.62)),
        softness: 0.28,
        ..FinishLayer::new(Mask::Grooves, rng.log_range(&(0.0007..0.0022)))
    };
    let figure = FinishLayer {
        color: Some(color * rng.range(&(0.78..0.92))),
        threshold: rng.range(&(0.4..0.55)),
        softness: 0.5,
        strength: rng.range(&(0.4..0.8)),
        ..FinishLayer::new(Mask::Noise, rng.log_range(&(0.01..0.035)))
    };
    (name, finish::grained(m, grain, 0.08).with_finish(lines).with_finish(figure))
}
