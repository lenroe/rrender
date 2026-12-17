use glam::Vec3;
use rrender_model::{FinishLayer, Mask, Material, Rng};

use crate::finish::{self, Grain, f0};

fn layer(mask: Mask, scale: f32, threshold: f32, softness: f32) -> FinishLayer {
    FinishLayer { threshold, softness, ..FinishLayer::new(mask, scale) }
}

fn orange_peel(tilt: f32) -> FinishLayer {
    FinishLayer { bump: tilt, ..layer(Mask::Noise, 0.003, 0.0, 1.0) }
}

fn flecks(color: Vec3, scale: f32, density: f32) -> FinishLayer {
    FinishLayer { color: Some(color), ..layer(Mask::Cells, scale, 1.0 - density, 0.01) }
}

fn variegation(color: Vec3, scale: f32, strength: f32) -> FinishLayer {
    FinishLayer { color: Some(color), ..layer(Mask::Noise, scale, 0.28, 0.75) }.strength(strength)
}

fn mottle(color: Vec3, scale: f32, strength: f32) -> FinishLayer {
    FinishLayer { color: Some(color), ..layer(Mask::Noise, scale, 0.35, 0.3) }.strength(strength)
}

pub fn enamel(rng: &mut Rng, color: Vec3) -> Material {
    Material::plastic(color, rng.range(&(0.22..0.38)))
        .clearcoat(1.0, rng.range(&(0.015..0.05)))
        .with_finish(orange_peel(rng.range(&(0.006..0.02))))
}

pub fn spatterware(rng: &mut Rng, color: Vec3, fleck: Vec3) -> Material {
    enamel(rng, color).with_finish(flecks(fleck, rng.range(&(0.0008..0.0014)), rng.range(&(0.1..0.2)))).with_finish(flecks(
        fleck * 0.6,
        rng.range(&(0.002..0.0035)),
        rng.range(&(0.01..0.03)),
    ))
}

pub fn seasoned_iron(rng: &mut Rng) -> Material {
    let shade = rng.range(&(0.028..0.05));
    let base = Material { metallic: rng.range(&(0.25..0.45)), ..Material::plastic(Vec3::splat(shade), rng.range(&(0.42..0.62))) };
    let cast =
        FinishLayer { bump: rng.range(&(0.1..0.2)), roughness: Some(0.7), ..layer(Mask::Noise, rng.range(&(0.0007..0.0014)), 0.0, 1.0) };
    let rubbed = FinishLayer {
        color: Some(Vec3::splat(shade * 2.2)),
        roughness: Some(0.32),
        ..layer(Mask::Noise, rng.range(&(0.012..0.03)), 0.42, 0.35)
    }
    .strength(rng.range(&(0.25..0.7)));
    let film = FinishLayer { clearcoat: Some(rng.range(&(0.3..0.7))), ..layer(Mask::Noise, rng.range(&(0.02..0.05)), 0.3, 0.5) };
    base.clearcoat(0.25, rng.range(&(0.2..0.4))).with_finish(cast).with_finish(rubbed).with_finish(film)
}

pub fn raw_cast_iron(rng: &mut Rng) -> Material {
    let shade = rng.range(&(0.09..0.14));
    Material { metallic: 0.35, ..Material::plastic(Vec3::splat(shade), rng.range(&(0.6..0.8))) }
        .with_finish(FinishLayer { bump: 0.25, ..layer(Mask::Noise, 0.0009, 0.0, 1.0) })
        .with_finish(mottle(Vec3::splat(shade * 0.65), rng.range(&(0.01..0.03)), 0.6))
}

pub fn carbon_steel(rng: &mut Rng) -> Material {
    let shade = rng.range(&(0.07..0.13));
    let base = Material::metal(Vec3::new(shade, shade, shade * 1.04), rng.range(&(0.34..0.5))).clearcoat(0.3, 0.22);
    let seasoned = FinishLayer {
        color: Some(Vec3::new(0.022, 0.02, 0.019)),
        roughness: Some(0.5),
        ..layer(Mask::Noise, rng.range(&(0.02..0.05)), 0.3, 0.45)
    }
    .strength(rng.range(&(0.5..0.9)));
    let heat_blue = FinishLayer { color: Some(Vec3::new(0.05, 0.075, 0.13)), ..layer(Mask::Noise, rng.range(&(0.03..0.08)), 0.4, 0.4) }
        .strength(rng.range(&(0.1..0.4)));
    base.with_finish(seasoned).with_finish(heat_blue)
}

pub fn spun_aluminium(rng: &mut Rng) -> Material {
    let m = Material::metal(f0::ALUMINIUM * rng.range(&(0.82..0.92)), rng.range(&(0.22..0.38)));
    finish::tool_marks(m, Grain::U, rng.range(&(0.6..0.9)), rng.log_range(&(0.0002..0.0007)), rng.range(&(0.01..0.03)), 0.6)
}

pub fn dark_nonstick(rng: &mut Rng) -> Material {
    let shade = rng.range(&(0.012..0.03));
    let m = Material::plastic(Vec3::splat(shade), rng.range(&(0.28..0.42))).clearcoat(0.35, 0.18).with_finish(orange_peel(0.01));
    if rng.chance(0.55) {
        m.with_finish(flecks(Vec3::new(0.32, 0.32, 0.34), rng.range(&(0.0004..0.0008)), rng.range(&(0.03..0.1))))
    } else {
        m
    }
}

pub fn stone_nonstick(rng: &mut Rng) -> Material {
    let shade = rng.range(&(0.1..0.2));
    Material::plastic(Vec3::splat(shade), rng.range(&(0.34..0.5)))
        .clearcoat(0.3, 0.2)
        .with_finish(flecks(Vec3::splat(shade * 2.5), 0.0007, 0.18))
        .with_finish(flecks(Vec3::splat(shade * 0.25), 0.0009, 0.2))
        .with_finish(flecks(Vec3::new(0.5, 0.42, 0.3), 0.0016, 0.015))
}

pub fn ceramic_nonstick(rng: &mut Rng, color: Vec3) -> Material {
    Material::plastic(color, rng.range(&(0.22..0.34))).clearcoat(0.6, 0.08).with_finish(orange_peel(0.008))
}

pub fn tin_lining(rng: &mut Rng) -> Material {
    let shade = rng.range(&(0.62..0.72));
    Material::metal(Vec3::new(shade, shade, shade * 0.96), rng.range(&(0.3..0.5))).with_finish(mottle(
        Vec3::splat(shade * 0.86),
        0.03,
        0.25,
    ))
}

pub fn copper(rng: &mut Rng) -> Material {
    let tarnish = rng.range(&(0.0..0.3));
    let color = f0::COPPER * (1.0 - tarnish) + Vec3::new(0.42, 0.21, 0.12) * tarnish;
    Material::metal(color, rng.range(&(0.14..0.3))).with_finish(mottle(color * 0.74, rng.range(&(0.02..0.06)), rng.range(&(0.1..0.4))))
}

pub fn hammered(m: Material, rng: &mut Rng) -> Material {
    m.with_finish(FinishLayer { bump: rng.range(&(0.03..0.07)), ..layer(Mask::Cells, rng.range(&(0.0045..0.0085)), 0.0, 1.0) })
}

pub fn phenolic(rng: &mut Rng) -> Material {
    let shade = rng.range(&(0.012..0.028));
    Material::plastic(Vec3::splat(shade), rng.range(&(0.28..0.44)))
        .clearcoat(0.45, 0.14)
        .with_finish(FinishLayer { roughness: Some(0.55), ..layer(Mask::Noise, 0.01, 0.45, 0.3) }.strength(0.5))
}

pub fn soft_touch(rng: &mut Rng, color: Vec3) -> Material {
    Material::plastic(color, rng.range(&(0.48..0.62))).with_finish(FinishLayer { bump: 0.05, ..layer(Mask::Noise, 0.0006, 0.0, 1.0) })
}

pub fn molded_plastic(rng: &mut Rng, color: Vec3) -> Material {
    Material::plastic(color, rng.range(&(0.22..0.4)))
        .clearcoat(0.4, 0.2)
        .with_finish(FinishLayer { bump: 0.03, ..layer(Mask::Noise, 0.0015, 0.0, 1.0) })
}

pub fn cookware_color(rng: &mut Rng) -> Vec3 {
    *rng.choose(&[
        Vec3::new(0.62, 0.07, 0.04),
        Vec3::new(0.66, 0.19, 0.03),
        Vec3::new(0.08, 0.22, 0.38),
        Vec3::new(0.05, 0.09, 0.27),
        Vec3::new(0.15, 0.33, 0.28),
        Vec3::new(0.82, 0.8, 0.74),
        Vec3::new(0.28, 0.42, 0.48),
        Vec3::new(0.7, 0.42, 0.06),
        Vec3::new(0.02, 0.02, 0.022),
        Vec3::new(0.46, 0.5, 0.42),
    ])
}

pub fn lining_cream(rng: &mut Rng) -> Vec3 {
    *rng.choose(&[Vec3::new(0.76, 0.7, 0.56), Vec3::new(0.8, 0.77, 0.68), Vec3::new(0.05, 0.05, 0.05)])
}

pub fn raw_clay(rng: &mut Rng, tone: ClayTone) -> Material {
    let c = match tone {
        ClayTone::Porcelain => Vec3::new(0.82, 0.8, 0.74),
        ClayTone::Buff => Vec3::new(0.62, 0.52, 0.37),
        ClayTone::Terracotta => Vec3::new(0.52, 0.25, 0.12),
        ClayTone::Toasted => Vec3::new(0.38, 0.24, 0.14),
    };
    Material::plastic(c, rng.range(&(0.72..0.92)))
        .with_finish(FinishLayer { bump: 0.2, ..layer(Mask::Noise, 0.0004, 0.0, 1.0) })
        .with_finish(flecks(c * 0.45, 0.0006, 0.08))
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ClayTone {
    Porcelain,
    Buff,
    Terracotta,
    Toasted,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Glaze {
    Porcelain,
    Satin,
    Reactive,
    Speckled,
    Melamine,
    Enamel,
    Celadon,
}

#[derive(Clone, Copy, Debug)]
pub struct GlazePick {
    pub kind: Glaze,
    pub name: &'static str,
    pub color: Vec3,
    pub accent: Vec3,
    pub wear: f32,
}

pub fn pick_glaze(rng: &mut Rng, weights: [f32; 7]) -> GlazePick {
    let kind = [Glaze::Porcelain, Glaze::Satin, Glaze::Reactive, Glaze::Speckled, Glaze::Melamine, Glaze::Enamel, Glaze::Celadon]
        [rng.weighted_index(&weights)];
    let wear = if rng.chance(0.3) { rng.range(&(0.25..1.0)) } else { 0.0 };
    let (name, color, accent) = match kind {
        Glaze::Porcelain => {
            let white = *rng.choose(&[Vec3::new(0.86, 0.86, 0.83), Vec3::new(0.87, 0.86, 0.81), Vec3::new(0.84, 0.85, 0.86)]);
            ("porcelain", white, white)
        }
        Glaze::Satin => *rng.choose(&[
            ("satin black glaze", Vec3::splat(0.03), Vec3::splat(0.1)),
            ("satin slate glaze", Vec3::new(0.24, 0.26, 0.27), Vec3::new(0.45, 0.46, 0.45)),
            ("satin sage glaze", Vec3::new(0.46, 0.53, 0.42), Vec3::new(0.62, 0.66, 0.54)),
            ("satin cream glaze", Vec3::new(0.82, 0.77, 0.64), Vec3::new(0.66, 0.54, 0.36)),
            ("satin terracotta glaze", Vec3::new(0.52, 0.22, 0.11), Vec3::new(0.72, 0.42, 0.22)),
            ("satin mustard glaze", Vec3::new(0.66, 0.46, 0.09), Vec3::new(0.78, 0.6, 0.24)),
        ]),
        Glaze::Reactive => *rng.choose(&[
            ("reactive cobalt glaze", Vec3::new(0.06, 0.14, 0.42), Vec3::new(0.26, 0.5, 0.62)),
            ("reactive teal glaze", Vec3::new(0.05, 0.27, 0.28), Vec3::new(0.32, 0.55, 0.46)),
            ("reactive iron glaze", Vec3::new(0.22, 0.08, 0.03), Vec3::new(0.62, 0.38, 0.14)),
            ("reactive moss glaze", Vec3::new(0.22, 0.27, 0.1), Vec3::new(0.56, 0.54, 0.22)),
        ]),
        Glaze::Speckled => *rng.choose(&[
            ("speckled oatmeal stoneware", Vec3::new(0.74, 0.67, 0.52), Vec3::new(0.48, 0.32, 0.15)),
            ("speckled white stoneware", Vec3::new(0.82, 0.8, 0.72), Vec3::new(0.55, 0.42, 0.22)),
            ("speckled gray stoneware", Vec3::new(0.46, 0.45, 0.42), Vec3::new(0.3, 0.26, 0.2)),
        ]),
        Glaze::Melamine => {
            let (n, c) = *rng.choose(&[
                ("melamine", Vec3::new(0.9, 0.89, 0.85)),
                ("red melamine", Vec3::new(0.62, 0.06, 0.05)),
                ("turquoise melamine", Vec3::new(0.08, 0.5, 0.52)),
                ("yellow melamine", Vec3::new(0.85, 0.6, 0.06)),
                ("green melamine", Vec3::new(0.32, 0.55, 0.2)),
            ]);
            (n, c, c)
        }
        Glaze::Enamel => {
            let c = Vec3::new(0.86, 0.85, 0.8);
            ("white enamel", c, *rng.choose(&[Vec3::new(0.03, 0.08, 0.3), Vec3::new(0.03, 0.03, 0.03), Vec3::new(0.55, 0.06, 0.04)]))
        }
        Glaze::Celadon => {
            let c = *rng.choose(&[Vec3::new(0.56, 0.68, 0.58), Vec3::new(0.48, 0.62, 0.58), Vec3::new(0.66, 0.68, 0.5)]);
            ("celadon glaze", c, c * 0.72)
        }
    };
    GlazePick { kind, name, color, accent, wear }
}

fn chips(wear: f32, body: Vec3) -> FinishLayer {
    FinishLayer {
        color: Some(body),
        roughness: Some(0.85),
        clearcoat: Some(0.0),
        threshold: 1.0 - 0.0025 * wear,
        softness: 0.004,
        bump: 0.3,
        ..FinishLayer::new(Mask::Cells, 0.0025)
    }
}

fn worn_dull(wear: f32) -> FinishLayer {
    FinishLayer { roughness: Some(0.45), ..layer(Mask::Noise, 0.02, 0.4, 0.3) }.strength(0.5 * wear)
}

pub fn glaze_surface(rng: &mut Rng, g: &GlazePick, body: Vec3) -> Material {
    let mut m = match g.kind {
        Glaze::Porcelain => Material::plastic(g.color, rng.range(&(0.3..0.45)))
            .clearcoat(1.0, rng.range(&(0.008..0.03)))
            .subsurface(0.25, Vec3::new(0.008, 0.005, 0.003)),
        Glaze::Satin => Material::plastic(g.color, rng.range(&(0.4..0.62))).clearcoat(rng.range(&(0.1..0.4)), rng.range(&(0.15..0.3))),
        Glaze::Reactive => Material::plastic(g.color, rng.range(&(0.25..0.4)))
            .clearcoat(1.0, rng.range(&(0.02..0.06)))
            .with_finish(variegation(g.accent, rng.range(&(0.002..0.006)), rng.range(&(0.2..0.42))))
            .with_finish(variegation(g.color * 0.6, rng.range(&(0.008..0.022)), rng.range(&(0.25..0.5)))),
        Glaze::Speckled => Material::plastic(g.color, rng.range(&(0.36..0.55)))
            .clearcoat(rng.range(&(0.4..1.0)), rng.range(&(0.03..0.08)))
            .with_finish(flecks(g.accent, rng.range(&(0.0005..0.0009)), rng.range(&(0.08..0.18))))
            .with_finish(flecks(g.accent * 0.55, rng.range(&(0.0016..0.0028)), rng.range(&(0.008..0.022)))),
        Glaze::Melamine => Material::plastic(g.color, rng.range(&(0.32..0.46))).clearcoat(0.45, 0.14),
        Glaze::Enamel => enamel(rng, g.color),
        Glaze::Celadon => Material::plastic(g.color, rng.range(&(0.22..0.34)))
            .clearcoat(1.0, rng.range(&(0.012..0.04)))
            .subsurface(0.3, Vec3::new(0.01, 0.012, 0.008)),
    };
    let undulation = match g.kind {
        Glaze::Porcelain | Glaze::Melamine | Glaze::Celadon => rng.range(&(0.004..0.012)),
        _ => rng.range(&(0.015..0.04)),
    };
    m = m.with_finish(FinishLayer { bump: undulation, ..layer(Mask::Noise, rng.range(&(0.003..0.007)), 0.0, 1.0) });
    if g.wear > 0.0 {
        m = m.with_finish(worn_dull(g.wear));
        if m.finish.len() < rrender_model::MAX_FINISH_LAYERS {
            m = m.with_finish(chips(g.wear, body));
        }
    }
    m
}
