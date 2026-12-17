use glam::Vec3;
use rrender_model::Rng;
use rrender_model::{FinishLayer, Mask, Material};

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Grain {
    None,
    U,
    V,
}

pub mod f0 {
    use glam::Vec3;
    pub const IRON: Vec3 = Vec3::new(0.531, 0.512, 0.496);
    pub const STEEL: Vec3 = Vec3::new(0.56, 0.57, 0.58);
    pub const STAINLESS: Vec3 = Vec3::new(0.62, 0.61, 0.58);
    pub const ALUMINIUM: Vec3 = Vec3::new(0.913, 0.922, 0.924);
    pub const NICKEL: Vec3 = Vec3::new(0.660, 0.609, 0.526);
    pub const COPPER: Vec3 = Vec3::new(0.955, 0.638, 0.538);
    pub const BRASS: Vec3 = Vec3::new(0.887, 0.789, 0.434);
    pub const BRONZE: Vec3 = Vec3::new(0.80, 0.56, 0.34);
    pub const TITANIUM: Vec3 = Vec3::new(0.542, 0.497, 0.449);
    pub const GOLD: Vec3 = Vec3::new(1.0, 0.766, 0.336);
}

const PLATED_ZINC: Vec3 = Vec3::new(0.62, 0.68, 0.70);

const NOISE_SLOPE: f32 = 1.5;

pub fn grained(m: Material, grain: Grain, amount: f32) -> Material {
    match grain {
        Grain::None => m,
        Grain::U => m.anisotropic(amount, 0.25),
        Grain::V => m.anisotropic(amount, 0.0),
    }
}

pub fn tool_marks(m: Material, grain: Grain, amount: f32, pitch: f32, tilt: f32, gloss: f32) -> Material {
    if grain == Grain::None {
        return m;
    }
    let roughness = (m.roughness * (1.0 + gloss)).min(1.0);
    let marks = FinishLayer { roughness: Some(roughness), bump: tilt / NOISE_SLOPE, ..FinishLayer::new(Mask::Grooves, pitch) };
    grained(m, grain, amount).with_finish(marks)
}

fn machining_marks(m: Material, grain: Grain, rng: &mut Rng) -> Material {
    let (amount, pitch, tilt, gloss) =
        (rng.range(&(0.5..0.9)), rng.log_range(&(0.0002..0.0009)), rng.range(&(0.01..0.04)), rng.range(&(0.3..1.0)));
    tool_marks(m, grain, amount, pitch, tilt, gloss)
}

fn metal(color: Vec3, roughness: f32, rng: &mut Rng) -> Material {
    Material::metal((color * rng.range(&(0.94..1.03))).min(Vec3::ONE), roughness)
}

pub fn blotches(scale: f32, strength: f32, color: Option<Vec3>, roughness: Option<f32>) -> FinishLayer {
    FinishLayer { color, roughness, threshold: 0.4, softness: 0.35, ..FinishLayer::new(Mask::Noise, scale).strength(strength) }
}

fn film_patches(scale: f32, strength: f32, thickness: f32) -> FinishLayer {
    FinishLayer { thin_film: Some(thickness), threshold: 0.4, softness: 0.35, ..FinishLayer::new(Mask::Noise, scale).strength(strength) }
}

fn bumps(scale: f32, tilt: f32, roughness: Option<f32>) -> FinishLayer {
    FinishLayer { roughness, bump: tilt / NOISE_SLOPE, ..FinishLayer::new(Mask::Noise, scale) }
}

pub fn machined_steel(rng: &mut Rng, grain: Grain) -> Material {
    let m = metal(f0::STEEL, rng.range(&(0.14..0.3)), rng).clearcoat(rng.range(&(0.0..0.3)), rng.range(&(0.05..0.2)));
    machining_marks(m, grain, rng)
}

pub fn ground_steel(rng: &mut Rng, grain: Grain) -> Material {
    let m = metal(f0::STEEL * 1.05, rng.range(&(0.04..0.12)), rng);
    let (amount, pitch, tilt) = (rng.range(&(0.2..0.6)), rng.log_range(&(0.0001..0.0004)), rng.range(&(0.003..0.01)));
    tool_marks(m, grain, amount, pitch, tilt, rng.range(&(0.5..1.5)))
}

pub fn stainless(rng: &mut Rng, grain: Grain) -> Material {
    let r = rng.range(&(0.12..0.32));
    let m = metal(f0::STAINLESS, r, rng);
    if grain == Grain::None {
        return m.with_finish(blotches(rng.log_range(&(0.004..0.02)), rng.range(&(0.2..0.5)), None, Some(r * 1.5)));
    }
    machining_marks(m, grain, rng)
}

pub fn zinc_plated(rng: &mut Rng) -> Material {
    let (thin, thick) = if rng.chance(0.5) { (20.0..50.0, 50.0..80.0) } else { (60.0..90.0, 90.0..115.0) };
    metal(PLATED_ZINC, rng.range(&(0.14..0.3)), rng)
        .thin_film(rng.range(&thin), rng.range(&(1.4..1.6)))
        .with_finish(film_patches(rng.log_range(&(0.004..0.02)), rng.range(&(0.4..0.9)), rng.range(&thick)))
        .with_finish(blotches(rng.log_range(&(0.004..0.02)), rng.range(&(0.2..0.5)), None, Some(rng.range(&(0.3..0.45)))))
}

pub fn yellow_zinc(rng: &mut Rng) -> Material {
    let tint = Vec3::new(1.0, rng.range(&(0.86..0.93)), rng.range(&(0.42..0.55)));
    let ior = rng.range(&(1.45..1.6));
    metal(PLATED_ZINC * tint, rng.range(&(0.18..0.32)), rng)
        .thin_film(rng.range(&(225.0..250.0)), ior)
        .with_finish(film_patches(rng.log_range(&(0.006..0.025)), rng.range(&(0.5..0.9)), rng.range(&(290.0..320.0))))
        .with_finish(film_patches(rng.log_range(&(0.003..0.012)), rng.range(&(0.3..0.7)), rng.range(&(340.0..370.0))))
        .with_finish(blotches(rng.log_range(&(0.004..0.02)), rng.range(&(0.2..0.4)), None, Some(rng.range(&(0.35..0.5)))))
}

pub fn zinc_nickel(rng: &mut Rng, black: bool) -> Material {
    if black {
        let shade = rng.range(&(0.03..0.06));
        return metal(Vec3::new(shade, shade, shade * 1.08), rng.range(&(0.25..0.4)), rng)
            .thin_film(rng.range(&(80.0..120.0)), 1.5)
            .clearcoat(rng.range(&(0.3..0.8)), rng.range(&(0.15..0.3)))
            .with_finish(film_patches(rng.log_range(&(0.005..0.02)), 0.4, rng.range(&(130.0..170.0))));
    }
    metal(Vec3::new(0.52, 0.53, 0.54), rng.range(&(0.2..0.35)), rng)
        .thin_film(rng.range(&(165.0..185.0)), 1.5)
        .with_finish(film_patches(rng.log_range(&(0.004..0.02)), rng.range(&(0.3..0.7)), rng.range(&(195.0..215.0))))
        .with_finish(blotches(rng.log_range(&(0.004..0.02)), 0.3, None, Some(0.42)))
}

pub fn zinc_flake(rng: &mut Rng) -> Material {
    if rng.chance(0.25) {
        let shade = rng.range(&(0.025..0.045));
        return Material::plastic(Vec3::splat(shade), rng.range(&(0.35..0.5))).with_finish(bumps(0.0015, 0.03, None));
    }
    let shade = rng.range(&(0.42..0.55));
    Material { metallic: rng.range(&(0.6..0.8)), ..Material::plastic(Vec3::new(shade, shade, shade * 1.03), rng.range(&(0.45..0.6))) }
        .with_finish(blotches(rng.log_range(&(0.005..0.02)), 0.3, None, Some(0.65)))
}

pub fn black_oxide(rng: &mut Rng) -> Material {
    let shade = rng.range(&(0.04..0.09));
    metal(Vec3::new(shade, shade, shade * 1.1), rng.range(&(0.3..0.5)), rng)
        .clearcoat(rng.range(&(0.3..0.8)), rng.range(&(0.08..0.25)))
        .with_finish(film_patches(rng.log_range(&(0.005..0.03)), rng.range(&(0.1..0.35)), rng.range(&(70.0..120.0))))
        .with_finish(blotches(rng.log_range(&(0.005..0.03)), rng.range(&(0.2..0.5)), Some(Vec3::splat(shade * 1.6)), None))
}

pub fn phosphated(rng: &mut Rng) -> Material {
    let shade = rng.range(&(0.04..0.09));
    let crystals = FinishLayer { roughness: Some(0.4), bump: 0.25, threshold: 0.6, softness: 0.4, ..FinishLayer::new(Mask::Cells, 0.0003) };
    Material { metallic: rng.range(&(0.2..0.5)), ..Material::plastic(Vec3::splat(shade), rng.range(&(0.55..0.75))) }
        .clearcoat(rng.range(&(0.0..0.4)), 0.3)
        .with_finish(crystals)
        .with_finish(blotches(rng.log_range(&(0.005..0.03)), rng.range(&(0.2..0.5)), Some(Vec3::splat(shade * 0.7)), None))
}

pub fn galvanized(rng: &mut Rng) -> Material {
    if rng.chance(0.35) {
        let spangle = FinishLayer {
            roughness: Some(rng.range(&(0.3..0.45))),
            bump: rng.range(&(0.06..0.15)),
            strength: rng.range(&(0.5..0.9)),
            ..FinishLayer::new(Mask::Cells, rng.log_range(&(0.002..0.008)))
        };
        let m = metal(PLATED_ZINC * 0.95, rng.range(&(0.15..0.25)), rng);
        return m.with_finish(spangle).with_finish(blotches(
            rng.log_range(&(0.02..0.08)),
            rng.range(&(0.1..0.4)),
            Some(Vec3::splat(0.4)),
            Some(0.6),
        ));
    }
    let shade = rng.range(&(0.38..0.5));
    metal(Vec3::new(shade, shade * 1.02, shade * 1.04), rng.range(&(0.4..0.55)), rng)
        .with_finish(bumps(rng.log_range(&(0.002..0.005)), rng.range(&(0.03..0.08)), None))
        .with_finish(blotches(rng.log_range(&(0.004..0.015)), 0.5, Some(Vec3::splat(shade * 0.75)), Some(0.65)))
        .with_finish(blotches(rng.log_range(&(0.02..0.06)), rng.range(&(0.1..0.4)), Some(Vec3::splat(0.5)), Some(0.7)))
}

pub fn aluminium(rng: &mut Rng, grain: Grain) -> Material {
    let m = metal(f0::ALUMINIUM, rng.range(&(0.12..0.3)), rng);
    machining_marks(m, grain, rng)
}

pub fn blasted_aluminium(rng: &mut Rng) -> Material {
    let r = rng.range(&(0.42..0.6));
    metal(f0::ALUMINIUM * 0.85, r, rng).with_finish(bumps(0.00015, 0.1, None)).with_finish(blotches(
        rng.log_range(&(0.01..0.04)),
        0.3,
        None,
        Some(r + 0.1),
    ))
}

pub fn anodized(rng: &mut Rng, color: Option<Vec3>) -> Material {
    let c = color.unwrap_or(f0::ALUMINIUM * 0.72);
    let r = rng.range(&(0.3..0.5));
    metal(c, r, rng).clearcoat(1.0, r * rng.range(&(0.7..1.0))).with_finish(blotches(
        rng.log_range(&(0.01..0.04)),
        0.25,
        None,
        Some(r + 0.1),
    ))
}

pub fn anodize_color(rng: &mut Rng) -> Option<Vec3> {
    match rng.below(10) {
        0..=3 => None,
        4..=6 => Some(Vec3::splat(rng.range(&(0.02..0.04)))),
        7 => Some(Vec3::new(0.55, 0.03, 0.03)),
        8 => Some(Vec3::new(0.03, 0.12, 0.55)),
        _ => Some(*rng.choose(&[
            Vec3::new(0.7, 0.45, 0.08),
            Vec3::new(0.05, 0.4, 0.1),
            Vec3::new(0.5, 0.08, 0.35),
            Vec3::new(0.35, 0.3, 0.28),
        ])),
    }
}

pub fn cast_aluminium(rng: &mut Rng) -> Material {
    if rng.chance(0.5) {
        let m = metal(f0::ALUMINIUM * 0.72, rng.range(&(0.35..0.5)), rng);
        return m.with_finish(bumps(rng.log_range(&(0.003..0.01)), 0.03, None)).with_finish(blotches(
            rng.log_range(&(0.005..0.03)),
            0.4,
            Some(f0::ALUMINIUM * 0.58),
            Some(0.6),
        ));
    }
    let m = metal(f0::ALUMINIUM * 0.62, rng.range(&(0.5..0.65)), rng);
    m.with_finish(bumps(rng.log_range(&(0.0004..0.0009)), rng.range(&(0.2..0.35)), Some(0.75))).with_finish(blotches(
        rng.log_range(&(0.005..0.03)),
        0.4,
        Some(f0::ALUMINIUM * 0.48),
        Some(0.7),
    ))
}

pub fn cast_iron(rng: &mut Rng) -> Material {
    let shade = rng.range(&(0.1..0.18));
    let mut m = Material { metallic: rng.range(&(0.3..0.6)), ..Material::plastic(Vec3::splat(shade), rng.range(&(0.65..0.85))) }
        .with_finish(bumps(rng.log_range(&(0.0003..0.0007)), rng.range(&(0.2..0.35)), None))
        .with_finish(blotches(rng.log_range(&(0.004..0.02)), 0.5, Some(Vec3::splat(shade * 0.7)), None));
    if rng.chance(0.3) {
        m = m.with_finish(blotches(rng.log_range(&(0.01..0.05)), rng.range(&(0.1..0.4)), Some(Vec3::new(0.2, 0.08, 0.03)), Some(0.9)));
    }
    m
}

pub fn machined_cast_iron(rng: &mut Rng, grain: Grain) -> Material {
    let m = metal(f0::IRON * 0.8, rng.range(&(0.22..0.36)), rng);
    machining_marks(m, grain, rng)
}

pub fn brass(rng: &mut Rng, grain: Grain) -> Material {
    let tarnish = rng.range(&(0.0..0.35));
    let c = f0::BRASS * (1.0 - tarnish) + Vec3::new(0.45, 0.35, 0.18) * tarnish;
    let m = machining_marks(metal(c, rng.range(&(0.12..0.32)), rng), grain, rng);
    m.with_finish(blotches(rng.log_range(&(0.005..0.03)), tarnish, Some(Vec3::new(0.42, 0.3, 0.14)), Some(0.4)))
}

pub fn bronze(rng: &mut Rng, sintered: bool) -> Material {
    if sintered {
        let c = f0::BRONZE * rng.range(&(0.7..0.85));
        let pores = FinishLayer {
            color: Some(c * 0.45),
            roughness: Some(0.8),
            threshold: 0.6,
            softness: 0.15,
            bump: 0.2,
            ..FinishLayer::new(Mask::Noise, 0.00012)
        };
        return metal(c, rng.range(&(0.4..0.6)), rng)
            .clearcoat(rng.range(&(0.0..0.5)), rng.range(&(0.15..0.35)))
            .with_finish(pores)
            .with_finish(blotches(0.01, 0.3, Some(c * 0.7), None));
    }
    let m = metal(f0::BRONZE * rng.range(&(0.75..0.95)), rng.range(&(0.2..0.38)), rng);
    machining_marks(m, Grain::U, rng)
}

pub fn copper(rng: &mut Rng) -> Material {
    let oxide = rng.range(&(0.0..0.5));
    let c = f0::COPPER * (1.0 - oxide) + Vec3::new(0.35, 0.15, 0.08) * oxide;
    metal(c, rng.range(&(0.15..0.4)), rng).thin_film(rng.range(&(0.0..10.0)), 2.6).with_finish(film_patches(
        rng.log_range(&(0.005..0.03)),
        rng.range(&(0.0..0.7)),
        rng.range(&(15.0..35.0)),
    ))
}

pub fn chrome(rng: &mut Rng) -> Material {
    metal(Vec3::new(0.58, 0.6, 0.63), rng.range(&(0.02..0.07)), rng)
}

pub fn nickel(rng: &mut Rng) -> Material {
    metal(f0::NICKEL, rng.range(&(0.08..0.22)), rng)
}

pub fn spring_steel(rng: &mut Rng, grain: Grain) -> Material {
    match rng.below(3) {
        0 => black_oxide(rng),
        1 => {
            let m = metal(f0::STEEL * 0.5, rng.range(&(0.2..0.35)), rng).thin_film(rng.range(&(42.0..55.0)), 2.6);
            grained(m.with_finish(film_patches(0.01, 0.6, rng.range(&(55.0..65.0)))), grain, 0.5)
        }
        _ => grained(metal(f0::STEEL * 0.95, rng.range(&(0.15..0.3)), rng), grain, 0.6),
    }
}

pub fn fastener(rng: &mut Rng, grain: Grain) -> (&'static str, Material) {
    let u = rng.f32();
    if u < 0.36 {
        ("zinc plated", zinc_plated(rng))
    } else if u < 0.56 {
        ("black oxide", black_oxide(rng))
    } else if u < 0.76 {
        ("stainless A2", stainless(rng, grain))
    } else if u < 0.82 {
        ("plain", machined_steel(rng, grain))
    } else if u < 0.88 {
        ("yellow zinc", yellow_zinc(rng))
    } else if u < 0.92 {
        ("zinc flake", zinc_flake(rng))
    } else if u < 0.96 {
        let black = rng.chance(0.4);
        (if black { "zinc-nickel, black" } else { "zinc-nickel" }, zinc_nickel(rng, black))
    } else {
        ("hot-dip galvanized", galvanized(rng))
    }
}

pub fn machine_color(rng: &mut Rng) -> Vec3 {
    let c = match rng.below(12) {
        0..=2 => Vec3::new(0.62, 0.64, 0.62),
        3 => Vec3::new(0.28, 0.3, 0.3),
        4 => Vec3::new(0.12, 0.13, 0.14),
        5 => Vec3::new(0.02, 0.1, 0.32),
        6 => Vec3::new(0.03, 0.18, 0.08),
        7 => Vec3::new(0.65, 0.33, 0.02),
        8 => Vec3::new(0.7, 0.55, 0.02),
        9 => Vec3::new(0.02, 0.02, 0.02),
        10 => Vec3::new(0.45, 0.04, 0.03),
        _ => Vec3::new(0.78, 0.78, 0.74),
    };
    (c * rng.range(&(0.9..1.08))).min(Vec3::ONE)
}

pub fn paint(rng: &mut Rng, color: Vec3) -> Material {
    let gloss = rng.f32();
    let m = Material::plastic(color, 0.25 + 0.5 * gloss);
    if gloss < 0.4 {
        m.clearcoat(rng.range(&(0.2..0.6)), rng.range(&(0.05..0.2))).with_finish(bumps(rng.log_range(&(0.001..0.003)), 0.015, None))
    } else if rng.chance(0.3) {
        m.with_finish(bumps(rng.log_range(&(0.0004..0.001)), rng.range(&(0.15..0.3)), None))
    } else {
        m
    }
}

pub fn solder_mask(rng: &mut Rng, color: Vec3) -> Material {
    Material::plastic(color * rng.range(&(0.9..1.1)), rng.range(&(0.2..0.35))).clearcoat(0.6, 0.1)
}

pub fn molded(rng: &mut Rng, color: Vec3) -> Material {
    Material::plastic(color, rng.range(&(0.3..0.6))).with_finish(blotches(rng.log_range(&(0.005..0.03)), 0.3, None, Some(0.25)))
}

pub fn textured(rng: &mut Rng, color: Vec3) -> Material {
    Material::plastic(color, rng.range(&(0.5..0.7)))
}

pub fn elastomer(rng: &mut Rng) -> (&'static str, Material) {
    let (name, color) = match rng.below(10) {
        0..=3 => ("NBR", Vec3::splat(rng.range(&(0.018..0.03)))),
        4 => ("FKM", Vec3::new(0.12, 0.05, 0.025)),
        5 => ("FKM", Vec3::new(0.03, 0.09, 0.04)),
        6 => ("EPDM", Vec3::splat(rng.range(&(0.02..0.035)))),
        7 => ("VMQ", Vec3::new(0.55, 0.06, 0.04)),
        8 => ("VMQ", Vec3::new(0.8, 0.78, 0.74)),
        _ => ("PU", *rng.choose(&[Vec3::new(0.55, 0.3, 0.05), Vec3::new(0.05, 0.15, 0.45)])),
    };
    (name, rubber(rng, color))
}

pub fn rubber(rng: &mut Rng, color: Vec3) -> Material {
    let bloom = rng.range(&(0.02..0.1));
    let haze = FinishLayer {
        color: Some(color + Vec3::splat(0.6 * bloom)),
        threshold: 0.45,
        softness: 0.4,
        ..FinishLayer::new(Mask::Noise, 0.01)
    };
    Material::plastic(color, rng.range(&(0.55..0.85))).sheen(Vec3::splat(bloom), 0.6).with_finish(haze.strength(rng.range(&(0.0..0.7))))
}

#[derive(Clone, Debug)]
pub struct Named {
    pub name: &'static str,
    pub material: Material,
}

impl Named {
    pub fn new(name: &'static str, material: Material) -> Self {
        Self { name, material }
    }
}

impl From<(&'static str, Material)> for Named {
    fn from((name, material): (&'static str, Material)) -> Self {
        Self { name, material }
    }
}

pub fn gold() -> Material {
    Material::metal(f0::GOLD, 0.2)
}

pub fn tin(rng: &mut Rng) -> Material {
    Material::metal(Vec3::new(0.71, 0.71, 0.685) * rng.range(&(0.92..1.01)), rng.range(&(0.18..0.45)))
}

pub fn clear_pc(rng: &mut Rng, tint: Vec3) -> Material {
    Material::glass(1.585).tint(tint.min(Vec3::ONE)).roughness(rng.range(&(0.02..0.1)))
}

pub fn black_rubber(rng: &mut Rng) -> Material {
    let shade = rng.range(&(0.015..0.03));
    rubber(rng, Vec3::splat(shade))
}

pub fn molded_batch(rng: &mut Rng, color: Vec3) -> Material {
    let shade = rng.range(&(0.92..1.06));
    molded(rng, (color * shade).min(Vec3::ONE))
}

pub fn powder_coat(rng: &mut Rng, color: Vec3) -> Material {
    let m = Material::plastic(color, rng.range(&(0.3..0.6)));
    if rng.chance(0.3) { m.clearcoat(rng.range(&(0.2..0.5)), rng.range(&(0.1..0.25))) } else { m }
}

pub fn machine_paint(rng: &mut Rng) -> Material {
    let color = machine_color(rng);
    paint(rng, color)
}

pub fn black_paint(rng: &mut Rng) -> Material {
    let shade = rng.range(&(0.015..0.03));
    paint(rng, Vec3::splat(shade))
}

pub fn cast_stainless(rng: &mut Rng) -> Material {
    Material::metal(f0::STAINLESS * rng.range(&(0.72..0.82)), rng.range(&(0.42..0.58)))
}

pub fn anodize_name(color: Option<Vec3>) -> &'static str {
    match color {
        None => "aluminium, anodized",
        Some(c) if c.max_element() < 0.08 => "aluminium, black anodized",
        Some(_) => "aluminium, color anodized",
    }
}

pub fn anodized_named(rng: &mut Rng) -> (&'static str, Material) {
    let color = anodize_color(rng);
    (anodize_name(color), anodized(rng, color))
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum GlassTint {
    Clear,
    Amber,
    Green,
    Blue,
    Smoke,
}

impl GlassTint {
    pub fn tableware(rng: &mut Rng) -> Self {
        rng.weighted(&[(Self::Clear, 8.0), (Self::Smoke, 0.8), (Self::Blue, 0.6), (Self::Green, 0.6), (Self::Amber, 0.4)])
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Clear => "clear",
            Self::Amber => "amber",
            Self::Green => "green",
            Self::Blue => "blue",
            Self::Smoke => "smoke",
        }
    }

    fn absorption(self) -> (Vec3, f32) {
        match self {
            Self::Clear => (Vec3::new(0.93, 0.975, 0.95), 0.1),
            Self::Amber => (Vec3::new(0.72, 0.36, 0.07), 0.003),
            Self::Green => (Vec3::new(0.3, 0.6, 0.22), 0.004),
            Self::Blue => (Vec3::new(0.2, 0.36, 0.82), 0.004),
            Self::Smoke => (Vec3::new(0.52, 0.5, 0.48), 0.005),
        }
    }
}

pub fn glass(rng: &mut Rng, tint: GlassTint, frosted: bool) -> Material {
    let (color, distance) = tint.absorption();
    let roughness = if frosted { rng.range(&(0.25..0.45)) } else { rng.range(&(0.0..0.015)) };
    Material::glass(1.52).absorption(color, distance * rng.range(&(0.8..1.25))).roughness(roughness)
}

pub fn pet(rng: &mut Rng) -> Material {
    let color = if rng.chance(0.3) { Vec3::new(0.82, 0.9, 0.97) } else { Vec3::new(0.97, 0.98, 0.98) };
    Material::glass(1.575).absorption(color, 0.01).roughness(rng.range(&(0.0..0.02)))
}

pub fn polished_stainless(rng: &mut Rng) -> Material {
    let r = rng.range(&(0.03..0.09));
    let m = metal(f0::STAINLESS * 1.02, r, rng);
    m.with_finish(blotches(rng.log_range(&(0.005..0.02)), rng.range(&(0.1..0.4)), None, Some(r * 2.0)))
}

pub fn kitchen_stainless(rng: &mut Rng, grain: Grain) -> (&'static str, Material) {
    if rng.chance(0.55) {
        ("polished stainless", polished_stainless(rng))
    } else {
        let m = metal(f0::STAINLESS, rng.range(&(0.15..0.28)), rng);
        let (amount, pitch) = (rng.range(&(0.6..0.9)), rng.log_range(&(0.00005..0.0002)));
        ("brushed stainless", tool_marks(m, grain, amount, pitch, rng.range(&(0.005..0.02)), rng.range(&(0.3..0.8))))
    }
}

pub fn wood(rng: &mut Rng, grain: Grain) -> (&'static str, Material) {
    let (name, color) = *rng.choose(&[
        ("beech", Vec3::new(0.52, 0.33, 0.18)),
        ("walnut", Vec3::new(0.2, 0.11, 0.06)),
        ("oak", Vec3::new(0.48, 0.34, 0.19)),
        ("olive wood", Vec3::new(0.5, 0.38, 0.2)),
        ("acacia", Vec3::new(0.36, 0.2, 0.09)),
    ]);
    let color = (color * rng.range(&(0.85..1.1))).min(Vec3::ONE);
    let m = Material::plastic(color, rng.range(&(0.45..0.7)));
    let m = if rng.chance(0.4) { m.clearcoat(rng.range(&(0.4..0.9)), rng.range(&(0.08..0.25))) } else { m };
    let lines = FinishLayer {
        color: Some(color * rng.range(&(0.45..0.7))),
        threshold: rng.range(&(0.45..0.6)),
        softness: 0.25,
        ..FinishLayer::new(Mask::Grooves, rng.log_range(&(0.0008..0.003)))
    };
    let m = grained(m, grain, 0.1).with_finish(lines);
    (name, m.with_finish(blotches(0.02, 0.4, Some((color * 1.15).min(Vec3::ONE)), None)))
}

pub fn glaze(rng: &mut Rng, color: Vec3, wear: f32) -> Material {
    let mut m = if rng.chance(0.25) {
        Material::plastic(color, rng.range(&(0.45..0.7)))
    } else {
        Material::plastic(color, rng.range(&(0.25..0.45))).clearcoat(1.0, rng.range(&(0.01..0.05)))
    };
    if rng.chance(0.2) {
        let specks = FinishLayer { color: Some(color * 0.25), threshold: 0.985, softness: 0.005, ..FinishLayer::new(Mask::Cells, 0.0008) };
        m = m.with_finish(specks);
    }
    if wear > 0.0 {
        m = m.with_finish(blotches(rng.log_range(&(0.01..0.03)), 0.6 * wear, None, Some(0.35)));
        let chips = FinishLayer {
            color: Some(Vec3::new(0.78, 0.72, 0.62)),
            roughness: Some(0.85),
            clearcoat: Some(0.0),
            threshold: 1.0 - 0.002 * wear,
            softness: 0.005,
            bump: 0.3,
            ..FinishLayer::new(Mask::Cells, rng.log_range(&(0.0015..0.003)))
        };
        m = m.with_finish(chips);
    }
    m
}

pub fn tinplate(rng: &mut Rng, color: Option<Vec3>) -> Material {
    match color {
        Some(c) => Material::plastic(c, rng.range(&(0.2..0.4))).clearcoat(1.0, rng.range(&(0.02..0.08))),
        None if rng.chance(0.3) => Material::metal(Vec3::new(0.85, 0.68, 0.36), rng.range(&(0.08..0.2))),
        None => Material::metal(Vec3::new(0.72, 0.72, 0.71) * rng.range(&(0.95..1.02)), rng.range(&(0.06..0.2))),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn named_finishes_and_their_names() {
        let mut rng = Rng::new(5);
        let n: Named = fastener(&mut rng, Grain::U).into();
        assert!(!n.name.is_empty());
        assert_eq!(anodize_name(Some(Vec3::splat(0.03))), "aluminium, black anodized");
        assert_eq!(anodize_name(None), "aluminium, anodized");
        for _ in 0..20 {
            let (name, m) = anodized_named(&mut rng);
            assert!(name.starts_with("aluminium") && m.metallic > 0.5);
        }
        let pc = clear_pc(&mut rng, Vec3::splat(2.0));
        assert!(pc.transmission > 0.5);
        for m in [tin(&mut rng), cast_stainless(&mut rng)] {
            assert!(m.metallic > 0.5);
        }
        for m in [black_rubber(&mut rng), molded_batch(&mut rng, Vec3::ONE), powder_coat(&mut rng, Vec3::X), black_paint(&mut rng)] {
            assert!(m.base_color.max_element() <= 1.0);
        }
        let _ = machine_paint(&mut rng);
    }
}
