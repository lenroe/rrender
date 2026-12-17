use crate::random::WearRandomizer;
use crate::stage::StageAssets;
use glam::{Vec2, Vec3};
use rrender::Result;
use rrender::scene::{MaterialId, Scene};
use rrender_model::color::{linear_to_srgb, srgb_to_linear_rgb};
use rrender_model::{FinishLayer, Mask, Material, Rng, TextureId};

use super::images;
use super::print;

pub fn srgb(c: Vec3) -> [f32; 4] {
    let c = c.clamp(Vec3::ZERO, Vec3::ONE).map(linear_to_srgb);
    [c.x, c.y, c.z, 1.0]
}

pub fn linear(c: [f32; 3]) -> Vec3 {
    srgb_to_linear_rgb(Vec3::from(c))
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Grain {
    U,
    V,
}

pub fn brushed(color: Vec3, roughness: f32, grain: Grain) -> Material {
    let rotation = match grain {
        Grain::U => 0.25,
        Grain::V => 0.0,
    };
    Material::metal(color, roughness).anisotropic(0.85, rotation)
}

pub fn fiber_sheen(color: Vec3, amount: f32) -> Vec3 {
    (color * 0.6 + Vec3::splat(0.3)).min(Vec3::ONE) * amount
}

pub fn cloth(color: Vec3, roughness: f32, sheen: f32, weave: TextureId) -> Material {
    let m = Material { normal_texture: Some(weave), normal_scale: 0.6, uv_scale: Vec2::splat(80.0), ..Material::plastic(color, roughness) };
    mottled(m.sheen(fiber_sheen(color, sheen), 0.35), color)
}

pub fn mottled(m: Material, color: Vec3) -> Material {
    m.with_finish(FinishLayer {
        color: Some(color * 0.72),
        threshold: 0.35,
        softness: 0.5,
        ..FinishLayer::new(Mask::Noise, 0.03).strength(0.45)
    })
    .with_finish(FinishLayer {
        color: Some((color * 1.3 + Vec3::splat(0.02)).min(Vec3::ONE)),
        threshold: 0.45,
        softness: 0.4,
        ..FinishLayer::new(Mask::Noise, 0.2).strength(0.35)
    })
}

pub fn wax(color: Vec3) -> Material {
    Material::plastic(color, 0.45).subsurface(1.0, Vec3::new(0.04, 0.025, 0.015))
}

pub fn soap(color: Vec3) -> Material {
    Material::plastic(color, 0.35).subsurface(0.9, Vec3::new(0.015, 0.01, 0.006))
}

pub fn fruit(color: Vec3, roughness: f32) -> Material {
    Material::plastic(color, roughness).clearcoat(0.3, 0.25).subsurface(0.7, Vec3::new(0.012, 0.005, 0.0025))
}

pub fn paint(rng: &mut Rng) -> Material {
    let u = rng.f32();
    let c = if u < 0.45 {
        Vec3::new(0.82, 0.8, 0.76) * rng.range(&(0.92..1.05))
    } else if u < 0.65 {
        Vec3::splat(rng.range(&(0.35..0.7)))
    } else if u < 0.85 {
        Vec3::new(0.75, 0.66, 0.52) * rng.range(&(0.7..1.05))
    } else {
        let hue = Vec3::new(rng.f32(), rng.f32(), rng.f32());
        (hue * 0.6 + Vec3::splat(0.25)) * rng.range(&(0.5..1.0))
    };
    Material::plastic(c.min(Vec3::splat(0.9)), rng.range(&(0.6..0.95)))
}

pub fn trim_color(rng: &mut Rng) -> Vec3 {
    if rng.chance(0.7) { Vec3::splat(rng.range(&(0.75..0.88))) } else { Vec3::new(0.35, 0.24, 0.15) * rng.range(&(0.6..1.3)) }
}

pub fn industrial(rng: &mut Rng) -> Material {
    let c = match rng.below(6) {
        0 => Vec3::new(0.02, 0.06, 0.2),
        1 => Vec3::new(0.05, 0.05, 0.055),
        2 => Vec3::new(0.3, 0.31, 0.32),
        3 => Vec3::new(0.6, 0.38, 0.02),
        4 => Vec3::new(0.04, 0.15, 0.06),
        _ => Vec3::new(0.55, 0.56, 0.55),
    };
    Material::plastic(c * rng.range(&(0.85..1.1)), rng.range(&(0.3..0.6)))
}

pub fn fabric_color(rng: &mut Rng) -> Vec3 {
    let options = [
        Vec3::new(0.35, 0.35, 0.34),
        Vec3::new(0.12, 0.12, 0.13),
        Vec3::new(0.55, 0.5, 0.42),
        Vec3::new(0.08, 0.12, 0.22),
        Vec3::new(0.14, 0.22, 0.15),
        Vec3::new(0.5, 0.35, 0.1),
        Vec3::new(0.45, 0.15, 0.08),
        Vec3::new(0.6, 0.58, 0.55),
        Vec3::new(0.25, 0.3, 0.38),
        Vec3::new(0.3, 0.12, 0.18),
    ];
    *rng.choose(&options) * rng.range(&(0.75..1.2))
}

pub fn package_color(rng: &mut Rng) -> Vec3 {
    let colors = [
        Vec3::new(0.62, 0.48, 0.3),
        Vec3::new(0.82, 0.8, 0.75),
        Vec3::splat(0.05),
        Vec3::new(0.55, 0.08, 0.06),
        Vec3::new(0.12, 0.2, 0.42),
        Vec3::new(0.8, 0.6, 0.12),
        Vec3::new(0.18, 0.32, 0.18),
        Vec3::new(0.45, 0.42, 0.38),
        Vec3::new(0.7, 0.35, 0.1),
    ];
    *rng.choose(&colors) * rng.range(&(0.75..1.1))
}

pub const WOODS: &[&str] = &[
    "black_walnut_veneer_02",
    "cherry_veneer",
    "silver_oak_veneer_01",
    "walnut_veneer",
    "white_oak_veneer",
    "japanese_sycamore",
    "stained_pine",
    "wood_table_001",
];
pub const FABRICS: &[&str] = &["velour_velvet", "scuba_suede", "floral_jacquard"];

const PLASTICS: &[[f32; 3]] = &[
    [0.92, 0.92, 0.9],
    [0.7, 0.71, 0.72],
    [0.2, 0.2, 0.21],
    [0.06, 0.06, 0.06],
    [0.15, 0.35, 0.7],
    [0.75, 0.12, 0.1],
    [0.95, 0.75, 0.12],
    [0.18, 0.5, 0.25],
    [0.95, 0.48, 0.08],
    [0.15, 0.55, 0.6],
    [0.85, 0.85, 0.78],
];
const CERAMICS: &[[f32; 3]] =
    &[[0.93, 0.92, 0.88], [0.15, 0.25, 0.45], [0.6, 0.75, 0.7], [0.85, 0.55, 0.35], [0.2, 0.2, 0.2], [0.75, 0.7, 0.6], [0.55, 0.15, 0.12]];
const CONTENTS: &[[f32; 3]] =
    &[[0.45, 0.05, 0.06], [0.85, 0.55, 0.1], [0.35, 0.22, 0.1], [0.45, 0.5, 0.15], [0.9, 0.85, 0.7], [0.15, 0.08, 0.05], [0.95, 0.6, 0.3]];

#[derive(Clone, Debug)]
pub struct Palette {
    pub wood: MaterialId,
    pub wood2: MaterialId,
    pub painted: MaterialId,
    pub upholstery: MaterialId,
    pub accent: MaterialId,
    pub cloth: MaterialId,
    pub black: MaterialId,
    pub steel: MaterialId,
    pub brass: MaterialId,
    pub white_plastic: MaterialId,
    pub black_plastic: MaterialId,
    pub rubber: MaterialId,
    pub ceramic: MaterialId,
    pub ceramics: Vec<MaterialId>,
    pub terracotta: MaterialId,
    pub soil: MaterialId,
    pub leaf: MaterialId,
    pub leaf_pale: MaterialId,
    pub paper: MaterialId,
    pub plastics: Vec<MaterialId>,
    pub tin: MaterialId,
    pub lids: Vec<MaterialId>,
    pub glass: Vec<MaterialId>,
    pub contents: Vec<MaterialId>,
    pub print: MaterialId,
    pub gloss: MaterialId,
    pub board: MaterialId,
    print_seeds: (u32, u64),
    pub tape: MaterialId,
    pub enamel: MaterialId,
    pub weave: TextureId,
}

impl Palette {
    pub fn new(scene: &mut Scene, assets: &mut StageAssets, rng: &mut Rng) -> Result<Self> {
        let mut wear = WearRandomizer { clearcoat_probability: 0.3, library: assets.finishes.clone(), ..Default::default() };
        let weave = scene.add_texture(images::weave())?;
        let library_wood = match rng.chance(0.35) {
            true => assets.named_material(scene, WOODS, rng)?,
            false => None,
        };
        let wood = match library_wood {
            Some(m) => m,
            None => {
                let tone = *rng.choose(&[
                    Vec3::new(0.45, 0.3, 0.17),
                    Vec3::new(0.6, 0.45, 0.3),
                    Vec3::new(0.25, 0.14, 0.08),
                    Vec3::new(0.62, 0.52, 0.38),
                ]);
                let tex = scene.add_texture(images::wood(rng.below(10_000) as u32, tone * rng.range(&(0.8..1.15))))?;
                scene.add_material(Material {
                    base_color_texture: Some(tex),
                    uv_scale: Vec2::new(2.0, 1.0),
                    ..Material::plastic(Vec3::ONE, rng.range(&(0.35..0.6)))
                })
            }
        };
        wear.apply(scene, wood, rng)?;
        let stain = if rng.chance(0.5) { Vec3::new(0.2, 0.12, 0.07) } else { Vec3::new(0.55, 0.4, 0.25) };
        let wood2 = scene.add_material(Material::plastic(stain * rng.range(&(0.6..1.2)), rng.range(&(0.35..0.6))));
        let paint = *rng.choose(&[
            Vec3::splat(0.8),
            Vec3::splat(0.7),
            Vec3::new(0.1, 0.1, 0.1),
            Vec3::new(0.15, 0.25, 0.3),
            Vec3::new(0.35, 0.4, 0.3),
            Vec3::new(0.7, 0.62, 0.5),
        ]);
        let painted = scene.add_material(Material::plastic(paint * rng.range(&(0.85..1.1)), rng.range(&(0.25..0.6))));
        wear.apply(scene, painted, rng)?;
        let upholstery = match rng.chance(0.2) {
            true => assets.named_material(scene, FABRICS, rng)?,
            false => None,
        };
        let upholstery = match upholstery {
            Some(m) => {
                let fabric = scene.material_mut(m);
                fabric.roughness = 1.0;
                (fabric.sheen_color, fabric.sheen_roughness) = (Vec3::splat(0.45), 0.3);
                m
            }
            None => scene.add_material(cloth(fabric_color(rng), 0.95, 0.7, weave)),
        };
        let accent = scene.add_material(cloth(fabric_color(rng), 0.9, 0.6, weave));
        let cloth = scene.add_material(cloth(fabric_color(rng), 0.9, 0.6, weave));
        let ceramic_color =
            *rng.choose(&[Vec3::splat(0.75), Vec3::new(0.2, 0.3, 0.35), Vec3::new(0.08, 0.08, 0.08), Vec3::new(0.6, 0.5, 0.35)]);

        let print_seeds = (rng.next_u64() as u32, rng.next_u64());
        let print = scene.add_material(Material::plastic(Vec3::ONE, 0.75));
        let gloss = scene.add_material(Material::plastic(Vec3::ONE, 0.4).clearcoat(0.5, 0.1));
        let board = scene.add_material(Material { uv_scale: Vec2::ONE / print::BOARD, ..Material::plastic(Vec3::ONE, 1.0) });
        WearRandomizer { clearcoat_probability: 0.0, library: assets.finishes.clone(), ..Default::default() }.apply(scene, board, rng)?;
        let mut add = |c: [f32; 3], rough: f32| scene.add_material(Material::plastic(linear(c), rough));
        let mut plastics = PLASTICS.to_vec();
        rng.shuffle(&mut plastics);
        let plastics: Vec<MaterialId> = plastics[..5].iter().map(|&c| add(c, 0.45)).collect();
        let ceramics = (0..3).map(|_| add(*rng.choose(CERAMICS), 0.15)).collect();
        let contents = (0..4).map(|_| add(*rng.choose(CONTENTS), 0.08)).collect();
        let glass = [[0.04, 0.09, 0.05], [0.18, 0.09, 0.03], [0.05, 0.05, 0.06]]
            .iter()
            .map(|&c| scene.add_material(Material::plastic(linear(c), 0.05).clearcoat(1.0, 0.02)))
            .collect();
        let lids = [[0.8, 0.65, 0.35], [0.7, 0.7, 0.7], [0.6, 0.1, 0.08], [0.1, 0.3, 0.15], [0.9, 0.9, 0.88]]
            .iter()
            .map(|&c| scene.add_material(Material::metal(linear(c), 0.3)))
            .collect();
        Ok(Self {
            wood,
            wood2,
            painted,
            upholstery,
            accent,
            cloth,
            black: scene.add_material(Material::metal(Vec3::splat(0.04), 0.45)),
            steel: scene.add_material(brushed(Vec3::splat(0.62), rng.range(&(0.15..0.35)), Grain::U)),
            brass: scene.add_material(Material::metal(Vec3::new(0.75, 0.55, 0.3), 0.3)),
            white_plastic: scene.add_material(Material::plastic(Vec3::splat(0.75), 0.4)),
            black_plastic: scene.add_material(Material::plastic(Vec3::splat(0.03), 0.35)),
            rubber: scene.add_material(Material::plastic(Vec3::splat(0.02), 0.8)),
            ceramic: scene.add_material(Material::plastic(ceramic_color, 0.15).clearcoat(0.6, 0.05)),
            ceramics,
            terracotta: scene.add_material(Material::plastic(Vec3::new(0.5, 0.22, 0.12) * rng.range(&(0.8..1.1)), 0.85)),
            soil: scene.add_material(Material::plastic(Vec3::new(0.06, 0.045, 0.03), 1.0)),
            leaf: scene.add_material(Material::plastic(Vec3::new(0.04, 0.12, 0.03) * rng.range(&(0.7..1.3)), 0.45)),
            leaf_pale: scene.add_material(Material::plastic(Vec3::new(0.12, 0.22, 0.05) * rng.range(&(0.7..1.2)), 0.5)),
            paper: scene.add_material(Material::plastic(Vec3::splat(0.8), 0.8)),
            plastics,
            tin: scene.add_material(Material::metal(Vec3::splat(0.8), 0.3)),
            lids,
            glass,
            contents,
            print,
            gloss,
            board,
            print_seeds,
            tape: scene.add_material(Material::plastic(Vec3::new(0.5, 0.38, 0.22), 0.3)),
            enamel: scene.add_material(Material::plastic(Vec3::new(0.8, 0.79, 0.75), 0.35).clearcoat(0.3, 0.2)),
            weave,
        })
    }

    pub fn print_textures(&self, scene: &mut Scene) -> Result<()> {
        let used = |scene: &Scene, m: MaterialId| scene.instances().iter().any(|i| i.material == m);
        if used(scene, self.print) || used(scene, self.gloss) {
            let atlas = scene.add_texture(print::atlas_texture(self.print_seeds.0))?;
            for m in [self.print, self.gloss] {
                scene.material_mut(m).base_color_texture = Some(atlas);
            }
        }
        if used(scene, self.board) {
            let rng = &mut Rng::new(self.print_seeds.1);
            let brand = *rng.choose(print::BRANDS);
            let marks: Vec<Vec<print::Mark>> =
                (0..print::PRINTED_CELLS).map(|_| print::carton_marks(print::BOARD_CELL, true, brand, rng)).collect();
            let (color, rough) = print::board_textures(&marks, rng.chance(0.15), rng.range(&(0.85..1.1)), rng.below(1000) as u32);
            let (color, rough) = (scene.add_texture(color)?, scene.add_texture(rough)?);
            let m = scene.material_mut(self.board);
            (m.base_color_texture, m.metallic_roughness_texture) = (Some(color), Some(rough));
        }
        Ok(())
    }

    pub fn fabric(&self, scene: &mut Scene, color: Vec3) -> MaterialId {
        scene.add_material(cloth(color, 0.95, 0.5, self.weave))
    }
}
