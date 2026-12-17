use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::{Elastomer, MM, Ptfe, revolved_hulls};
use crate::finish::{self, Grain};
use crate::mesh::{Corner, revolve_closed, rounded, segments_for, torus};
use crate::metric::decimal;
use crate::{Part, hull};

#[derive(Clone, Copy)]
struct Gland {
    r: f32,
    s: f32,
    h: f32,
    piston: bool,
}

impl Gland {
    fn at(&self, u: f32, v: f32, y0: f32) -> Vec2 {
        let r = if self.piston { self.r - u * self.s } else { self.r + u * self.s };
        Vec2::new(r, y0 + v * self.h)
    }

    fn section(&self, pts: &[(f32, f32, f32)], y0: f32) -> Vec<Vec2> {
        let mut points: Vec<Vec2> = pts.iter().map(|&(u, v, _)| self.at(u, v, y0)).collect();
        let mut corners: Vec<Corner> =
            pts.iter().map(|&(_, _, f)| if f > 0.0 { Corner::Fillet(f * self.s) } else { Corner::Sharp }).collect();
        if self.piston {
            points.reverse();
            corners.reverse();
        }
        rounded(&points, &corners, true)
    }

    fn radii(&self) -> (f32, f32) {
        if self.piston { (self.r - self.s, self.r) } else { (self.r, self.r + self.s) }
    }
}

fn rod_diameter(rng: &mut Rng) -> f32 {
    *rng.choose(&[12.0, 16.0, 18.0, 20.0, 22.0, 25.0, 28.0, 30.0, 32.0, 36.0, 40.0, 45.0, 50.0, 56.0, 63.0, 70.0, 80.0, 90.0, 100.0])
}

fn rod_section(d: f32, rng: &mut Rng) -> (f32, f32) {
    let s = if d < 20.0 {
        *rng.choose(&[4.0, 5.0])
    } else if d < 40.0 {
        *rng.choose(&[4.0, 5.0, 5.0, 7.5])
    } else if d < 70.0 {
        *rng.choose(&[5.0, 7.5, 7.5])
    } else {
        *rng.choose(&[7.5, 10.0])
    };
    let h = s * rng.choose(&[1.2, 1.25, 1.4, 1.6]);
    (s, (h * 2.0).round() / 2.0)
}

fn bore_section(d: f32, rng: &mut Rng) -> (f32, f32) {
    let s = if d <= 40.0 {
        *rng.choose(&[4.0, 5.0])
    } else if d <= 80.0 {
        *rng.choose(&[5.0, 7.5])
    } else {
        *rng.choose(&[7.5, 10.0, 12.5])
    };
    let h = s * rng.choose(&[1.0, 1.2, 1.25, 1.4]);
    (s, (h * 2.0).round() / 2.0)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum UCupMaterial {
    Pu93Blue,
    Pu93Amber,
    Pu93Green,
    Pu95RedBrown,
    Rubber(Elastomer),
}

impl UCupMaterial {
    pub fn sample(rng: &mut Rng) -> Self {
        if rng.chance(0.6) {
            [Self::Pu93Blue, Self::Pu93Amber, Self::Pu93Green, Self::Pu95RedBrown][rng.below(4)]
        } else {
            Self::Rubber(Elastomer::sample(rng))
        }
    }

    fn made(self, rng: &mut Rng) -> (&'static str, Material) {
        let (name, color) = match self {
            Self::Rubber(e) => return (e.name(), e.material(rng)),
            Self::Pu93Blue => ("PU 93, blue", Vec3::new(0.04, 0.12, 0.42)),
            Self::Pu93Amber => ("PU 93, amber", Vec3::new(0.55, 0.3, 0.05)),
            Self::Pu93Green => ("PU 93, green", Vec3::new(0.06, 0.3, 0.1)),
            Self::Pu95RedBrown => ("PU 95, red-brown", Vec3::new(0.3, 0.07, 0.04)),
        };
        (name, Material::plastic(color * rng.range(&(0.85..1.1)), rng.range(&(0.25..0.42))).sheen(Vec3::splat(0.04), 0.5))
    }
}

const U_CUP: &[(f32, f32, f32)] = &[
    (0.07, 0.0, 0.05),
    (1.0, 0.0, 0.05),
    (1.0, 0.78, 0.0),
    (1.04, 0.9, 0.06),
    (0.9, 0.97, 0.04),
    (0.7, 0.97, 0.05),
    (0.5, 0.62, 0.13),
    (0.32, 1.0, 0.04),
    (0.1, 1.0, 0.04),
    (-0.05, 0.82, 0.008),
    (0.0, 0.62, 0.1),
    (0.03, 0.35, 0.1),
    (0.0, 0.14, 0.01),
];

const U_CUP_SYMMETRIC: &[(f32, f32, f32)] = &[
    (0.07, 0.0, 0.05),
    (0.93, 0.0, 0.05),
    (1.04, 0.84, 0.02),
    (0.92, 1.0, 0.05),
    (0.7, 1.0, 0.05),
    (0.5, 0.6, 0.14),
    (0.3, 1.0, 0.05),
    (0.08, 1.0, 0.05),
    (-0.04, 0.84, 0.02),
];

fn ptfe_set(part: &mut Part, gland: Gland, rng: &mut Rng, step: bool) {
    let filled = rng.chance(0.6);
    let material = Ptfe::sample(rng, filled).material(rng);
    let slot = part.material(material);
    let t = 0.42;
    let ring: Vec<(f32, f32, f32)> = if step {
        vec![
            (0.05, 0.0, 0.0),
            (t, 0.0, 0.03),
            (t, 0.85, 0.03),
            (0.08, 0.85, 0.02),
            (-0.03, 0.72, 0.005),
            (0.0, 0.62, 0.0),
            (0.05, 0.55, 0.0),
        ]
    } else {
        vec![(0.08, 0.0, 0.03), (t, 0.0, 0.03), (t, 0.85, 0.03), (0.08, 0.85, 0.03), (-0.03, 0.5, 0.01)]
    };
    let section = gland.section(&ring, 0.075 * gland.h);
    part.add(slot, &revolve_closed(&section, segments_for(gland.r) + 32));
    part.hulls(revolved_hulls(&section, 8));
    let rubber = Elastomer::sample(rng).material(rng);
    let o = part.material(rubber);
    let d = (1.0 - t) * gland.s * 1.08;
    let center = gland.at(t + 0.5 * d / gland.s - 0.04, 0.5, 0.0);
    part.add(o, &torus(center.x, 0.5 * d, segments_for(center.x) + 32, 24).transformed(Affine3A::from_translation(Vec3::Y * center.y)));
    part.hulls(hull::ring(center.x - 0.5 * d, center.x + 0.5 * d, center.y - 0.5 * d, center.y + 0.5 * d, 8));
}

pub(super) fn rod_seal(rng: &mut Rng) -> Part {
    RodSeal::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Groove {
    pub inner: f32,
    pub outer: f32,
    pub height: f32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RodStyle {
    UCup { symmetric: bool, material: UCupMaterial },
    StepSeal,
}

#[derive(Clone, Debug)]
pub struct RodSeal {
    pub rod: f32,
    pub section: f32,
    pub height: f32,
    pub style: RodStyle,
}

impl RodSeal {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::for_rod(rod_diameter(rng), rng)
    }

    pub fn for_rod(rod: f32, rng: &mut Rng) -> Self {
        let (section, height) = rod_section(rod, rng);
        let style = rng.below(10);
        let style =
            if style >= 7 { RodStyle::StepSeal } else { RodStyle::UCup { symmetric: style >= 5, material: UCupMaterial::sample(rng) } };
        Self { rod, section, height, style }
    }

    pub fn groove(&self) -> Groove {
        Groove { inner: self.rod * MM, outer: (self.rod + 2.0 * self.section) * MM, height: self.height * MM }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (d, s, h) = (self.rod, self.section, self.height);
        let gland = Gland { r: 0.5 * d * MM, s: s * MM, h: h * MM, piston: false };
        let dims = format!("{}×{}×{}", decimal(d, 2), decimal(d + 2.0 * s, 2), decimal(h, 2));
        let RodStyle::UCup { symmetric, material } = self.style else {
            let mut part = Part::new("rod_seal", format!("Step seal {dims}, PTFE with NBR O-ring"));
            ptfe_set(&mut part, gland, rng, true);
            part.symmetry(Symmetry::revolution(Vec3::Y));
            return part;
        };
        let (material_name, material) = material.made(rng);
        let what = if symmetric { "U-cup symmetric" } else { "U-cup rod seal" };
        let mut part = Part::new("rod_seal", format!("{what} {dims}, {material_name}"));
        let slot = part.material(material);
        let section = gland.section(if symmetric { U_CUP_SYMMETRIC } else { U_CUP }, 0.0);
        part.add(slot, &revolve_closed(&section, segments_for(gland.r + gland.s) + 32));
        part.hulls(revolved_hulls(&section, 8));
        part.symmetry(Symmetry::revolution(Vec3::Y));
        part
    }
}

pub(super) fn piston_seal(rng: &mut Rng) -> Part {
    PistonSeal::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PistonStyle {
    UCup(UCupMaterial),
    Compact(Elastomer),
    GlydRing,
}

#[derive(Clone, Debug)]
pub struct PistonSeal {
    pub bore: f32,
    pub section: f32,
    pub height: f32,
    pub style: PistonStyle,
}

impl PistonSeal {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::for_bore(*rng.choose(&[25.0, 32.0, 40.0, 50.0, 63.0, 80.0, 100.0, 125.0, 140.0, 160.0]), rng)
    }

    pub fn for_bore(bore: f32, rng: &mut Rng) -> Self {
        let (section, height) = bore_section(bore, rng);
        let style = match rng.below(10) {
            0..=3 => PistonStyle::UCup(UCupMaterial::sample(rng)),
            4..=7 => PistonStyle::Compact(Elastomer::sample(rng)),
            _ => PistonStyle::GlydRing,
        };
        Self { bore, section, height, style }
    }

    pub fn groove(&self) -> Groove {
        Groove { inner: (self.bore - 2.0 * self.section) * MM, outer: self.bore * MM, height: self.height * MM }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (d, s, h) = (self.bore, self.section, self.height);
        let gland = Gland { r: 0.5 * d * MM, s: s * MM, h: h * MM, piston: true };
        let dims = format!("{}×{}×{}", decimal(d, 2), decimal(d - 2.0 * s, 2), decimal(h, 2));
        match self.style {
            PistonStyle::UCup(material) => {
                let (material_name, material) = material.made(rng);
                let mut part = Part::new("piston_seal", format!("U-cup piston seal {dims}, {material_name}"));
                let slot = part.material(material);
                let section = gland.section(U_CUP, 0.0);
                part.add(slot, &revolve_closed(&section, segments_for(gland.r) + 32));
                part.hulls(revolved_hulls(&section, 8));
                part.symmetry(Symmetry::revolution(Vec3::Y));
                part
            }
            PistonStyle::Compact(elastomer) => {
                let (compound, rubber) = (elastomer.name(), elastomer.material(rng));
                let pom_color = *rng.choose(&[Vec3::splat(0.02), Vec3::new(0.82, 0.81, 0.77), Vec3::new(0.35, 0.2, 0.1)]);
                let mut part = Part::new("piston_seal", format!("Compact piston seal {dims}, {compound} with POM guide rings"));
                let r = part.material(rubber);
                let pom = part.material(Material::plastic(pom_color, rng.range(&(0.3..0.45))));
                let g = 0.24;
                for v0 in [0.0, 1.0 - g] {
                    let pts = [(0.03, v0, 0.04), (0.95, v0, 0.03), (0.95, v0 + g, 0.03), (0.03, v0 + g, 0.04)];
                    part.add(pom, &revolve_closed(&gland.section(&pts, 0.0), segments_for(gland.r) + 32));
                }
                let (a, b) = (g - 0.02, 1.0 - g + 0.02);
                let pts = [
                    (0.12, a, 0.03),
                    (1.0, a, 0.03),
                    (1.0, b, 0.03),
                    (0.12, b, 0.03),
                    (0.0, b, 0.0),
                    (-0.04, 0.68, 0.04),
                    (0.06, 0.5, 0.1),
                    (-0.04, 0.32, 0.04),
                    (0.0, a, 0.0),
                ];
                part.add(r, &revolve_closed(&gland.section(&pts, 0.0), segments_for(gland.r) + 32));
                let (ri, ro) = gland.radii();
                part.hulls(hull::ring(ri, ro + 0.04 * gland.s, 0.0, gland.h, 8));
                part.symmetry(Symmetry::revolution_flip(Vec3::Y, Vec3::X).transformed(Affine3A::from_translation(Vec3::new(
                    0.0,
                    0.5 * gland.h,
                    0.0,
                ))));
                part
            }
            PistonStyle::GlydRing => {
                let mut part = Part::new("piston_seal", format!("PTFE slipper seal {dims}, with NBR O-ring"));
                ptfe_set(&mut part, gland, rng, false);
                part.symmetry(Symmetry::revolution(Vec3::Y));
                part
            }
        }
    }
}

pub(super) fn wiper_seal(rng: &mut Rng) -> Part {
    WiperSeal::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WiperStyle {
    SnapIn,
    DoubleLip,
    MetalCased,
}

#[derive(Clone, Debug)]
pub struct WiperSeal {
    pub rod: f32,
    pub section: f32,
    pub height: f32,
    pub style: WiperStyle,
    pub material: UCupMaterial,
}

impl WiperSeal {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::for_rod(rod_diameter(rng), rng)
    }

    pub fn for_rod(rod: f32, rng: &mut Rng) -> Self {
        let (section, _) = rod_section(rod, rng);
        let height = (section * rng.range(&(1.2..1.6)) * 2.0).round() / 2.0;
        let style = match rng.below(10) {
            7.. => WiperStyle::MetalCased,
            4..=6 => WiperStyle::DoubleLip,
            _ => WiperStyle::SnapIn,
        };
        let material =
            if style == WiperStyle::MetalCased { UCupMaterial::Rubber(Elastomer::sample(rng)) } else { UCupMaterial::sample(rng) };
        Self { rod, section, height, style, material }
    }

    pub fn groove(&self) -> Groove {
        Groove { inner: self.rod * MM, outer: (self.rod + 2.0 * self.section) * MM, height: self.height * MM }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (d, s, h) = (self.rod, self.section, self.height);
        let gland = Gland { r: 0.5 * d * MM, s: s * MM, h: h * MM, piston: false };
        let dims = format!("{}×{}×{}", decimal(d, 2), decimal(d + 2.0 * s, 2), decimal(h, 2));
        let cased = self.style == WiperStyle::MetalCased;
        let double = self.style == WiperStyle::DoubleLip;
        let (material_name, material) = self.material.made(rng);
        let what = if cased {
            "Metal-cased wiper"
        } else if double {
            "Double-lip wiper"
        } else {
            "Snap-in wiper"
        };
        let mut part = Part::new("wiper_seal", format!("{what} {dims}, {material_name}"));
        let slot = part.material(material);
        let pts: Vec<(f32, f32, f32)> = if cased {
            vec![
                (0.15, 0.05, 0.03),
                (0.9, 0.05, 0.0),
                (0.9, 0.66, 0.0),
                (0.51, 0.66, 0.0),
                (0.47, 0.76, 0.08),
                (0.06, 0.97, 0.02),
                (-0.04, 1.0, 0.006),
                (0.02, 0.85, 0.05),
                (0.12, 0.62, 0.1),
                (0.1, 0.3, 0.05),
            ]
        } else {
            let mut p = vec![
                (0.15, 0.0, 0.04),
                (1.0, 0.0, 0.04),
                (1.0, 0.52, 0.03),
                (1.04, 0.57, 0.02),
                (0.98, 0.62, 0.02),
                (0.55, 0.62, 0.05),
                (0.45, 0.68, 0.1),
                (0.05, 0.97, 0.02),
                (-0.04, 1.0, 0.006),
                (0.02, 0.84, 0.05),
                (0.13, 0.6, 0.1),
                (0.1, 0.3, 0.06),
            ];
            if double {
                p.extend([(-0.04, 0.12, 0.008), (0.06, 0.02, 0.02)]);
            }
            p
        };
        let section = gland.section(&pts, 0.0);
        let segments = segments_for(gland.r + gland.s) + 32;
        part.add(slot, &revolve_closed(&section, segments));
        part.hulls(revolved_hulls(&section, 8));
        if cased {
            let case = part.material(if rng.chance(0.7) { finish::machined_steel(rng, Grain::U) } else { finish::zinc_plated(rng) });
            let case_pts =
                [(0.88, 0.0, 0.02), (1.0, 0.0, 0.02), (1.0, 0.72, 0.03), (0.5, 0.72, 0.02), (0.5, 0.64, 0.02), (0.88, 0.64, 0.02)];
            let section = gland.section(&case_pts, 0.0);
            part.add(case, &revolve_closed(&section, segments));
            part.hulls(revolved_hulls(&section, 8));
        }
        part.symmetry(Symmetry::revolution(Vec3::Y));
        part
    }
}
