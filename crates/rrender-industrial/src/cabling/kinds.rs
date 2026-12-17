use std::collections::HashMap;
use std::f32::consts::{PI, TAU};
use std::sync::{Arc, Mutex, OnceLock};

use glam::{Vec2, Vec3};
use rrender_model::color::linear_to_srgb8;
use rrender_model::{Material, Rng, Texture};

use super::layout::PathWalk;
use super::path::length;
use crate::families::electrical::ral;
use crate::mesh::{circle, cuboid, hollow_sweep, path_frames, rounded_rect, segments_for, sweep, sweep_twisted};
use crate::metric::MM;
use crate::{Part, finish};

pub fn insulation_diameter(section: f32) -> f32 {
    const DIAMETERS: [(f32, f32); 7] = [(0.5, 2.4), (0.75, 2.6), (1.0, 2.8), (1.5, 3.2), (2.5, 3.8), (4.0, 4.4), (6.0, 5.1)];
    DIAMETERS.iter().find(|(s, _)| *s >= section - 1e-3).unwrap_or(&DIAMETERS[6]).1 * MM
}

pub const WIRE_COLORS: [(&str, Vec3); 7] = [
    ("black", Vec3::new(0.016, 0.016, 0.018)),
    ("dark blue", Vec3::new(0.02, 0.04, 0.3)),
    ("red", Vec3::new(0.604, 0.002, 0.002)),
    ("light blue", Vec3::new(0.08, 0.3, 0.7)),
    ("orange", Vec3::new(0.85, 0.3, 0.02)),
    ("gray", Vec3::new(0.3, 0.3, 0.3)),
    ("brown", Vec3::new(0.12, 0.05, 0.02)),
];

pub const CORE_COLORS: [Vec3; 4] =
    [Vec3::new(0.12, 0.05, 0.02), Vec3::new(0.016, 0.016, 0.018), Vec3::new(0.3, 0.3, 0.3), Vec3::new(0.08, 0.3, 0.7)];

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ConduitSize {
    pub nominal: u32,
    pub outer: f32,
    pub inner: f32,
    pub pitch: f32,
}

pub const CONDUIT_SIZES: [ConduitSize; 6] = [
    ConduitSize { nominal: 12, outer: 15.8, inner: 12.0, pitch: 3.0 },
    ConduitSize { nominal: 17, outer: 21.2, inner: 17.0, pitch: 3.6 },
    ConduitSize { nominal: 23, outer: 28.5, inner: 22.9, pitch: 4.2 },
    ConduitSize { nominal: 29, outer: 34.5, inner: 28.4, pitch: 4.6 },
    ConduitSize { nominal: 36, outer: 42.5, inner: 35.7, pitch: 5.2 },
    ConduitSize { nominal: 48, outer: 54.5, inner: 47.0, pitch: 5.8 },
];

impl ConduitSize {
    pub fn nw(nw: u32) -> Self {
        *CONDUIT_SIZES.iter().find(|s| s.nominal == nw).unwrap_or_else(|| panic!("no conduit NW {nw}"))
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VBeltSection {
    pub name: &'static str,
    pub top: f32,
    pub height: f32,
    pub datum_width: f32,
    pub datum_depth: f32,
}

pub const V_BELTS: [VBeltSection; 4] = [
    VBeltSection { name: "SPZ", top: 9.7, height: 8.0, datum_width: 8.5, datum_depth: 2.0 },
    VBeltSection { name: "SPA", top: 12.7, height: 10.0, datum_width: 11.0, datum_depth: 2.75 },
    VBeltSection { name: "SPB", top: 16.3, height: 13.0, datum_width: 14.0, datum_depth: 3.5 },
    VBeltSection { name: "SPC", top: 22.0, height: 18.0, datum_width: 19.0, datum_depth: 4.8 },
];

pub const TUBE_SIZES: &[(f32, f32, f32)] = &[
    (3.0, 2.1, 2.0),
    (4.0, 2.5, 2.7),
    (6.0, 4.0, 4.0),
    (8.0, 5.5, 6.0),
    (10.0, 7.0, 8.0),
    (12.0, 8.0, 9.0),
    (14.0, 10.0, 11.0),
    (16.0, 11.0, 13.0),
];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TubeMaterial {
    Pu,
    Pa,
    Pe,
    Ptfe,
}

impl TubeMaterial {
    pub fn name(&self) -> &'static str {
        match self {
            Self::Pu => "PU",
            Self::Pa => "PA",
            Self::Pe => "PE",
            Self::Ptfe => "PTFE",
        }
    }

    pub fn min_bend(&self) -> f32 {
        match self {
            Self::Pu => 2.5,
            Self::Pa => 5.0,
            Self::Pe => 4.0,
            Self::Ptfe => 7.0,
        }
    }

    pub fn color(&self, rng: &mut Rng) -> Vec3 {
        let blue = Vec3::new(0.02, 0.1, 0.45);
        let black = Vec3::splat(0.015);
        let natural = Vec3::new(0.72, 0.7, 0.62);
        match self {
            Self::Pu => *rng.choose(&[
                blue,
                blue,
                blue,
                black,
                black,
                Vec3::new(0.6, 0.62, 0.64),
                Vec3::new(0.6, 0.03, 0.02),
                Vec3::new(0.75, 0.55, 0.02),
                Vec3::new(0.02, 0.3, 0.08),
                Vec3::new(0.7, 0.22, 0.01),
                natural,
            ]),
            Self::Pa => *rng.choose(&[black, black, natural, natural, blue, Vec3::new(0.6, 0.03, 0.02)]),
            Self::Pe => *rng.choose(&[black, natural, blue]),
            Self::Ptfe => Vec3::new(0.85, 0.85, 0.82),
        }
    }
}

pub const TIE_SIZES: [(f32, f32, &[f32]); 4] = [
    (2.5, 1.0, &[100.0, 140.0, 160.0]),
    (3.6, 1.1, &[140.0, 150.0, 200.0, 250.0]),
    (4.8, 1.3, &[180.0, 200.0, 250.0, 300.0]),
    (7.6, 1.6, &[250.0, 300.0, 380.0]),
];

pub const BRAID_SECTIONS: [(f32, f32); 5] = [(10.0, 1.5), (16.0, 2.0), (20.0, 2.5), (25.0, 3.0), (32.0, 3.0)];

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Section {
    Round,
    Tube { bore: f32 },
    Twin { split: [f32; 2] },
    Flat { width: f32 },
    Ribbon { ways: u32 },
    V { width: f32 },
    PolyV { ribs: u32, pitch: f32 },
    Timing { width: f32, pitch: f32 },
    Corrugated { bore: f32, pitch: f32 },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Jacket {
    Pvc,
    Pur,
    Rubber,
    Nylon,
    Braid,
}

#[derive(Clone, Debug)]
pub struct Cable {
    pub name: String,
    pub diameter: f32,
    pub section: Section,
    pub color: Vec3,
    pub jacket: Jacket,
    pub stripe: Option<Stripe>,
    pub min_bend: f32,
    pub stiffness: f32,
    pub coil: Option<f32>,
}

impl Cable {
    fn new(name: String, diameter: f32, color: Vec3, jacket: Jacket, bend: f32, stiffness: f32) -> Self {
        Self { name, diameter, section: Section::Round, color, jacket, stripe: None, min_bend: bend * diameter, stiffness, coil: None }
    }

    pub fn wire(section: f32, color: Vec3) -> Self {
        let name = format!("Wire {} {section} mm²", if section <= 1.0 { "H05V-K" } else { "H07V-K" });
        Self::new(name, insulation_diameter(section), color, Jacket::Pvc, 3.0, if section >= 1.5 { 0.5 } else { 0.35 })
    }

    pub fn lead(diameter: f32, color: Vec3) -> Self {
        Self::new(format!("Lead UL1007, Ø{:.1} mm", diameter / MM), diameter, color, Jacket::Pvc, 3.0, 0.3)
    }

    pub fn earth(section: f32) -> Self {
        Self { stripe: Some(Stripe::EARTH), ..Self::wire(section, ral::YELLOW) }
    }

    pub fn multicore(cores: u32, section: f32, rng: &mut Rng) -> Self {
        let core = insulation_diameter(section) * 0.85;
        let bundle = core * super::path::bundle_radius(cores as usize, 0.5) * 2.0;
        let d = bundle + 2.0 * rng.range(&(0.7..1.2)) * MM;
        let (jacket, color) = match rng.below(8) {
            0..=3 => (Jacket::Pvc, Vec3::new(0.3, 0.31, 0.31) * rng.range(&(0.8..1.15))),
            4 | 5 => (Jacket::Pvc, ral::BLACK),
            6 => (Jacket::Pur, ral::ORANGE * 0.8),
            _ => (Jacket::Pur, Vec3::splat(0.02)),
        };
        let name = format!("Control cable {cores}G{section} {}, Ø{:.1} mm", if jacket == Jacket::Pur { "PUR" } else { "PVC" }, d / MM);
        Self::new(name, d, color, jacket, 5.0, 0.6)
    }

    pub fn cordset(rng: &mut Rng) -> Self {
        let m12 = rng.chance(0.65);
        let d = if m12 { rng.range(&(4.8..6.0)) } else { rng.range(&(3.8..4.6)) } * MM;
        let color = *rng.choose(&[ral::BLACK, ral::BLACK, ral::ORANGE * 0.8, Vec3::new(0.3, 0.31, 0.31), Vec3::new(0.75, 0.5, 0.02)]);
        Self::new(format!("{} sensor cable PUR, Ø{:.1} mm", if m12 { "M12" } else { "M8" }, d / MM), d, color, Jacket::Pur, 5.0, 0.35)
    }

    pub fn servo(rng: &mut Rng) -> Self {
        let d = rng.range(&(8.0..14.0)) * MM;
        let color = *rng.choose(&[ral::ORANGE * 0.8, ral::ORANGE * 0.8, Vec3::new(0.03, 0.22, 0.08), ral::BLACK]);
        Self::new(format!("Servo cable PUR, Ø{:.1} mm", d / MM), d, color, Jacket::Pur, 7.5, 0.7)
    }

    pub fn drag_chain(rng: &mut Rng) -> Self {
        let d = rng.range(&(5.0..12.0)) * MM;
        let color = *rng.choose(&[Vec3::new(0.3, 0.31, 0.31), ral::BLACK, ral::ORANGE * 0.8]);
        Self::new(format!("Drag-chain cable PUR, Ø{:.1} mm", d / MM), d, color, Jacket::Pur, 7.5, 0.55)
    }

    pub fn ribbon(ways: u32) -> Self {
        let mut c = Self::new(format!("Ribbon cable {ways}-way"), 0.9 * MM, Vec3::splat(0.45), Jacket::Pvc, 3.0, 0.3);
        c.section = Section::Ribbon { ways };
        c
    }

    pub fn patch(category: &str, diameter: f32, color: Vec3) -> Self {
        Self::new(format!("Patch cord {category}, Ø{:.1} mm", diameter / MM), diameter, color, Jacket::Pvc, 4.0, 0.3)
    }

    pub fn fiber(duplex: bool, diameter: f32, color: Vec3) -> Self {
        let d = if duplex { 2.0 * MM } else { diameter };
        let mut c = Self::new(
            format!("Fiber cord {}, Ø{:.1} mm", if duplex { "duplex" } else { "round" }, d / MM),
            d,
            color,
            Jacket::Pvc,
            10.0,
            0.25,
        );
        if duplex {
            c.section = Section::Twin { split: [0.0; 2] };
        }
        c.min_bend = c.min_bend.max(15.0 * MM);
        c
    }

    pub fn twinax(diameter: f32, color: Vec3) -> Self {
        let mut c = Self::new(format!("DAC cable, Ø{:.1} mm", diameter / MM), diameter, color, Jacket::Pvc, 6.0, 0.8);
        c.min_bend = c.min_bend.max(30.0 * MM);
        c
    }

    pub fn power_cord(diameter: f32, color: Vec3) -> Self {
        Self::new(format!("Power cord H05VV-F 3G, Ø{:.1} mm", diameter / MM), diameter, color, Jacket::Rubber, 4.0, 0.45)
    }

    pub fn coiled(diameter: f32, coil: f32, color: Vec3) -> Self {
        let mut c = Self::new(format!("Coiled cord PUR, Ø{:.1} mm", diameter / MM), diameter, color, Jacket::Pur, 3.0, 0.2);
        c.coil = Some(coil.max(3.0 * diameter));
        c
    }

    pub fn tube(od: f32, material: TubeMaterial, color: Vec3) -> Self {
        let mm = od / MM;
        let size = TUBE_SIZES.iter().min_by(|a, b| (a.0 - mm).abs().total_cmp(&(b.0 - mm).abs())).expect("tube sizes");
        let bore = if material == TubeMaterial::Pu { size.1 } else { size.2 } * MM;
        let jacket = if material == TubeMaterial::Pu { Jacket::Pur } else { Jacket::Nylon };
        let stiffness = match material {
            TubeMaterial::Pu => 0.35,
            TubeMaterial::Pe => 0.55,
            TubeMaterial::Pa => 0.7,
            TubeMaterial::Ptfe => 0.8,
        };
        let mut c =
            Self::new(format!("Tube {} {mm}×{:.1} mm", material.name(), bore / MM), od, color, jacket, material.min_bend(), stiffness);
        c.section = Section::Tube { bore };
        c
    }

    pub fn sample_tube(rng: &mut Rng) -> Self {
        let material = *rng.choose(&[TubeMaterial::Pu, TubeMaterial::Pu, TubeMaterial::Pu, TubeMaterial::Pa, TubeMaterial::Pe]);
        let od = *rng.choose(&[4.0, 6.0, 6.0, 8.0, 8.0, 10.0, 12.0]) * MM;
        Self::tube(od, material, material.color(rng))
    }

    pub fn hose(od: f32) -> Self {
        let mut c = Self::new(format!("Hydraulic hose, Ø{:.1} mm", od / MM), od, Vec3::splat(0.02), Jacket::Rubber, 5.0, 0.85);
        c.stripe = Some(Stripe { color: Vec3::new(0.8, 0.75, 0.6), share: 0.05, count: 1 });
        c
    }

    pub fn flat_braid(section: usize, tinned: bool) -> Self {
        let (w, t) = BRAID_SECTIONS[section.min(BRAID_SECTIONS.len() - 1)];
        let color = if tinned { Vec3::new(0.62, 0.62, 0.6) } else { Vec3::new(0.75, 0.38, 0.22) };
        let mut c = Self::new(
            format!("Flat braid {w}×{t} mm, {}", if tinned { "tinned" } else { "bare copper" }),
            t * MM,
            color,
            Jacket::Braid,
            2.0,
            0.2,
        );
        c.section = Section::Flat { width: w * MM };
        c
    }

    pub fn strap(width: f32, thickness: f32, color: Vec3) -> Self {
        let mut c = Self::new(format!("Strap {:.0}×{:.1} mm", width / MM, thickness / MM), thickness, color, Jacket::Nylon, 2.0, 0.4);
        c.section = Section::Flat { width };
        c.min_bend = 3.0 * MM;
        c
    }

    pub fn belt(name: impl Into<String>, section: Section, height: f32) -> Self {
        let mut c = Self::new(name.into(), height, Vec3::splat(0.025), Jacket::Rubber, 1.0, 0.9);
        c.section = section;
        c
    }

    pub fn timing_belt(profile: &str, pitch: f32, depth: f32, width: f32) -> Self {
        let name = format!("Timing belt {profile} {:.0} mm wide", width / MM);
        Self::belt(name, Section::Timing { width, pitch }, depth / 0.55)
    }

    pub fn v_belt(section: &VBeltSection) -> Self {
        Self::belt(format!("V-belt {}, wrapped", section.name), Section::V { width: section.top * MM }, section.height * MM)
    }

    pub fn poly_v_belt(name: &str, pitch: f32, depth: f32, ribs: u32) -> Self {
        Self::belt(format!("V-ribbed belt {ribs}{name}, EPDM"), Section::PolyV { ribs, pitch }, depth / 0.55)
    }

    pub fn belt_inset(&self) -> f32 {
        let h = self.diameter;
        match self.section {
            Section::Timing { .. } | Section::PolyV { .. } => 0.05 * h,
            Section::V { .. } => {
                V_BELTS.iter().find(|s| (s.height * MM - h).abs() < 1e-5).map_or(0.25 * h, |s| 0.5 * h - s.datum_depth * MM)
            }
            _ => 0.0,
        }
    }

    pub fn conduit(size: ConduitSize, rng: &mut Rng) -> Self {
        let (name, color) = match rng.below(10) {
            0..=5 => ("black", Vec3::splat(rng.range(&(0.015..0.03)))),
            6 => ("gray", Vec3::new(0.3, 0.31, 0.32)),
            7 => ("orange", Vec3::new(0.75, 0.25, 0.02)),
            8 => ("blue", Vec3::new(0.03, 0.12, 0.42)),
            _ => ("yellow", Vec3::new(0.75, 0.55, 0.02)),
        };
        let mut c =
            Self::new(format!("Conduit NW {} corrugated PA6 {name}", size.nominal), size.outer * MM, color, Jacket::Nylon, 1.2, 0.75);
        c.section = Section::Corrugated { bore: size.inner * MM, pitch: size.pitch * MM };
        c
    }

    pub fn is_fluid_line(&self) -> bool {
        matches!(self.section, Section::Tube { .. }) || self.name.starts_with("Hydraulic hose")
    }

    pub fn material(&self, part: &mut Part, rng: &mut Rng) -> Material {
        let color = (self.color * rng.range(&(0.92..1.06))).min(Vec3::ONE);
        let m = match self.jacket {
            Jacket::Pvc => Material::plastic(color, rng.range(&(0.35..0.6))).clearcoat(rng.range(&(0.0..0.3)), 0.2),
            Jacket::Pur => Material::plastic(color, rng.range(&(0.28..0.42))),
            Jacket::Rubber => finish::rubber(rng, color),
            Jacket::Nylon => Material::plastic(color, rng.range(&(0.2..0.35))),
            Jacket::Braid => {
                let id = part.texture(super::dress::braid_texture());
                let pitch = rng.range(&(2.0..3.0)) * MM;
                return Material::metal(color, rng.range(&(0.35..0.5))).tint(color).base_texture(id).uv_scale(Vec2::splat(1.0 / pitch));
            }
        };
        match self.stripe {
            Some(stripe) => {
                let id = part.texture(stripes(self.color, stripe));
                m.tint(Vec3::ONE).base_texture(id).uv_scale(Vec2::new(1.0 / (PI * self.diameter), 1.0))
            }
            None => m,
        }
    }

    pub fn laid(&self, path: &[Vec3], up: Vec3, rng: &mut Rng) -> Part {
        let mut part = Part::new("dressing", self.name.clone());
        self.add(&mut part, path, up, rng);
        part
    }

    pub fn add(&self, part: &mut Part, path: &[Vec3], up: Vec3, rng: &mut Rng) {
        if path.len() < 2 {
            return;
        }
        let m = self.material(part, rng);
        let slot = part.material(m);
        let r = 0.5 * self.diameter;
        let sides = (segments_for(r) / 2).clamp(8, 20);
        let twist = rng.range(&(-1.0..1.0)) * TAU * (1.0 - 0.6 * self.stiffness);
        if let Some(coil) = self.coil {
            part.add(
                slot,
                &sweep(&coiled(path, 0.5 * coil - r, self.diameter * rng.range(&(1.05..2.5))), &circle(r, sides), false, true, up),
            );
            return;
        }
        match self.section {
            Section::Round => part.add(slot, &sweep_twisted(path, &circle(r, sides), false, true, up, twist)),
            Section::Tube { bore } => part.add(slot, &hollow_sweep(path, r, 0.5 * bore, sides)),
            Section::Twin { split } => {
                let frames = path_frames(path, false, up);
                let total = length(path);
                let zipped = 0.48 * self.diameter;
                let ease = |d: f32| 1.0 - crate::mesh::ease(d / (40.0 * MM));
                let mut s = 0.0;
                let offsets: Vec<f32> = (0..path.len())
                    .map(|i| {
                        s += if i > 0 { path[i].distance(path[i - 1]) } else { 0.0 };
                        let open = |w: f32, d: f32| if w > 0.0 { (0.5 * w - zipped) * ease(d) } else { 0.0 };
                        zipped + open(split[0], s) + open(split[1], total - s)
                    })
                    .collect();
                for side in [-1.0f32, 1.0] {
                    let lane: Vec<Vec3> = path.iter().zip(&frames).zip(&offsets).map(|((p, (_, n)), o)| *p + *n * side * *o).collect();
                    part.add(slot, &sweep_twisted(&lane, &circle(r, sides), false, true, up, twist));
                }
            }
            Section::Flat { width } => part.add(slot, &belt_sweep(path, &rounded_rect(Vec2::new(width, self.diameter), 0.3 * r), up)),
            Section::Ribbon { ways } => {
                let width = ways as f32 * 1.27 * MM;
                part.add(slot, &sweep(path, &rounded_rect(Vec2::new(width, self.diameter), 0.45 * self.diameter), false, true, up));
                let red = part.material(Material::plastic(Vec3::new(0.55, 0.02, 0.02), 0.45));
                let frames = path_frames(path, false, up);
                let edge: Vec<Vec3> = path.iter().zip(&frames).map(|(p, (_, n))| *p + *n * (0.5 * width - 0.6 * MM)).collect();
                part.add(red, &sweep(&edge, &circle(0.5 * self.diameter + 0.02 * MM, 8), false, true, up));
            }
            Section::V { width } => {
                let h = self.diameter;
                let bottom = width - 2.0 * h * 20f32.to_radians().tan();
                let outline = [
                    Vec2::new(-0.5 * width, 0.5 * h),
                    Vec2::new(-0.5 * bottom, -0.5 * h),
                    Vec2::new(0.5 * bottom, -0.5 * h),
                    Vec2::new(0.5 * width, 0.5 * h),
                ];
                part.add(slot, &belt_sweep(path, &outline, up));
            }
            Section::PolyV { ribs, pitch } => {
                let h = self.diameter;
                let width = ribs as f32 * pitch;
                let back = 0.45 * h;
                let mut outline = vec![Vec2::new(-0.5 * width, 0.5 * h), Vec2::new(-0.5 * width, 0.5 * h - back)];
                for k in 0..ribs {
                    let x = -0.5 * width + (k as f32 + 0.5) * pitch;
                    outline.extend([Vec2::new(x - 0.15 * pitch, -0.5 * h), Vec2::new(x + 0.15 * pitch, -0.5 * h)]);
                    if k + 1 < ribs {
                        outline.push(Vec2::new(x + 0.5 * pitch, 0.5 * h - back));
                    }
                }
                outline.extend([Vec2::new(0.5 * width, 0.5 * h - back), Vec2::new(0.5 * width, 0.5 * h)]);
                outline.reverse();
                part.add(slot, &belt_sweep(path, &outline, up));
            }
            Section::Corrugated { bore, pitch } => part.add(slot, &corrugated(path, r, 0.5 * bore, pitch, sides.max(16))),
            Section::Timing { width, pitch } => {
                let h = self.diameter;
                let back = 0.45 * h;
                let outline = rounded_rect(Vec2::new(width, back), 0.1 * MM)
                    .into_iter()
                    .map(|p| p + Vec2::Y * (0.5 * h - 0.5 * back))
                    .collect::<Vec<_>>();
                part.add(slot, &belt_sweep(path, &outline, up));
                let frames = path_frames(path, path.first() == path.last(), up);
                let total = length(path);
                let teeth = (total / pitch).floor() as usize;
                let mut s = 0.0;
                let mut k = 0;
                for (i, w) in path.windows(2).enumerate() {
                    let l = w[0].distance(w[1]);
                    while k < teeth && (k as f32 + 0.5) * pitch <= s + l {
                        let at = w[0].lerp(w[1], ((k as f32 + 0.5) * pitch - s) / l.max(1e-9));
                        let (t, n) = frames[i];
                        let b = t.cross(n);
                        let tooth = cuboid(
                            Vec3::new(-0.5 * width, -0.5 * h, -0.2 * pitch),
                            Vec3::new(0.5 * width, 0.5 * h - back + 0.05 * MM, 0.2 * pitch),
                        );
                        let frame = glam::Affine3A::from_mat3_translation(glam::Mat3::from_cols(n, b, t), at);
                        part.add(slot, &tooth.transformed(frame));
                        k += 1;
                    }
                    s += l;
                }
            }
        }
    }
}

fn belt_sweep(path: &[Vec3], outline: &[Vec2], up: Vec3) -> crate::mesh::Shape {
    let closed = path.len() > 2 && path[0].distance(path[path.len() - 1]) < 1e-6;
    let path = if closed { &path[..path.len() - 1] } else { path };
    sweep(path, outline, closed, !closed, up)
}

fn corrugated(path: &[Vec3], outer: f32, inner: f32, pitch: f32, segments: u32) -> crate::mesh::Shape {
    let path = super::layout::resample(path, pitch / 6.0);
    let wall = 0.5 * (outer - inner);
    let (mean, amp) = (outer - 0.5 * wall, 0.5 * wall);
    let mut s0 = 0.0;
    let wave = |i: usize| {
        s0 += if i > 0 { path[i].distance(path[i - 1]) } else { 0.0 };
        mean + amp * (TAU * s0 / pitch).cos().clamp(-0.85, 0.85) / 0.85
    };
    crate::mesh::hollow_sweep_with(&path, wave, inner, segments)
}

fn coiled(path: &[Vec3], radius: f32, pitch: f32) -> Vec<Vec3> {
    let total = length(path);
    let frames = path_frames(path, false, Vec3::Y);
    let step = (pitch / 16.0).max(0.2 * MM);
    let steps = (total / step).ceil() as usize;
    let mut out = Vec::with_capacity(steps + 1);
    let mut walk = PathWalk::new(path);
    for k in 0..=steps {
        let s = total * k as f32 / steps as f32;
        let (i, p) = walk.to(s);
        let (t, n) = frames[i];
        let b = t.cross(n);
        let ease = (s / (2.0 * pitch)).min((total - s) / (2.0 * pitch)).clamp(0.0, 1.0);
        let a = TAU * s / pitch;
        out.push(p + (n * a.cos() + b * a.sin()) * radius * ease);
    }
    out
}

pub fn belt_loop(pulleys: &[(Vec2, f32)], frame: glam::Affine3A) -> Vec<Vec3> {
    let n = pulleys.len();
    let mut points: Vec<Vec2> = Vec::new();
    let tangent = |a: (Vec2, f32), b: (Vec2, f32)| -> (Vec2, Vec2) {
        let d = b.0 - a.0;
        let len = d.length().max(1e-9);
        let u = d / len;
        let cos = ((a.1 - b.1) / len).clamp(-1.0, 1.0);
        let sin = (1.0 - cos * cos).sqrt();
        let normal = Vec2::new(u.x * cos + u.y * sin, -u.x * sin + u.y * cos);
        (a.0 + normal * a.1, b.0 + normal * b.1)
    };
    let tangents: Vec<(Vec2, Vec2)> = (0..n).map(|i| tangent(pulleys[i], pulleys[(i + 1) % n])).collect();
    for i in 0..n {
        let (c, r) = pulleys[i];
        let from = tangents[(i + n - 1) % n].1 - c;
        let to = tangents[i].0 - c;
        let (a0, mut a1) = (from.y.atan2(from.x), to.y.atan2(to.x));
        while a1 < a0 {
            a1 += TAU;
        }
        let steps = (((a1 - a0) / 5f32.to_radians()).ceil() as usize).max(1);
        for k in 0..=steps {
            let a = a0 + (a1 - a0) * k as f32 / steps as f32;
            points.push(c + Vec2::from_angle(a) * r);
        }
    }
    if let Some(&first) = points.first() {
        points.push(first);
    }
    points.dedup_by(|a, b| a.distance(*b) < 1e-7);
    points.into_iter().map(|p| frame.transform_point3(p.extend(0.0))).collect()
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stripe {
    pub color: Vec3,
    pub share: f32,
    pub count: u32,
}

impl Stripe {
    pub const EARTH: Stripe = Stripe { color: ral::GREEN, share: 0.33, count: 2 };
}

fn stripes(base: Vec3, stripe: Stripe) -> Arc<Texture> {
    static CACHE: OnceLock<Mutex<HashMap<[u32; 8], Arc<Texture>>>> = OnceLock::new();
    let c = stripe.color;
    let key = [base.x, base.y, base.z, c.x, c.y, c.z, stripe.share, stripe.count as f32].map(f32::to_bits);
    let mut cache = CACHE.get_or_init(Default::default).lock().expect("stripe cache");
    cache
        .entry(key)
        .or_insert_with(|| {
            let (b, s) = (linear_to_srgb8(base), linear_to_srgb8(c));
            let w = 64;
            let data = (0..w * 2)
                .flat_map(|i| {
                    let u = (i % w) as f32 / w as f32;
                    let c = if (u * stripe.count as f32).fract() < stripe.share { s } else { b };
                    [c[0], c[1], c[2], 255]
                })
                .collect();
            Arc::new(Texture::from_rgba8(w, 2, data).expect("stripe texture"))
        })
        .clone()
}

pub fn earth_stripes() -> Arc<Texture> {
    stripes(ral::YELLOW, Stripe::EARTH)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cabling::path::rounded;

    #[test]
    fn every_kind_lays_along_a_path() {
        let path = rounded(&[Vec3::ZERO, Vec3::new(0.3, 0.0, 0.0), Vec3::new(0.3, 0.2, 0.1)], 0.05);
        let mut rng = Rng::new(5);
        let kinds = [
            Cable::wire(1.5, WIRE_COLORS[1].1),
            Cable::earth(2.5),
            Cable::lead(1.3 * MM, WIRE_COLORS[2].1),
            Cable::multicore(5, 1.5, &mut rng),
            Cable::cordset(&mut rng),
            Cable::servo(&mut rng),
            Cable::drag_chain(&mut rng),
            Cable::ribbon(16),
            Cable::patch("Cat6", 6.0 * MM, Vec3::new(0.02, 0.12, 0.5)),
            Cable::fiber(true, 2.0 * MM, Vec3::new(0.85, 0.6, 0.02)),
            Cable::fiber(false, 3.0 * MM, Vec3::new(0.02, 0.5, 0.55)),
            Cable::twinax(5.0 * MM, Vec3::splat(0.02)),
            Cable::power_cord(7.0 * MM, Vec3::splat(0.02)),
            Cable::coiled(4.0 * MM, 20.0 * MM, Vec3::splat(0.02)),
            Cable::sample_tube(&mut rng),
            Cable::hose(19.0 * MM),
            Cable::strap(12.0 * MM, 0.6 * MM, Vec3::new(0.8, 0.1, 0.02)),
            Cable::flat_braid(2, true),
            Cable::belt("V-ribbed belt 6PK", Section::PolyV { ribs: 6, pitch: 3.56 * MM }, 4.0 * MM),
            Cable::conduit(ConduitSize::nw(17), &mut rng),
            Cable::v_belt(&V_BELTS[1]),
            Cable::timing_belt("2GT", 2.0 * MM, 0.75 * MM, 6.0 * MM),
            Cable::belt("Timing belt 2GT 6 mm", Section::Timing { width: 6.0 * MM, pitch: 2.0 * MM }, 1.4 * MM),
        ];
        for cable in &kinds {
            let mut part = Part::new("dressing", cable.name.clone());
            cable.add(&mut part, &path, Vec3::Y, &mut rng);
            let b = part.bounds();
            assert!(part.triangle_count() > 0 && b.min.x < 1e-4 && b.max.x > 0.29, "{}: {b:?}", cable.name);
            assert!(cable.min_bend >= cable.diameter, "{}", cable.name);
        }
        let mut part = Part::new("dressing", "earth");
        Cable::earth(2.5).add(&mut part, &path, Vec3::Y, &mut rng);
        assert_eq!(part.textures.len(), 1);
    }

    #[test]
    fn belts_wrap_their_pulleys_closed() {
        let pulleys = [(Vec2::ZERO, 0.03), (Vec2::new(0.25, 0.0), 0.06)];
        let loop_ = belt_loop(&pulleys, glam::Affine3A::IDENTITY);
        assert_eq!(loop_.first(), loop_.last());
        for p in &loop_ {
            for (c, r) in pulleys {
                assert!(p.truncate().distance(c) > r - 1e-4, "{p} inside the pulley at {c}");
            }
        }
        let d: f32 = 0.25;
        let expected = 2.0 * (d * d - 0.03f32.powi(2)).sqrt() + PI * (0.03 + 0.06) + 2.0 * 0.03 * (0.03 / d).asin();
        assert!((length(&loop_) - expected).abs() < 0.01, "{} vs {expected}", length(&loop_));
    }
}
