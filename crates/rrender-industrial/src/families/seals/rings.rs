use std::f32::consts::TAU;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::{Elastomer, MM, Ptfe, revolved_hulls, snap, split_ring};
use crate::families::screws::Coating;
use crate::families::springs::coil;
use crate::finish::{self, Grain};
use crate::mesh::{Corner, revolve_closed, rounded, segments_for, torus, tube};
use crate::metric::decimal;
use crate::{Part, hull};

const SECTIONS: &[f32] = &[1.0, 1.5, 1.78, 2.0, 2.5, 2.62, 3.0, 3.53, 4.0, 5.0, 5.33, 6.0, 6.99, 8.0];

fn flip_at(y: f32) -> Symmetry {
    Symmetry::revolution_flip(Vec3::Y, Vec3::X).transformed(Affine3A::from_translation(Vec3::new(0.0, y, 0.0)))
}

fn ring_pieces(inner: f32) -> u32 {
    if inner > 0.04 {
        16
    } else if inner > 0.015 {
        12
    } else {
        8
    }
}

pub(super) fn o_ring(rng: &mut Rng) -> Part {
    ORing::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct ORing {
    pub inner: f32,
    pub section: f32,
    pub quad: bool,
    pub elastomer: Elastomer,
}

impl ORing {
    pub fn sample(rng: &mut Rng) -> Self {
        let d2 = *rng.choose(SECTIONS);
        let inch = [1.78, 2.62, 3.53, 5.33, 6.99].contains(&d2);
        let lo = (3.0 * d2).max(4.0);
        let hi = (45.0 * d2).min(200.0);
        let mut d1 = rng.log_range(&(lo..hi));
        d1 = if inch { snap(d1 / 25.4, 1.0 / 32.0) * 25.4 } else { snap(d1, 0.5) };
        let quad = rng.chance(0.15) && d2 >= 1.78;
        Self { inner: d1, section: d2, quad, elastomer: Elastomer::sample(rng) }
    }

    pub fn with_inner(inner: f32, section: f32, rng: &mut Rng) -> Option<Self> {
        (SECTIONS.contains(&section) && inner >= 1.0).then(|| Self { inner, section, quad: false, elastomer: Elastomer::sample(rng) })
    }

    pub fn for_groove(groove: f32, section: f32, rng: &mut Rng) -> Option<Self> {
        Self::with_inner(snap(groove / 1.03, 0.5), section, rng)
    }

    pub fn inner_diameter(&self) -> f32 {
        self.inner * MM
    }

    pub fn outer_diameter(&self) -> f32 {
        (self.inner + 2.0 * self.section) * MM
    }

    pub fn gland_depth(&self) -> f32 {
        0.8 * self.section * MM
    }

    pub fn gland_width(&self) -> f32 {
        1.35 * self.section * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (d1, d2, quad) = (self.inner, self.section, self.quad);
        let (compound, material) = (self.elastomer.name(), self.elastomer.material(rng));
        let what = if quad { "X-ring (quad ring)" } else { "O-ring" };
        let standard = if quad { "" } else { " ISO 3601-1" };
        let mut part = Part::new("o_ring", format!("{what} {}×{}{standard}, {compound}", decimal(d1, 2), decimal(d2, 2)));
        let rubber = part.material(material);

        let (s, r1) = (d2 * MM * rng.range(&(0.985..1.015)), 0.5 * d1 * MM);
        let major = r1 + 0.5 * s;
        let segments = (segments_for(major) + 32).min(192);
        if quad {
            let sides = 64;
            let section: Vec<Vec2> = (0..sides)
                .map(|k| {
                    let a = TAU * k as f32 / sides as f32;
                    let (c, sn) = (a.cos(), a.sin());
                    let square = (c.abs().powf(3.5) + sn.abs().powf(3.5)).powf(-1.0 / 3.5);
                    let groove = 1.0 - 0.13 * (0.5 + 0.5 * (4.0 * a).cos()).powi(6);
                    Vec2::new(major, 0.0) + Vec2::new(c, sn) * 0.5 * s * square * groove
                })
                .collect();
            part.add(rubber, &revolve_closed(&section, segments));
        } else {
            part.add(rubber, &torus(major, 0.5 * s, segments, 28));
        }
        part.hulls(hull::ring(r1, r1 + s, -0.5 * s, 0.5 * s, ring_pieces(r1)));
        part.symmetry(flip_at(0.0));
        part
    }
}

pub(super) fn backup_ring(rng: &mut Rng) -> Part {
    BackupRing::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BackupStyle {
    Solid,
    ScarfCut,
    Spiral,
    Contoured,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BackupMaterial {
    Ptfe(Ptfe),
    Pa,
    Nbr90,
    Pu95Blue,
    Pu95Brown,
}

#[derive(Clone, Debug)]
pub struct BackupRing {
    pub inner: f32,
    pub o_ring: f32,
    pub width: f32,
    pub thickness: f32,
    pub style: BackupStyle,
    pub material: BackupMaterial,
}

impl BackupRing {
    pub fn sample(rng: &mut Rng) -> Self {
        let d2: f32 = *rng.choose(&[1.78, 2.62, 3.0, 3.53, 4.0, 5.33, 6.99]);
        let d1 = snap(rng.log_range(&((4.0 * d2).max(8.0f32)..(40.0 * d2).min(180.0))), 1.0);
        let style = match rng.below(10) {
            0..=2 => BackupStyle::Solid,
            3..=5 => BackupStyle::ScarfCut,
            6..=7 => BackupStyle::Spiral,
            _ => BackupStyle::Contoured,
        };
        Self::with(d1, d2, style, rng)
    }

    pub fn for_o_ring(o_ring: &ORing, style: BackupStyle, rng: &mut Rng) -> Self {
        Self::with(o_ring.inner, o_ring.section, style, rng)
    }

    fn with(inner: f32, o_ring: f32, style: BackupStyle, rng: &mut Rng) -> Self {
        let material = if style == BackupStyle::Contoured {
            if rng.chance(0.6) {
                BackupMaterial::Nbr90
            } else if rng.chance(0.5) {
                BackupMaterial::Pu95Blue
            } else {
                BackupMaterial::Pu95Brown
            }
        } else if rng.chance(0.15) {
            BackupMaterial::Pa
        } else {
            let filled = rng.chance(0.25);
            BackupMaterial::Ptfe(Ptfe::sample(rng, filled))
        };
        let width = o_ring * rng.range(&(0.82..0.95));
        let thickness = if o_ring < 2.0 {
            1.0
        } else if o_ring < 4.5 {
            1.4
        } else {
            1.8
        } * rng.range(&(0.95..1.05));
        Self { inner, o_ring, width, thickness, style, material }
    }

    pub fn height(&self) -> f32 {
        let t = self.thickness * MM;
        if self.style == BackupStyle::Spiral { t + 2.0 * 1.01 * t } else { t }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (d1, d2) = (self.inner, self.o_ring);
        let style_name = match self.style {
            BackupStyle::Solid => "solid",
            BackupStyle::ScarfCut => "scarf-cut",
            BackupStyle::Spiral => "spiral",
            BackupStyle::Contoured => "contoured",
        };
        let (material_name, material) = match self.material {
            BackupMaterial::Nbr90 => ("NBR 90", finish::rubber(rng, Vec3::splat(0.022)).roughness(0.45)),
            BackupMaterial::Pu95Blue => ("PU 95", Material::plastic(Vec3::new(0.05, 0.12, 0.4), 0.42)),
            BackupMaterial::Pu95Brown => ("PU 95", Material::plastic(Vec3::new(0.42, 0.24, 0.07), 0.42)),
            BackupMaterial::Pa => ("PA", Material::plastic(Vec3::new(0.75, 0.7, 0.58), rng.range(&(0.35..0.5)))),
            BackupMaterial::Ptfe(p) => (p.name(), p.material(rng)),
        };
        let mut part = Part::new(
            "backup_ring",
            format!("Back-up ring {style_name} for O-ring {}×{}, {material_name}", decimal(d1, 2), decimal(d2, 2)),
        );
        let slot = part.material(material);

        let r1 = 0.5 * d1 * MM;
        let w = self.width * MM;
        let t = self.thickness * MM;
        let edge = Corner::Chamfer(0.08 * t);
        let rect = rounded(&[Vec2::new(r1, 0.0), Vec2::new(r1 + w, 0.0), Vec2::new(r1 + w, t), Vec2::new(r1, t)], &[edge; 4], true);
        let segments = segments_for(r1 + w) + 32;
        let mut height = t;
        match style_name {
            "solid" => {
                part.add(slot, &revolve_closed(&rect, segments));
                part.symmetry(flip_at(0.5 * t));
            }
            "scarf-cut" => {
                let gap = 0.15 * MM / r1;
                part.add(slot, &split_ring(&rect, gap, rng.range(&(1.0..2.2)), 0.5 * t, segments));
                part.symmetry(Symmetry::cyclic(Vec3::X, 2).transformed(Affine3A::from_translation(Vec3::new(0.0, 0.5 * t, 0.0))));
            }
            "spiral" => {
                let section: Vec<Vec2> = rect.iter().map(|p| *p - Vec2::new(r1 + 0.5 * w, 0.5 * t)).collect();
                let turns = 2.0;
                let n = (segments as f32 * turns) as usize;
                let pitch = t * 1.01;
                let path: Vec<(f32, f32, f32)> = (0..=n)
                    .map(|k| (TAU * turns * k as f32 / n as f32, r1 + 0.5 * w, 0.5 * t + pitch * turns * k as f32 / n as f32))
                    .collect();
                part.add(slot, &coil(&section, &path));
                height = t + pitch * turns;
                part.symmetry(Symmetry::cyclic(Vec3::X, 2).transformed(Affine3A::from_translation(Vec3::new(0.0, 0.5 * height, 0.0))));
            }
            _ => {
                let ro = 0.5 * d2 * MM;
                let mid = r1 + 0.5 * w;
                let half = (ro * ro - (ro - 0.4 * t).powi(2)).sqrt().min(0.47 * w);
                let rise = (ro * ro - half * half).sqrt();
                let center = Vec2::new(mid, t + rise);
                let (a0, a1) = (Vec2::new(half, -rise).to_angle(), Vec2::new(-half, -rise).to_angle());
                let mut section = vec![Vec2::new(r1, 0.0), Vec2::new(r1 + w, 0.0), Vec2::new(r1 + w, t)];
                section.extend(crate::mesh::arc(center, ro, a0, a1, 16));
                section.push(Vec2::new(r1, t));
                let corners: Vec<Corner> = (0..section.len()).map(|i| if i < 2 { edge } else { Corner::Sharp }).collect();
                part.add(slot, &revolve_closed(&rounded(&section, &corners, true), segments));
                part.symmetry(Symmetry::revolution(Vec3::Y));
            }
        }
        part.hulls(hull::ring(r1, r1 + w, 0.0, height, ring_pieces(r1)));
        part
    }
}

pub(super) fn wear_ring(rng: &mut Rng) -> Part {
    WearRing::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WearMaterial {
    FabricResin,
    Ptfe(Ptfe),
    PomBlack,
    PomNatural,
}

#[derive(Clone, Debug)]
pub struct WearRing {
    pub inner: f32,
    pub thickness: f32,
    pub width: f32,
    pub material: WearMaterial,
    pub angled: bool,
}

impl WearRing {
    pub fn sample(rng: &mut Rng) -> Self {
        let inner = snap(rng.log_range(&(16.0..220.0)), 1.0);
        let thickness = *rng.choose(&[1.5, 2.0, 2.5, 2.5, 3.0, 4.0]);
        let width = *rng.choose(&[4.0, 5.6, 9.7, 9.7, 15.0, 20.0, 25.0]);
        let material = match rng.below(10) {
            0..=3 => WearMaterial::FabricResin,
            4..=6 => WearMaterial::Ptfe(Ptfe::sample(rng, true)),
            7 | 8 => WearMaterial::PomBlack,
            _ => WearMaterial::PomNatural,
        };
        Self { inner, thickness, width, material, angled: rng.chance(0.6) }
    }

    pub fn outer_diameter(&self) -> f32 {
        (self.inner + 2.0 * self.thickness) * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (d, thickness, width, angled) = (self.inner, self.thickness, self.width, self.angled);
        let (material_name, material) = match self.material {
            WearMaterial::FabricResin => {
                let tone = *rng.choose(&[Vec3::new(0.42, 0.22, 0.08), Vec3::new(0.55, 0.38, 0.2), Vec3::new(0.3, 0.12, 0.05)]);
                ("fabric resin", Material::plastic(tone * rng.range(&(0.85..1.1)), rng.range(&(0.45..0.65))))
            }
            WearMaterial::Ptfe(p) => (p.name(), p.material(rng)),
            WearMaterial::PomBlack => ("POM", Material::plastic(Vec3::splat(rng.range(&(0.015..0.03))), rng.range(&(0.3..0.45)))),
            WearMaterial::PomNatural => ("POM", Material::plastic(Vec3::new(0.82, 0.81, 0.77), rng.range(&(0.3..0.45)))),
        };
        let cut = if angled { "45° cut" } else { "straight cut" };
        let mut part = Part::new(
            "wear_ring",
            format!("Guide ring {}×{}×{}, {cut}, {material_name}", decimal(d, 2), decimal(width, 2), decimal(thickness, 2)),
        );
        let slot = part.material(material);

        let (r1, t, w) = (0.5 * d * MM, thickness * MM, width * MM);
        let c = Corner::Chamfer(rng.range(&(0.15..0.3)) * t);
        let rect = rounded(&[Vec2::new(r1, 0.0), Vec2::new(r1 + t, 0.0), Vec2::new(r1 + t, w), Vec2::new(r1, w)], &[c; 4], true);
        let gap = rng.range(&(1.0..4.0)) * MM / r1;
        let slope = if angled { 1.0 } else { 0.0 };
        part.add(slot, &split_ring(&rect, gap, slope, 0.5 * w, segments_for(r1) + 32));
        part.hulls(revolved_hulls(&rect, ring_pieces(r1)));
        part.symmetry(Symmetry::cyclic(Vec3::X, 2).transformed(Affine3A::from_translation(Vec3::new(0.0, 0.5 * w, 0.0))));
        part
    }
}

const DIN7603_A: &[(f32, f32, f32)] = &[
    (5.0, 9.0, 1.0),
    (6.0, 10.0, 1.0),
    (8.0, 12.0, 1.0),
    (10.0, 14.0, 1.0),
    (10.0, 16.0, 1.0),
    (12.0, 16.0, 1.5),
    (12.0, 18.0, 1.5),
    (14.0, 18.0, 1.5),
    (14.0, 20.0, 1.5),
    (16.0, 20.0, 1.5),
    (16.0, 22.0, 1.5),
    (18.0, 22.0, 1.5),
    (18.0, 24.0, 1.5),
    (20.0, 24.0, 1.5),
    (20.0, 26.0, 1.5),
    (22.0, 27.0, 1.5),
    (24.0, 29.0, 2.0),
    (26.0, 31.0, 2.0),
    (27.0, 32.0, 2.0),
    (30.0, 36.0, 2.0),
    (33.0, 39.0, 2.0),
    (36.0, 42.0, 2.0),
    (42.0, 49.0, 2.0),
    (48.0, 55.0, 2.0),
];

const DIN7603_C: &[(f32, f32, f32)] = &[
    (8.0, 14.0, 2.0),
    (10.0, 16.0, 2.0),
    (12.0, 18.0, 2.0),
    (14.0, 20.0, 2.0),
    (16.0, 22.0, 2.0),
    (18.0, 24.0, 2.0),
    (20.0, 26.0, 2.0),
    (22.0, 29.0, 2.0),
    (24.0, 32.0, 2.0),
    (26.0, 32.0, 2.0),
    (27.0, 32.0, 2.0),
    (30.0, 36.0, 2.0),
    (33.0, 39.0, 2.0),
];

pub(super) fn sealing_ring(rng: &mut Rng) -> Part {
    SealingRing::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SealingMaterial {
    Copper,
    Aluminium,
    Fibre,
}

#[derive(Clone, Debug)]
pub struct SealingRing {
    pub filled: bool,
    pub inner: f32,
    pub outer: f32,
    pub thickness: f32,
    pub material: SealingMaterial,
}

impl SealingRing {
    pub fn sample(rng: &mut Rng) -> Self {
        let filled = rng.chance(0.35);
        let &row = rng.choose(if filled { DIN7603_C } else { DIN7603_A });
        Self::with(filled, row, rng)
    }

    pub fn for_thread(d: f32, filled: bool, rng: &mut Rng) -> Option<Self> {
        let &row = (if filled { DIN7603_C } else { DIN7603_A }).iter().find(|r| r.0 == d)?;
        Some(Self::with(filled, row, rng))
    }

    fn with(filled: bool, (inner, outer, thickness): (f32, f32, f32), rng: &mut Rng) -> Self {
        let material = if filled {
            SealingMaterial::Copper
        } else {
            match rng.below(10) {
                0..=5 => SealingMaterial::Copper,
                6..=7 => SealingMaterial::Aluminium,
                _ => SealingMaterial::Fibre,
            }
        };
        Self { filled, inner, outer, thickness, material }
    }

    pub fn diameters(&self) -> (f32, f32) {
        (self.inner * MM, self.outer * MM)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (filled, d1, d2, s) = (self.filled, self.inner, self.outer, self.thickness);
        let (material_name, material) = match self.material {
            SealingMaterial::Copper => ("Cu", finish::copper(rng)),
            SealingMaterial::Aluminium => ("Al", finish::blasted_aluminium(rng)),
            SealingMaterial::Fibre => {
                ("vulcanized fibre", Material::plastic(*rng.choose(&[Vec3::new(0.28, 0.04, 0.03), Vec3::new(0.2, 0.2, 0.2)]), 0.5))
            }
        };
        let form = if filled { "C" } else { "A" };
        let mut part =
            Part::new("sealing_ring", format!("DIN 7603 {form} {}×{}×{} {material_name}", decimal(d1, 2), decimal(d2, 2), decimal(s, 2)));
        let slot = part.material(material);

        let (ri, ro, h) = (0.5 * d1 * MM, 0.5 * d2 * MM, s * MM * rng.range(&(0.97..1.03)));
        let segments = segments_for(ro) + 16;
        if filled {
            let lap = 0.18 * h;
            let pts = [
                Vec2::new(ri + lap, 0.0),
                Vec2::new(ro, 0.0),
                Vec2::new(ro, h),
                Vec2::new(ri, h),
                Vec2::new(ri, 0.5 * h),
                Vec2::new(ri + lap, 0.45 * h),
            ];
            let corners = [
                Corner::Fillet(0.25 * h),
                Corner::Fillet(0.48 * h),
                Corner::Fillet(0.48 * h),
                Corner::Fillet(0.2 * h),
                Corner::Fillet(0.06 * h),
                Corner::Fillet(0.06 * h),
            ];
            part.add(slot, &revolve_closed(&rounded(&pts, &corners, true), segments));
            part.symmetry(Symmetry::revolution(Vec3::Y));
        } else {
            part.add(slot, &tube(ri, ro, 0.0, h, 0.08 * h, segments));
            part.symmetry(flip_at(0.5 * h));
        }
        part.hulls(hull::ring(ri, ro, 0.0, h, 8));
        part
    }
}

const BONDED: [(&str, f32, f32, f32); 16] = [
    ("M8", 8.7, 14.0, 1.0),
    ("M10", 10.7, 16.0, 2.0),
    ("M12", 12.7, 18.0, 2.0),
    ("M14", 14.7, 20.5, 1.5),
    ("M16", 16.7, 22.0, 1.5),
    ("M18", 18.7, 26.0, 2.0),
    ("M20", 20.7, 28.0, 2.0),
    ("M22", 22.7, 30.0, 2.0),
    ("M27", 27.7, 35.0, 2.0),
    ("G1/8", 10.4, 15.9, 2.0),
    ("G1/4", 13.7, 20.6, 2.0),
    ("G3/8", 17.3, 23.8, 2.0),
    ("G1/2", 21.5, 28.6, 2.0),
    ("G3/4", 27.4, 35.7, 2.0),
    ("G1", 34.1, 43.0, 2.5),
    ("G1/4", 13.7, 20.6, 2.0),
];

#[derive(Clone, Debug)]
pub struct BondedSeal {
    pub port: &'static str,
    pub centering: bool,
    pub coating: Coating,
}

impl BondedSeal {
    pub fn sample(rng: &mut Rng) -> Self {
        let port = BONDED[rng.below(BONDED.len())].0;
        let centering = rng.chance(0.3);
        let coating = match rng.below(10) {
            0..=4 => Coating::Zinc,
            5..=7 => Coating::YellowZinc,
            _ => Coating::Stainless,
        };
        Self { port, centering, coating }
    }

    fn dims(&self) -> (&'static str, f32, f32, f32) {
        *BONDED.iter().find(|r| r.0 == self.port).unwrap_or_else(|| panic!("no bonded seal for port {}", self.port))
    }

    pub fn thickness(&self) -> f32 {
        self.dims().3 * MM
    }

    pub fn diameters(&self) -> (f32, f32) {
        let (_, d1, d2, _) = self.dims();
        (d1 * MM, d2 * MM)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        bonded(self, rng)
    }
}

pub(super) fn bonded_seal(rng: &mut Rng) -> Part {
    BondedSeal::sample(rng).build(rng)
}

fn bonded(spec: &BondedSeal, rng: &mut Rng) -> Part {
    let &BondedSeal { centering, coating, .. } = spec;
    let (name, d1, d2, t_mm) = spec.dims();
    let steel_name = coating.name();
    let steel_material = coating.material(rng, Grain::U);
    let (rubber_name, color) = match rng.below(8) {
        0..=5 => ("NBR", Vec3::splat(rng.range(&(0.018..0.03)))),
        6 => ("FKM", Vec3::new(0.12, 0.05, 0.025)),
        _ => ("FKM", Vec3::new(0.03, 0.09, 0.04)),
    };
    let rubber = finish::rubber(rng, color);
    let kind = if centering { "self-centering" } else { "standard" };
    let mut part = Part::new("bonded_seal", format!("Bonded seal {name} {d1}×{d2}×{t_mm}, {kind}, {steel_name}, {rubber_name}"));
    let steel = part.material(steel_material);
    let lip_slot = part.material(rubber);

    let (inner, outer, t) = (0.5 * d1 * MM, 0.5 * d2 * MM, t_mm * MM);
    let width = (outer - inner) * rng.range(&(0.3..0.38));
    let bore = inner + width;
    let segments = segments_for(outer);
    let e = Corner::Chamfer(0.08 * t);
    let pts = [Vec2::new(bore, 0.0), Vec2::new(outer, 0.0), Vec2::new(outer, t), Vec2::new(bore, t)];
    part.add(steel, &revolve_closed(&rounded(&pts, &[e; 4], true), segments));
    let bulge = rng.range(&(0.12..0.22)) * MM * t_mm.sqrt();
    let (mid, low) = (0.5 * t, 0.4 * t);
    let bond = bore + 0.05 * MM;
    let mut section = vec![
        (Vec2::new(inner, mid - low), Corner::Fillet(0.3 * low)),
        (Vec2::new(bond, -bulge), Corner::Sharp),
        (Vec2::new(bond, t + bulge), Corner::Sharp),
        (Vec2::new(inner, mid + low), Corner::Fillet(0.3 * low)),
    ];
    if centering {
        let (skin, reach) = (0.35 * MM, rng.range(&(0.6..1.0)) * MM);
        section.extend([
            (Vec2::new(inner, mid + 0.5 * skin), Corner::Fillet(0.3 * skin)),
            (Vec2::new(inner - reach, mid + 0.5 * skin), Corner::Fillet(0.4 * skin)),
            (Vec2::new(inner - reach, mid - 0.5 * skin), Corner::Fillet(0.4 * skin)),
            (Vec2::new(inner, mid - 0.5 * skin), Corner::Fillet(0.3 * skin)),
        ]);
    }
    let (points, corners): (Vec<Vec2>, Vec<Corner>) = section.into_iter().unzip();
    part.add(lip_slot, &revolve_closed(&rounded(&points, &corners, true), segments));
    let hole = if centering { inner - 1.0 * MM } else { inner };
    part.hulls(hull::ring(hole, outer, -bulge, t + bulge, 8));
    part.symmetry(flip_at(0.5 * t));
    part
}
