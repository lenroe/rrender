use std::f32::consts::TAU;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;
use rrender_model::Symmetry;
use rrender_model::{FinishLayer, Mask, Material};

use super::{Elastomer, MM, revolved_hulls, snap, thin_out};
use crate::Part;
use crate::finish;
use crate::hull::{self, Hull};
use crate::mesh::{Corner, circle, circle_at, convex_hull, plate, revolve, revolve_closed, rounded, rounded_rect, segments_for, tube};
use crate::metric::decimal;

const FLANGES: &[(u32, f32, f32, f32, f32, u32, f32)] = &[
    (15, 22.0, 51.0, 95.0, 65.0, 4, 14.0),
    (20, 27.0, 61.0, 105.0, 75.0, 4, 14.0),
    (25, 34.0, 71.0, 115.0, 85.0, 4, 14.0),
    (32, 43.0, 82.0, 140.0, 100.0, 4, 18.0),
    (40, 49.0, 92.0, 150.0, 110.0, 4, 18.0),
    (50, 61.0, 107.0, 165.0, 125.0, 4, 18.0),
    (65, 77.0, 127.0, 185.0, 145.0, 8, 18.0),
    (80, 89.0, 142.0, 200.0, 160.0, 8, 18.0),
    (100, 115.0, 162.0, 220.0, 180.0, 8, 18.0),
    (125, 141.0, 192.0, 250.0, 210.0, 8, 18.0),
    (150, 169.0, 218.0, 285.0, 240.0, 8, 22.0),
];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GasketSheet {
    Fibre,
    Rubber,
    Silicone,
    Graphite,
    Ptfe,
    CorkRubber,
}

impl GasketSheet {
    fn sample(rng: &mut Rng) -> Self {
        match rng.below(20) {
            0..=7 => Self::Fibre,
            8..=12 => {
                if rng.chance(0.8) {
                    Self::Rubber
                } else {
                    Self::Silicone
                }
            }
            13..=15 => Self::Graphite,
            16..=17 => Self::Ptfe,
            _ => Self::CorkRubber,
        }
    }

    pub fn thicknesses(self) -> &'static [f32] {
        match self {
            Self::Fibre => &[1.0, 1.5, 2.0, 2.0, 3.0],
            Self::Rubber | Self::Silicone => &[2.0, 3.0, 3.0, 4.0, 5.0],
            Self::Graphite => &[1.0, 1.5, 2.0, 3.0],
            Self::Ptfe => &[1.5, 2.0, 3.0],
            Self::CorkRubber => &[3.0, 4.0, 5.0],
        }
    }

    fn made(self, rng: &mut Rng) -> (&'static str, Material) {
        match self {
            Self::Fibre => {
                let (name, color) = *rng.choose(&[
                    ("fibre, green", Vec3::new(0.16, 0.3, 0.14)),
                    ("fibre, gray-green", Vec3::new(0.25, 0.3, 0.24)),
                    ("fibre, blue-gray", Vec3::new(0.18, 0.24, 0.32)),
                    ("fibre, beige", Vec3::new(0.62, 0.55, 0.42)),
                    ("fibre, red-brown", Vec3::new(0.32, 0.1, 0.06)),
                    ("fibre, white", Vec3::new(0.78, 0.77, 0.72)),
                ]);
                (name, Material::plastic(color * rng.range(&(0.9..1.1)), rng.range(&(0.6..0.8))))
            }
            Self::Rubber => {
                let shade = Vec3::splat(rng.range(&(0.02..0.035)));
                (*rng.choose(&["EPDM", "NBR", "CR"]), finish::rubber(rng, shade))
            }
            Self::Silicone => ("VMQ, red", finish::rubber(rng, Vec3::new(0.5, 0.06, 0.04))),
            Self::Graphite => {
                let m = Material {
                    metallic: rng.range(&(0.35..0.6)),
                    ..Material::plastic(Vec3::new(0.12, 0.12, 0.13), rng.range(&(0.35..0.5)))
                };
                ("graphite", m)
            }
            Self::Ptfe => ("PTFE", Material::plastic(Vec3::new(0.85, 0.85, 0.83), rng.range(&(0.4..0.6)))),
            Self::CorkRubber => {
                let grains = FinishLayer {
                    color: Some(Vec3::new(0.2, 0.12, 0.06)),
                    threshold: 0.5,
                    softness: 0.15,
                    ..FinishLayer::new(Mask::Noise, 0.0012).strength(0.6)
                };
                ("cork-rubber", Material::plastic(Vec3::new(0.48, 0.33, 0.19), 0.85).with_finish(grains))
            }
        }
    }
}

fn plate_hulls(outline: &[Vec2], bore: f32, t: f32, sectors: u32) -> Vec<Hull> {
    let step = TAU / sectors as f32;
    (0..sectors)
        .map(|k| {
            let (a0, a1) = (step * k as f32, step * (k + 1) as f32);
            let inside = |p: &Vec2| {
                let a = p.y.atan2(p.x).rem_euclid(TAU);
                a >= a0 - 1e-4 && a <= a1 + 1e-4
            };
            let mut pts: Vec<Vec2> = outline.iter().copied().filter(inside).collect();
            for a in [a0, a1] {
                let dir = Vec2::from_angle(a);
                pts.push(dir * ray_reach(outline, dir));
                pts.push(dir * bore);
            }
            pts.push(Vec2::from_angle(0.5 * (a0 + a1)) * bore);
            let mut h = Vec::with_capacity(pts.len() * 2);
            for p in convex_hull(&pts) {
                h.push(Vec3::new(p.x, 0.0, -p.y));
                h.push(Vec3::new(p.x, t, -p.y));
            }
            h
        })
        .collect()
}

fn ray_reach(outline: &[Vec2], dir: Vec2) -> f32 {
    let n = outline.len();
    (0..n)
        .filter_map(|i| {
            let (a, b) = (outline[i], outline[(i + 1) % n]);
            let e = b - a;
            let det = dir.perp_dot(e);
            if det.abs() < 1e-12 {
                return None;
            }
            let t = a.perp_dot(e) / det;
            let s = a.perp_dot(dir) / det;
            (t > 0.0 && (-1e-6..=1.0 + 1e-6).contains(&s)).then_some(t)
        })
        .fold(0.0, f32::max)
}

pub(super) fn flat_gasket(rng: &mut Rng) -> Part {
    FlatGasket::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum GasketStyle {
    Flange { dn: u32, full_face: bool },
    Cover { width: f32, length: f32, land: f32, hole: f32, corner: f32, spacing: f32 },
    Oval { bore: f32, hole: f32, pitch: f32 },
}

#[derive(Clone, Debug)]
pub struct FlatGasket {
    pub sheet: GasketSheet,
    pub thickness: f32,
    pub style: GasketStyle,
}

impl FlatGasket {
    pub fn sample(rng: &mut Rng) -> Self {
        let sheet = GasketSheet::sample(rng);
        let thickness = *rng.choose(sheet.thicknesses());
        let style = rng.below(20);
        let style = if style < 13 {
            let i = rng.weighted_index(&[3.0, 3.0, 3.0, 2.0, 2.0, 2.0, 2.0, 2.0, 1.0, 1.0, 1.0]);
            GasketStyle::Flange { dn: FLANGES[i].0, full_face: style >= 7 }
        } else if style < 18 {
            let width = snap(rng.log_range(&(50.0..240.0)), 1.0);
            let length = snap(width * rng.range(&(0.45..0.95)), 1.0);
            let land = rng.range(&(7.0..14.0)).min(0.2 * length);
            let hole = (*rng.choose(&[5.5f32, 6.6, 9.0, 11.0])).min(0.7 * land);
            let corner = rng.range(&(0.04..0.15)) * length;
            GasketStyle::Cover { width, length, land, hole, corner, spacing: rng.range(&(45.0..80.0)) }
        } else {
            let bore = snap(rng.range(&(10.0..40.0)), 1.0);
            let hole = *rng.choose(&[6.6, 9.0, 11.0, 13.5]);
            GasketStyle::Oval { bore, hole, pitch: bore + 2.0 * hole + rng.range(&(4.0..12.0)) }
        };
        Self { sheet, thickness, style }
    }

    pub fn flange(dn: u32, full_face: bool, rng: &mut Rng) -> Option<Self> {
        FLANGES.iter().any(|f| f.0 == dn).then(|| {
            let sheet = GasketSheet::sample(rng);
            Self { sheet, thickness: *rng.choose(sheet.thicknesses()), style: GasketStyle::Flange { dn, full_face } }
        })
    }

    fn flange_row(dn: u32) -> (u32, f32, f32, f32, f32, u32, f32) {
        *FLANGES.iter().find(|f| f.0 == dn).unwrap_or(&FLANGES[0])
    }

    pub fn bore(&self) -> f32 {
        match self.style {
            GasketStyle::Flange { dn, .. } => Self::flange_row(dn).1 * MM,
            GasketStyle::Cover { width, land, .. } => (width - 2.0 * land) * MM,
            GasketStyle::Oval { bore, .. } => bore * MM,
        }
    }

    fn bolt_holes(&self) -> (Vec<Vec2>, f32) {
        match self.style {
            GasketStyle::Flange { full_face: false, .. } => (Vec::new(), 0.0),
            GasketStyle::Flange { dn, .. } => {
                let (_, _, _, _, k, holes, hole) = Self::flange_row(dn);
                ((0..holes).map(|j| Vec2::from_angle(TAU * (j as f32 + 0.5) / holes as f32) * 0.5 * k * MM).collect(), hole * MM)
            }
            GasketStyle::Cover { width, length, land, hole, spacing, .. } => {
                let (w, l, land, spacing) = (width * MM, length * MM, land * MM, spacing * MM);
                let (hx, hy) = (0.5 * w - 0.5 * land, 0.5 * l - 0.5 * land);
                let nx = ((2.0 * hx / spacing).round() as i32).max(1);
                let ny = ((2.0 * hy / spacing).round() as i32).max(1);
                let mut at = Vec::new();
                for i in 0..=nx {
                    let x = -hx + 2.0 * hx * i as f32 / nx as f32;
                    at.extend([Vec2::new(x, -hy), Vec2::new(x, hy)]);
                }
                for j in 1..ny {
                    let y = -hy + 2.0 * hy * j as f32 / ny as f32;
                    at.extend([Vec2::new(-hx, y), Vec2::new(hx, y)]);
                }
                (at, hole * MM)
            }
            GasketStyle::Oval { hole, pitch, .. } => (vec![Vec2::new(-0.5 * pitch * MM, 0.0), Vec2::new(0.5 * pitch * MM, 0.0)], hole * MM),
        }
    }

    pub fn holes(&self) -> (Vec<Vec2>, f32) {
        let (at, d) = self.bolt_holes();
        (at.into_iter().map(|p| Vec2::new(p.x, -p.y)).collect(), d)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (sheet, material) = self.sheet.made(rng);
        let t = self.thickness * MM;
        let flat_at =
            |n: u32| Symmetry::dihedral(Vec3::Y, n, Vec3::X).transformed(Affine3A::from_translation(Vec3::new(0.0, 0.5 * t, 0.0)));
        let (mut part, slot);
        let (bolts, bolt_d) = self.bolt_holes();
        let bolt_cutouts = |segments: u32| -> Vec<Vec<Vec2>> { bolts.iter().map(|&c| circle_at(c, 0.5 * bolt_d, segments)).collect() };
        match self.style {
            GasketStyle::Flange { dn, full_face: full } => {
                let (dn, bore, ibc, outer, _, holes, _) = Self::flange_row(dn);
                let form = if full { "full face" } else { "IBC" };
                part = Part::new("flat_gasket", format!("EN 1514-1 DN {dn} PN 16 {form} gasket, {sheet} {}", decimal(t / MM, 2)));
                slot = part.material(material);
                let ri = 0.5 * bore * MM;
                if full {
                    let ro = 0.5 * outer * MM;
                    let outline = circle(ro, segments_for(ro) + 32);
                    let mut cutouts = vec![circle(ri, segments_for(ri) + 16)];
                    cutouts.extend(bolt_cutouts(32));
                    part.add(slot, &plate(&outline, &cutouts, 0.0, t, 0.0));
                    part.hulls(hull::ring(ri, ro, 0.0, t, 12));
                    part.symmetry(flat_at(holes));
                } else {
                    let ro = 0.5 * ibc * MM;
                    part.add(slot, &tube(ri, ro, 0.0, t, 0.0, segments_for(ro) + 32));
                    part.hulls(hull::ring(ri, ro, 0.0, t, 12));
                    part.symmetry(Symmetry::revolution_flip(Vec3::Y, Vec3::X).transformed(Affine3A::from_translation(Vec3::new(
                        0.0,
                        0.5 * t,
                        0.0,
                    ))));
                }
            }
            GasketStyle::Cover { width: w, length: l, land, corner, .. } => {
                part =
                    Part::new("flat_gasket", format!("Cover gasket {}×{}×{}, {sheet}", decimal(w, 2), decimal(l, 2), decimal(t / MM, 2)));
                slot = part.material(material);
                let (w, l, land, corner) = (w * MM, l * MM, land * MM, corner * MM);
                let outline = rounded_rect(Vec2::new(w, l), corner);
                let mut cutouts = vec![rounded_rect(Vec2::new(w - 2.0 * land, l - 2.0 * land), (corner - land).max(0.25 * land))];
                cutouts.extend(bolt_cutouts(24));
                part.add(slot, &plate(&outline, &cutouts, 0.0, t, 0.0));
                let (x0, x1, z0, z1) = (-0.5 * w, 0.5 * w, -0.5 * l, 0.5 * l);
                part.hulls([
                    hull::cuboid(Vec3::new(x0, 0.0, z0), Vec3::new(x0 + land, t, z1)),
                    hull::cuboid(Vec3::new(x1 - land, 0.0, z0), Vec3::new(x1, t, z1)),
                    hull::cuboid(Vec3::new(x0, 0.0, z0), Vec3::new(x1, t, z0 + land)),
                    hull::cuboid(Vec3::new(x0, 0.0, z1 - land), Vec3::new(x1, t, z1)),
                ]);
                part.symmetry(flat_at(2));
            }
            GasketStyle::Oval { bore, hole, pitch } => {
                part = Part::new(
                    "flat_gasket",
                    format!(
                        "Oval flange gasket {} bore, {} holes at {}, {sheet}",
                        decimal(bore, 2),
                        decimal(hole, 2),
                        decimal(snap(pitch, 1.0), 2)
                    ),
                );
                slot = part.material(material);
                let (rb, rh, e) = (0.5 * bore * MM, 0.5 * hole * MM, 0.5 * pitch * MM);
                let rc = rb + rng.range(&(4.0..8.0)) * MM;
                let re = rh + rng.range(&(3.5..6.0)) * MM;
                let mut pts = circle(rc, 96);
                for s in [-1.0, 1.0] {
                    pts.extend(circle_at(Vec2::new(s * e, 0.0), re, 64));
                }
                let outline = crate::mesh::densify(&convex_hull(&pts), 2.0 * MM, true);
                let mut cutouts = vec![circle(rb, segments_for(rb) + 16)];
                cutouts.extend(bolt_cutouts(32));
                part.add(slot, &plate(&outline, &cutouts, 0.0, t, 0.0));
                part.hulls(plate_hulls(&outline, rb, t, 6));
                part.symmetry(flat_at(2));
            }
        }
        part
    }
}

pub(super) fn grommet(rng: &mut Rng) -> Part {
    Grommet::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GrommetStyle {
    Open { symmetric: bool },
    Membrane,
    Sleeve,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GrommetMaterial {
    Rubber(Elastomer),
    Pvc,
}

#[derive(Clone, Debug)]
pub struct Grommet {
    pub hole: f32,
    pub panel: f32,
    pub flange: f32,
    pub style: GrommetStyle,
    pub material: GrommetMaterial,
}

impl Grommet {
    pub fn sample(rng: &mut Rng) -> Self {
        let hole = *rng.choose(&[6.0, 8.0, 10.0, 12.0, 14.0, 16.0, 18.0, 20.0, 22.0, 25.0, 28.0, 32.0, 38.0, 45.0, 50.0]);
        let panel = *rng.choose(&[1.0, 1.5, 1.5, 2.0, 3.0]);
        Self::for_hole(hole, panel, rng)
    }

    pub fn for_hole(hole: f32, panel: f32, rng: &mut Rng) -> Self {
        let style = rng.below(10);
        let material = if rng.chance(0.15) { GrommetMaterial::Pvc } else { GrommetMaterial::Rubber(Elastomer::sample(rng)) };
        let flange = rng.range(&(1.2..2.2)) + 0.03 * hole;
        let style = match style {
            0..=4 => GrommetStyle::Open { symmetric: rng.chance(0.3) },
            5..=7 => GrommetStyle::Membrane,
            _ => GrommetStyle::Sleeve,
        };
        Self { hole, panel, flange, style, material }
    }

    pub fn groove(&self) -> (f32, f32) {
        (self.flange * MM, (self.flange + self.panel) * MM)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (hole, panel) = (self.hole, self.panel);
        let (compound, material) = match self.material {
            GrommetMaterial::Pvc => ("PVC, gray", Material::plastic(Vec3::new(0.3, 0.31, 0.32), 0.45)),
            GrommetMaterial::Rubber(e) => (e.name(), e.material(rng)),
        };
        let what = match self.style {
            GrommetStyle::Open { .. } => "Grommet",
            GrommetStyle::Membrane => "Membrane grommet",
            GrommetStyle::Sleeve => "Grommet with cable sleeve",
        };
        let mut part = Part::new("grommet", format!("{what} for hole {}, panel {}, {compound}", decimal(hole, 2), decimal(panel, 2)));
        let slot = part.material(material);

        let rh = 0.5 * hole * MM;
        let rg = rh * 0.96;
        let rb = rh * rng.range(&(0.45..0.75));
        let over = (rng.range(&(1.5..3.5)) + 0.12 * hole) * MM;
        let rf = rh + over;
        let tf = self.flange * MM;
        let g = panel * MM;
        let symmetric = self.style == GrommetStyle::Open { symmetric: true };
        let lead = if symmetric { 0.35 } else { 0.85 };
        let mut outside: Vec<(Vec2, Corner)> = vec![
            (Vec2::new(rb, 0.0), Corner::Fillet(0.3 * tf)),
            (Vec2::new(rf - lead * over, 0.0), Corner::Fillet(0.25 * tf)),
            (Vec2::new(rf, tf * if symmetric { 0.6 } else { 0.85 }), Corner::Fillet(0.2 * tf)),
            (Vec2::new(rf, tf), Corner::Fillet(0.15 * tf)),
            (Vec2::new(rg, tf), Corner::Fillet(0.1 * g)),
            (Vec2::new(rg, tf + g), Corner::Fillet(0.1 * g)),
            (Vec2::new(rf, tf + g), Corner::Fillet(0.15 * tf)),
        ];
        let top_flange = tf + g + tf;
        let (mut top, sleeve) = (top_flange, self.style == GrommetStyle::Sleeve);
        if symmetric {
            outside.push((Vec2::new(rf, top_flange - 0.4 * tf), Corner::Fillet(0.2 * tf)));
            outside.push((Vec2::new(rf - lead * over, top_flange), Corner::Fillet(0.25 * tf)));
        } else if sleeve {
            let length = rng.range(&(1.0..2.5)) * hole * MM;
            let wall = (0.25 * (rf - rb)).max(1.0 * MM);
            outside.push((Vec2::new(rf, top_flange - 0.3 * tf), Corner::Fillet(0.3 * tf)));
            outside.push((Vec2::new(rb + 2.2 * wall, top_flange + 0.15 * length), Corner::Fillet(1.5 * wall)));
            outside.push((Vec2::new(rb + wall, top_flange + length), Corner::Fillet(0.3 * wall)));
            top = top_flange + length;
        } else {
            outside.push((Vec2::new(rf, top_flange - 0.25 * tf), Corner::Fillet(0.4 * tf)));
        }
        outside.push((Vec2::new(rb, top), Corner::Fillet(0.3 * tf)));
        let segments = segments_for(rf) + 24;
        let section: Vec<Vec2>;
        if self.style == GrommetStyle::Membrane {
            let tm = (0.08 * hole).clamp(0.4, 1.2) * MM;
            let ym = tf + 0.5 * g;
            let mut pts = vec![(Vec2::new(0.0, ym - 0.5 * tm), Corner::Sharp), (Vec2::new(rb, ym - 0.5 * tm), Corner::Fillet(0.5 * tm))];
            pts.extend(outside);
            pts.push((Vec2::new(rb, ym + 0.5 * tm), Corner::Fillet(0.5 * tm)));
            pts.push((Vec2::new(0.0, ym + 0.5 * tm), Corner::Sharp));
            let points: Vec<Vec2> = pts.iter().map(|p| p.0).collect();
            let corners: Vec<Corner> = pts.iter().map(|p| p.1).collect();
            section = rounded(&points, &corners, false);
            part.add(slot, &revolve(&section, segments));
        } else {
            let points: Vec<Vec2> = outside.iter().map(|p| p.0).collect();
            let corners: Vec<Corner> = outside.iter().map(|p| p.1).collect();
            section = rounded(&points, &corners, true);
            part.add(slot, &revolve_closed(&section, segments));
        }
        part.hulls(revolved_hulls(&section, 8));
        part.symmetry(if symmetric {
            Symmetry::revolution_flip(Vec3::Y, Vec3::X).transformed(Affine3A::from_translation(Vec3::new(0.0, 0.5 * top, 0.0)))
        } else {
            Symmetry::revolution(Vec3::Y)
        });
        part
    }
}

pub(super) fn bellows(rng: &mut Rng) -> Part {
    Bellows::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BellowsMaterial {
    Cr,
    Nbr,
    Tpe,
    Vmq,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cuff {
    pub bore: f32,
    pub length: f32,
    pub wall: f32,
}

impl Cuff {
    fn sample(bore: f32, rng: &mut Rng) -> Self {
        let r = 0.5 * bore;
        Self { bore, length: (rng.range(&(0.35..0.6)) * r).clamp(6.0, 18.0), wall: (0.16 * r).clamp(2.0, 4.0) }
    }
}

#[derive(Clone, Debug)]
pub struct Bellows {
    pub cuffs: (Cuff, Cuff),
    pub conical: bool,
    pub folds: u32,
    pub wall: f32,
    pub depth: f32,
    pub pitch: f32,
    pub material: BellowsMaterial,
}

impl Bellows {
    pub fn sample(rng: &mut Rng) -> Self {
        let conical = rng.chance(0.45);
        let ra = rng.range(&(6.0..36.0));
        let rb = if conical { ra * rng.range(&(0.3..0.65)) } else { ra };
        let folds = rng.count(&(3..11));
        let wall = rng.range(&(0.9..1.8));
        let depth = (rng.range(&(0.25..0.6)) * ra).clamp(3.0, 16.0);
        let pitch = (depth * rng.range(&(0.55..0.9))).max(3.0 * wall);
        let material = match rng.below(10) {
            0..=5 => BellowsMaterial::Cr,
            6 | 7 => BellowsMaterial::Nbr,
            8 => BellowsMaterial::Tpe,
            _ => BellowsMaterial::Vmq,
        };
        let a = Cuff::sample(2.0 * ra, rng);
        let b = if conical || rng.chance(0.3) { Cuff::sample(2.0 * rb, rng) } else { Cuff { bore: 2.0 * rb, ..a } };
        let wall = wall.min(0.8 * a.wall.min(b.wall));
        Self { cuffs: (a, b), conical, folds, wall, depth, pitch, material }
    }

    pub fn length(&self) -> f32 {
        let (a, b) = self.cuffs;
        (a.length + 0.8 * self.pitch + self.folds as f32 * self.pitch + b.length) * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (a, b) = self.cuffs;
        let conical = self.conical;
        let (ra, rb) = (0.5 * a.bore * MM, 0.5 * b.bore * MM);
        let folds = self.folds as usize;
        let (wall, depth, pitch) = (self.wall * MM, self.depth * MM, self.pitch * MM);
        let black = Vec3::splat(rng.range(&(0.02..0.035)));
        let (compound, material) = match self.material {
            BellowsMaterial::Cr => ("CR", finish::rubber(rng, black)),
            BellowsMaterial::Nbr => ("NBR", finish::rubber(rng, black)),
            BellowsMaterial::Tpe => ("TPE", Material::plastic(Vec3::splat(0.025), rng.range(&(0.25..0.4)))),
            BellowsMaterial::Vmq => {
                let color = *rng.choose(&[Vec3::new(0.5, 0.06, 0.04), Vec3::new(0.3, 0.3, 0.3)]);
                ("VMQ", finish::rubber(rng, color))
            }
        };
        let (la, ta, lb, tb) = (a.length * MM, a.wall * MM, b.length * MM, b.wall * MM);
        let symmetric = !conical && la == lb;
        let gap = 0.4 * pitch;
        let (y0, y1) = (la + gap, la + gap + folds as f32 * pitch);
        let height = y1 + gap + lb;
        let shape = if conical { "conical" } else { "cylindrical" };
        let mut part = Part::new(
            "bellows",
            format!(
                "Bellows {shape} {} folds, cuffs {}/{}, length {}, {compound}",
                folds,
                decimal(2.0 * ra / MM, 2),
                decimal(2.0 * rb / MM, 2),
                decimal(height / MM, 2)
            ),
        );
        let slot = part.material(material);

        let (ma, mb) = (ra + 0.5 * ta, rb + 0.5 * tb);
        let valley = |s: f32| ma + (mb - ma) * s + 0.5 * wall + 0.4 * MM;
        let taper = if conical { 0.35 } else { 0.0 };
        let peak = |s: f32| valley(s) + depth * (1.0 - taper * s);
        let fillet = Corner::Fillet((0.3 * pitch).max(1.1 * wall));
        let mut mid = vec![(Vec2::new(ma, la - 1.0 * MM), Corner::Sharp), (Vec2::new(ma, y0 - 0.5 * gap), Corner::Fillet(0.5 * gap))];
        for k in 0..2 * folds - 1 {
            let y = y0 + 0.5 * pitch * (k + 1) as f32;
            let s = (y - y0) / (y1 - y0);
            mid.push((Vec2::new(if k % 2 == 0 { peak(s) } else { valley(s) }, y), fillet));
        }
        mid.push((Vec2::new(mb, y1 + 0.5 * gap), Corner::Fillet(0.5 * gap)));
        mid.push((Vec2::new(mb, height - lb + 1.0 * MM), Corner::Sharp));
        let points: Vec<Vec2> = mid.iter().map(|p| p.0).collect();
        let corners: Vec<Corner> = mid.iter().map(|p| p.1).collect();
        let line = thin_out(&rounded(&points, &corners, false), 14f32.to_radians());
        let section = offset_line(&line, wall);
        let segments = segments_for(peak(0.0));
        part.add(slot, &revolve_closed(&section, segments));

        let cuff_section = |r: f32, t: f32, l: f32, y: f32| {
            let (g0, g1, gd) = (y + 0.3 * l, y + 0.7 * l, 0.3 * t);
            let pts = [
                Vec2::new(r, y),
                Vec2::new(r + t, y),
                Vec2::new(r + t, g0),
                Vec2::new(r + t - gd, g0),
                Vec2::new(r + t - gd, g1),
                Vec2::new(r + t, g1),
                Vec2::new(r + t, y + l),
                Vec2::new(r, y + l),
            ];
            let c = Corner::Fillet(0.2 * t);
            let f = Corner::Fillet(0.15 * t);
            rounded(&pts, &[c, c, f, f, f, f, c, c], true)
        };
        let bottom = cuff_section(ra, ta, la, 0.0);
        let top = cuff_section(rb, tb, lb, height - lb);
        part.add(slot, &revolve_closed(&bottom, segments_for(ra + ta) + 16));
        part.add(slot, &revolve_closed(&top, segments_for(rb + tb) + 16));

        part.hulls(revolved_hulls(&bottom, 4));
        part.hulls(revolved_hulls(&top, 4));
        let (fold_low, fold_high) = (la, height - lb);
        let folds_section: Vec<Vec2> = section.iter().copied().filter(|p| p.y >= fold_low && p.y <= fold_high).collect();
        let outside = bounding_line(&folds_section, fold_low, fold_high, true);
        let inside = bounding_line(&folds_section, fold_low, fold_high, false);
        let sectors = 6;
        let step = TAU / sectors as f32;
        let grow = 1.0 / (0.25 * step).cos();
        for k in 0..sectors {
            let mut h = Vec::new();
            for a in [step * k as f32, step * (k as f32 + 0.5), step * (k + 1) as f32] {
                let dir = Vec3::new(a.cos(), 0.0, -a.sin());
                for (y, r_in, r_out) in [(fold_low, inside.0, outside.0), (fold_high, inside.1, outside.1)] {
                    h.extend([dir * r_in + Vec3::Y * y, dir * r_out * grow + Vec3::Y * y]);
                }
            }
            part.hull(h);
        }
        part.symmetry(if symmetric {
            Symmetry::revolution_flip(Vec3::Y, Vec3::X).transformed(Affine3A::from_translation(Vec3::new(0.0, 0.5 * height, 0.0)))
        } else {
            Symmetry::revolution(Vec3::Y)
        });
        part
    }
}

fn bounding_line(points: &[Vec2], y0: f32, y1: f32, outer: bool) -> (f32, f32) {
    let sign = if outer { 1.0 } else { -1.0 };
    let span = y1 - y0;
    let extreme = |lo: f32, hi: f32| {
        points
            .iter()
            .filter(|p| p.y >= lo && p.y <= hi)
            .copied()
            .max_by(|a, b| (sign * a.x).total_cmp(&(sign * b.x)))
            .unwrap_or(Vec2::new(0.0, lo))
    };
    let (a, b) = (extreme(y0, y0 + 0.3 * span), extreme(y1 - 0.3 * span, y1));
    let slope = if (b.y - a.y).abs() > 1e-6 { (b.x - a.x) / (b.y - a.y) } else { 0.0 };
    let reach = points.iter().map(|p| sign * (p.x - slope * p.y)).fold(f32::MIN, f32::max) * sign;
    let limit = points.iter().map(|p| sign * p.x).fold(f32::MIN, f32::max) * sign;
    let at = |y: f32| {
        let r = reach + slope * y;
        if outer { r.min(limit) } else { r.max(limit) }
    };
    (at(y0), at(y1))
}

pub fn offset_line(line: &[Vec2], thickness: f32) -> Vec<Vec2> {
    let n = line.len();
    let normals: Vec<Vec2> = (0..n)
        .map(|i| {
            let (a, b) = (line[i.saturating_sub(1)], line[(i + 1).min(n - 1)]);
            let d = (b - a).normalize_or(Vec2::Y);
            Vec2::new(d.y, -d.x)
        })
        .collect();
    let half = 0.5 * thickness;
    let mut section: Vec<Vec2> = (0..n).map(|i| line[i] + normals[i] * half).collect();
    section.extend((0..n).rev().map(|i| line[i] - normals[i] * half));
    section
}
