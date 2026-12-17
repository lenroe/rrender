use std::f32::consts::{FRAC_PI_2, PI};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::Finish;
use crate::families::handling::shapes::{ChamferedHole, plate};
use crate::finish;
use crate::mesh::{Corner, LAY_FLAT, arc, circle, circle_at, rounded, rounded_rect, segments_for, tube};
use crate::metric::MM;
use crate::{Part, hull};

pub const EDGE_SHEET_RANGES: [(f32, f32); 5] = [(0.5, 2.0), (1.0, 3.0), (1.0, 4.0), (2.0, 5.0), (3.0, 6.0)];

#[derive(Clone, Debug)]
pub struct EdgeProtection {
    pub sheet: (f32, f32),
    pub length: f32,
    pub core: bool,
    pub bulb: bool,
    pub finish: Finish,
    pub compound: &'static str,
    pub wall_scale: f32,
    pub depth_scale: f32,
}

impl EdgeProtection {
    pub fn sample(rng: &mut Rng) -> Self {
        let sheet = *rng.choose(&EDGE_SHEET_RANGES);
        let length = *rng.choose(&[30.0f32, 50.0, 80.0, 100.0, 120.0, 150.0, 200.0, 250.0]);
        Self::new(sheet, length, rng)
    }

    pub fn new(sheet: (f32, f32), length: f32, rng: &mut Rng) -> Self {
        let core = rng.chance(0.45);
        let bulb = rng.chance(0.3);
        let (name, color) = match rng.below(10) {
            0..=7 => ("black", Vec3::splat(rng.range(&(0.015..0.03)))),
            8 => ("gray", Vec3::new(0.2, 0.21, 0.22)),
            _ => ("white", Vec3::new(0.75, 0.75, 0.72)),
        };
        let compound = if core { "PVC with steel core" } else { *rng.choose(&["PVC", "EPDM"]) };
        let finish = Finish { name, material: finish::rubber(rng, color) };
        let wall_scale = rng.range(&(0.9..1.15));
        let depth_scale = rng.range(&(0.9..1.1));
        Self { sheet, length, core, bulb, finish, compound, wall_scale, depth_scale }
    }

    pub fn for_sheet(thickness: f32, length: f32, rng: &mut Rng) -> Self {
        let sheet = EDGE_SHEET_RANGES
            .iter()
            .filter(|r| (r.0..=r.1).contains(&thickness))
            .min_by(|a, b| (a.1 - a.0).total_cmp(&(b.1 - b.0)))
            .copied()
            .unwrap_or(if thickness < 0.5 { EDGE_SHEET_RANGES[0] } else { EDGE_SHEET_RANGES[4] });
        Self::new(sheet, length, rng)
    }

    pub fn slot_width(&self) -> f32 {
        (self.sheet.0 * 0.7).max(0.5) * MM
    }

    pub fn slot_depth(&self) -> f32 {
        (6.0 + 1.6 * self.sheet.1) * MM * self.depth_scale
    }

    pub fn wall(&self) -> f32 {
        (1.6 + 0.35 * self.sheet.1 + if self.core { 1.0 } else { 0.0 }) * MM * self.wall_scale
    }

    pub fn section(&self) -> Vec2 {
        Vec2::new(self.slot_width() + 2.0 * self.wall(), self.slot_depth() + (1.5 + 0.2 * self.sheet.1) * MM)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let Self { sheet, length, core, bulb, .. } = *self;
        let bulb_name = if bulb { ", sealing bulb" } else { "" };
        let mut part = Part::new(
            "edge_protection",
            format!(
                "Edge protection profile for sheet {}–{} mm, {length:.0} mm, {} {}{bulb_name}",
                sheet.0, sheet.1, self.compound, self.finish.name
            ),
        );
        let rubber = part.material(self.finish.material.clone());

        let slot = self.slot_width();
        let wall = self.wall();
        let (hs, hw) = (0.5 * slot, 0.5 * slot + wall);
        let depth = self.slot_depth();
        let height = self.section().y;
        let top_r = 0.45 * hw;
        let lips = if depth > 9.0 * MM { 3 } else { 2 };
        let lip = (0.48 * slot).min(1.4 * MM) + 0.4 * MM;
        let mut section = vec![Vec2::new(-hw, 0.0), Vec2::new(-hs - 0.25 * wall, 0.0), Vec2::new(-hs, 0.4 * MM)];
        for k in 0..lips {
            let y = (0.18 + 0.7 * k as f32 / lips as f32) * depth;
            section.extend([Vec2::new(-hs, y), Vec2::new(-hs + lip, y + 0.9 * lip), Vec2::new(-hs, y + 0.9 * lip + 0.5 * MM)]);
        }
        section.extend([Vec2::new(-hs, depth), Vec2::new(hs, depth)]);
        for k in (0..lips).rev() {
            let y = (0.18 + 0.7 * k as f32 / lips as f32) * depth;
            section.extend([Vec2::new(hs, y + 0.9 * lip + 0.5 * MM), Vec2::new(hs - lip, y + 0.9 * lip), Vec2::new(hs, y)]);
        }
        section.extend([Vec2::new(hs, 0.4 * MM), Vec2::new(hs + 0.25 * wall, 0.0), Vec2::new(hw, 0.0)]);
        section.extend(arc(Vec2::new(hw - top_r, height - top_r), top_r, 0.0, FRAC_PI_2, 8));
        section.extend(arc(Vec2::new(-hw + top_r, height - top_r), top_r, FRAC_PI_2, PI, 8));
        let corners: Vec<Corner> =
            section.iter().map(|p| if p.y == 0.0 && p.x.abs() == hw { Corner::Fillet(0.3 * MM) } else { Corner::Sharp }).collect();
        let section = rounded(&section, &corners, true);
        let l = length * MM;
        let mut holes = Vec::new();
        if core {
            let (gap, ct) = (0.35 * (wall - 0.5 * MM), 0.5 * MM);
            let (inner, outer) = (hs + gap, hs + gap + ct);
            let (low, top) = (0.12 * depth, depth + 0.35 * (height - depth - ct));
            let u = vec![
                Vec2::new(-outer, low),
                Vec2::new(-inner, low),
                Vec2::new(-inner, top),
                Vec2::new(inner, top),
                Vec2::new(inner, low),
                Vec2::new(outer, low),
                Vec2::new(outer, top + ct),
                Vec2::new(-outer, top + ct),
            ];
            let steel = part.material(finish::galvanized(rng));
            part.add(steel, &plate(&u, &[], -0.5 * l, 0.5 * l, 0.0, 0.0));
            holes.push(ChamferedHole { outline: u, bottom: 0.0, top: 0.0 });
        }
        part.add(rubber, &plate(&section, &holes, -0.5 * l, 0.5 * l, 0.2 * MM, 0.2 * MM));
        part.hull(hull::cuboid(Vec3::new(-hw, 0.0, -0.5 * l), Vec3::new(-hs, height, 0.5 * l)));
        part.hull(hull::cuboid(Vec3::new(hs, 0.0, -0.5 * l), Vec3::new(hw, height, 0.5 * l)));
        part.hull(hull::cuboid(Vec3::new(-hw, depth, -0.5 * l), Vec3::new(hw, height, 0.5 * l)));
        if bulb {
            let br = (0.8 * hw).max(3.0 * MM);
            let center = Vec2::new(0.0, height + 0.75 * br);
            let ring = circle_at(center, br, 32);
            let inside = ChamferedHole { outline: circle_at(center, 0.72 * br, 32), bottom: 0.0, top: 0.0 };
            part.add(rubber, &plate(&ring, &[inside], -0.5 * l, 0.5 * l, 0.0, 0.0));
            part.hull(hull::cuboid(Vec3::new(-br, height - 0.25 * br, -0.5 * l), Vec3::new(br, height + 1.75 * br, 0.5 * l)));
        }
        part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
        part
    }
}

pub fn edge_protection(rng: &mut Rng) -> Part {
    EdgeProtection::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum FoamShape {
    Rectangle,
    Square,
    Round,
    Strip,
}

#[derive(Clone, Debug)]
pub struct FoamPad {
    pub shape: FoamShape,
    pub width: f32,
    pub length: f32,
    pub thickness: f32,
    pub corner: f32,
    pub foam: Finish,
    pub liner: Option<Material>,
}

impl FoamPad {
    pub fn sample(rng: &mut Rng) -> Self {
        let shape = *rng.choose(&[FoamShape::Rectangle, FoamShape::Square, FoamShape::Round, FoamShape::Strip, FoamShape::Strip]);
        let (width, length) = match shape {
            FoamShape::Rectangle => (rng.range(&(20.0..80.0)).round(), rng.range(&(30.0..150.0)).round()),
            FoamShape::Square => {
                let s = rng.range(&(15.0..100.0)).round();
                (s, s)
            }
            FoamShape::Round => {
                let d = rng.range(&(10.0..80.0)).round();
                (d, d)
            }
            FoamShape::Strip => (*rng.choose(&[6.0f32, 9.0, 10.0, 12.0, 15.0, 19.0, 25.0]), rng.range(&(80.0..300.0)).round()),
        };
        let t = *rng.choose(&[2.0f32, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0, 15.0, 20.0]);
        let thickness = if shape == FoamShape::Strip { t.min(10.0) } else { t };
        Self::new(shape, width, length, thickness, rng)
    }

    pub fn new(shape: FoamShape, width: f32, length: f32, thickness: f32, rng: &mut Rng) -> Self {
        let (name, color, roughness) = match rng.below(10) {
            0..=2 => ("PU foam", *rng.choose(&[Vec3::splat(0.03), Vec3::new(0.18, 0.18, 0.19), Vec3::new(0.06, 0.06, 0.065)]), 0.95),
            3..=5 => (
                "PE foam",
                *rng.choose(&[Vec3::splat(0.025), Vec3::new(0.8, 0.8, 0.78), Vec3::new(0.3, 0.31, 0.32), Vec3::new(0.05, 0.15, 0.45)]),
                0.8,
            ),
            6..=8 => ("EPDM sponge", Vec3::splat(rng.range(&(0.02..0.04))), 0.9),
            _ => ("neoprene", Vec3::splat(rng.range(&(0.015..0.03))), 0.75),
        };
        let foam = Finish { name, material: Material::plastic(color, roughness).sheen(Vec3::splat(0.08), 0.8) };
        let liner = rng.chance(0.55);
        let corner = if rng.chance(0.5) { 0.0 } else { (0.08 * width * MM).min(4.0 * MM) };
        let liner = liner.then(|| {
            let liner_color = match rng.below(5) {
                0..=1 => Vec3::new(0.85, 0.84, 0.8),
                2 => Vec3::new(0.7, 0.08, 0.05),
                3 => Vec3::new(0.85, 0.7, 0.2),
                _ => Vec3::new(0.15, 0.3, 0.6),
            };
            Material::plastic(liner_color, rng.range(&(0.3..0.6)))
        });
        Self { shape, width, length, thickness, corner, foam, liner }
    }

    pub fn height(&self) -> f32 {
        self.thickness * MM
    }

    pub fn build(&self, _rng: &mut Rng) -> Part {
        let Self { shape, width: w, length: l, thickness: t, .. } = *self;
        let round = shape == FoamShape::Round;
        let liner = self.liner.is_some();
        let size = if round { format!("Ø{w:.0}×{t:.0}") } else { format!("{l:.0}×{w:.0}×{t:.0}") };
        let liner_name = if liner { ", self-adhesive" } else { "" };
        let what = if shape == FoamShape::Strip { "Damping strip" } else { "Foam pad" };
        let mut part = Part::new("foam_pad", format!("{what} {size}, {}{liner_name}", self.foam.name));
        let body = part.material(self.foam.material.clone());

        let (w, l, t) = (w * MM, l * MM, t * MM);
        let outline = if round { circle(0.5 * w, segments_for(0.5 * w).max(48)) } else { rounded_rect(Vec2::new(l, w), self.corner) };
        let liner_t = if liner { 0.15 * MM } else { 0.0 };
        let edge = (0.12 * t).min(1.2 * MM);
        let flat = LAY_FLAT;
        part.add(body, &plate(&outline, &[], liner_t, t, if liner { 0.0 } else { edge }, edge).transformed(flat));
        if let Some(m) = &self.liner {
            let paper = part.material(m.clone());
            part.add(paper, &plate(&outline, &[], 0.0, liner_t + 0.01 * MM, 0.0, 0.0).transformed(flat));
        }
        let half = if round { Vec3::new(0.5 * w, 0.0, 0.5 * w) } else { Vec3::new(0.5 * l, 0.0, 0.5 * w) };
        part.hull(hull::cuboid(Vec3::new(-half.x, 0.0, -half.z), Vec3::new(half.x, t, half.z)));
        let mid = Affine3A::from_translation(Vec3::new(0.0, 0.5 * t, 0.0));
        let square = shape == FoamShape::Square || (shape == FoamShape::Rectangle && w == l);
        part.symmetry(match (round, square, liner) {
            (true, _, false) => Symmetry::revolution_flip(Vec3::Y, Vec3::X).transformed(mid),
            (true, _, true) => Symmetry::revolution(Vec3::Y),
            (_, true, false) => Symmetry::dihedral(Vec3::Y, 4, Vec3::X).transformed(mid),
            (_, true, true) => Symmetry::cyclic(Vec3::Y, 4),
            (_, _, false) => Symmetry::dihedral(Vec3::Y, 2, Vec3::X).transformed(mid),
            (_, _, true) => Symmetry::cyclic(Vec3::Y, 2),
        });
        part
    }
}

pub fn foam_pad(rng: &mut Rng) -> Part {
    FoamPad::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum HeatShrinkForm {
    Flat,
    Round,
    Sleeve,
}

#[derive(Clone, Debug)]
pub struct HeatShrink {
    pub d: f32,
    pub length: f32,
    pub form: HeatShrinkForm,
    pub finish: Finish,
}

impl HeatShrink {
    pub fn sample(rng: &mut Rng) -> Self {
        let d = *rng.choose(&[2.4f32, 3.2, 4.8, 6.4, 6.4, 9.5, 9.5, 12.7, 12.7, 19.0, 25.4, 38.0, 51.0]);
        let length = (rng.range(&(15.0..120.0)) + 0.5 * d).round();
        let sleeve = rng.chance(0.25);
        let form = if sleeve {
            HeatShrinkForm::Sleeve
        } else if rng.chance(0.6) {
            HeatShrinkForm::Flat
        } else {
            HeatShrinkForm::Round
        };
        Self::new(d, length, form, rng)
    }

    pub fn new(d: f32, length: f32, form: HeatShrinkForm, rng: &mut Rng) -> Self {
        let (name, color) = match rng.below(12) {
            0..=4 => ("black", Vec3::splat(0.02)),
            5 => ("red", Vec3::new(0.55, 0.02, 0.02)),
            6 => ("blue", Vec3::new(0.02, 0.1, 0.45)),
            7 => ("yellow", Vec3::new(0.85, 0.65, 0.02)),
            8 => ("green", Vec3::new(0.03, 0.35, 0.08)),
            9 => ("white", Vec3::new(0.8, 0.8, 0.77)),
            10 => ("transparent", Vec3::new(0.6, 0.6, 0.55)),
            _ => ("gray", Vec3::new(0.25, 0.26, 0.27)),
        };
        let roughness = if form == HeatShrinkForm::Sleeve { rng.range(&(0.3..0.5)) } else { rng.range(&(0.25..0.45)) };
        Self { d, length, form, finish: Finish { name, material: Material::plastic(color, roughness).clearcoat(0.2, 0.2) } }
    }

    pub fn wall(&self) -> f32 {
        let d = self.d;
        let wall = if self.form == HeatShrinkForm::Sleeve { (0.06 * d + 0.3).clamp(0.4, 1.5) } else { (0.03 * d + 0.15).clamp(0.2, 1.0) };
        wall * MM
    }

    pub fn bore(&self) -> f32 {
        self.d * MM - 2.0 * self.wall()
    }

    pub fn flat_width(&self) -> f32 {
        0.5 * PI * self.d * MM
    }

    pub fn build(&self, _rng: &mut Rng) -> Part {
        let sleeve = self.form == HeatShrinkForm::Sleeve;
        let flat = self.form == HeatShrinkForm::Flat;
        let (d, length) = (self.d, self.length);
        let what = if sleeve { "Insulation sleeve PVC" } else { "Heat shrink tube 2:1 polyolefin" };
        let mut part = Part::new(
            "heat_shrink",
            format!("{what} {d}/{:.1} mm, {}, {length:.0} mm cut", if sleeve { d } else { 0.5 * d }, self.finish.name),
        );
        let body = part.material(self.finish.material.clone());

        let (r, l, wall) = (0.5 * d * MM, length * MM, self.wall());
        if flat {
            let half_w = 0.5 * self.flat_width();
            let thick = 2.0 * wall + 0.05 * MM;
            let fold = 0.5 * thick;
            let outline = rounded_rect(Vec2::new(2.0 * half_w, thick), 0.999 * fold);
            let slit = rounded_rect(Vec2::new(2.0 * (half_w - wall), 0.05 * MM), 0.024 * MM);
            part.add(body, &plate(&outline, &[ChamferedHole { outline: slit, bottom: 0.0, top: 0.0 }], -0.5 * l, 0.5 * l, 0.0, 0.0));
            part.hull(hull::cuboid(Vec3::new(-half_w, -0.5 * thick, -0.5 * l), Vec3::new(half_w, 0.5 * thick, 0.5 * l)));
            part.symmetry(Symmetry::dihedral(Vec3::Z, 2, Vec3::X));
        } else {
            let along = Affine3A::from_translation(Vec3::new(0.0, 0.0, 0.5 * l)) * Affine3A::from_rotation_x(FRAC_PI_2);
            part.add(body, &tube(r - wall, r, -l, 0.0, 0.2 * wall, segments_for(r).max(32)).transformed(along));
            let pieces = hull::ring(r - wall, r, -l, 0.0, 8);
            part.hulls(pieces.iter().map(|h| hull::transformed(h, along)));
            part.symmetry(Symmetry::revolution_flip(Vec3::Z, Vec3::X));
        }
        part
    }
}

pub fn heat_shrink(rng: &mut Rng) -> Part {
    HeatShrink::sample(rng).build(rng)
}
