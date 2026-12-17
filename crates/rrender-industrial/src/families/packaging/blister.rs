use glam::{Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;

use super::loft::{RoundRect, fillets, loft, offset_profile, shelves};
use crate::mesh::{Shape, triangulate};
use crate::metric::MM;
use crate::{Part, hull};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BlisterSheet {
    pub name: &'static str,
    pub color: Vec3,
    pub clear: bool,
}

impl BlisterSheet {
    pub fn draw(rng: &mut Rng) -> Self {
        match rng.below(20) {
            0..=6 => Self { name: "APET clear", color: Vec3::new(0.96, 0.97, 0.97), clear: true },
            7 | 8 => Self { name: "PETG clear", color: Vec3::new(0.95, 0.97, 0.96), clear: true },
            9..=14 => Self { name: "PS conductive black", color: Vec3::splat(rng.range(&(0.02..0.04))), clear: false },
            15 | 16 => Self { name: "HIPS white", color: Vec3::new(0.78, 0.78, 0.76), clear: false },
            17 => Self { name: "HIPS gray", color: Vec3::splat(0.3), clear: false },
            _ => Self { name: "PET blue tint", color: Vec3::new(0.75, 0.86, 0.97), clear: true },
        }
    }

    fn material(&self, rng: &mut Rng) -> Material {
        if self.clear {
            Material::glass(1.57).absorption(self.color, rng.range(&(0.01..0.04))).roughness(rng.range(&(0.02..0.08)))
        } else {
            Material::plastic(self.color, rng.range(&(0.25..0.45))).clearcoat(0.1, 0.2)
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BlisterCavity {
    pub mouth: RoundRect,
    pub depth: f32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Footprint {
    pub size: Vec2,
    pub depth: f32,
    pub round: bool,
}

#[derive(Clone, Debug)]
pub struct BlisterTray {
    pub size: Vec2,
    pub corner: f32,
    pub thickness: f32,
    pub skirt: f32,
    pub draft: f32,
    pub stacking: bool,
    pub cavities: Vec<BlisterCavity>,
    pub sheet: BlisterSheet,
}

const SIZES: &[(f32, f32)] = &[(196.0, 146.0), (297.0, 197.0), (297.0, 197.0), (396.0, 296.0), (396.0, 296.0), (596.0, 396.0)];

impl BlisterTray {
    pub fn sample(rng: &mut Rng) -> Self {
        if rng.chance(0.3) {
            let n = rng.count(&(3..10));
            let parts: Vec<Footprint> = (0..n)
                .map(|_| {
                    let round = rng.chance(0.35);
                    let a = rng.log_range(&(12.0..90.0)) * MM;
                    let size = if round { Vec2::splat(a) } else { Vec2::new(a, a * rng.range(&(0.25..1.0))) };
                    Footprint { size, depth: rng.range(&(6.0..30.0)) * MM, round }
                })
                .collect();
            return Self::kit(&parts, rng);
        }
        let (x, z) = *rng.choose(SIZES);
        let size = Vec2::new(x, z) * MM;
        let round = rng.chance(0.35);
        let a = rng.log_range(&(14.0..80.0)) * MM;
        let footprint = if round { Vec2::splat(a) } else { Vec2::new(a, a * rng.range(&(0.35..1.0))) };
        let depth = rng.range(&(8.0..(0.25 * size.y / MM).min(60.0))) * MM;
        Self::grid(size, Footprint { size: footprint, depth, round }, rng)
    }

    pub fn grid(size: Vec2, part: Footprint, rng: &mut Rng) -> Self {
        let mut tray = Self::blank(size, rng);
        let mouth = tray.mouth_for(&part, rng);
        let gap = tray.gap(part.depth, rng);
        let margin = 0.5 * gap + rng.range(&(8.0..16.0)) * MM;
        let pitch = mouth.size() + Vec2::splat(gap);
        let n = ((size - Vec2::splat(2.0 * margin) + Vec2::splat(gap)) / pitch).floor().max(Vec2::ONE);
        let (cols, rows) = (n.x as u32, n.y as u32);
        let first = -0.5 * pitch * (n - Vec2::ONE);
        for c in 0..cols {
            for r in 0..rows {
                let center = first + pitch * Vec2::new(c as f32, r as f32);
                tray.cavities.push(BlisterCavity { mouth: RoundRect { center, ..mouth }, depth: part.depth });
            }
        }
        tray.size = tray.size.max(mouth.size() + Vec2::splat(2.0 * margin));
        tray
    }

    pub fn kit(parts: &[Footprint], rng: &mut Rng) -> Self {
        let mut tray = Self::blank(Vec2::ZERO, rng);
        let mouths: Vec<RoundRect> = parts.iter().map(|p| tray.mouth_for(p, rng)).collect();
        let deepest = parts.iter().map(|p| p.depth).fold(0.0, f32::max);
        let gap = tray.gap(deepest, rng);
        let margin = rng.range(&(8.0..14.0)) * MM;
        let sizes: Vec<Vec2> = mouths.iter().map(|m| m.size()).collect();
        let fit = |width: f32| shelves(&sizes, width - 2.0 * margin, gap);
        let standard = SIZES.iter().map(|&(x, z)| Vec2::new(x, z) * MM).find(|s| {
            let (_, used) = fit(s.x);
            used.y <= s.y - 2.0 * margin && used.x <= s.x - 2.0 * margin
        });
        let size = match standard {
            Some(s) => s,
            None => {
                let total: f32 = sizes.iter().map(|s| (s.x + gap) * (s.y + gap)).sum();
                let width = (1.5 * total.sqrt()).max(sizes.iter().map(|s| s.x).fold(0.0, f32::max) + 2.0 * gap) + 2.0 * margin;
                let (_, used) = fit(width);
                Vec2::new(width, used.y + 2.0 * margin)
            }
        };
        let (centers, used) = fit(size.x);
        let origin = -0.5 * Vec2::new(size.x - 2.0 * margin, used.y);
        for (i, m) in mouths.iter().enumerate() {
            let c = origin + centers[i];
            tray.cavities.push(BlisterCavity { mouth: RoundRect { center: c, ..*m }, depth: parts[i].depth });
        }
        tray.size = size;
        tray
    }

    fn blank(size: Vec2, rng: &mut Rng) -> Self {
        let sheet = BlisterSheet::draw(rng);
        Self {
            size,
            corner: rng.range(&(6.0..20.0)) * MM,
            thickness: rng.range(&(0.4..1.0)) * MM,
            skirt: rng.range(&(4.0..10.0)) * MM,
            draft: rng.range(&(3.0f32..8.0)).to_radians(),
            stacking: rng.chance(0.5),
            cavities: Vec::new(),
            sheet,
        }
    }

    fn mouth_for(&self, part: &Footprint, rng: &mut Rng) -> RoundRect {
        let ledge = if self.ledge(part.depth) { Self::LEDGE } else { 0.0 };
        let floor = part.size + Vec2::splat(2.0 * rng.range(&(1.0..2.5)) * MM);
        let size = floor + Vec2::splat(2.0 * (part.depth * self.draft.tan() + self.edge_round() + ledge));
        let radius = if part.round { 0.5 * size.min_element() } else { (0.2 * size.min_element()).clamp(2.0 * MM, 8.0 * MM) };
        RoundRect::new(Vec2::ZERO, size, radius)
    }

    fn gap(&self, depth: f32, rng: &mut Rng) -> f32 {
        (0.25 * depth).max(3.0 * MM) + rng.range(&(2.0..6.0)) * MM
    }

    fn edge_round(&self) -> f32 {
        (2.0 * self.thickness).max(1.0 * MM)
    }

    pub fn top(&self) -> f32 {
        self.cavities.iter().map(|c| c.depth).fold(self.skirt, f32::max) + self.thickness
    }

    pub fn floor(&self, i: usize) -> Vec3 {
        let c = &self.cavities[i];
        Vec3::new(c.mouth.center.x, self.top() - c.depth, c.mouth.center.y)
    }

    fn section(&self, c: &BlisterCavity) -> Vec<Vec2> {
        let top = self.top();
        let d = c.depth;
        let slope = self.draft.tan();
        let r_top = self.edge_round();
        let r_floor = (0.15 * d).clamp(1.5 * MM, 4.0 * MM);
        let mut points = vec![Vec2::new(-2.0 * MM, top), Vec2::new(0.0, top)];
        let mut radii = vec![0.0, r_top];
        if self.ledge(d) {
            let ds = 0.3 * d;
            points.extend([Vec2::new(ds * slope, top - ds), Vec2::new(ds * slope + Self::LEDGE, top - ds)]);
            radii.extend([0.8 * MM, 0.8 * MM]);
        }
        let last = points[points.len() - 1];
        let inset = last.x + (last.y - (top - d)) * slope;
        let end = (inset + r_floor + 0.5 * MM).min(0.9 * c.mouth.half.min_element());
        points.extend([Vec2::new(inset, top - d), Vec2::new(end.max(inset + 0.1 * MM), top - d)]);
        radii.extend([r_floor, 0.0]);
        fillets(&points, &radii, 3)
    }

    const LEDGE: f32 = 1.2 * MM;

    fn ledge(&self, depth: f32) -> bool {
        self.stacking && depth > 12.0 * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let t = self.thickness;
        let top = self.top();
        let outer = RoundRect::new(Vec2::ZERO, self.size, self.corner);
        let mut s = Shape::new();
        let mut top_holes = Vec::new();
        let mut bottom_holes = Vec::new();
        for c in &self.cavities {
            let arc = ((c.mouth.radii.iter().copied().fold(0.0, f32::max) / MM).sqrt() * 1.6).clamp(2.0, 8.0) as u32;
            let profile = self.section(c);
            let under = offset_profile(&profile, t);
            let loops = |p: &[Vec2]| -> Vec<(RoundRect, f32)> { p[1..].iter().map(|q| (c.mouth.inset(q.x), q.y)).collect() };
            let (mut face, mut back) = (loops(&profile), loops(&under));
            top_holes.push(face[0].0.points(arc).into_iter().rev().collect::<Vec<_>>());
            bottom_holes.push(back[0].0.points(arc).into_iter().rev().collect::<Vec<_>>());
            face.push((RoundRect::point(c.mouth.center), profile.last().unwrap().y));
            back.push((RoundRect::point(c.mouth.center), under.last().unwrap().y));
            back.reverse();
            s.append(&loft(&face, arc));
            s.append(&loft(&back, arc));
        }
        let flare = self.skirt * rng.range(&(0.05..0.15));
        let foot = rng.range(&(0.0..3.0)) * MM;
        let mut skirt = vec![Vec2::new(-2.0 * MM, top), Vec2::new(0.0, top), Vec2::new(flare, top - self.skirt)];
        let mut radii = vec![0.0, rng.range(&(1.5..3.0)) * MM, 0.0];
        if foot > 0.5 * MM {
            radii[2] = 0.8 * MM;
            skirt.push(Vec2::new(flare + foot, top - self.skirt));
        }
        let skirt = fillets(&skirt, &radii, 4);
        let skirt_under = offset_profile(&skirt, t);
        let arc = 6;
        let edge = |p: &Vec2| (outer.inset(-p.x), p.y);
        let mut rim: Vec<(RoundRect, f32)> = skirt_under[1..].iter().map(edge).collect();
        rim.extend(skirt[1..].iter().rev().map(edge));
        s.append(&loft(&rim, arc));
        let mut land = Shape::new();
        for (outline, holes, y, up) in [(rim.last().unwrap().0, &top_holes, top, true), (rim[0].0, &bottom_holes, skirt_under[1].y, false)]
        {
            let (points, tris) = triangulate(&outline.points(arc), holes);
            land.face(points.iter().map(|p| (Vec3::new(p.x, y, p.y), *p)), &tris, !up);
        }

        let kit = self.cavities.windows(2).any(|w| w[0].mouth.size() != w[1].mouth.size());
        let mut part = Part::new(
            "blister_tray",
            format!(
                "{} {:.0}×{:.0}, {} cavities{}, {} {:.1} mm",
                if kit { "Kit blister tray" } else { "Blister tray" },
                self.size.x / MM,
                self.size.y / MM,
                self.cavities.len(),
                if kit {
                    String::new()
                } else {
                    format!(" {:.0}×{:.0}", self.cavities[0].mouth.size().x / MM, self.cavities[0].mouth.size().y / MM)
                },
                self.sheet.name,
                t / MM,
            ),
        );
        let m = part.material(self.sheet.material(rng));
        part.add_creased(m, &s, 40.0);
        part.add(m, &land);
        let reach = outer.inset(-(flare + foot + t));
        let skirt_bottom = top - self.skirt - t;
        part.hull(hull::cuboid(Vec3::new(reach.min().x, skirt_bottom, reach.min().y), Vec3::new(reach.max().x, top, reach.max().y)));
        if self.cavities.len() <= 24 {
            for c in &self.cavities {
                let floor = top - c.depth - t;
                if floor < skirt_bottom {
                    let (lo, hi) = (c.mouth.min(), c.mouth.max());
                    part.hull(hull::cuboid(Vec3::new(lo.x, floor, lo.y), Vec3::new(hi.x, skirt_bottom + t, hi.y)));
                }
            }
        } else {
            let lo = self.cavities.iter().fold(Vec2::splat(f32::MAX), |a, c| a.min(c.mouth.min()));
            let hi = self.cavities.iter().fold(Vec2::splat(f32::MIN), |a, c| a.max(c.mouth.max()));
            part.hull(hull::cuboid(Vec3::new(lo.x, 0.0, lo.y), Vec3::new(hi.x, skirt_bottom + t, hi.y)));
        }
        part
    }
}

pub fn blister_tray(rng: &mut Rng) -> Part {
    BlisterTray::sample(rng).build(rng)
}
