use std::f32::consts::FRAC_PI_2;

use glam::{Affine3A, Vec2, Vec3, Vec3A};
use rrender_model::Rng;
use rrender_model::{FinishLayer, Mask, Material};

use super::loft::{RoundRect, block, contour, fillets, loft_open, shelves};
use crate::families::handling::shapes::{ChamferedHole, plate};
use crate::families::molded::{Color, Resin};
use crate::mesh::{Shape, arc as arc_points, prism, rounded_rect};
use crate::metric::MM;
use crate::sdf::Sdf2;
use crate::{Part, hull};

#[derive(Clone, Copy, Debug)]
pub struct KittingTray {
    pub size: Vec2,
    pub height: f32,
    pub wall: f32,
    pub draft: f32,
    pub resin: Resin,
    pub ribs: bool,
    pub handles: bool,
}

const FOOTPRINTS: &[((f32, f32), &[f32])] =
    &[((300.0, 200.0), &[50.0, 75.0, 120.0]), ((400.0, 300.0), &[75.0, 120.0]), ((600.0, 400.0), &[75.0, 120.0])];

impl KittingTray {
    const FOOT: f32 = 6.0 * MM;
    const RIM: f32 = 5.0 * MM;

    pub fn sample(rng: &mut Rng) -> Self {
        let ((x, z), heights) = *rng.choose(FOOTPRINTS);
        let height = *rng.choose(heights) * MM;
        Self::new(Vec2::new(x, z) * MM, height, rng)
    }

    pub fn new(size: Vec2, height: f32, rng: &mut Rng) -> Self {
        let color = match rng.below(10) {
            0..=2 => Color { name: "RAL 7001 gray", rgb: Vec3::new(0.36, 0.39, 0.41), translucent: false },
            3 | 4 => Color { name: "RAL 5012 blue", rgb: Vec3::new(0.05, 0.25, 0.52), translucent: false },
            5 | 6 => Color { name: "black ESD", rgb: Vec3::splat(0.025), translucent: false },
            7 => Color { name: "red", rgb: Vec3::new(0.5, 0.05, 0.04), translucent: false },
            8 => Color { name: "yellow", rgb: Vec3::new(0.8, 0.6, 0.05), translucent: false },
            _ => Color { name: "green", rgb: Vec3::new(0.1, 0.35, 0.12), translucent: false },
        };
        Self {
            size,
            height,
            wall: rng.range(&(2.2..3.0)) * MM,
            draft: rng.range(&(1.0f32..2.0)).to_radians(),
            resin: Resin { name: "PP", color, filled: false },
            ribs: rng.chance(0.7),
            handles: height >= 74.0 * MM && rng.chance(0.8),
        }
    }

    pub fn floor(&self) -> f32 {
        Self::FOOT + self.wall
    }

    fn outer_inset(&self, y: f32) -> f32 {
        Self::RIM + (self.height - self.wall - y) * self.draft.tan()
    }

    pub fn inner(&self) -> Vec2 {
        self.size - Vec2::splat(2.0 * (self.outer_inset(self.floor()) + self.wall))
    }

    pub fn stack_pitch(&self) -> f32 {
        self.height - Self::FOOT
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let KittingTray { size, height: h, wall: t, resin, ribs, handles, .. } = *self;
        let foot = Self::FOOT;
        let floor = self.floor();
        let under_rim = h - t;
        let lip = rng.range(&(7.0..11.0)) * MM;
        let u_o = |y: f32| self.outer_inset(y);
        let u_i = |y: f32| self.outer_inset(y) + t;
        let u_f = u_o(foot) + 1.5 * MM;
        let corner = (rng.range(&(10.0..18.0)) * MM).max(u_f + t + 3.0 * MM);
        let outline = RoundRect::new(Vec2::ZERO, size, corner);
        let slot = handles.then(|| {
            let (len, tall) = ((rng.range(&(90.0..115.0)) * MM).min(size.y - 2.0 * corner - 20.0 * MM), rng.range(&(24.0..30.0)) * MM);
            (len, tall, h - lip - 0.5 * tall - rng.range(&(4.0..8.0)) * MM)
        });
        let (yb, yt) = match slot {
            Some((_, tall, y)) => (y - 0.5 * tall - 3.0 * MM, y + 0.5 * tall + 3.0 * MM),
            None => (0.5 * (floor + h), 0.5 * (floor + h) + 1.0 * MM),
        };
        let band_out = [Vec2::new(u_o(yb), yb), Vec2::new(u_o(yt), yt)];
        let band_in = [Vec2::new(u_i(yt), yt), Vec2::new(u_i(yb), yb)];
        let points = [
            Vec2::new(u_f + t + 4.0 * MM, foot),
            Vec2::new(u_f + t, foot),
            Vec2::new(u_f + t, 0.0),
            Vec2::new(u_f, 0.0),
            Vec2::new(u_f, foot),
            Vec2::new(u_o(foot), foot),
            band_out[0],
            band_out[1],
            Vec2::new(u_o(under_rim), under_rim),
            Vec2::new(t, under_rim),
            Vec2::new(t, h - lip),
            Vec2::new(0.0, h - lip),
            Vec2::new(0.0, h),
            Vec2::new(u_i(h), h),
            band_in[0],
            band_in[1],
            Vec2::new(u_i(floor), floor),
            Vec2::new(u_i(floor) + 4.0 * MM, floor),
        ];
        let radii = [0.0, 0.0, 0.6, 1.0, 0.6, 2.5, 0.0, 0.0, 1.0, 1.0, 0.6, 0.8, 1.2, 1.5, 0.0, 0.0, 3.0, 0.0].map(|r| r * MM);
        let section = fillets(&points, &radii, 3);
        let at = |p: Vec2| section.iter().position(|q| *q == p).unwrap();
        let loop_of = |p: &Vec2| (outline.inset(p.x), p.y);
        let mut loops = vec![(RoundRect::point(Vec2::ZERO), foot)];
        loops.extend(section.iter().map(loop_of));
        loops.push((RoundRect::point(Vec2::ZERO), floor));
        let arc = 6;
        let ends = RoundRect::end_edges(arc);
        let (out_band, in_band) = (at(band_out[0]) + 1, at(band_in[0]) + 1);
        let skip = |strip: usize, edge: usize| slot.is_some() && (strip == out_band || strip == in_band) && ends.contains(&edge);
        let split_at = in_band;
        let outside = loft_open(&loops[..=split_at], arc, skip);
        let inside = loft_open(&loops[split_at..], arc, |s, e| skip(s + split_at, e));
        let mut extra = Shape::new();
        if let Some((len, tall, y)) = slot {
            let z = 0.5 * size.y - corner;
            let wall = [Vec2::new(-z, yb), Vec2::new(z, yb), Vec2::new(z, yt), Vec2::new(-z, yt)];
            let r = 0.5 * tall;
            let mut hole = arc_points(Vec2::new(0.5 * len - r, y), r, -FRAC_PI_2, FRAC_PI_2, 10);
            hole.extend(arc_points(Vec2::new(-0.5 * len + r, y), r, FRAC_PI_2, 3.0 * FRAC_PI_2, 10));
            let panel = prism(&wall, &[hole], 0.0, 1.0, 0.0);
            for side in [1.0f32, -1.0] {
                let hx = 0.5 * size.x;
                let s = panel.clone().deform(|p| Vec3::new(side * (hx - u_o(p.y) - p.z * t), p.y, p.x));
                extra.append(&if side > 0.0 { s } else { s.flipped() });
            }
        }
        if ribs {
            let spacing = rng.range(&(45.0..65.0)) * MM;
            let (rib, depth) = (1.6 * MM, Self::RIM - t - 0.4 * MM);
            let y0 = foot + 3.0 * MM;
            let rib_box = |along: f32| {
                crate::mesh::cuboid(Vec3::new(along - 0.5 * rib, y0, -0.5 * MM), Vec3::new(along + 0.5 * rib, under_rim, depth))
            };
            let straight = |half: f32| half - corner;
            for (axis, half_along, half_across) in [(0, 0.5 * size.x, 0.5 * size.y), (1, 0.5 * size.y, 0.5 * size.x)] {
                let n = ((2.0 * straight(half_along) / spacing) as u32).max(1);
                for k in 0..=n {
                    let along = -straight(half_along) + 2.0 * straight(half_along) * k as f32 / n as f32;
                    if axis == 1 && slot.is_some_and(|(len, ..)| along.abs() < 0.5 * len + 6.0 * MM) {
                        continue;
                    }
                    for side in [1.0f32, -1.0] {
                        let s = rib_box(along).deform(|p| {
                            let across = side * (half_across - u_o(p.y) + p.z);
                            if axis == 0 { Vec3::new(p.x, p.y, across) } else { Vec3::new(across, p.y, p.x) }
                        });
                        let mirrored = (axis == 0) != (side > 0.0);
                        extra.append(&if mirrored { s.flipped() } else { s });
                    }
                }
            }
        }
        let under = size - Vec2::splat(2.0 * (u_f + t));
        let pitch = rng.range(&(40.0..70.0)) * MM;
        let (nx, nz) = ((under.x / pitch) as u32, (under.y / pitch) as u32);
        for k in 1..nx.max(1) {
            let x = -0.5 * under.x + under.x * k as f32 / nx as f32;
            extra.append(&block(Vec2::new(x - 0.6 * t, -0.5 * under.y), Vec2::new(x + 0.6 * t, 0.5 * under.y), 1.5 * MM, foot + 0.3 * t));
        }
        for k in 1..nz.max(1) {
            let z = -0.5 * under.y + under.y * k as f32 / nz as f32;
            extra.append(&block(Vec2::new(-0.5 * under.x, z - 0.6 * t), Vec2::new(0.5 * under.x, z + 0.6 * t), 1.5 * MM, foot + 0.3 * t));
        }

        let mut part = Part::new(
            "kitting_tray",
            format!(
                "Kitting tray {:.0}×{:.0}×{:.0}, {}{}",
                size.x / MM,
                size.y / MM,
                h / MM,
                resin.designation(),
                if handles { ", hand openings" } else { "" }
            ),
        );
        let outer = part.material(resin.textured(rng));
        let inner = part.material(resin.polished(rng));
        part.add(outer, &outside);
        part.add(outer, &extra);
        part.add(inner, &inside);
        let (hx, hz) = (0.5 * size.x, 0.5 * size.y);
        let w = u_i(foot);
        part.hulls([
            hull::cuboid(Vec3::new(-hx + u_f, 0.0, -hz + u_f), Vec3::new(hx - u_f, floor, hz - u_f)),
            hull::cuboid(Vec3::new(-hx, foot, -hz), Vec3::new(hx, h, -hz + w)),
            hull::cuboid(Vec3::new(-hx, foot, hz - w), Vec3::new(hx, h, hz)),
            hull::cuboid(Vec3::new(-hx, foot, -hz), Vec3::new(-hx + w, h, hz)),
            hull::cuboid(Vec3::new(hx - w, foot, -hz), Vec3::new(hx, h, hz)),
        ]);
        part
    }
}

pub fn kitting_tray(rng: &mut Rng) -> Part {
    KittingTray::sample(rng).build(rng)
}

#[derive(Clone, Debug, PartialEq)]
pub enum Outline {
    Rect { size: Vec2, radius: f32 },
    Circle { radius: f32 },
    Slot { length: f32, radius: f32 },
    Polygon(Vec<Vec2>),
}

impl Outline {
    pub fn size(&self) -> Vec2 {
        match self {
            Outline::Rect { size, .. } => *size,
            Outline::Circle { radius } => Vec2::splat(2.0 * radius),
            Outline::Slot { length, radius } => Vec2::new(length + 2.0 * radius, 2.0 * radius),
            Outline::Polygon(points) => {
                let (lo, hi) = points.iter().fold((Vec2::MAX, Vec2::MIN), |(lo, hi), &p| (lo.min(p), hi.max(p)));
                hi - lo
            }
        }
    }

    fn sdf(&self, at: Vec2) -> Sdf2 {
        match self {
            Outline::Rect { size, radius } => Sdf2::rect(at, *size, *radius),
            Outline::Circle { radius } => Sdf2::circle(at, *radius),
            Outline::Slot { length, radius } => Sdf2::slot(at - Vec2::X * 0.5 * length, at + Vec2::X * 0.5 * length, *radius),
            Outline::Polygon(points) => Sdf2::polygon(&points.iter().map(|&p| p + at).collect::<Vec<_>>()),
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Cutout {
    pub outline: Outline,
    pub center: Vec2,
    pub depth: f32,
    pub notches: Vec<Vec2>,
    pub notch_radius: f32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FoamColor {
    pub name: &'static str,
    pub rgb: Vec3,
}

#[derive(Clone, Debug)]
pub struct FoamInsert {
    pub size: Vec2,
    pub height: f32,
    pub top_layer: f32,
    pub top: FoamColor,
    pub base: FoamColor,
    pub cutouts: Vec<Cutout>,
}

const FOAM_COLORS: &[FoamColor] = &[
    FoamColor { name: "blue", rgb: Vec3::new(0.04, 0.16, 0.5) },
    FoamColor { name: "red", rgb: Vec3::new(0.55, 0.05, 0.04) },
    FoamColor { name: "yellow", rgb: Vec3::new(0.85, 0.65, 0.05) },
    FoamColor { name: "orange", rgb: Vec3::new(0.8, 0.28, 0.03) },
    FoamColor { name: "green", rgb: Vec3::new(0.08, 0.4, 0.12) },
    FoamColor { name: "gray", rgb: Vec3::new(0.35, 0.36, 0.37) },
];

impl FoamInsert {
    pub fn sample(rng: &mut Rng) -> Self {
        let tray = KittingTray::sample(rng);
        let height = rng.range(&(20.0..(tray.height - tray.floor() - 5.0 * MM).clamp(25.0 * MM, 60.0 * MM) / MM)) * MM;
        let n = rng.count(&(3..12));
        let outlines: Vec<(Outline, f32)> = (0..n)
            .map(|_| {
                let a = rng.log_range(&(12.0..110.0)) * MM;
                let outline = match rng.below(4) {
                    0 => Outline::Circle { radius: 0.5 * a.min(70.0 * MM) },
                    1 => Outline::Slot { length: a, radius: rng.range(&(4.0..14.0)) * MM },
                    2 => {
                        let (r0, r1, w) = (rng.range(&(8.0..16.0)) * MM, rng.range(&(6.0..12.0)) * MM, rng.range(&(4.0..8.0)) * MM);
                        let l = a.max(4.0 * r0);
                        let mut p = Vec::new();
                        for k in 0..=12 {
                            let q = std::f32::consts::PI * (0.5 + k as f32 / 12.0);
                            p.push(Vec2::new(-0.5 * l, 0.0) + Vec2::from_angle(q) * r0);
                        }
                        for k in 0..=12 {
                            let q = std::f32::consts::PI * (1.5 + k as f32 / 12.0);
                            p.push(Vec2::new(0.5 * l, 0.0) + Vec2::from_angle(q) * r1);
                        }
                        let mut outline = vec![p[12], Vec2::new(-0.5 * l + r0 * 0.6, -0.5 * w), Vec2::new(0.5 * l - r1 * 0.6, -0.5 * w)];
                        outline.extend_from_slice(&p[13..]);
                        outline.extend([Vec2::new(0.5 * l - r1 * 0.6, 0.5 * w), Vec2::new(-0.5 * l + r0 * 0.6, 0.5 * w)]);
                        outline.extend_from_slice(&p[..12]);
                        Outline::Polygon(outline)
                    }
                    _ => Outline::Rect { size: Vec2::new(a, a * rng.range(&(0.3..1.0))), radius: rng.range(&(1.0..6.0)) * MM },
                };
                (outline, rng.range(&(0.25..0.7)) * height)
            })
            .collect();
        let (insert, _) = Self::kit(tray.inner() - Vec2::splat(1.0 * MM), height, &outlines, rng);
        insert
    }

    pub fn kit(size: Vec2, height: f32, outlines: &[(Outline, f32)], rng: &mut Rng) -> (Self, Vec<Option<usize>>) {
        let notch_radius = rng.range(&(9.0..13.0)) * MM;
        let gap = notch_radius + rng.range(&(4.0..8.0)) * MM;
        let sheet = *rng.choose(&[5.0, 5.0, 10.0]) * MM;
        let depth_of = |d: f32| ((d / sheet - 0.05).ceil().max(1.0) * sheet).min(height - 5.0 * MM);
        let sizes: Vec<Vec2> = outlines.iter().map(|(o, _)| o.size()).collect();
        let (centers, used) = shelves(&sizes, size.x, gap);
        let shift = -0.5 * size + Vec2::new(0.0, 0.5 * (size.y - used.y).max(0.0));
        let mut cutouts = Vec::new();
        let mut placed = Vec::new();
        for (i, (outline, depth)) in outlines.iter().enumerate() {
            let c = centers[i];
            let s = sizes[i];
            let fits = c.y + 0.5 * s.y <= size.y - 0.5 * gap && c.x - 0.5 * s.x >= 0.0 && c.x + 0.5 * s.x <= size.x;
            if !fits {
                placed.push(None);
                continue;
            }
            let notches = if s.x >= s.y {
                vec![Vec2::new(0.0, 0.5 * s.y), Vec2::new(0.0, -0.5 * s.y)]
            } else {
                vec![Vec2::new(0.5 * s.x, 0.0), Vec2::new(-0.5 * s.x, 0.0)]
            };
            let notches = if rng.chance(0.5) { notches[..1].to_vec() } else { notches };
            placed.push(Some(cutouts.len()));
            cutouts.push(Cutout { outline: outline.clone(), center: c + shift, depth: depth_of(*depth), notches, notch_radius });
        }
        let black = FoamColor { name: "black", rgb: Vec3::splat(0.03) };
        let (top, base, top_layer) = if rng.chance(0.6) {
            (*rng.choose(FOAM_COLORS), black, rng.range(&(3.0..6.0)) * MM)
        } else {
            let c = if rng.chance(0.5) { black } else { *rng.choose(FOAM_COLORS) };
            (c, c, 0.0)
        };
        (Self { size, height, top_layer, top, base, cutouts }, placed)
    }

    pub fn floor(&self, i: usize) -> f32 {
        self.height - self.cutouts[i].depth
    }

    fn hole(&self, i: usize) -> Vec<Vec2> {
        let c = &self.cutouts[i];
        let mut shape = c.outline.sdf(c.center);
        if c.notches.is_empty()
            && let Outline::Polygon(points) = &c.outline
        {
            return points.iter().map(|&p| p + c.center).collect();
        }
        for &n in &c.notches {
            shape = shape.union(Sdf2::circle(c.center + n, c.notch_radius));
        }
        contour(&shape, 0.4 * MM)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let h = self.height;
        let edge = rng.range(&(0.8..2.0)) * MM;
        let holes: Vec<Vec<Vec2>> = (0..self.cutouts.len()).map(|i| self.hole(i)).collect();
        let seam = h - self.top_layer;
        let mut levels: Vec<f32> = (0..self.cutouts.len()).map(|i| self.floor(i)).chain([0.0, seam, h]).collect();
        levels.sort_by(f32::total_cmp);
        levels.dedup_by(|a, b| (*a - *b).abs() < 0.2 * MM);
        let corner = rng.range(&(2.0..8.0)) * MM;
        let outline = rounded_rect(self.size, corner);
        let two_tone = self.top_layer > 0.0;
        let mut part = Part::new(
            "foam_insert",
            format!(
                "Foam insert {:.0}×{:.0}×{:.0}, PE {}{}, {} cutouts",
                self.size.x / MM,
                self.size.y / MM,
                h / MM,
                self.top.name,
                if two_tone { format!(" on {}", self.base.name) } else { String::new() },
                self.cutouts.len()
            ),
        );
        let foam = |rng: &mut Rng, c: Vec3| {
            Material::plastic(c, rng.range(&(0.75..0.9)))
                .with_finish(FinishLayer { bump: rng.range(&(0.2..0.4)), ..FinishLayer::new(Mask::Noise, rng.range(&(0.0003..0.0006))) })
        };
        let top = part.material(foam(rng, self.top.rgb));
        let base = if two_tone { part.material(foam(rng, self.base.rgb)) } else { top };
        let swap = Affine3A::from_cols(Vec3A::X, Vec3A::Z, Vec3A::Y, Vec3A::ZERO);
        for pair in levels.windows(2) {
            let (y0, y1) = (pair[0], pair[1]);
            let through: Vec<ChamferedHole> = (0..self.cutouts.len())
                .filter(|&i| self.floor(i) <= y0 + 0.1 * MM)
                .map(|i| ChamferedHole { outline: holes[i].clone(), bottom: 0.0, top: if y1 >= h { 0.4 * MM } else { 0.0 } })
                .collect();
            let (bottom, top_edge) = (if y0 <= 0.0 { edge } else { 0.0 }, if y1 >= h { edge } else { 0.0 });
            let slab = plate(&outline, &through, y0, y1, bottom, top_edge).transformed(swap);
            part.add(if y0 >= seam - 0.1 * MM { top } else { base }, &slab);
        }
        let half = 0.5 * self.size;
        part.hull(hull::cuboid(Vec3::new(-half.x, 0.0, -half.y), Vec3::new(half.x, h, half.y)));
        part
    }
}

pub fn foam_insert(rng: &mut Rng) -> Part {
    FoamInsert::sample(rng).build(rng)
}
