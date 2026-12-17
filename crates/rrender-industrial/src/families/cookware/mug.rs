use std::f32::consts::{PI, TAU};

use glam::{Vec2, Vec3};
use rrender_model::{Rng, Symmetry};

use super::decor::{self, Band, Pattern};
use super::hardware::{chunk_hulls, wall_plate};
use super::shell::{self, Rim, Walls, Wobble};
use super::surface::{self, ClayTone, Glaze, GlazePick};
use super::ware::{Cuts, Place, Pooling, RimFinish, Ware, rim_name};
use super::{designation, range};
use crate::Part;
use crate::families::handling::shapes::loft;
use crate::finish::{self, Grain};
use crate::mesh::{self, Corner, Shape};
use crate::metric::MM;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum MugStyle {
    Straight,
    Diner,
    Tapered,
    Belly,
    Thrown,
    Camp,
    Barrel,
    Faceted,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum HandleShape {
    Ear,
    Loop,
    Dee,
    Pulled,
    Square,
}

#[derive(Clone, Debug)]
pub struct MugHandle {
    pub shape: HandleShape,
    pub reach: f32,
    pub top: f32,
    pub bottom: f32,
    pub width: f32,
    pub thick: f32,
    pub taper: f32,
}

#[derive(Clone, Debug)]
pub struct Mug {
    pub style: MugStyle,
    pub diameter: f32,
    pub foot_diameter: f32,
    pub height: f32,
    pub wall: f32,
    pub wall_rim: f32,
    pub belly: f32,
    pub lip_flare: f32,
    pub foot_height: f32,
    pub ribs: u32,
    pub rib_depth: f32,
    pub facets: u32,
    pub rolled_rim: f32,
    pub dip_height: Option<f32>,
    pub handle: MugHandle,
    pub glaze: GlazePick,
    pub inside_glaze: GlazePick,
    pub raw: Option<ClayTone>,
    pub rim_finish: RimFinish,
    pub pattern: Pattern,
    pub wobble: f32,
}

impl Mug {
    pub fn sample(rng: &mut Rng) -> Self {
        let style = rng.weighted(&[
            (MugStyle::Straight, 2.4),
            (MugStyle::Diner, 1.2),
            (MugStyle::Tapered, 1.6),
            (MugStyle::Belly, 1.2),
            (MugStyle::Thrown, 2.0),
            (MugStyle::Camp, 1.2),
            (MugStyle::Barrel, 0.8),
            (MugStyle::Faceted, 0.8),
        ]);
        let (d, h, wall, wall_rim, flare_foot) = Self::proportions(rng, style);
        let glaze = Self::glaze_for(rng, style);
        let inside_glaze =
            if style != MugStyle::Camp && rng.chance(0.4) { surface::pick_glaze(rng, [2.0, 0.4, 0.2, 0.3, 0.0, 0.0, 0.3]) } else { glaze };
        let raw = matches!(style, MugStyle::Thrown)
            .then_some(())
            .or_else(|| matches!(glaze.kind, Glaze::Speckled | Glaze::Reactive).then_some(()))
            .map(|_| *rng.choose(&[ClayTone::Buff, ClayTone::Toasted, ClayTone::Terracotta]));
        let dip_height = (raw.is_some() && matches!(style, MugStyle::Thrown) && rng.chance(0.6)).then(|| h * MM * range(rng, 0.2, 0.42));
        let handle = Self::handle_for(rng, style, h * MM);
        let ribs = if matches!(style, MugStyle::Barrel) { *rng.choose(&[2, 3, 4]) } else { 0 };
        Self {
            style,
            diameter: d * MM,
            foot_diameter: d * MM * flare_foot,
            height: h * MM,
            wall,
            wall_rim,
            belly: match style {
                MugStyle::Belly => range(rng, 3.0, 8.0) * MM,
                MugStyle::Barrel => range(rng, 1.5, 4.0) * MM,
                MugStyle::Thrown => range(rng, 0.5, 4.5) * MM,
                _ => 0.0,
            },
            lip_flare: if rng.chance(0.4) { range(rng, 0.5, 3.0) * MM } else { 0.0 },
            foot_height: range(rng, 0.6, 3.0) * MM,
            ribs,
            rib_depth: range(rng, 0.9, 1.8) * MM,
            facets: if style == MugStyle::Faceted { *rng.choose(&[6, 8, 10, 12]) } else { 0 },
            rolled_rim: if style == MugStyle::Camp { range(rng, 1.5, 2.6) * MM } else { 0.0 },
            dip_height,
            handle,
            rim_finish: mug_rim(rng, &glaze, style),
            pattern: mug_pattern(rng, style, &glaze, h * MM, d * MM),
            wobble: if style == MugStyle::Thrown { range(rng, 0.005, 0.016) } else { range(rng, 0.0, 0.002) },
            glaze,
            inside_glaze,
            raw,
        }
    }

    fn proportions(rng: &mut Rng, style: MugStyle) -> (f32, f32, f32, f32, f32) {
        match style {
            MugStyle::Straight => (
                range(rng, 78.0, 92.0),
                range(rng, 86.0, 108.0),
                range(rng, 3.2, 5.0) * MM,
                range(rng, 2.6, 4.0) * MM,
                range(rng, 0.92, 1.0),
            ),
            MugStyle::Diner => (
                range(rng, 80.0, 90.0),
                range(rng, 80.0, 96.0),
                range(rng, 5.5, 8.0) * MM,
                range(rng, 4.5, 6.5) * MM,
                range(rng, 0.82, 0.92),
            ),
            MugStyle::Tapered => (
                range(rng, 82.0, 98.0),
                range(rng, 88.0, 112.0),
                range(rng, 2.8, 4.2) * MM,
                range(rng, 2.2, 3.4) * MM,
                range(rng, 0.62, 0.78),
            ),
            MugStyle::Belly => (
                range(rng, 76.0, 90.0),
                range(rng, 84.0, 104.0),
                range(rng, 3.2, 4.8) * MM,
                range(rng, 2.4, 3.6) * MM,
                range(rng, 0.78, 0.92),
            ),
            MugStyle::Thrown => (
                range(rng, 78.0, 100.0),
                range(rng, 84.0, 112.0),
                range(rng, 4.5, 7.5) * MM,
                range(rng, 3.2, 5.0) * MM,
                range(rng, 0.8, 1.02),
            ),
            MugStyle::Camp => (
                range(rng, 78.0, 100.0),
                range(rng, 62.0, 92.0),
                range(rng, 1.0, 1.5) * MM,
                range(rng, 1.0, 1.4) * MM,
                range(rng, 0.94, 1.0),
            ),
            MugStyle::Barrel => (
                range(rng, 80.0, 92.0),
                range(rng, 92.0, 118.0),
                range(rng, 4.0, 6.0) * MM,
                range(rng, 3.2, 5.0) * MM,
                range(rng, 0.92, 1.0),
            ),
            MugStyle::Faceted => (
                range(rng, 78.0, 92.0),
                range(rng, 84.0, 108.0),
                range(rng, 3.4, 5.0) * MM,
                range(rng, 2.8, 3.8) * MM,
                range(rng, 0.84, 0.98),
            ),
        }
    }

    fn glaze_for(rng: &mut Rng, style: MugStyle) -> GlazePick {
        let w = match style {
            MugStyle::Diner => [3.0, 0.5, 0.2, 0.2, 0.0, 0.0, 0.3],
            MugStyle::Thrown => [0.2, 1.2, 2.0, 3.0, 0.0, 0.0, 0.8],
            MugStyle::Camp => [0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
            _ => [2.2, 1.6, 1.0, 1.2, 0.0, 0.0, 0.6],
        };
        surface::pick_glaze(rng, w)
    }

    fn handle_for(rng: &mut Rng, style: MugStyle, height: f32) -> MugHandle {
        let shape = match style {
            MugStyle::Camp => *rng.choose(&[HandleShape::Dee, HandleShape::Ear]),
            MugStyle::Thrown => HandleShape::Pulled,
            MugStyle::Barrel => *rng.choose(&[HandleShape::Ear, HandleShape::Dee]),
            MugStyle::Diner => *rng.choose(&[HandleShape::Ear, HandleShape::Dee, HandleShape::Loop]),
            _ => *rng.choose(&[HandleShape::Ear, HandleShape::Loop, HandleShape::Dee, HandleShape::Square]),
        };
        let top = height * range(rng, 0.72, 0.86);
        let bottom = height * range(rng, 0.14, 0.28);
        let (thick, width) = match style {
            MugStyle::Camp => (range(rng, 2.0, 3.4) * MM, range(rng, 9.0, 14.0) * MM),
            MugStyle::Diner => (range(rng, 9.0, 13.0) * MM, range(rng, 15.0, 22.0) * MM),
            MugStyle::Thrown => (range(rng, 6.0, 9.5) * MM, range(rng, 14.0, 22.0) * MM),
            _ => (range(rng, 6.0, 10.0) * MM, range(rng, 12.0, 20.0) * MM),
        };
        MugHandle { shape, reach: range(rng, 24.0, 36.0) * MM, top, bottom, width, thick, taper: range(rng, 0.0, 0.5) }
    }

    fn walls(&self) -> Walls {
        let (r, h, rb) = (0.5 * self.diameter, self.height, 0.5 * self.foot_diameter);
        let fh = self.foot_height;
        let mut pts = vec![
            Vec2::new(rb - 6.0 * MM, fh + 0.8 * MM),
            Vec2::new(rb - 4.0 * MM, 0.0),
            Vec2::new(rb - 0.5 * MM, 0.0),
            Vec2::new(rb + 0.3 * MM, 0.9 * fh + 1.0 * MM),
        ];
        let mut corners = vec![Corner::Sharp, Corner::Fillet(0.8 * MM), Corner::Fillet(0.7 * MM), Corner::Sharp];
        match self.style {
            MugStyle::Belly | MugStyle::Thrown | MugStyle::Barrel => {
                pts.push(Vec2::new(r + self.belly * 0.5, 0.25 * h));
                corners.push(Corner::Fillet(0.2 * h));
                pts.push(Vec2::new(r + self.belly, 0.55 * h));
                corners.push(Corner::Fillet(0.3 * h));
                pts.push(Vec2::new(r - 0.2 * self.belly, 0.9 * h));
                corners.push(Corner::Fillet(0.1 * h));
            }
            MugStyle::Tapered | MugStyle::Diner => {
                pts.push(Vec2::new(r * 0.98, 0.72 * h));
                corners.push(Corner::Fillet(0.4 * h));
            }
            _ => {
                pts.push(Vec2::new(r, 0.5 * h));
                corners.push(Corner::Fillet(0.08 * h));
            }
        }
        pts.push(Vec2::new(r + self.lip_flare, h));
        corners.push(Corner::Sharp);
        let outside = shell::profile(&pts, &corners, 2.5 * MM);
        let rim = if self.rolled_rim > 0.0 { Rim::Rolled(self.rolled_rim) } else { Rim::Round };
        let floor = fh + 1.2 * self.wall + 1.5 * MM;
        shell::walls_tapered(outside, self.wall, self.wall_rim, floor, 0.32 * rb, rim)
    }

    pub fn capacity(&self) -> f32 {
        crate::families::glassware::capacity(&self.walls().vessel.inside())
    }

    fn name_head(&self) -> &'static str {
        match self.style {
            MugStyle::Straight => "Mug",
            MugStyle::Diner => "Diner mug",
            MugStyle::Tapered => "Tapered mug",
            MugStyle::Belly => "Bellied mug",
            MugStyle::Thrown => "Hand-thrown mug",
            MugStyle::Camp => "Enamel camp mug",
            MugStyle::Barrel => "Barrel mug",
            MugStyle::Faceted => "Faceted mug",
        }
    }

    fn deformer(&self, wobble: Wobble) -> Box<dyn Fn(Shape) -> Shape> {
        let (ribs, depth, h) = (self.ribs, self.rib_depth, self.height);
        let (facets, r) = (self.facets, 0.5 * self.diameter);
        Box::new(move |shape: Shape| {
            let shape = wobble.apply(shape);
            if ribs == 0 && facets == 0 {
                return shape;
            }
            shape.deform(move |p| {
                let rho = Vec2::new(p.x, p.z).length().max(1e-6);
                let edge = (p.y / h).min(1.0 - p.y / h);
                let window = ((edge - 0.05) / 0.1).clamp(0.0, 1.0);
                let window = window * window * (3.0 - 2.0 * window);
                let mut offset = 0.0;
                if ribs > 0 {
                    let band = |k: u32| 0.14 + 0.72 * (k as f32 + 0.5) / ribs as f32;
                    offset += depth * window * (0..ribs).map(|k| (-((p.y / h - band(k)) / 0.035).powi(2)).exp()).sum::<f32>();
                }
                if facets > 0 {
                    let a = p.z.atan2(p.x).rem_euclid(TAU / facets as f32) - PI / facets as f32;
                    let flat = (PI / facets as f32).cos() / a.cos() - 1.0;
                    offset += window * flat * rho.min(r);
                }
                let scale = 1.0 + offset / rho;
                Vec3::new(p.x * scale, p.y, p.z * scale)
            })
        })
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let walls = self.walls();
        let mut part = Part::new(
            "mug",
            designation(
                format!("{} {:.0} ml, {}", self.name_head(), self.capacity() * 1e6, self.glaze.name),
                &[decor::pattern_name(&self.pattern), rim_name(self.rim_finish)],
            ),
        );
        let wobble = Wobble::thrown(rng, self.height, 0.5 * self.diameter, self.wobble);
        let deform = self.deformer(wobble);
        let inner_deform = move |shape: Shape| wobble.apply(shape);
        let foot_end = match self.dip_height {
            Some(y) => walls.section.arc_at_height((0.0, walls.rim_start), y),
            None if self.raw.is_some() => walls.section.arc_at_height((0.0, walls.rim_start), self.foot_height + 1.2 * MM),
            None => 0.0,
        };
        let cuts = Cuts { foot_end, rim_start: walls.rim_start, rim_end: walls.rim_end };
        let pooling = (self.dip_height.is_none() && matches!(self.glaze.kind, Glaze::Speckled | Glaze::Reactive)).then(|| Pooling {
            at: walls.section.length() - walls.rim_end,
            width: 0.02,
            depth: 0.25,
        });
        let ware = Ware {
            section: &walls.section,
            cuts,
            segments: if self.facets > 0 || self.ribs > 0 { 192 } else { 128 },
            outer: &self.glaze,
            inner: &self.inside_glaze,
            raw: self.raw,
            edge_wobble: if self.dip_height.is_some() { rng.range(&(1.0..2.5)) * MM } else { 0.4 * MM },
            rim: self.rim_finish,
            pattern: &self.pattern,
            place: Place::Outer,
            pooling,
            deform: &*deform,
            deform_inner: &inner_deform,
        };
        ware.add(&mut part, rng);
        part.hulls(walls.hulls(3, 10));
        self.add_handle(&mut part, rng, &walls);
        part.symmetry(Symmetry::none());
        part
    }

    fn handle_path(&self, walls: &Walls) -> Vec<Vec3> {
        let h = &self.handle;
        let (xt, xb) = (walls.radius_at(h.top), walls.radius_at(h.bottom));
        let into = (self.wall - 0.4 * MM).clamp(0.7 * MM, 6.0 * MM);
        let out = xt.max(xb) + h.reach;
        let span = h.top - h.bottom;
        let pts: Vec<Vec2> = match h.shape {
            HandleShape::Pulled => vec![
                Vec2::new(xt - into, h.top + 0.05 * span),
                Vec2::new(xt + 0.65 * h.reach, h.top + 0.1 * span),
                Vec2::new(out, h.top - 0.25 * span),
                Vec2::new(out - 0.15 * h.reach, h.bottom + 0.3 * span),
                Vec2::new(xb - into, h.bottom - 0.02 * span),
            ],
            HandleShape::Square => vec![
                Vec2::new(xt - into, h.top),
                Vec2::new(out, h.top),
                Vec2::new(out, h.bottom + 0.1 * span),
                Vec2::new(xb - into, h.bottom),
            ],
            HandleShape::Dee => vec![
                Vec2::new(xt - into, h.top),
                Vec2::new(out, h.top + 0.05 * span),
                Vec2::new(out, h.bottom - 0.05 * span),
                Vec2::new(xb - into, h.bottom),
            ],
            HandleShape::Ear | HandleShape::Loop => vec![
                Vec2::new(xt - into, h.top),
                Vec2::new(out, h.top - 0.05 * span),
                Vec2::new(out, h.bottom + 0.05 * span),
                Vec2::new(xb - into, h.bottom),
            ],
        };
        let fillet = match h.shape {
            HandleShape::Square => 0.25 * h.reach,
            HandleShape::Dee => 0.45 * h.reach,
            HandleShape::Pulled => 0.42 * h.reach,
            HandleShape::Ear | HandleShape::Loop => 0.8 * h.reach,
        };
        let corners: Vec<Corner> =
            (0..pts.len()).map(|i| if i == 0 || i == pts.len() - 1 { Corner::Sharp } else { Corner::Fillet(fillet) }).collect();
        let p = mesh::rounded(&pts, &corners, false);
        mesh::densify(&p, 2.5 * MM, false).into_iter().map(|p| p.extend(0.0)).collect()
    }

    fn handle_sizes(&self, n: usize) -> Vec<Vec2> {
        let h = &self.handle;
        (0..n)
            .map(|i| {
                let t = i as f32 / (n - 1) as f32;
                let mid = (2.0 * t - 1.0).abs();
                let attach = (((mid - 0.72) / 0.28).max(0.0)).powi(2);
                let waist = 1.0 - h.taper * (1.0 - mid.powi(2));
                let lean = if h.shape == HandleShape::Pulled { 1.0 + 0.45 * (1.0 - t).powi(3) } else { 1.0 };
                Vec2::new(0.5 * h.width * lean * waist * (1.0 + 0.55 * attach), 0.5 * h.thick * lean * (1.0 + 0.8 * attach))
            })
            .collect()
    }

    fn add_handle(&self, part: &mut Part, rng: &mut Rng, walls: &Walls) {
        let path = self.handle_path(walls);
        let sizes = self.handle_sizes(path.len());
        let power = if self.handle.shape == HandleShape::Pulled { 2.2 } else { 2.8 };
        let shape = loft(&path, &sizes, power, Vec3::Z, 18);
        let hulls = chunk_hulls(&path, &sizes, power, Vec3::Z, 9);
        let material = if self.style == MugStyle::Camp {
            surface::glaze_surface(rng, &self.glaze, Vec3::splat(0.05))
        } else {
            surface::glaze_surface(rng, &self.glaze, Vec3::new(0.7, 0.66, 0.56))
        };
        let slot = part.material(material);
        part.add(slot, &shape);
        part.hulls(hulls);
        if self.style == MugStyle::Camp {
            let steel = part.material(finish::kitchen_stainless(rng, Grain::U).1);
            for y in [self.handle.top, self.handle.bottom] {
                let x = walls.radius_at(y);
                part.add(steel, &wall_plate(x, y, 1.5 * self.handle.width, 1.2 * self.handle.width, 0.8 * MM));
            }
        }
    }
}

fn mug_rim(rng: &mut Rng, g: &GlazePick, style: MugStyle) -> RimFinish {
    if style == MugStyle::Camp {
        return RimFinish::Accent;
    }
    match g.kind {
        Glaze::Speckled | Glaze::Reactive | Glaze::Satin if rng.chance(0.75) => RimFinish::Break,
        Glaze::Porcelain if rng.chance(0.15) => *rng.choose(&[RimFinish::Gold, RimFinish::Platinum]),
        _ => RimFinish::Glaze,
    }
}

fn mug_pattern(rng: &mut Rng, style: MugStyle, g: &GlazePick, h: f32, d: f32) -> Pattern {
    let plain = match style {
        MugStyle::Thrown | MugStyle::Faceted | MugStyle::Barrel => 0.8,
        MugStyle::Camp => 0.65,
        _ => 0.5,
    };
    if rng.chance(plain) || matches!(g.kind, Glaze::Speckled) {
        return Pattern::Plain;
    }
    let ink =
        *rng.choose(&[Vec3::new(0.05, 0.1, 0.34), Vec3::new(0.38, 0.05, 0.05), Vec3::new(0.03, 0.03, 0.05), Vec3::new(0.08, 0.26, 0.2)]);
    let accent = *rng.choose(&[Vec3::new(0.62, 0.12, 0.08), Vec3::new(0.68, 0.46, 0.08), Vec3::new(0.2, 0.42, 0.6)]);
    match rng.below(5) {
        0 => Pattern::Bands(
            (0..rng.below(3) + 2)
                .map(|k| Band {
                    at: h * rng.range(&(0.08..0.18)) + 0.012 * k as f32,
                    width: rng.range(&(0.0024..0.009)),
                    color: ink,
                    wobble: rng.range(&(0.0..0.0008)),
                })
                .collect(),
        ),
        1 => Pattern::Sprigs {
            ink,
            accent,
            count: rng.below(5) as u32 + 4,
            size: rng.range(&(0.22..0.36)) * d,
            at: h * rng.range(&(0.3..0.62)),
            bands: vec![Band { at: 0.006, width: 0.002, color: ink, wobble: 0.0003 }],
        },
        2 => Pattern::Dots {
            color: ink,
            count: rng.below(16) as u32 + 10,
            rows: rng.below(4) as u32 + 2,
            radius: rng.range(&(0.002..0.005)),
            spacing: rng.range(&(0.009..0.018)),
            at: h * rng.range(&(0.1..0.3)),
        },
        3 => Pattern::Checks { color: ink, count: rng.below(10) as u32 + 10, rows: 3, height: rng.range(&(0.012..0.024)), at: 0.01 },
        _ => Pattern::Brush {
            colors: vec![ink, accent],
            width: rng.range(&(0.006..0.012)),
            wobble: rng.range(&(0.0005..0.002)),
            at: h * rng.range(&(0.15..0.4)),
        },
    }
}

pub fn mug(rng: &mut Rng) -> Part {
    Mug::sample(rng).build(rng)
}
