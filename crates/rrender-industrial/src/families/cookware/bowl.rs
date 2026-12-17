use std::f32::consts::PI;

use glam::{Vec2, Vec3};
use rrender_model::{Material, Rng, Symmetry};

use super::decor::{self, Band, Pattern};
use super::shell::{self, Rim, Walls, Wobble};
use super::surface::{self, ClayTone, Glaze, GlazePick};
use super::ware::{Cuts, Place, Pooling, RimFinish, Ware, rim_name};
use super::{designation, range};
use crate::Part;
use crate::finish::{self, Grain};
use crate::mesh::{self, Corner, Shape};
use crate::metric::MM;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum BowlStyle {
    Rice,
    Donburi,
    Cereal,
    Serving,
    Mixing,
    Melamine,
    Enamel,
    SteelMixing,
}

#[derive(Clone, Debug)]
pub struct Bowl {
    pub style: BowlStyle,
    pub diameter: f32,
    pub height: f32,
    pub wall: f32,
    pub wall_rim: f32,
    pub foot_ratio: f32,
    pub foot_height: f32,
    pub foot_width: f32,
    pub curve: f32,
    pub flare: f32,
    pub flutes: u32,
    pub flute_depth: f32,
    pub rolled_rim: f32,
    pub glaze: GlazePick,
    pub inside_glaze: GlazePick,
    pub raw: Option<ClayTone>,
    pub rim_finish: RimFinish,
    pub pattern: Pattern,
    pub pattern_inside: bool,
    pub wobble: f32,
}

impl Bowl {
    pub fn sample(rng: &mut Rng) -> Self {
        let style = rng.weighted(&[
            (BowlStyle::Rice, 2.0),
            (BowlStyle::Donburi, 1.4),
            (BowlStyle::Cereal, 3.0),
            (BowlStyle::Serving, 1.8),
            (BowlStyle::Mixing, 1.4),
            (BowlStyle::Melamine, 1.2),
            (BowlStyle::Enamel, 1.0),
            (BowlStyle::SteelMixing, 0.8),
        ]);
        let (d, h) = match style {
            BowlStyle::Rice => (range(rng, 105.0, 130.0), range(rng, 55.0, 70.0)),
            BowlStyle::Donburi => (range(rng, 140.0, 190.0), range(rng, 72.0, 96.0)),
            BowlStyle::Cereal => (range(rng, 135.0, 175.0), range(rng, 50.0, 78.0)),
            BowlStyle::Serving => (range(rng, 200.0, 290.0), range(rng, 75.0, 125.0)),
            BowlStyle::Mixing => (range(rng, 200.0, 300.0), range(rng, 95.0, 150.0)),
            BowlStyle::Melamine => (range(rng, 130.0, 200.0), range(rng, 55.0, 85.0)),
            BowlStyle::Enamel => (range(rng, 150.0, 260.0), range(rng, 60.0, 115.0)),
            BowlStyle::SteelMixing => (range(rng, 180.0, 320.0), range(rng, 75.0, 140.0)),
        };
        let (glaze, raw) = Self::glaze_for(rng, style);
        let inside_glaze = if rng.chance(0.35) && matches!(glaze.kind, Glaze::Satin | Glaze::Melamine | Glaze::Reactive) {
            surface::pick_glaze(rng, [1.5, 0.3, 0.1, 0.4, if glaze.kind == Glaze::Melamine { 3.0 } else { 0.0 }, 0.0, 0.4])
        } else {
            glaze
        };
        let (wall, wall_rim, curve, flare, flutes, flute_depth, rolled) = Self::shape(rng, style);
        let rim_finish = bowl_rim(rng, &glaze, style);
        let pattern = bowl_pattern(rng, style, d * MM, h * MM);
        Self {
            style,
            diameter: d * MM,
            height: h * MM,
            wall,
            wall_rim,
            foot_ratio: Self::foot(rng, style),
            foot_height: if style == BowlStyle::SteelMixing { 0.0 } else { range(rng, 3.0, 9.0) * MM },
            foot_width: range(rng, 3.0, 8.0) * MM,
            curve,
            flare,
            flutes,
            flute_depth,
            rolled_rim: rolled,
            pattern_inside: rng.chance(0.6),
            wobble: if matches!(glaze.kind, Glaze::Speckled | Glaze::Reactive | Glaze::Satin) {
                range(rng, 0.003, 0.012)
            } else {
                range(rng, 0.0, 0.0015)
            },
            glaze,
            inside_glaze,
            raw,
            rim_finish,
            pattern,
        }
    }

    fn glaze_for(rng: &mut Rng, style: BowlStyle) -> (GlazePick, Option<ClayTone>) {
        let weights = match style {
            BowlStyle::Rice => [2.0, 0.6, 1.2, 0.6, 0.0, 0.0, 1.2],
            BowlStyle::Donburi => [1.4, 1.2, 1.8, 0.8, 0.0, 0.0, 0.6],
            BowlStyle::Melamine => [0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
            BowlStyle::Enamel => [0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
            BowlStyle::SteelMixing => [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            _ => [1.8, 1.2, 1.4, 1.6, 0.0, 0.0, 0.5],
        };
        let g = surface::pick_glaze(rng, weights);
        let raw = matches!(g.kind, Glaze::Reactive | Glaze::Speckled | Glaze::Satin)
            .then(|| *rng.choose(&[ClayTone::Buff, ClayTone::Toasted, ClayTone::Terracotta]));
        (g, raw)
    }

    fn foot(rng: &mut Rng, style: BowlStyle) -> f32 {
        match style {
            BowlStyle::Rice | BowlStyle::Donburi => range(rng, 0.34, 0.5),
            BowlStyle::Mixing | BowlStyle::SteelMixing => range(rng, 0.42, 0.58),
            BowlStyle::Enamel => range(rng, 0.5, 0.7),
            _ => range(rng, 0.4, 0.62),
        }
    }

    fn shape(rng: &mut Rng, style: BowlStyle) -> (f32, f32, f32, f32, u32, f32, f32) {
        let flute = rng.chance(0.15);
        let (flutes, depth) = if flute && !matches!(style, BowlStyle::Enamel | BowlStyle::SteelMixing) {
            (*rng.choose(&[10, 12, 16, 20, 24]), range(rng, 0.8, 2.2) * MM)
        } else {
            (0, 0.0)
        };
        match style {
            BowlStyle::Enamel => (
                range(rng, 1.0, 1.5) * MM,
                range(rng, 1.0, 1.4) * MM,
                range(rng, 0.6, 1.2),
                range(rng, 0.0, 0.06),
                flutes,
                depth,
                range(rng, 1.8, 3.0) * MM,
            ),
            BowlStyle::SteelMixing => {
                (range(rng, 0.7, 1.2) * MM, range(rng, 0.7, 1.0) * MM, range(rng, 0.55, 0.9), 0.0, 0, 0.0, range(rng, 2.0, 3.5) * MM)
            }
            BowlStyle::Melamine => {
                (range(rng, 2.8, 4.2) * MM, range(rng, 2.2, 3.4) * MM, range(rng, 0.6, 1.1), range(rng, 0.0, 0.1), flutes, depth, 0.0)
            }
            BowlStyle::Rice => {
                (range(rng, 2.8, 4.2) * MM, range(rng, 2.0, 3.0) * MM, range(rng, 0.65, 1.0), range(rng, 0.0, 0.12), flutes, depth, 0.0)
            }
            BowlStyle::Mixing => {
                (range(rng, 5.0, 8.0) * MM, range(rng, 4.5, 7.0) * MM, range(rng, 0.55, 0.9), 0.0, flutes, depth, range(rng, 0.0, 3.0) * MM)
            }
            _ => (range(rng, 3.2, 6.0) * MM, range(rng, 2.5, 4.5) * MM, range(rng, 0.6, 1.2), range(rng, 0.0, 0.1), flutes, depth, 0.0),
        }
    }

    fn walls(&self) -> Walls {
        let (r, h) = (0.5 * self.diameter, self.height);
        let rf = self.foot_ratio * r;
        let fh = self.foot_height;
        let mut outside = Vec::new();
        if fh > 0.0 {
            let foot_pts = [
                Vec2::new(rf - self.foot_width - 1.5 * MM, fh + 0.5 * MM),
                Vec2::new(rf - self.foot_width, 0.0),
                Vec2::new(rf + 0.5 * MM, 0.0),
                Vec2::new(rf + 2.5 * MM, fh + 1.0 * MM),
            ];
            outside.extend(mesh::densify(
                &mesh::rounded(&foot_pts, &[Corner::Sharp, Corner::Fillet(0.8 * MM), Corner::Fillet(0.8 * MM), Corner::Sharp], false),
                1.2 * MM,
                false,
            ));
        } else {
            outside.push(Vec2::new(rf - 6.0 * MM, 0.0));
            outside.push(Vec2::new(rf, 0.0));
        }
        let start_y = fh + 1.0 * MM;
        let n = 40;
        for k in 1..=n {
            let t = k as f32 / n as f32;
            let span = r * (1.0 - 0.1 * self.flare) - rf - 2.5 * MM;
            let conical = ((self.curve - 0.6) / 0.6).clamp(0.0, 1.0);
            let round = Vec2::new((0.5 * PI * t).sin(), 1.0 - (0.5 * PI * t).cos());
            let line = Vec2::new(t, t);
            let along = round.lerp(line, conical);
            let x = rf + 2.5 * MM + span * along.x;
            let rise = start_y + (h - start_y) * along.y;
            let flare = self.flare * r * ((t - 0.86) / 0.14).max(0.0).powi(2);
            outside.push(Vec2::new(x + flare, rise));
        }
        let rim = if self.rolled_rim > 0.0 { Rim::Rolled(self.rolled_rim) } else { Rim::Round };
        let floor = (fh + 1.3 * self.wall).max(start_y + 2.0 * MM);
        shell::walls_tapered(outside, self.wall, self.wall_rim, floor, 0.5 * r, rim)
    }

    pub fn capacity(&self) -> f32 {
        crate::families::glassware::capacity(&self.walls().vessel.inside())
    }

    fn form_name(&self) -> &'static str {
        match self.style {
            BowlStyle::Rice => "Rice bowl",
            BowlStyle::Donburi => "Donburi bowl",
            BowlStyle::Cereal => "Cereal bowl",
            BowlStyle::Serving => "Serving bowl",
            BowlStyle::Mixing => "Mixing bowl",
            BowlStyle::Melamine => "Melamine bowl",
            BowlStyle::Enamel => "Enamel bowl",
            BowlStyle::SteelMixing => "Stainless mixing bowl",
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let walls = self.walls();
        let name = designation(
            format!("{} {:.0} mm, {}", self.form_name(), self.diameter / MM, self.glaze.name),
            &[decor::pattern_name(&self.pattern), rim_name(self.rim_finish)],
        );
        let mut part = Part::new("bowl", name);
        if self.style == BowlStyle::SteelMixing {
            self.build_steel(&mut part, rng, &walls);
        } else {
            self.build_glazed(&mut part, rng, &walls);
        }
        part.hulls(walls.hulls(3, 12));
        part.symmetry(if self.flutes > 0 { Symmetry::cyclic(Vec3::Y, self.flutes) } else { Symmetry::revolution(Vec3::Y) });
        part
    }

    fn build_steel(&self, part: &mut Part, rng: &mut Rng, walls: &Walls) {
        let brushed = finish::kitchen_stainless(rng, Grain::U).1;
        let polished: Material = finish::polished_stainless(rng);
        let slot = part.material(polished);
        let inner = part.material(brushed);
        part.add(slot, &walls.outside(160));
        part.add(slot, &walls.rim(160));
        part.add(inner, &walls.inside(160));
    }

    fn build_glazed(&self, part: &mut Part, rng: &mut Rng, walls: &Walls) {
        let section = &walls.section;
        let cuts = self.cuts(walls);
        let wobble = Wobble::thrown(rng, self.height, 0.5 * self.diameter, self.wobble);
        let inner_deform = move |shape: Shape| wobble.apply(shape);
        let (n, depth, h, r0) = (self.flutes, self.flute_depth, self.height, self.foot_ratio * 0.5 * self.diameter);
        let deform = move |shape: Shape| {
            let shape = wobble.apply(shape);
            if n == 0 {
                return shape;
            }
            shape.deform(move |p| {
                let rho = Vec2::new(p.x, p.z).length();
                if rho < r0 * 1.1 {
                    return p;
                }
                let t = ((p.y / h).clamp(0.0, 1.0) * PI).sin();
                let theta = p.z.atan2(p.x);
                let offset = depth * t * (n as f32 * theta).cos().abs();
                let scale = 1.0 + offset / rho;
                Vec3::new(p.x * scale, p.y, p.z * scale)
            })
        };
        let pooling = matches!(self.glaze.kind, Glaze::Speckled | Glaze::Reactive | Glaze::Celadon).then(|| Pooling {
            at: section.length() - cuts.rim_end,
            width: rng.range(&(0.02..0.06)),
            depth: rng.range(&(0.15..0.35)),
        });
        Ware {
            section,
            cuts,
            segments: if n > 0 { 240 } else { 160 },
            outer: &self.glaze,
            inner: &self.inside_glaze,
            raw: self.raw,
            edge_wobble: rng.range(&(0.2..0.8)) * MM,
            rim: self.rim_finish,
            pattern: &self.pattern,
            place: if self.pattern_inside { Place::Inner } else { Place::Outer },
            pooling,
            deform: &deform,
            deform_inner: &inner_deform,
        }
        .add(part, rng);
    }

    fn cuts(&self, walls: &Walls) -> Cuts {
        let foot_y = self.foot_height + 1.5 * MM;
        let foot_end = if self.raw.is_some() { walls.section.arc_at_height((0.0, walls.rim_start), foot_y) } else { 0.0 };
        Cuts { foot_end, rim_start: walls.rim_start, rim_end: walls.rim_end }
    }
}

fn bowl_rim(rng: &mut Rng, g: &GlazePick, style: BowlStyle) -> RimFinish {
    if style == BowlStyle::Enamel {
        return RimFinish::Accent;
    }
    match g.kind {
        Glaze::Speckled | Glaze::Reactive | Glaze::Satin if rng.chance(0.7) => RimFinish::Break,
        Glaze::Porcelain if rng.chance(0.18) => *rng.choose(&[RimFinish::Gold, RimFinish::Platinum]),
        _ => RimFinish::Glaze,
    }
}

fn bowl_pattern(rng: &mut Rng, style: BowlStyle, d: f32, h: f32) -> Pattern {
    let plain = match style {
        BowlStyle::Rice | BowlStyle::Donburi => 0.45,
        BowlStyle::Melamine => 0.25,
        BowlStyle::SteelMixing => 1.0,
        _ => 0.6,
    };
    if rng.chance(plain) {
        return Pattern::Plain;
    }
    let ink =
        *rng.choose(&[Vec3::new(0.04, 0.09, 0.34), Vec3::new(0.22, 0.05, 0.04), Vec3::new(0.03, 0.03, 0.05), Vec3::new(0.07, 0.25, 0.2)]);
    let accent = *rng.choose(&[Vec3::new(0.62, 0.12, 0.08), Vec3::new(0.65, 0.45, 0.1)]);
    let v_top = rng.range(&(0.008..0.018));
    let span = h * 0.9;
    match rng.below(5) {
        0 => Pattern::Bands(
            (0..rng.below(4) + 2)
                .map(|k| Band {
                    at: v_top + span * 0.09 * k as f32,
                    width: rng.range(&(0.002..0.012)),
                    color: ink,
                    wobble: rng.range(&(0.0..0.0012)),
                })
                .collect(),
        ),
        1 => Pattern::Sprigs {
            ink,
            accent,
            count: rng.below(5) as u32 + 5,
            size: rng.range(&(0.12..0.22)) * d,
            at: span * rng.range(&(0.2..0.5)),
            bands: vec![Band { at: v_top * 0.5, width: 0.002, color: ink, wobble: 0.0003 }],
        },
        2 => Pattern::Dots {
            color: ink,
            count: rng.below(20) as u32 + 12,
            rows: rng.below(3) as u32 + 2,
            radius: rng.range(&(0.0025..0.006)),
            spacing: rng.range(&(0.012..0.022)),
            at: v_top + 0.006,
        },
        3 => Pattern::Brush {
            colors: vec![ink, accent],
            width: rng.range(&(0.006..0.015)),
            wobble: rng.range(&(0.0005..0.0022)),
            at: v_top + 0.005,
        },
        _ => {
            Pattern::Checks { color: ink, count: rng.below(14) as u32 + 14, rows: 2, height: rng.range(&(0.01..0.018)), at: v_top + 0.004 }
        }
    }
}

pub fn bowl(rng: &mut Rng) -> Part {
    Bowl::sample(rng).build(rng)
}
