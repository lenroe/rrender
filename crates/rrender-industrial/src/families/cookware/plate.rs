use glam::{Vec2, Vec3};
use rrender_model::{Rng, Symmetry};

use super::decor::{self, Band, Pattern};
use super::shell::{self, Rim, Section, Walls, Wobble};
use super::surface::{self, ClayTone, Glaze, GlazePick};
use super::ware::{Cuts, Place, Pooling, RimFinish, Ware, rim_name};
use super::{designation, range};
use crate::mesh::{Corner, Shape};
use crate::metric::MM;
use crate::{Part, hull, vessel};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum PlateStyle {
    Rimmed,
    Coupe,
    Square,
    Scalloped,
    Soup,
    Melamine,
    EnamelCamp,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PlateForm {
    Dinner,
    Side,
    Soup,
    Saucer,
}

#[derive(Clone, Debug)]
pub struct Plate {
    pub style: PlateStyle,
    pub form: PlateForm,
    pub diameter: f32,
    pub height: f32,
    pub rim_width: f32,
    pub well: f32,
    pub thick: f32,
    pub edge: f32,
    pub foot_ratio: f32,
    pub foot_height: f32,
    pub foot_width: f32,
    pub lobes: u32,
    pub lobe_depth: f32,
    pub squareness: f32,
    pub glaze: GlazePick,
    pub raw_foot: Option<ClayTone>,
    pub rim_finish: RimFinish,
    pub pattern: Pattern,
    pub wobble: f32,
}

impl Plate {
    pub fn sample(rng: &mut Rng) -> Self {
        let style = rng.weighted(&[
            (PlateStyle::Rimmed, 3.0),
            (PlateStyle::Coupe, 2.4),
            (PlateStyle::Square, 1.2),
            (PlateStyle::Scalloped, 1.0),
            (PlateStyle::Soup, 1.4),
            (PlateStyle::Melamine, 1.2),
            (PlateStyle::EnamelCamp, 1.0),
        ]);
        let form = match style {
            PlateStyle::Soup => PlateForm::Soup,
            _ => *rng.choose(&[PlateForm::Dinner, PlateForm::Dinner, PlateForm::Side, PlateForm::Saucer]),
        };
        let diameter = match form {
            PlateForm::Dinner => range(rng, 250.0, 290.0),
            PlateForm::Side => range(rng, 180.0, 220.0),
            PlateForm::Soup => range(rng, 210.0, 250.0),
            PlateForm::Saucer => range(rng, 130.0, 165.0),
        } * MM;
        let (glaze, raw_foot) = plate_glaze(rng, style);
        let thick = range(rng, 3.0, 5.5) * MM * if style == PlateStyle::Melamine { 1.2 } else { 1.0 };
        let (rim_width, well, height, lobes, lobe_depth, squareness) = match style {
            PlateStyle::Rimmed => (range(rng, 0.18, 0.28), range(rng, 7.0, 13.0), range(rng, 18.0, 30.0), 0, 0.0, 0.0),
            PlateStyle::Coupe => (range(rng, 0.02, 0.08), range(rng, 6.0, 12.0), range(rng, 20.0, 34.0), 0, 0.0, 0.0),
            PlateStyle::Square => (range(rng, 0.12, 0.2), range(rng, 6.0, 12.0), range(rng, 16.0, 26.0), 0, 0.0, range(rng, 3.0, 7.0)),
            PlateStyle::Scalloped => (
                range(rng, 0.2, 0.28),
                range(rng, 7.0, 12.0),
                range(rng, 20.0, 30.0),
                *rng.choose(&[8, 10, 12, 16, 20]),
                range(rng, 0.012, 0.03),
                0.0,
            ),
            PlateStyle::Soup => (range(rng, 0.2, 0.3), range(rng, 5.0, 8.0), range(rng, 32.0, 50.0), 0, 0.0, 0.0),
            PlateStyle::Melamine => (range(rng, 0.14, 0.24), range(rng, 8.0, 13.0), range(rng, 18.0, 26.0), 0, 0.0, 0.0),
            PlateStyle::EnamelCamp => (range(rng, 0.1, 0.2), range(rng, 8.0, 14.0), range(rng, 20.0, 32.0), 0, 0.0, 0.0),
        };
        let scale = diameter / (270.0 * MM);
        let foot_height = range(rng, 2.0, 4.5) * MM * if style == PlateStyle::Melamine { 1.4 } else { 1.0 };
        let well_floor = foot_height + thick + 1.2 * MM;
        let wobble = if matches!(style, PlateStyle::Coupe) && matches!(glaze.kind, Glaze::Speckled | Glaze::Reactive | Glaze::Satin) {
            range(rng, 0.003, 0.012)
        } else {
            range(rng, 0.0, 0.002)
        };
        Self {
            style,
            form,
            diameter,
            height: height * MM * scale.powf(0.6),
            rim_width,
            well: (well * MM * scale).max(well_floor),
            thick,
            edge: range(rng, 2.0, 3.6) * MM,
            foot_ratio: range(rng, 0.38, 0.72),
            foot_height,
            foot_width: range(rng, 3.0, 7.0) * MM,
            lobes,
            lobe_depth,
            squareness,
            rim_finish: rim_for(rng, &glaze),
            pattern: plate_pattern(rng, style, &glaze, diameter, thick),
            glaze,
            raw_foot,
            wobble,
        }
    }

    fn rim_radius(&self) -> f32 {
        0.5 * self.diameter
    }

    fn top_profile(&self) -> Vec<Vec2> {
        let r = self.rim_radius();
        let (h, well) = (self.height, self.well);
        let rim_start = r * (1.0 - self.rim_width);
        let rim_drop = (h - well) * if self.style == PlateStyle::Coupe { 0.18 } else { 0.12 };
        let well_r = rim_start - if self.style == PlateStyle::Coupe { 0.3 * r } else { 0.16 * r };
        let pts = [
            Vec2::new(r - 1.2 * MM, h),
            Vec2::new(rim_start, h - rim_drop),
            Vec2::new(well_r.max(0.1 * r), well + 0.6 * MM),
            Vec2::new(0.0, well),
        ];
        let bend = if self.style == PlateStyle::Coupe { 0.42 * r } else { 0.09 * r };
        let bend2 = if self.style == PlateStyle::Coupe { 0.3 * r } else { 0.14 * r };
        shell::profile(&pts, &[Corner::Sharp, Corner::Fillet(bend), Corner::Fillet(bend2), Corner::Sharp], 3.5 * MM)
    }

    fn under_profile(&self) -> Vec<Vec2> {
        let r = self.rim_radius();
        let t = self.thick;
        let under = (self.well - t).max(self.foot_height + 0.8 * MM);
        let (rf, fw) = (self.foot_ratio * r, self.foot_width);
        let rim_start = r * (1.0 - self.rim_width);
        let mid_y = self.height - (self.height - self.well) * 0.12 - t;
        let edge = self.edge;
        let pts = vec![
            Vec2::new(0.0, under),
            Vec2::new(rf - fw - 2.0 * MM, under),
            Vec2::new(rf - fw, 0.0),
            Vec2::new(rf, 0.0),
            Vec2::new(rf + 2.5 * MM, under + 0.6 * MM),
            Vec2::new(rim_start, mid_y),
            Vec2::new(r - 1.0 * MM, self.height - 0.75 * edge),
            Vec2::new(r, self.height - 0.25 * edge),
        ];
        let corners = [
            Corner::Sharp,
            Corner::Fillet(1.5 * MM),
            Corner::Fillet(1.0 * MM),
            Corner::Fillet(1.0 * MM),
            Corner::Fillet(2.0 * MM),
            Corner::Fillet(0.1 * r),
            Corner::Fillet(1.0 * MM),
            Corner::Sharp,
        ];
        shell::profile(&pts, &corners, 3.5 * MM)
    }

    fn enamel_walls(&self) -> Walls {
        let r = self.rim_radius();
        let base = r * self.foot_ratio.max(0.5);
        let rim_start = r * (1.0 - self.rim_width);
        let outside = shell::profile(
            &[
                Vec2::new(base - 4.0 * MM, 0.0),
                Vec2::new(base + 1.0 * MM, 0.0),
                Vec2::new(rim_start, self.height - 4.0 * MM),
                Vec2::new(r - 2.0 * MM, self.height),
            ],
            &[Corner::Sharp, Corner::Fillet(0.08 * r), Corner::Fillet(0.08 * r), Corner::Sharp],
            3.5 * MM,
        );
        shell::walls(outside, 1.1 * MM, 1.3 * MM, 0.1 * r, Rim::Rolled(1.6 * MM))
    }

    fn section(&self) -> (Section, Cuts, f32) {
        if self.style == PlateStyle::EnamelCamp {
            let walls = self.enamel_walls();
            let cuts = Cuts { foot_end: 0.0, rim_start: walls.rim_start, rim_end: walls.rim_end };
            return (walls.section, cuts, walls.rim_top);
        }
        let mut pts = self.under_profile();
        let foot_index = pts.iter().position(|p| p.x > self.foot_ratio * self.rim_radius() + 3.0 * MM).unwrap_or(4);
        let rim_index = pts.len() - 1;
        pts.extend(self.top_profile());
        let section = Section::new(pts);
        let (rim_start, rim_end) = (section.arc(rim_index), section.arc(rim_index + 1));
        let cuts = Cuts { foot_end: section.arc(foot_index), rim_start, rim_end };
        (section, cuts, self.height)
    }

    fn deformer(&self, rng: &mut Rng) -> Box<dyn Fn(Shape) -> Shape> {
        let wobble = Wobble::thrown(rng, self.height.max(0.02), self.rim_radius(), self.wobble);
        let (r, lobes, depth, n) = (self.rim_radius(), self.lobes, self.lobe_depth, self.squareness);
        Box::new(move |shape: Shape| {
            let shape = wobble.apply(shape);
            if lobes == 0 && n == 0.0 {
                return shape;
            }
            shape.deform(move |p| {
                let rho = Vec2::new(p.x, p.z).length();
                if rho < 1e-6 {
                    return p;
                }
                let theta = p.z.atan2(p.x);
                let t = (rho / r).clamp(0.0, 1.0);
                let mut scale = 1.0;
                if n > 0.0 {
                    let square = 1.0 / (theta.cos().abs().powf(n) + theta.sin().abs().powf(n)).powf(1.0 / n);
                    let blend = (t * t * (3.0 - 2.0 * t)).powf(1.5);
                    scale *= 1.0 + (square - 1.0) * blend;
                }
                if lobes > 0 {
                    scale *= 1.0 + depth * t.powi(3) * (lobes as f32 * theta).cos();
                }
                let lift = if lobes > 0 { depth * 0.6 * r * t.powi(4) * (lobes as f32 * theta).cos() } else { 0.0 };
                Vec3::new(p.x * scale, p.y + lift, p.z * scale)
            })
        })
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let form = match self.style {
            PlateStyle::Square => "Square plate",
            PlateStyle::Coupe => "Coupe plate",
            PlateStyle::Scalloped => "Scalloped plate",
            PlateStyle::Melamine => "Melamine plate",
            PlateStyle::EnamelCamp => "Enamel plate",
            PlateStyle::Rimmed | PlateStyle::Soup => match self.form {
                PlateForm::Soup => "Soup plate",
                PlateForm::Side => "Side plate",
                PlateForm::Saucer => "Saucer",
                PlateForm::Dinner => "Dinner plate",
            },
        };
        let mut part = Part::new(
            "plate",
            designation(
                format!("{form} {:.0} mm, {}", self.diameter / MM, self.glaze.name),
                &[decor::pattern_name(&self.pattern), rim_name(self.rim_finish)],
            ),
        );
        let (section, cuts, rim_top) = self.section();
        let segments = if self.squareness > 0.0 || self.lobes > 0 { 240 } else { 180 };
        let deform = self.deformer(rng);
        let crease = self.rim_radius() * (self.rim_width + if self.style == PlateStyle::Coupe { 0.34 } else { 0.2 })
            + 0.5 * (self.height - self.well);
        let pool = (matches!(self.glaze.kind, Glaze::Speckled | Glaze::Reactive | Glaze::Celadon) && self.style != PlateStyle::EnamelCamp)
            .then(|| Pooling { at: crease, width: rng.range(&(0.006..0.016)), depth: rng.range(&(0.08..0.2)) });
        Ware {
            section: &section,
            cuts,
            segments,
            outer: &self.glaze,
            inner: &self.glaze,
            raw: self.raw_foot,
            edge_wobble: rng.range(&(0.2..0.7)) * MM,
            rim: self.rim_finish,
            pattern: &self.pattern,
            place: Place::Inner,
            pooling: pool,
            deform: &*deform,
            deform_inner: &*deform,
        }
        .add(&mut part, rng);
        let r = self.rim_radius();
        part.hull(hull::cylinder(0.62 * r, 0.0, self.well));
        if self.squareness > 0.0 || self.lobes > 0 {
            let reference =
                deform(shell::Section::new(self.under_profile()).band(0.0, shell::Section::new(self.under_profile()).length(), 48));
            part.hull(reference.positions);
        } else {
            part.hulls(vessel::ring_band(r, r, 0.25 * r, 0.0, rim_top, 10));
        }
        part.symmetry(self.symmetry());
        part
    }

    fn symmetry(&self) -> Symmetry {
        if self.lobes > 0 {
            Symmetry::cyclic(Vec3::Y, self.lobes)
        } else if self.squareness > 0.0 {
            Symmetry::cyclic(Vec3::Y, 4)
        } else {
            Symmetry::revolution(Vec3::Y)
        }
    }
}

fn plate_glaze(rng: &mut Rng, style: PlateStyle) -> (GlazePick, Option<ClayTone>) {
    let g = match style {
        PlateStyle::Melamine => surface::pick_glaze(rng, [0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0]),
        PlateStyle::EnamelCamp => surface::pick_glaze(rng, [0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0]),
        PlateStyle::Rimmed | PlateStyle::Scalloped => surface::pick_glaze(rng, [4.0, 0.6, 0.4, 0.4, 0.0, 0.0, 0.5]),
        _ => surface::pick_glaze(rng, [2.0, 1.6, 1.0, 1.6, 0.0, 0.0, 0.6]),
    };
    let raw = matches!(g.kind, Glaze::Speckled | Glaze::Reactive | Glaze::Satin)
        .then(|| *rng.choose(&[ClayTone::Buff, ClayTone::Toasted, ClayTone::Buff]));
    (g, raw)
}

fn rim_for(rng: &mut Rng, g: &GlazePick) -> RimFinish {
    match g.kind {
        Glaze::Enamel => RimFinish::Accent,
        Glaze::Speckled | Glaze::Reactive | Glaze::Satin => {
            if rng.chance(0.75) {
                RimFinish::Break
            } else {
                RimFinish::Glaze
            }
        }
        Glaze::Porcelain => match rng.below(10) {
            0 | 1 => RimFinish::Gold,
            2 => RimFinish::Platinum,
            _ => RimFinish::Glaze,
        },
        _ => RimFinish::Glaze,
    }
}

fn plate_pattern(rng: &mut Rng, style: PlateStyle, g: &GlazePick, diameter: f32, thick: f32) -> Pattern {
    let plain_chance = match g.kind {
        Glaze::Speckled | Glaze::Reactive => 0.85,
        Glaze::Satin => 0.7,
        Glaze::Melamine => 0.2,
        Glaze::Enamel => 0.75,
        _ => 0.4,
    };
    if rng.chance(plain_chance) {
        return Pattern::Plain;
    }
    let r = 0.5 * diameter;
    let at = rng.range(&(0.01..0.03)) + thick * 0.5;
    let ink =
        *rng.choose(&[Vec3::new(0.03, 0.08, 0.32), Vec3::new(0.05, 0.06, 0.2), Vec3::new(0.32, 0.05, 0.05), Vec3::new(0.1, 0.25, 0.14)]);
    let accent = *rng.choose(&[Vec3::new(0.62, 0.12, 0.08), Vec3::new(0.65, 0.45, 0.1), Vec3::new(0.15, 0.3, 0.55)]);
    let hairline = Band { at: 0.003, width: 0.0014, color: ink, wobble: 0.0003 };
    if g.kind == Glaze::Porcelain && rng.chance(0.3) {
        let band =
            *rng.choose(&[Vec3::new(0.04, 0.3, 0.32), Vec3::new(0.36, 0.05, 0.1), Vec3::new(0.05, 0.08, 0.3), Vec3::new(0.7, 0.55, 0.2)]);
        let gilt = Vec3::new(0.72, 0.56, 0.22);
        let w = rng.range(&(0.008..0.024));
        return Pattern::Bands(vec![
            Band { at: at * 0.5, width: 0.0012, color: gilt, wobble: 0.0 },
            Band { at: at * 0.5 + 0.0028, width: w, color: band, wobble: 0.0 },
            Band { at: at * 0.5 + 0.0028 + w + 0.0015, width: 0.001, color: gilt, wobble: 0.0 },
        ]);
    }
    match rng.below(if style == PlateStyle::Melamine { 3 } else { 6 }) {
        0 => Pattern::Bands(vec![
            Band { at: at * 0.6, width: rng.range(&(0.003..0.009)), color: ink, wobble: rng.range(&(0.0..0.001)) },
            Band { at: at * 0.6 + rng.range(&(0.008..0.02)), width: rng.range(&(0.0014..0.004)), color: accent, wobble: 0.0003 },
        ]),
        1 => Pattern::Sprigs {
            ink,
            accent,
            count: rng.below(8) as u32 + 8,
            size: rng.range(&(0.1..0.18)) * r,
            at: at + 0.01,
            bands: vec![hairline],
        },
        2 => Pattern::Dots {
            color: ink,
            count: rng.below(28) as u32 + 18,
            rows: rng.below(3) as u32 + 1,
            radius: rng.range(&(0.0018..0.004)),
            spacing: rng.range(&(0.006..0.012)),
            at: at + 0.006,
        },
        3 => Pattern::Scallops {
            color: ink,
            count: rng.below(10) as u32 + 14,
            depth: rng.range(&(0.008..0.016)),
            at: at + 0.01,
            inner: g.color,
        },
        4 => Pattern::Checks { color: ink, count: rng.below(14) as u32 + 18, rows: 2, height: rng.range(&(0.008..0.014)), at: at * 0.5 },
        _ => Pattern::Medallion {
            ink,
            accent,
            radius: rng.range(&(0.2..0.36)) * r,
            petals: rng.below(4) as u32 + 6,
            bands: vec![Band { at: at * 0.6, width: rng.range(&(0.002..0.006)), color: ink, wobble: 0.0003 }],
        },
    }
}

pub fn plate(rng: &mut Rng) -> Part {
    Plate::sample(rng).build(rng)
}
