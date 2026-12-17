use std::f32::consts::PI;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::{Material, Rng, Symmetry};

use super::handles::{Grip, HandleSlots, LongHandle};
use super::hardware::cast_ear;
use super::shell::{self, Rim, Walls};
use super::surface;
use super::{designation, range};
use crate::finish::{self, Grain, f0};
use crate::mesh::{self, Corner};
use crate::metric::MM;
use crate::{Part, hull};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum PanStyle {
    NonStick,
    CeramicNonStick,
    CladStainless,
    CastIron,
    CarbonSteel,
    Copper,
    EnamelledIron,
    GrillPan,
    Crepe,
}

#[derive(Clone, Debug)]
pub struct Ribs {
    pub pitch: f32,
    pub width: f32,
    pub height: f32,
}

#[derive(Clone, Debug)]
pub struct FryingPan {
    pub style: PanStyle,
    pub diameter: f32,
    pub height: f32,
    pub base_ratio: f32,
    pub wall: f32,
    pub floor: f32,
    pub corner: f32,
    pub curve: f32,
    pub rim: Rim,
    pub handle: LongHandle,
    pub handle_height: f32,
    pub spouts: bool,
    pub helper: Option<(f32, f32, f32)>,
    pub ribs: Option<Ribs>,
    pub color: Vec3,
    pub hammered: bool,
    pub base_rings: bool,
}

impl FryingPan {
    pub fn sample(rng: &mut Rng) -> Self {
        let style = rng.weighted(&[
            (PanStyle::NonStick, 3.2),
            (PanStyle::CeramicNonStick, 1.2),
            (PanStyle::CladStainless, 2.0),
            (PanStyle::CastIron, 2.2),
            (PanStyle::CarbonSteel, 1.6),
            (PanStyle::Copper, 1.0),
            (PanStyle::EnamelledIron, 1.0),
            (PanStyle::GrillPan, 1.0),
            (PanStyle::Crepe, 0.6),
        ]);
        let diameter = match style {
            PanStyle::Crepe => *rng.choose(&[220.0, 240.0, 280.0]),
            PanStyle::GrillPan => *rng.choose(&[260.0, 280.0, 300.0]),
            _ => *rng.choose(&[200.0, 220.0, 240.0, 260.0, 280.0, 300.0]),
        } * MM
            * range(rng, 0.98, 1.02);
        let height = diameter
            * match style {
                PanStyle::Crepe => range(rng, 0.05, 0.08),
                PanStyle::CarbonSteel => range(rng, 0.14, 0.21),
                PanStyle::CastIron | PanStyle::EnamelledIron => range(rng, 0.16, 0.22),
                _ => range(rng, 0.16, 0.24),
            };
        let (grip, wall, floor, rim) = Self::construction(rng, style);
        let handle = LongHandle::sample(rng, grip, diameter);
        let cast = matches!(style, PanStyle::CastIron | PanStyle::EnamelledIron | PanStyle::GrillPan);
        Self {
            style,
            diameter,
            height,
            base_ratio: range(rng, 0.66, 0.82),
            wall,
            floor,
            corner: range(rng, 10.0, 28.0) * MM,
            curve: range(rng, 0.0, 0.14),
            rim,
            handle,
            handle_height: height * range(rng, 0.62, 0.86),
            spouts: cast && rng.chance(0.75),
            helper: (cast && rng.chance(0.85))
                .then(|| (range(rng, 18.0, 34.0) * MM, range(rng, 26.0, 46.0) * MM, range(rng, 8.0, 13.0) * MM)),
            ribs: (style == PanStyle::GrillPan).then(|| Ribs {
                pitch: range(rng, 14.0, 24.0) * MM,
                width: range(rng, 3.0, 6.0) * MM,
                height: range(rng, 3.0, 6.0) * MM,
            }),
            color: match style {
                PanStyle::NonStick | PanStyle::GrillPan => *rng.choose(&[
                    Vec3::splat(0.035),
                    Vec3::new(0.32, 0.05, 0.03),
                    Vec3::new(0.06, 0.06, 0.09),
                    Vec3::new(0.15, 0.15, 0.16),
                ]),
                PanStyle::CeramicNonStick => surface::cookware_color(rng),
                PanStyle::EnamelledIron => surface::cookware_color(rng),
                _ => Vec3::ONE,
            },
            hammered: style == PanStyle::Copper && rng.chance(0.65),
            base_rings: matches!(style, PanStyle::NonStick | PanStyle::CeramicNonStick | PanStyle::CladStainless) && rng.chance(0.75),
        }
    }

    fn construction(rng: &mut Rng, style: PanStyle) -> (Grip, f32, f32, Rim) {
        match style {
            PanStyle::NonStick => (
                rng.weighted(&[
                    (Grip::Phenolic, 2.0),
                    (Grip::SoftTouch(Vec3::splat(0.03)), 1.5),
                    (Grip::StampedSteel, 1.0),
                    (Grip::Wood, 0.5),
                ]),
                range(rng, 2.5, 4.2) * MM,
                range(rng, 3.5, 6.0) * MM,
                if rng.chance(0.5) { Rim::Rolled(range(rng, 1.4, 2.4) * MM) } else { Rim::Round },
            ),
            PanStyle::CeramicNonStick => (
                rng.weighted(&[(Grip::Wood, 1.0), (Grip::SoftTouch(Vec3::new(0.05, 0.05, 0.06)), 1.0), (Grip::StampedSteel, 1.0)]),
                range(rng, 2.5, 3.8) * MM,
                range(rng, 3.5, 5.5) * MM,
                Rim::Round,
            ),
            PanStyle::CladStainless => (
                *rng.choose(&[Grip::StampedSteel, Grip::TubeSteel, Grip::StampedSteel]),
                range(rng, 1.8, 3.0) * MM,
                range(rng, 3.0, 5.0) * MM,
                Rim::Rolled(range(rng, 1.2, 2.2) * MM),
            ),
            PanStyle::CastIron => (Grip::CastIron, range(rng, 3.8, 5.5) * MM, range(rng, 4.5, 7.0) * MM, Rim::Round),
            PanStyle::CarbonSteel => (Grip::FlatStrap, range(rng, 1.8, 3.2) * MM, range(rng, 2.0, 3.2) * MM, Rim::Round),
            PanStyle::Copper => (
                *rng.choose(&[Grip::Brass, Grip::CastIron]),
                range(rng, 2.0, 3.2) * MM,
                range(rng, 2.5, 3.6) * MM,
                Rim::Rolled(range(rng, 1.4, 2.6) * MM),
            ),
            PanStyle::EnamelledIron => (Grip::CastIron, range(rng, 3.8, 5.2) * MM, range(rng, 4.5, 7.0) * MM, Rim::Round),
            PanStyle::GrillPan => {
                (*rng.choose(&[Grip::CastIron, Grip::Phenolic]), range(rng, 3.8, 5.0) * MM, range(rng, 4.5, 6.5) * MM, Rim::Round)
            }
            PanStyle::Crepe => (
                *rng.choose(&[Grip::Wood, Grip::Phenolic, Grip::FlatStrap]),
                range(rng, 2.0, 3.0) * MM,
                range(rng, 2.5, 4.0) * MM,
                Rim::Round,
            ),
        }
    }

    fn walls(&self) -> Walls {
        let (r, h) = (0.5 * self.diameter, self.height);
        let rb = self.base_ratio * r;
        let step = 1.1 * MM;
        let mut pts = vec![Vec2::new(0.7 * rb, 0.0)];
        let mut corners = vec![Corner::Sharp];
        if self.base_rings {
            pts.extend([
                Vec2::new(0.8 * rb, 0.0),
                Vec2::new(0.8 * rb, 0.5 * step),
                Vec2::new(0.84 * rb, 0.5 * step),
                Vec2::new(0.84 * rb, 0.0),
            ]);
            corners.extend([Corner::Sharp; 4]);
        }
        pts.extend([Vec2::new(rb - step, 0.0), Vec2::new(rb + 0.14 * (r - rb), step * 0.8 + self.corner * 0.2)]);
        corners.extend([Corner::Fillet(0.5 * self.corner), Corner::Fillet(0.9 * self.corner)]);
        let bow = self.curve * (h - self.corner);
        pts.extend([Vec2::new(r - 0.35 * (r - rb), 0.55 * h + bow), Vec2::new(r, h)]);
        corners.extend([Corner::Fillet(0.5 * h), Corner::Sharp]);
        let outside = shell::profile(&pts, &corners, 3.0 * MM);
        let rim_wall = if matches!(self.style, PanStyle::CastIron | PanStyle::EnamelledIron | PanStyle::GrillPan) {
            1.1 * self.wall
        } else {
            0.85 * self.wall
        };
        shell::walls_tapered(outside, self.wall, rim_wall, self.floor, 0.9 * self.corner, self.rim)
    }

    pub fn capacity(&self) -> f32 {
        crate::families::glassware::capacity(&self.walls().vessel.inside())
    }

    fn surfaces(&self, rng: &mut Rng) -> PanSurfaces {
        let enamel_color = self.color;
        match self.style {
            PanStyle::NonStick => {
                let outside = surface::enamel(rng, self.color);
                let inner = if rng.chance(0.3) { surface::stone_nonstick(rng) } else { surface::dark_nonstick(rng) };
                PanSurfaces {
                    outside,
                    inside: inner,
                    rim: bare_alu(rng),
                    metal: finish::polished_stainless(rng),
                    iron: surface::phenolic(rng),
                }
            }
            PanStyle::CeramicNonStick => {
                let inner = *rng.choose(&[Vec3::new(0.88, 0.86, 0.8), Vec3::new(0.82, 0.8, 0.72), Vec3::new(0.3, 0.42, 0.34)]);
                PanSurfaces {
                    outside: surface::enamel(rng, self.color),
                    inside: surface::ceramic_nonstick(rng, inner),
                    rim: bare_alu(rng),
                    metal: finish::polished_stainless(rng),
                    iron: surface::phenolic(rng),
                }
            }
            PanStyle::CladStainless => {
                let outside = finish::polished_stainless(rng);
                let inside = finish::kitchen_stainless(rng, Grain::U).1;
                PanSurfaces { rim: outside.clone(), metal: outside.clone(), iron: surface::phenolic(rng), outside, inside }
            }
            PanStyle::CastIron | PanStyle::GrillPan => {
                let m = surface::seasoned_iron(rng);
                let outside = surface::raw_cast_iron(rng);
                PanSurfaces { rim: m.clone(), metal: m.clone(), iron: m.clone(), inside: m, outside }
            }
            PanStyle::CarbonSteel => {
                let m = surface::carbon_steel(rng);
                PanSurfaces { rim: m.clone(), metal: finish::machined_steel(rng, Grain::U), iron: m.clone(), inside: m.clone(), outside: m }
            }
            PanStyle::Copper => {
                let mut outside = surface::copper(rng);
                if self.hammered {
                    outside = surface::hammered(outside, rng);
                }
                PanSurfaces {
                    rim: surface::copper(rng),
                    metal: finish::brass(rng, Grain::U),
                    iron: surface::seasoned_iron(rng),
                    inside: surface::tin_lining(rng),
                    outside,
                }
            }
            PanStyle::EnamelledIron => {
                let outside = surface::enamel(rng, enamel_color);
                let inside = Material::plastic(Vec3::splat(0.04), 0.45).clearcoat(0.55, 0.1);
                let rim = Material::plastic(Vec3::splat(0.03), 0.4).clearcoat(0.45, 0.2);
                PanSurfaces { iron: outside.clone(), metal: rim.clone(), rim, inside, outside }
            }
            PanStyle::Crepe => {
                let m = if rng.chance(0.5) { surface::carbon_steel(rng) } else { surface::dark_nonstick(rng) };
                PanSurfaces { rim: m.clone(), metal: finish::polished_stainless(rng), iron: m.clone(), inside: m.clone(), outside: m }
            }
        }
    }

    fn style_name(&self) -> &'static str {
        match self.style {
            PanStyle::NonStick => "non-stick",
            PanStyle::CeramicNonStick => "ceramic non-stick",
            PanStyle::CladStainless => "clad stainless",
            PanStyle::CastIron => "seasoned cast iron",
            PanStyle::CarbonSteel => "carbon steel",
            PanStyle::Copper => "copper, tin lined",
            PanStyle::EnamelledIron => "enamelled cast iron",
            PanStyle::GrillPan => "grill pan",
            PanStyle::Crepe => "crêpe pan",
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let walls = self.walls();
        let surfaces = self.surfaces(rng);
        let mut names = vec![self.style_name(), self.handle.name()];
        if self.hammered {
            names.push("hammered");
        }
        if self.spouts {
            names.push("pour spouts");
        }
        let mut part = Part::new("frying_pan", designation(format!("Frying pan {:.0} cm", self.diameter / (10.0 * MM)), &names));
        let out = part.material(surfaces.outside);
        let ins = part.material(surfaces.inside);
        let rim = part.material(surfaces.rim);
        let metal = part.material(surfaces.metal.clone());
        let segments = 192;
        let spouts = self.spouts;
        let h = self.height;
        let lips = move |shape| {
            if spouts { shell::pour_lips(shape, &[0.5 * PI, -0.5 * PI], h - 14.0 * MM, h, 7.0 * MM, 0.28) } else { shape }
        };
        part.add(out, &lips(walls.outside(segments)));
        part.add(rim, &lips(walls.rim(segments)));
        part.add(ins, &lips(walls.inside(segments)));
        part.hulls(walls.hulls(2, 12));
        if let Some(ribs) = &self.ribs {
            add_ribs(&mut part, ins, ribs, self.floor, self.base_ratio * 0.5 * self.diameter);
        }
        let y = self.handle_height;
        let r = walls.radius_at(y);
        let grip_material = self.handle.material(rng, &surfaces.metal, &surfaces.iron);
        let grip = part.material(grip_material);
        self.handle.attach(&mut part, rng, Vec3::new(r - 1.0 * MM, y, 0.0), self.wall, HandleSlots { grip, metal });
        if let Some((reach, width, thick)) = self.helper {
            let (shape, hulls) = cast_ear(r, 0.92 * h, reach, width, thick);
            let flip = Affine3A::from_rotation_y(PI);
            part.add(grip, &shape.transformed(flip));
            for hull_points in hulls {
                part.hull(hull::transformed(&hull_points, flip));
            }
        }
        part.symmetry(Symmetry::none());
        part
    }
}

struct PanSurfaces {
    outside: Material,
    inside: Material,
    rim: Material,
    metal: Material,
    iron: Material,
}

fn bare_alu(rng: &mut Rng) -> Material {
    Material::metal(f0::ALUMINIUM * rng.range(&(0.85..0.95)), rng.range(&(0.18..0.34)))
}

fn add_ribs(part: &mut Part, slot: usize, ribs: &Ribs, floor: f32, radius: f32) {
    let count = (2.0 * radius / ribs.pitch).floor() as i32;
    for k in -(count / 2)..=(count / 2) {
        let x = k as f32 * ribs.pitch;
        let half_chord = (radius * radius - x * x).max(0.0).sqrt() - 4.0 * MM;
        if half_chord < 10.0 * MM {
            continue;
        }
        let shape = mesh::rounded_box(
            Vec3::new(x - 0.5 * ribs.width, floor - 1.0 * MM, -half_chord),
            Vec3::new(x + 0.5 * ribs.width, floor + ribs.height, half_chord),
            0.45 * ribs.width.min(ribs.height),
        );
        part.add(slot, &shape);
    }
}

pub fn frying_pan(rng: &mut Rng) -> Part {
    FryingPan::sample(rng).build(rng)
}
