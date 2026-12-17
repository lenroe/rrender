use std::f32::consts::PI;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::{Material, Rng, Symmetry};

use super::decor::{self, Band, Painter, Pattern};
use super::handles::{Grip, HandleSlots, LongHandle};
use super::hardware::{LoopHandle, both_sides, cast_ear, loop_handle, rivet, wall_plate};
use super::lid::{KnobStyle, Lid, LidSlots, LidStyle, lid_glass};
use super::shell::{self, Rim, Walls};
use super::surface::{self, ClayTone};
use super::{designation, range};
use crate::finish::{self, Grain};
use crate::mesh::Corner;
use crate::metric::MM;
use crate::{Part, hull};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum PotStyle {
    CladSaucepan,
    CladStockpot,
    DutchOven,
    EnamelSteel,
    Copper,
    Aluminium,
    Earthenware,
}

#[derive(Clone, Debug)]
pub enum PotGrip {
    Long(LongHandle),
    Loops { handle: LoopHandle, rivets: u32, plates: bool },
    Ears { reach: f32, width: f32, thick: f32 },
}

#[derive(Clone, Debug)]
pub struct Pot {
    pub style: PotStyle,
    pub diameter: f32,
    pub height: f32,
    pub wall: f32,
    pub floor: f32,
    pub corner: f32,
    pub capsule: f32,
    pub capsule_inset: f32,
    pub belly: f32,
    pub flare: Vec2,
    pub rim: Rim,
    pub grip: PotGrip,
    pub grip_height: f32,
    pub lid: Option<Lid>,
    pub color: Vec3,
    pub fade: Option<Vec3>,
    pub spatter: bool,
    pub pattern: Pattern,
    pub spouts: bool,
    pub hammered: bool,
}

impl Pot {
    pub fn sample(rng: &mut Rng) -> Self {
        let style = rng.weighted(&[
            (PotStyle::CladSaucepan, 2.4),
            (PotStyle::CladStockpot, 1.6),
            (PotStyle::DutchOven, 2.2),
            (PotStyle::EnamelSteel, 1.8),
            (PotStyle::Copper, 1.2),
            (PotStyle::Aluminium, 1.2),
            (PotStyle::Earthenware, 1.0),
        ]);
        match style {
            PotStyle::CladSaucepan => Self::clad_saucepan(rng),
            PotStyle::CladStockpot => Self::clad_stockpot(rng),
            PotStyle::DutchOven => Self::dutch_oven(rng),
            PotStyle::EnamelSteel => Self::enamel_steel(rng),
            PotStyle::Copper => Self::copper(rng),
            PotStyle::Aluminium => Self::aluminium(rng),
            PotStyle::Earthenware => Self::earthenware(rng),
        }
    }

    fn base(style: PotStyle, diameter: f32, height: f32) -> Self {
        Self {
            style,
            diameter,
            height,
            wall: 1.0 * MM,
            floor: 3.0 * MM,
            corner: 10.0 * MM,
            capsule: 0.0,
            capsule_inset: 0.0,
            belly: 0.0,
            flare: Vec2::ZERO,
            rim: Rim::Round,
            grip: PotGrip::Ears { reach: 20.0 * MM, width: 40.0 * MM, thick: 12.0 * MM },
            grip_height: 0.8 * height,
            lid: None,
            color: Vec3::ONE,
            fade: None,
            spatter: false,
            pattern: Pattern::Plain,
            spouts: false,
            hammered: false,
        }
    }

    fn clad_saucepan(rng: &mut Rng) -> Self {
        let d = *rng.choose(&[140.0, 160.0, 180.0, 200.0]) * MM * range(rng, 0.98, 1.02);
        let mut s = Self::base(PotStyle::CladSaucepan, d, d * range(rng, 0.5, 0.68));
        s.wall = range(rng, 1.2, 2.6) * MM;
        s.floor = range(rng, 4.0, 7.0) * MM;
        s.corner = range(rng, 6.0, 16.0) * MM;
        s.capsule = if rng.chance(0.6) { range(rng, 3.5, 7.0) * MM } else { 0.0 };
        s.capsule_inset = range(rng, 5.0, 10.0) * MM;
        s.flare = Vec2::new(range(rng, 1.0, 4.0), range(rng, 4.0, 12.0)) * MM;
        s.rim = if rng.chance(0.5) { Rim::Rolled(range(rng, 1.1, 2.2) * MM) } else { Rim::Round };
        s.spouts = rng.chance(0.45);
        let grip = rng.weighted(&[(Grip::StampedSteel, 2.0), (Grip::TubeSteel, 1.0), (Grip::Phenolic, 1.5), (Grip::Wood, 0.5)]);
        s.grip = PotGrip::Long(LongHandle::sample(rng, grip, d));
        s.grip_height = s.height * range(rng, 0.7, 0.88);
        if rng.chance(0.72) {
            let (style, knob) = lid_look(rng);
            s.lid = Some(Lid::sample(rng, style, knob, d));
        }
        s
    }

    fn clad_stockpot(rng: &mut Rng) -> Self {
        let d = *rng.choose(&[200.0, 220.0, 240.0, 260.0, 280.0]) * MM * range(rng, 0.98, 1.02);
        let mut s = Self::base(PotStyle::CladStockpot, d, d * range(rng, 0.72, 1.05));
        s.wall = range(rng, 0.8, 1.6) * MM;
        s.floor = range(rng, 4.0, 8.0) * MM;
        s.corner = range(rng, 8.0, 18.0) * MM;
        s.capsule = range(rng, 3.5, 7.5) * MM;
        s.capsule_inset = range(rng, 6.0, 12.0) * MM;
        s.flare = Vec2::new(range(rng, 0.5, 3.0), range(rng, 3.0, 10.0)) * MM;
        s.rim = if rng.chance(0.7) { Rim::Rolled(range(rng, 1.4, 2.8) * MM) } else { Rim::Round };
        s.grip = PotGrip::Loops {
            handle: LoopHandle {
                width: range(rng, 16.0, 28.0) * MM,
                height: range(rng, 70.0, 120.0) * MM,
                thick: range(rng, 4.0, 7.0) * MM,
                reach: range(rng, 26.0, 40.0) * MM,
                round: range(rng, 0.5, 1.0),
            },
            rivets: *rng.choose(&[0, 2, 2, 3]),
            plates: rng.chance(0.5),
        };
        s.grip_height = s.height * range(rng, 0.8, 0.93);
        if rng.chance(0.8) {
            let (style, knob) = lid_look(rng);
            s.lid = Some(Lid::sample(rng, style, knob, d));
        }
        s
    }

    fn dutch_oven(rng: &mut Rng) -> Self {
        let d = *rng.choose(&[200.0, 220.0, 240.0, 260.0, 280.0, 300.0]) * MM * range(rng, 0.98, 1.02);
        let mut s = Self::base(PotStyle::DutchOven, d, d * range(rng, 0.38, 0.58));
        s.wall = range(rng, 3.8, 6.0) * MM;
        s.floor = range(rng, 4.5, 7.5) * MM;
        s.corner = range(rng, 16.0, 34.0) * MM;
        s.belly = range(rng, 0.0, 2.5) * MM;
        s.grip =
            PotGrip::Ears { reach: range(rng, 20.0, 34.0) * MM, width: range(rng, 34.0, 56.0) * MM, thick: range(rng, 12.0, 18.0) * MM };
        s.grip_height = s.height * range(rng, 0.84, 0.96);
        s.color = surface::cookware_color(rng);
        s.fade = rng.chance(0.55).then(|| s.color * range(rng, 0.25, 0.5) + Vec3::splat(0.02));
        let knob = *rng.choose(&[KnobStyle::Mushroom, KnobStyle::Ball, KnobStyle::Loop]);
        s.lid = Some(Lid::sample(rng, LidStyle::Cast, knob, d));
        s
    }

    fn enamel_steel(rng: &mut Rng) -> Self {
        let d = *rng.choose(&[160.0, 180.0, 200.0, 220.0, 240.0]) * MM * range(rng, 0.98, 1.02);
        let mut s = Self::base(PotStyle::EnamelSteel, d, d * range(rng, 0.46, 0.78));
        s.wall = range(rng, 1.0, 1.6) * MM;
        s.floor = range(rng, 1.8, 3.0) * MM;
        s.corner = range(rng, 18.0, 34.0) * MM;
        s.belly = range(rng, 0.0, 3.0) * MM;
        s.rim = Rim::Rolled(range(rng, 1.6, 3.2) * MM);
        s.color = surface::cookware_color(rng);
        s.spatter = rng.chance(0.45);
        s.pattern = pot_pattern(rng, d, s.color);
        s.grip = if d <= 180.0 * MM && rng.chance(0.5) {
            let grip = *rng.choose(&[Grip::Phenolic, Grip::Wood, Grip::StampedSteel]);
            PotGrip::Long(LongHandle::sample(rng, grip, d))
        } else {
            PotGrip::Loops {
                handle: LoopHandle {
                    width: range(rng, 14.0, 24.0) * MM,
                    height: range(rng, 55.0, 95.0) * MM,
                    thick: range(rng, 4.0, 7.0) * MM,
                    reach: range(rng, 20.0, 32.0) * MM,
                    round: range(rng, 0.6, 1.0),
                },
                rivets: *rng.choose(&[0, 2]),
                plates: rng.chance(0.3),
            }
        };
        s.grip_height = s.height * range(rng, 0.74, 0.9);
        if rng.chance(0.85) {
            let knob = *rng.choose(&[KnobStyle::Mushroom, KnobStyle::Ball]);
            s.lid = Some(Lid::sample(rng, LidStyle::PressedSteel, knob, d));
        }
        s
    }

    fn copper(rng: &mut Rng) -> Self {
        let d = *rng.choose(&[140.0, 160.0, 180.0, 200.0, 240.0]) * MM * range(rng, 0.98, 1.02);
        let mut s = Self::base(PotStyle::Copper, d, d * range(rng, 0.5, 0.72));
        s.wall = range(rng, 1.8, 3.0) * MM;
        s.floor = range(rng, 2.5, 3.5) * MM;
        s.corner = range(rng, 6.0, 14.0) * MM;
        s.rim = Rim::Rolled(range(rng, 1.8, 3.0) * MM);
        s.hammered = rng.chance(0.6);
        s.spouts = rng.chance(0.3);
        let grip = *rng.choose(&[Grip::Brass, Grip::CastIron]);
        s.grip = PotGrip::Long(LongHandle::sample(rng, grip, d));
        s.grip_height = s.height * range(rng, 0.7, 0.86);
        if rng.chance(0.7) {
            let knob = *rng.choose(&[KnobStyle::Loop, KnobStyle::Mushroom]);
            s.lid = Some(Lid::sample(rng, LidStyle::PressedSteel, knob, d));
        }
        s
    }

    fn aluminium(rng: &mut Rng) -> Self {
        let d = *rng.choose(&[160.0, 180.0, 200.0, 240.0, 280.0, 320.0]) * MM * range(rng, 0.98, 1.02);
        let mut s = Self::base(PotStyle::Aluminium, d, d * range(rng, 0.55, 0.85));
        s.wall = range(rng, 1.4, 3.2) * MM;
        s.floor = range(rng, 3.0, 6.0) * MM;
        s.corner = range(rng, 8.0, 20.0) * MM;
        s.belly = range(rng, -3.0, 0.0) * MM;
        s.capsule = range(rng, 1.5, 3.5) * MM;
        s.capsule_inset = range(rng, 8.0, 18.0) * MM;
        s.rim = if rng.chance(0.75) { Rim::Rolled(range(rng, 1.4, 2.6) * MM) } else { Rim::Round };
        s.grip = if d <= 200.0 * MM && rng.chance(0.65) {
            PotGrip::Long(LongHandle::sample(rng, Grip::Phenolic, d))
        } else {
            PotGrip::Loops {
                handle: LoopHandle {
                    width: range(rng, 20.0, 30.0) * MM,
                    height: range(rng, 80.0, 130.0) * MM,
                    thick: range(rng, 5.0, 9.0) * MM,
                    reach: range(rng, 24.0, 36.0) * MM,
                    round: range(rng, 0.6, 1.0),
                },
                rivets: 2,
                plates: false,
            }
        };
        s.grip_height = s.height * range(rng, 0.76, 0.92);
        if rng.chance(0.8) {
            let (style, knob) = lid_look(rng);
            s.lid = Some(Lid::sample(rng, style, knob, d));
        }
        s
    }

    fn earthenware(rng: &mut Rng) -> Self {
        let d = rng.range(&(180.0..300.0)) * MM;
        let mut s = Self::base(PotStyle::Earthenware, d, d * range(rng, 0.42, 0.75));
        s.wall = range(rng, 5.0, 9.0) * MM;
        s.floor = range(rng, 6.0, 11.0) * MM;
        s.corner = range(rng, 18.0, 46.0) * MM;
        s.belly = range(rng, 2.0, 12.0) * MM;
        s.flare = Vec2::new(range(rng, -3.0, 2.0), range(rng, 6.0, 14.0)) * MM;
        s.color = *rng.choose(&[Vec3::new(0.48, 0.2, 0.09), Vec3::new(0.6, 0.31, 0.15), Vec3::new(0.24, 0.17, 0.12)]);
        s.grip =
            PotGrip::Ears { reach: range(rng, 14.0, 26.0) * MM, width: range(rng, 30.0, 52.0) * MM, thick: range(rng, 10.0, 16.0) * MM };
        s.grip_height = s.height * range(rng, 0.7, 0.86);
        if rng.chance(0.82) {
            s.lid = Some(Lid::sample(rng, LidStyle::Clay, KnobStyle::Ball, d));
        }
        s
    }

    fn walls(&self) -> Walls {
        let (r, h) = (0.5 * self.diameter, self.height);
        let mut pts = Vec::with_capacity(8);
        let mut corners = Vec::with_capacity(8);
        if self.capsule > 0.0 {
            let inset = self.capsule_inset;
            pts.extend([
                Vec2::new(r - inset - 2.0 * MM, 0.0),
                Vec2::new(r - inset, 0.0),
                Vec2::new(r - inset, self.capsule),
                Vec2::new(r - inset + 1.0 * MM, self.capsule + 1.0 * MM),
            ]);
            corners.extend([Corner::Sharp, Corner::Fillet(0.6 * MM), Corner::Fillet(0.6 * MM), Corner::Sharp]);
        } else {
            pts.push(Vec2::new(r - self.corner * 1.3, 0.0));
            corners.push(Corner::Sharp);
        }
        let bottom = self.capsule + if self.capsule > 0.0 { 2.0 * MM } else { 0.0 };
        pts.push(Vec2::new(r - 0.4 * self.corner, bottom + 0.05 * self.corner));
        corners.push(Corner::Fillet(0.7 * self.corner));
        pts.push(Vec2::new(r + self.belly * 0.4, bottom + 1.1 * self.corner));
        corners.push(Corner::Fillet(0.6 * self.corner));
        pts.push(Vec2::new(r + self.belly, 0.5 * h));
        corners.push(Corner::Fillet(0.25 * h));
        if self.flare != Vec2::ZERO {
            pts.push(Vec2::new(r, h - self.flare.y));
            corners.push(Corner::Fillet(2.0 * self.flare.y));
            pts.push(Vec2::new(r + self.flare.x, h));
            corners.push(Corner::Sharp);
        } else {
            pts.push(Vec2::new(r, h));
            corners.push(Corner::Sharp);
        }
        let outside = shell::profile(&pts, &corners, 4.0 * MM);
        let rim_wall = 0.92 * self.wall;
        shell::walls_tapered(outside, self.wall, rim_wall, self.floor, 0.8 * self.corner.max(4.0 * MM), self.rim)
    }

    pub fn capacity(&self) -> f32 {
        crate::families::glassware::capacity(&self.walls().vessel.inside())
    }

    fn material_name(&self) -> &'static str {
        match self.style {
            PotStyle::CladSaucepan | PotStyle::CladStockpot => "clad stainless",
            PotStyle::DutchOven => "enamelled cast iron",
            PotStyle::EnamelSteel => "enamelled steel",
            PotStyle::Copper => "copper",
            PotStyle::Aluminium => "aluminium",
            PotStyle::Earthenware => "earthenware",
        }
    }

    fn form_name(&self) -> &'static str {
        match self.style {
            PotStyle::CladSaucepan | PotStyle::Copper => "Saucepan",
            PotStyle::CladStockpot => "Stockpot",
            PotStyle::DutchOven => "Dutch oven",
            PotStyle::EnamelSteel | PotStyle::Aluminium => "Cooking pot",
            PotStyle::Earthenware => "Casserole",
        }
    }

    fn surfaces(&self, rng: &mut Rng) -> PotSurfaces {
        match self.style {
            PotStyle::CladSaucepan | PotStyle::CladStockpot => {
                let body = finish::kitchen_stainless(rng, Grain::U).1;
                let inner = finish::kitchen_stainless(rng, Grain::U).1;
                PotSurfaces {
                    outer: body.clone(),
                    rim: body.clone(),
                    inner,
                    metal: finish::polished_stainless(rng),
                    knob: finish::polished_stainless(rng),
                }
            }
            PotStyle::DutchOven => {
                let outer = surface::enamel(rng, self.color);
                let rim = Material::plastic(Vec3::splat(0.03), 0.4).clearcoat(0.5, 0.2);
                let lining = surface::lining_cream(rng);
                let inner = surface::enamel(rng, lining);
                PotSurfaces { outer, rim, inner, metal: finish::polished_stainless(rng), knob: finish::polished_stainless(rng) }
            }
            PotStyle::EnamelSteel => {
                let outer = if self.spatter {
                    surface::spatterware(rng, self.color, Vec3::new(0.82, 0.8, 0.74))
                } else {
                    surface::enamel(rng, self.color)
                };
                let rim_color = if rng.chance(0.6) { Vec3::splat(0.03) } else { self.color };
                let rim = surface::enamel(rng, rim_color);
                let inner = surface::enamel(rng, Vec3::new(0.85, 0.84, 0.8));
                PotSurfaces { outer, rim, inner, metal: finish::polished_stainless(rng), knob: surface::phenolic(rng) }
            }
            PotStyle::Copper => {
                let mut outer = surface::copper(rng);
                if self.hammered {
                    outer = surface::hammered(outer, rng);
                }
                let inner = surface::tin_lining(rng);
                let rim = surface::copper(rng);
                PotSurfaces { outer, rim, inner, metal: finish::brass(rng, Grain::U), knob: finish::brass(rng, Grain::U) }
            }
            PotStyle::Aluminium => {
                let outer = surface::spun_aluminium(rng);
                let inner = surface::spun_aluminium(rng);
                PotSurfaces { outer: outer.clone(), rim: outer, inner, metal: surface::spun_aluminium(rng), knob: surface::phenolic(rng) }
            }
            PotStyle::Earthenware => {
                let outer = surface::raw_clay(rng, ClayTone::Terracotta);
                let inner = surface::enamel(rng, Vec3::new(0.4, 0.2, 0.08));
                PotSurfaces { outer: outer.clone(), rim: outer.clone(), inner, metal: outer.clone(), knob: outer }
            }
        }
    }

    fn painted_outer(&self, part: &mut Part, rng: &mut Rng, base: Material, walls: &Walls) -> Material {
        let length = walls.rim_start;
        let needs_texture = self.fade.is_some() || !matches!(self.pattern, Pattern::Plain);
        if !needs_texture {
            return base;
        }
        let height = 512;
        let (r, h) = (0.5 * self.diameter, self.height);
        let around = move |s: f32| std::f32::consts::TAU * (r * (s / length).clamp(0.05, 1.0).max(0.3));
        let mut p = Painter::new(1024, height, length, &around, self.color);
        if let Some(dark) = self.fade {
            let start = 0.2 * length + h * 0.3;
            let span = 0.6 * h;
            p.tint(|_, v| {
                let t = ((v - start) / span).clamp(0.0, 1.0);
                (dark, (t * t * (3.0 - 2.0 * t)).clamp(0.0, 1.0))
            });
        }
        decor::paint(&mut p, &self.pattern, rng);
        let id = part.texture(p.texture());
        Material { base_color: Vec3::ONE, base_color_texture: Some(id), ..base }
            .uv_scale(Vec2::new(1.0 / (std::f32::consts::TAU * r), 1.0 / length))
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let walls = self.walls();
        let surfaces = self.surfaces(rng);
        let mut names: Vec<&str> = vec![self.material_name()];
        if self.spatter {
            names.push("spatter enamel");
        }
        let name = decor::pattern_name(&self.pattern);
        if !name.is_empty() {
            names.push(name);
        }
        if self.hammered {
            names.push("hammered");
        }
        match (&self.grip, &self.lid) {
            (PotGrip::Long(h), _) => names.push(h.name()),
            (PotGrip::Loops { .. }, _) => names.push("loop handles"),
            (PotGrip::Ears { .. }, _) => names.push("cast ears"),
        }
        if self.lid.is_some() {
            names.push("lid");
        }
        let mut part = Part::new(
            "pot",
            designation(format!("{} {:.0} cm, {:.1} l", self.form_name(), self.diameter / (10.0 * MM), self.capacity() * 1000.0), &names),
        );
        let outer_material = self.painted_outer(&mut part, rng, surfaces.outer, &walls);
        let (out, rim, ins) = (part.material(outer_material), part.material(surfaces.rim), part.material(surfaces.inner));
        let metal_material = surfaces.metal;
        let metal = part.material(metal_material.clone());
        let segments = 180;
        let spouts = self.spouts;
        let lips = move |shape| {
            if spouts {
                shell::pour_lips(shape, &[0.5 * PI, -0.5 * PI], self.height - 16.0 * MM, self.height, 5.0 * MM, 0.3)
            } else {
                shape
            }
        };
        part.add(out, &lips(walls.outside(segments)));
        part.add(rim, &lips(walls.rim(segments)));
        part.add(ins, &lips(walls.inside(segments)));
        part.hulls(walls.hulls(if self.height > 0.14 { 3 } else { 2 }, 12));
        let knob = part.material(surfaces.knob.clone());
        self.add_grip(&mut part, rng, &walls, metal, &metal_material, &surfaces.knob);
        if let Some(lid) = &self.lid {
            let shell_material = match lid.style {
                LidStyle::Glass => lid_glass(rng),
                LidStyle::Clay => surface::raw_clay(rng, ClayTone::Terracotta),
                LidStyle::Cast => surface::enamel(rng, self.color),
                LidStyle::PressedSteel => match self.style {
                    PotStyle::EnamelSteel => surface::enamel(rng, self.color),
                    PotStyle::Copper => surface::copper(rng),
                    PotStyle::Aluminium => surface::spun_aluminium(rng),
                    _ => finish::kitchen_stainless(rng, Grain::U).1,
                },
            };
            let shell = part.material(shell_material);
            let inner_r = 0.5 * self.diameter - self.wall + 0.8 * MM;
            lid.add(&mut part, rng, inner_r, walls.rim_top + 0.3 * MM, LidSlots { shell, metal, knob });
        }
        part.symmetry(if matches!(self.grip, PotGrip::Long(_)) || self.lid.as_ref().is_some_and(|l| l.vent) {
            Symmetry::none()
        } else {
            Symmetry::cyclic(Vec3::Y, 2)
        });
        part
    }

    fn add_grip(&self, part: &mut Part, rng: &mut Rng, walls: &Walls, metal: usize, metal_material: &Material, knob_material: &Material) {
        let y = self.grip_height;
        let r = walls.radius_at(y);
        match &self.grip {
            PotGrip::Long(handle) => {
                let iron = surface::seasoned_iron(rng);
                let grip_material = handle.material(rng, metal_material, &iron);
                let grip = part.material(grip_material);
                handle.attach(part, rng, Vec3::new(r - 1.0 * MM, y, 0.0), self.wall, HandleSlots { grip, metal });
            }
            PotGrip::Loops { handle, rivets, plates } => {
                let material = if self.style == PotStyle::Aluminium { knob_material.clone() } else { metal_material.clone() };
                let slot = part.material(material);
                let (shape, hulls) = loop_handle(handle, r, y);
                part.add(slot, &both_sides(&shape));
                for h in hulls {
                    part.hull(hull::transformed(&h, Affine3A::from_rotation_y(PI)));
                    part.hull(h);
                }
                let span = 0.5 * handle.height;
                for side in [-1.0f32, 1.0] {
                    let angle = (side * span / r).clamp(-1.0, 1.0).asin();
                    let turn = Affine3A::from_rotation_y(-angle);
                    if *plates {
                        let plate = wall_plate(r, y, 1.7 * handle.width, 1.5 * handle.width, 1.3 * MM).transformed(turn);
                        part.add(metal, &both_sides(&plate));
                    }
                    for k in 0..*rivets {
                        let dy = ((k as f32 + 0.5) / *rivets as f32 - 0.5) * 0.7 * handle.width;
                        let inside =
                            rivet(0.13 * handle.width, Vec3::new(r - self.wall - 0.1 * MM, y + dy, 0.0), Vec3::NEG_X).transformed(turn);
                        part.add(metal, &both_sides(&inside));
                    }
                }
            }
            PotGrip::Ears { reach, width, thick } => {
                let (shape, hulls) = cast_ear(r, y, *reach, *width, *thick);
                let ear_slot = part.material(if self.style == PotStyle::Earthenware {
                    surface::raw_clay(rng, ClayTone::Terracotta)
                } else {
                    surface::enamel(rng, self.color)
                });
                part.add(ear_slot, &both_sides(&shape));
                for h in hulls {
                    part.hull(hull::transformed(&h, Affine3A::from_rotation_y(PI)));
                    part.hull(h);
                }
            }
        }
    }
}

struct PotSurfaces {
    outer: Material,
    rim: Material,
    inner: Material,
    metal: Material,
    knob: Material,
}

fn lid_look(rng: &mut Rng) -> (LidStyle, KnobStyle) {
    if rng.chance(0.45) {
        (LidStyle::Glass, *rng.choose(&[KnobStyle::Ball, KnobStyle::Mushroom, KnobStyle::Loop]))
    } else {
        (LidStyle::PressedSteel, *rng.choose(&[KnobStyle::Loop, KnobStyle::Mushroom, KnobStyle::Ball]))
    }
}

fn pot_pattern(rng: &mut Rng, diameter: f32, base: Vec3) -> Pattern {
    if rng.chance(0.55) {
        return Pattern::Plain;
    }
    let ink = if base.length() > 1.0 { Vec3::new(0.05, 0.12, 0.3) } else { Vec3::new(0.86, 0.84, 0.78) };
    let at = rng.range(&(0.08..0.18));
    if rng.chance(0.5) {
        Pattern::Sprigs {
            ink,
            accent: Vec3::new(0.65, 0.12, 0.08),
            count: rng.below(6) as u32 + 6,
            size: rng.range(&(0.09..0.15)) * diameter,
            at: at + 0.08,
            bands: vec![Band { at: 0.02, width: 0.004, color: ink, wobble: 0.0005 }],
        }
    } else {
        Pattern::Bands(vec![
            Band { at: at * 0.5, width: rng.range(&(0.006..0.018)), color: ink, wobble: 0.0006 },
            Band { at: at * 0.5 + 0.026, width: rng.range(&(0.003..0.008)), color: ink, wobble: 0.0006 },
        ])
    }
}

pub fn pot(rng: &mut Rng) -> Part {
    Pot::sample(rng).build(rng)
}
