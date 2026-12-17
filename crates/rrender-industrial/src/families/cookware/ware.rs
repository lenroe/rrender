use std::f32::consts::TAU;

use glam::{Vec2, Vec3};
use rrender_model::{Material, Rng};

use super::decor::{self, Painter, Pattern};
use super::shell::Section;
use super::surface::{self, ClayTone, Glaze, GlazePick};
use crate::Part;
use crate::finish::{self, f0};
use crate::mesh::Shape;

#[derive(Clone, Copy, Debug)]
pub struct Cuts {
    pub foot_end: f32,
    pub rim_start: f32,
    pub rim_end: f32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum RimFinish {
    Glaze,
    Break,
    Accent,
    Gold,
    Platinum,
    Bare,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Place {
    Inner,
    Outer,
}

pub struct Pooling {
    pub at: f32,
    pub width: f32,
    pub depth: f32,
}

pub struct Ware<'a> {
    pub section: &'a Section,
    pub cuts: Cuts,
    pub segments: u32,
    pub outer: &'a GlazePick,
    pub inner: &'a GlazePick,
    pub raw: Option<ClayTone>,
    pub edge_wobble: f32,
    pub rim: RimFinish,
    pub pattern: &'a Pattern,
    pub place: Place,
    pub pooling: Option<Pooling>,
    pub deform: &'a dyn Fn(Shape) -> Shape,
    pub deform_inner: &'a dyn Fn(Shape) -> Shape,
}

fn body_color(g: &GlazePick) -> Vec3 {
    match g.kind {
        Glaze::Melamine => g.color * 1.05,
        Glaze::Enamel => Vec3::splat(0.04),
        Glaze::Reactive | Glaze::Speckled => Vec3::new(0.52, 0.42, 0.3),
        _ => Vec3::new(0.76, 0.72, 0.62),
    }
}

fn break_color(g: &GlazePick) -> Vec3 {
    match g.kind {
        Glaze::Speckled | Glaze::Reactive => g.accent * 1.15,
        Glaze::Satin => (g.accent + Vec3::splat(0.05)).min(Vec3::ONE),
        _ => g.color,
    }
}

pub fn wavy_edge(rng: &mut Rng, base: f32, amplitude: f32) -> impl Fn(f32) -> f32 + Copy + use<> {
    let (a, b) = (rng.range(&(0.0..TAU)), rng.range(&(0.0..TAU)));
    let n = rng.range(&(3.0..9.0)).round();
    move |theta: f32| base + amplitude * (0.6 * (n * theta + a).sin() + 0.4 * ((n * 1.7).round() * theta + b).sin())
}

impl Ware<'_> {
    fn paint_zone(&self, part: &mut Part, rng: &mut Rng, material: Material, zone: (f32, f32), color: Vec3, patterned: bool) -> Material {
        let (from, to) = zone;
        let length = to - from;
        let circumference = |v: f32| TAU * self.section.point(from + v).x.max(1e-4);
        let pooling = self.pooling.as_ref();
        let needs = patterned && !matches!(self.pattern, Pattern::Plain) || pooling.is_some();
        if !needs || length < 1e-4 {
            return material;
        }
        let height = (length / 0.0006).clamp(128.0, 768.0) as u32;
        let width = if patterned && !matches!(self.pattern, Pattern::Plain) { 1536 } else { 16 };
        let mut p = Painter::new(width, height, length, &circumference, color);
        if let Some(pool) = pooling {
            p.shade(|v| 1.0 - pool.depth * (-((v - pool.at) / pool.width).powi(2)).exp());
        }
        if patterned {
            if self.place == Place::Outer {
                p.flip_v();
            }
            decor::paint(&mut p, self.pattern, rng);
            if self.place == Place::Outer {
                p.flip_v();
            }
        }
        let id = part.texture(p.texture());
        let around = TAU * self.section.points().iter().map(|p| p.x).fold(0.0, f32::max);
        Material { base_color: Vec3::ONE, base_color_texture: Some(id), ..material }.uv_scale(Vec2::new(1.0 / around, 1.0 / length))
    }

    pub fn add(&self, part: &mut Part, rng: &mut Rng) {
        let cuts = self.cuts;
        let length = self.section.length();
        let body = body_color(self.outer);
        let outer_material = surface::glaze_surface(rng, self.outer, body);
        let inner_material = surface::glaze_surface(rng, self.inner, body);
        let rim_material = self.rim_material(rng, &outer_material);
        let edge = wavy_edge(rng, cuts.foot_end, self.edge_wobble);
        if let Some(tone) = self.raw {
            let slot = part.material(surface::raw_clay(rng, tone));
            let foot = self.section.wavy_band(&|_| 0.0, &edge, self.segments);
            part.add(slot, &(self.deform)(foot));
        }
        let start = |t: f32| if self.raw.is_some() { edge(t) } else { 0.0 };
        let outer = self.paint_zone(
            part,
            rng,
            outer_material,
            (if self.raw.is_some() { cuts.foot_end } else { 0.0 }, cuts.rim_start),
            self.outer.color,
            self.place == Place::Outer,
        );
        let slot = part.material(outer);
        let band = self.section.wavy_band(&start, &|_| cuts.rim_start, self.segments);
        part.add(slot, &(self.deform)(band));
        let rim_slot = part.material(rim_material);
        part.add(rim_slot, &(self.deform)(self.section.band(cuts.rim_start, cuts.rim_end, self.segments)));
        let inner = self.paint_zone(part, rng, inner_material, (cuts.rim_end, length), self.inner.color, self.place == Place::Inner);
        let slot = part.material(inner);
        part.add(slot, &(self.deform_inner)(self.section.band(cuts.rim_end, length, self.segments)));
    }

    fn rim_material(&self, rng: &mut Rng, outer: &Material) -> Material {
        match self.rim {
            RimFinish::Glaze => outer.clone(),
            RimFinish::Break => surface::glaze_surface(rng, &GlazePick { color: break_color(self.outer), ..*self.outer }, Vec3::splat(0.5)),
            RimFinish::Accent => Material::plastic(self.outer.accent, 0.3).clearcoat(1.0, 0.04),
            RimFinish::Gold => Material::metal(f0::GOLD * rng.range(&(0.92..1.0)), rng.range(&(0.12..0.3))),
            RimFinish::Platinum => Material::metal(Vec3::new(0.72, 0.72, 0.74), rng.range(&(0.1..0.28))),
            RimFinish::Bare => finish::polished_stainless(rng),
        }
    }
}

pub fn rim_name(rim: RimFinish) -> &'static str {
    match rim {
        RimFinish::Gold => "gold rim",
        RimFinish::Platinum => "platinum rim",
        RimFinish::Accent => "coloured rim",
        RimFinish::Bare => "bare rim",
        _ => "",
    }
}
