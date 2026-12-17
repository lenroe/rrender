use std::f32::consts::{FRAC_PI_2, PI, TAU};

use glam::{Vec2, Vec3};
use rrender_model::{Material, Rng, Symmetry};

use super::lathe::{self, Body, Decor, Lip, Paint, Relief, Tint, Turned, Wall};
use crate::metric::{MM, range_mm};
use crate::{Part, finish, hull, mesh};

const SCALE_OFFSET: f32 = 0.35;
const CUP_ML: f32 = 236.6;
const OUNCE_ML: f32 = 29.57;

struct Scale<'a> {
    wall: &'a Wall<'a>,
    top: f32,
    tall: f32,
    stroke: f32,
    reference: f32,
}

impl Scale<'_> {
    fn tick(&self, shape: &mut mesh::Shape, s0: f32, s1: f32, y: f32) {
        self.wall.arc(shape, s0, s1, y, self.stroke, self.reference);
    }

    fn label(&self, shape: &mut mesh::Shape, text: &str, at: Vec2) {
        self.wall.text(shape, text, at, self.tall, self.stroke, self.reference);
    }

    fn fraction(&self, shape: &mut mesh::Shape, at: Vec2, value: (u32, u32)) {
        let size = 0.62 * self.tall;
        let center = at - Vec2::new(0.9 * size, 0.0);
        self.wall.text(shape, &value.0.to_string(), center + Vec2::new(-0.55 * size, 0.28 * size), size, self.stroke, self.reference);
        self.wall.text(shape, &value.1.to_string(), center + Vec2::new(0.55 * size, -0.28 * size), size, self.stroke, self.reference);
        self.wall.stroke(
            shape,
            center + Vec2::new(-0.5 * size, -0.55 * size),
            center + Vec2::new(0.5 * size, 0.55 * size),
            self.stroke,
            self.reference,
        );
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum JugForm {
    Borosilicate,
    Pressed,
    Polypropylene,
    Tritan,
    Stainless,
    Enamel,
    Aluminium,
}

impl JugForm {
    pub const ALL: [Self; 7] =
        [Self::Borosilicate, Self::Pressed, Self::Polypropylene, Self::Tritan, Self::Stainless, Self::Enamel, Self::Aluminium];

    pub fn name(self) -> &'static str {
        match self {
            Self::Borosilicate => "Borosilicate measuring jug",
            Self::Pressed => "Pressed glass measuring jug",
            Self::Polypropylene => "Polypropylene measuring jug",
            Self::Tritan => "Clear plastic measuring jug",
            Self::Stainless => "Stainless measuring jug",
            Self::Enamel => "Enamelled measuring jug",
            Self::Aluminium => "Aluminium measuring jug",
        }
    }

    fn is_glass(self) -> bool {
        matches!(self, Self::Borosilicate | Self::Pressed)
    }

    fn is_metal(self) -> bool {
        matches!(self, Self::Stainless | Self::Enamel | Self::Aluminium)
    }
}

#[derive(Clone, Debug)]
pub struct MeasuringJug {
    pub form: JugForm,
    pub ml: f32,
    pub height: f32,
    pub rim: f32,
    pub base: f32,
    pub wall: f32,
    pub bottom: f32,
    pub heel: f32,
    pub spout_out: f32,
    pub spout_width: f32,
    pub spout_rise: f32,
    pub spout_height: f32,
    pub pinch: f32,
    pub handle_reach: f32,
    pub handle_width: f32,
    pub handle_thick: f32,
    pub handle_top: f32,
    pub handle_bottom: f32,
    pub lip: Lip,
    pub ink: Vec3,
    pub cups: bool,
    pub ounces: bool,
    pub foot: Option<(f32, f32)>,
    pub hook: bool,
    pub inside_marks: bool,
    pub rim_band: Option<Vec3>,
    pub handle_color: Option<Vec3>,
}

impl MeasuringJug {
    pub fn sample(rng: &mut Rng) -> Self {
        let form = *rng.choose(&JugForm::ALL);
        Self::new(form, rng)
    }

    pub fn new(form: JugForm, rng: &mut Rng) -> Self {
        let ml: f32 = *rng.choose(&[250.0, 300.0, 500.0, 500.0, 600.0, 1000.0, 1000.0, 2000.0]);
        let slender = rng.range(&(0.95..1.35));
        let brim = rng.range(&(1.18..1.42));
        let taper = match form {
            JugForm::Polypropylene | JugForm::Tritan => rng.range(&(0.76..0.9)),
            JugForm::Stainless => rng.range(&(0.62..0.86)),
            _ => rng.range(&(0.84..0.98)),
        };
        let bore = (ml * 1e-6 * brim * 4.0 / (PI * slender * (0.5 + 0.5 * taper * taper))).cbrt();
        let wall = match form {
            JugForm::Borosilicate => range_mm(rng, 2.2, 3.4),
            JugForm::Pressed => range_mm(rng, 3.2, 5.0),
            JugForm::Polypropylene | JugForm::Tritan => range_mm(rng, 1.4, 2.6),
            JugForm::Stainless => range_mm(rng, 0.7, 1.1),
            JugForm::Enamel => range_mm(rng, 1.0, 1.5),
            JugForm::Aluminium => range_mm(rng, 1.0, 1.8),
        };
        let rim = bore + 2.0 * wall;
        let height = bore * slender + 3.0 * wall;
        let handle_top = height * rng.range(&(0.72..0.86));
        let handle_bottom = height * rng.range(&(0.2..0.34));
        let foot = (form == JugForm::Stainless && rng.chance(0.6)).then(|| (range_mm(rng, 5.0, 11.0), range_mm(rng, 2.0, 5.0)));
        let rim_color = *rng.choose(&[Vec3::new(0.04, 0.1, 0.4), Vec3::splat(0.03), Vec3::new(0.5, 0.05, 0.05)]);
        let handle_color = finish_color(rng);
        Self {
            form,
            ml,
            height,
            rim,
            base: rim * taper,
            wall,
            bottom: if form.is_glass() { wall * rng.range(&(1.6..2.6)) } else { wall * rng.range(&(1.1..1.6)) },
            heel: range_mm(rng, 3.0, 8.0),
            spout_out: rim * rng.range(&(0.09..0.17)),
            spout_width: rng.range(&(0.2..0.36)),
            spout_rise: range_mm(rng, 0.0, 5.0),
            spout_height: height * rng.range(&(0.16..0.28)),
            pinch: range_mm(rng, 0.0, 1.8),
            handle_reach: rim * rng.range(&(0.28..0.42)),
            handle_width: match form {
                JugForm::Borosilicate | JugForm::Pressed => range_mm(rng, 15.0, 24.0),
                JugForm::Stainless => range_mm(rng, 8.0, 16.0),
                _ => range_mm(rng, 14.0, 26.0),
            },
            handle_thick: if form.is_metal() { range_mm(rng, 2.0, 3.6) } else { range_mm(rng, 7.0, 13.0) },
            handle_top,
            handle_bottom,
            lip: if form.is_glass() { Lip::FirePolished } else { Lip::Bead(range_mm(rng, 0.3, 0.9)) },
            ink: ink_color(form, rng),
            cups: rng.chance(0.65),
            ounces: rng.chance(0.4),
            foot,
            hook: matches!(form, JugForm::Polypropylene | JugForm::Tritan) && rng.chance(0.5),
            inside_marks: form == JugForm::Stainless && rng.chance(0.7),
            rim_band: (form == JugForm::Enamel).then_some(rim_color),
            handle_color: (form == JugForm::Polypropylene).then_some(handle_color),
        }
    }

    fn outer(&self) -> Vec<Vec2> {
        let (rb, rr, h) = (0.5 * self.base, 0.5 * self.rim, self.height);
        let start = (2.4 * self.heel).max(4.0 * MM);
        let (mut points, mut corners) = lathe::base_points(rb, 3.0 * MM, self.heel, 0.8 * MM);
        let mut first = start;
        if let Some((extra, step)) = self.foot {
            let edge = rb + extra;
            points[3] = Vec2::new(edge, 0.0);
            points.push(Vec2::new(edge, step));
            corners.push(mesh::Corner::Fillet(0.4 * step));
            let shoulder = step + 6.0 * MM;
            points.push(Vec2::new(rb + (rr - rb) * shoulder / h, shoulder));
            corners.push(mesh::Corner::Fillet(0.8 * step));
            first = shoulder + 4.0 * MM;
        }
        for k in 0..=24 {
            let y = first + (h - first) * k as f32 / 24.0;
            points.push(Vec2::new(rb + (rr - rb) * y / h, y));
            corners.push(mesh::Corner::Sharp);
        }
        mesh::rounded(&points, &corners, false)
    }

    pub fn turned(&self) -> Turned {
        let outer = lathe::refine(&self.outer(), None, 1.0 * MM, 3.0 * MM);
        let wall = self.wall;
        let fillet = (0.6 * self.heel).max(wall).min(9.0 * MM);
        let inner = lathe::cup_floor(lathe::inner_wall(&outer, self.bottom + fillet, |_| wall), self.bottom, fillet, 0.0);
        Turned { outer, inner, lip: self.lip }
    }

    pub fn capacity(&self) -> f32 {
        self.turned().capacity()
    }

    fn material(&self, rng: &mut Rng) -> Material {
        match self.form {
            JugForm::Borosilicate => Material::glass(1.474).absorption(Vec3::new(0.96, 0.98, 0.97), 0.1).roughness(rng.range(&(0.0..0.01))),
            JugForm::Pressed => {
                let tint = if rng.chance(0.75) { Tint::Clear } else { Tint::Aqua };
                lathe::glass(rng, tint)
            }
            JugForm::Polypropylene => {
                let mut milky = Material::glass(1.49).absorption(Vec3::new(0.92, 0.92, 0.9), 0.03).roughness(rng.range(&(0.34..0.5)));
                milky.transmission = rng.range(&(0.45..0.75));
                milky.base_color = Vec3::new(0.9, 0.9, 0.88);
                milky
            }
            JugForm::Tritan => Material::glass(1.56)
                .absorption(Vec3::new(0.96, 0.97, 0.97), 0.08)
                .roughness(rng.range(&(0.02..0.08)))
                .worn(rng.range(&(0.2..0.6)), 0.1, 0.0),
            JugForm::Stainless => finish::kitchen_stainless(rng, finish::Grain::U).1,
            JugForm::Enamel => {
                Material::plastic(Vec3::new(0.86, 0.86, 0.82), rng.range(&(0.12..0.28))).clearcoat(1.0, 0.03).worn(0.15, 0.0, 0.0)
            }
            JugForm::Aluminium => finish::aluminium(rng, finish::Grain::U),
        }
    }

    fn handle_material(&self, rng: &mut Rng, body: &Material) -> Material {
        match (self.form, self.handle_color) {
            (JugForm::Polypropylene, Some(c)) => finish::molded(rng, c),
            (JugForm::Enamel, _) => Material::plastic(Vec3::new(0.86, 0.86, 0.82), 0.2).clearcoat(1.0, 0.03),
            _ => body.clone(),
        }
    }

    fn handle_path(&self) -> Vec<Vec3> {
        let radius_at = |y: f32| 0.5 * self.base + 0.5 * (self.rim - self.base) * (y / self.height);
        let (top, bottom, reach) = (self.handle_top, self.handle_bottom, self.handle_reach);
        let (xt, xb) = (radius_at(top) - 0.45 * self.wall, radius_at(bottom) - 0.45 * self.wall);
        let out = xt.max(xb) + reach;
        let span = top - bottom;
        let mut keys = vec![
            Vec2::new(xt, top),
            Vec2::new(xt + 0.5 * reach, top + 0.05 * span),
            Vec2::new(out, top - 0.25 * span),
            Vec2::new(out - 0.1 * reach, bottom + 0.22 * span),
        ];
        if self.hook {
            keys.push(Vec2::new(out - 0.22 * reach, bottom + 0.02 * span));
        } else {
            keys.push(Vec2::new(xb + 0.35 * reach, bottom + 0.02 * span));
            keys.push(Vec2::new(xb, bottom));
        }
        lathe::spline(&keys, 8).into_iter().map(|p| p.extend(0.0)).collect()
    }

    fn handle_half(&self, t: f32) -> Vec2 {
        let far = if self.hook { -0.35 * crate::mesh::ease((t - 0.82) / 0.18) } else { (-((1.0 - t) / 0.09).powi(2)).exp() };
        let end = (-(t / 0.09).powi(2)).exp() + far;
        Vec2::new(0.5 * self.handle_thick * (1.0 + 0.45 * end), 0.5 * self.handle_width * (1.0 + 0.16 * end))
    }

    fn warp(&self, theta: f32, p: Vec2) -> Vec2 {
        let (h, sh) = (self.height, self.spout_height);
        let lift = ((p.y - (h - sh)) / sh).max(0.0).powi(2);
        if lift == 0.0 {
            return p;
        }
        let delta = theta.rem_euclid(TAU) - PI;
        let g = (-(delta / self.spout_width).powi(2)).exp();
        let side = (-((delta.abs() - 1.7 * self.spout_width) / (0.8 * self.spout_width)).powi(2)).exp();
        Vec2::new(p.x + self.spout_out * lift * g - self.pinch * lift * side, p.y + self.spout_rise * lift * g)
    }

    fn graduation_steps(&self) -> (f32, f32) {
        match self.ml as u32 {
            0..=300 => (50.0, 25.0),
            301..=700 => (100.0, 50.0),
            701..=1200 => (200.0, 50.0),
            _ => (500.0, 100.0),
        }
    }

    fn add_scales(&self, shape: &mut mesh::Shape, turned: &Turned, rng: &mut Rng) {
        let wall = if self.inside_marks {
            Wall { turned, lift: -self.wall - 0.06 * MM, base: -self.wall + 0.02 * MM }
        } else {
            Wall { turned, lift: 0.06 * MM, base: -0.02 * MM }
        };
        let reference = 0.5 * self.rim;
        let scale = Scale {
            wall: &wall,
            top: self.height - self.spout_height - 3.0 * MM,
            tall: (0.024 * self.height).clamp(4.5 * MM, 7.0 * MM),
            stroke: 0.45 * MM + 0.15 * MM * rng.f32(),
            reference,
        };
        let column = -(FRAC_PI_2 - SCALE_OFFSET) * reference;
        self.add_metric_scale(shape, turned, &scale, column);
        if self.cups {
            self.add_cup_scale(shape, turned, &scale, (FRAC_PI_2 + SCALE_OFFSET) * reference);
        }
        if self.ounces {
            self.add_ounce_scale(shape, turned, &scale, column - 0.72 * reference);
        }
    }

    fn add_metric_scale(&self, shape: &mut mesh::Shape, turned: &Turned, scale: &Scale<'_>, column: f32) {
        let (major, minor) = self.graduation_steps();
        let reference = scale.reference;
        let mut ml = minor;
        while ml <= self.ml + 1.0 {
            let y = turned.level(ml * 1e-6);
            if y > scale.top {
                break;
            }
            let is_major = (ml / major).fract().abs() < 1e-3;
            let half = if is_major { 0.2 * reference } else { 0.11 * reference };
            scale.tick(shape, column - half, column + half, y);
            if is_major {
                let text = if (ml - self.ml).abs() < 1.0 { format!("{} ML", ml as u32) } else { format!("{}", ml as u32) };
                scale.label(shape, &text, Vec2::new(column + half + 0.5 * crate::text::stroke_width(&text, scale.tall) + 2.0 * MM, y));
            }
            ml += minor;
        }
    }

    fn add_cup_scale(&self, shape: &mut mesh::Shape, turned: &Turned, scale: &Scale<'_>, column: f32) {
        let reference = scale.reference;
        let mut quarter = 1;
        loop {
            let ml = CUP_ML * quarter as f32 / 4.0;
            let y = turned.level(ml * 1e-6);
            if y > scale.top || ml > self.ml + 1.0 {
                break;
            }
            let half = if quarter % 4 == 0 { 0.2 * reference } else { 0.1 * reference };
            scale.tick(shape, column - half, column + half, y);
            let at = Vec2::new(column - half - 2.0 * MM, y);
            match quarter % 4 {
                0 => {
                    let text = format!("{} CUP", quarter / 4);
                    scale.label(shape, &text, at - Vec2::new(0.5 * crate::text::stroke_width(&text, scale.tall), 0.0));
                }
                2 => scale.fraction(shape, at, (1, 2)),
                part => scale.fraction(shape, at, (part, 4)),
            }
            quarter += 1;
        }
    }

    fn add_ounce_scale(&self, shape: &mut mesh::Shape, turned: &Turned, scale: &Scale<'_>, column: f32) {
        let reference = scale.reference;
        let step = if self.ml > 700.0 { 8 } else { 4 };
        let mut oz = step;
        loop {
            let ml = oz as f32 * OUNCE_ML;
            let y = turned.level(ml * 1e-6);
            if y > scale.top || ml > self.ml + 1.0 {
                break;
            }
            scale.tick(shape, column - 0.08 * reference, column + 0.08 * reference, y);
            let text = format!("{oz} OZ");
            scale.label(
                shape,
                &text,
                Vec2::new(column + 0.1 * reference + 0.5 * crate::text::stroke_width(&text, scale.tall) + 1.5 * MM, y),
            );
            oz += step;
        }
    }

    fn decors(&self) -> Vec<Decor> {
        match self.rim_band {
            Some(color) => vec![Decor::band(self.height - 5.0 * MM, self.height + self.spout_rise + 5.0 * MM, Paint::Enamel(color))],
            None => Vec::new(),
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let turned = self.turned();
        let mut part = Part::new("measuring_jug", format!("{} {:.0} ml", self.form.name(), self.ml));
        let material = self.material(rng);
        let handle_material = self.handle_material(rng, &material);
        let slot = part.material(material);
        let decors = self.decors();
        let warp = |theta: f32, p: Vec2| self.warp(theta, p);
        let segments = mesh::segments_for(0.5 * self.rim).max(128);
        let body = Body {
            turned: &turned,
            reliefs: &[Relief::Plain],
            decors: &decors,
            tint: Tint::Clear,
            wobble: None,
            seams: None,
            warp: Some(&warp),
            crease: 75.0,
            segments,
        };
        body.add_to(&mut part, slot, rng);
        let mut marks = mesh::Shape::new();
        self.add_scales(&mut marks, &turned, rng);
        lathe::with_ink(&mut part, Material::plastic(self.ink, rng.range(&(0.28..0.45))), &marks);
        let handle_slot = if self.handle_color.is_some() || self.form == JugForm::Enamel { part.material(handle_material) } else { slot };
        let path = self.handle_path();
        let half = |t: f32| self.handle_half(t);
        part.add(handle_slot, &lathe::strap(&path, half, 3.0, 24));
        part.hulls(lathe::strap_hulls(&path, half, 5));
        part.hulls(turned.hulls(self.bottom, 1.4 * self.wall, 3, 8));
        let r = 0.5 * self.rim;
        part.hull(hull::cuboid(
            Vec3::new(-r - self.spout_out - 1.0 * MM, self.height - self.spout_height, -0.32 * r),
            Vec3::new(-r + 3.0 * MM, self.height + self.spout_rise + 2.0 * MM, 0.32 * r),
        ));
        part.symmetry(Symmetry::none());
        part
    }
}

fn ink_color(form: JugForm, rng: &mut Rng) -> Vec3 {
    let glass = [Vec3::new(0.6, 0.04, 0.03), Vec3::new(0.62, 0.05, 0.04), Vec3::new(0.05, 0.1, 0.45), Vec3::new(0.85, 0.85, 0.82)];
    let dark = [Vec3::new(0.06, 0.07, 0.3), Vec3::splat(0.03), Vec3::new(0.5, 0.05, 0.04)];
    let metal = [Vec3::splat(0.04), Vec3::new(0.05, 0.1, 0.35)];
    match form {
        JugForm::Borosilicate | JugForm::Pressed => *rng.choose(&glass),
        JugForm::Polypropylene | JugForm::Tritan => *rng.choose(&dark),
        JugForm::Stainless | JugForm::Aluminium => *rng.choose(&metal),
        JugForm::Enamel => *rng.choose(&dark),
    }
}

fn finish_color(rng: &mut Rng) -> Vec3 {
    *rng.choose(&[
        Vec3::new(0.88, 0.87, 0.82),
        Vec3::new(0.62, 0.08, 0.05),
        Vec3::new(0.04, 0.2, 0.4),
        Vec3::new(0.2, 0.4, 0.15),
        Vec3::splat(0.05),
    ])
}

pub fn measuring_jug(rng: &mut Rng) -> Part {
    MeasuringJug::sample(rng).build(rng)
}
