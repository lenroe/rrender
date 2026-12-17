use std::sync::Arc;

use glam::{Mat2, Vec2, Vec3};
use rrender_model::color::linear_to_srgb8;
use rrender_model::{Material, Rng, Texture};

use super::font;
use crate::Part;
use crate::metric::MM;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ink {
    pub color: Vec3,
    pub roughness: f32,
    pub metallic: f32,
}

impl Ink {
    pub fn new(color: Vec3, roughness: f32) -> Self {
        Self { color, roughness, metallic: 0.0 }
    }

    pub fn foil(color: Vec3, roughness: f32) -> Self {
        Self { color, roughness, metallic: 1.0 }
    }

    pub fn mix(self, other: Ink, t: f32) -> Ink {
        Ink {
            color: self.color.lerp(other.color, t),
            roughness: self.roughness + (other.roughness - self.roughness) * t,
            metallic: self.metallic + (other.metallic - self.metallic) * t,
        }
    }
}

pub fn hsv(h: f32, s: f32, v: f32) -> Vec3 {
    let h6 = h.rem_euclid(1.0) * 6.0;
    let c = v * s;
    let x = c * (1.0 - (h6.rem_euclid(2.0) - 1.0).abs());
    let (r, g, b) = match h6 as u32 {
        0 => (c, x, 0.0),
        1 => (x, c, 0.0),
        2 => (0.0, c, x),
        3 => (0.0, x, c),
        4 => (x, 0.0, c),
        _ => (c, 0.0, x),
    };
    let m = v - c;
    Vec3::new(r + m, g + m, b + m).powf(2.2)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Align {
    Left,
    Center,
    Right,
}

#[derive(Clone, Copy, Debug)]
pub struct Type {
    pub weight: f32,
    pub stretch: f32,
    pub slant: f32,
    pub tracking: f32,
    pub serif: bool,
}

impl Type {
    pub const SANS: Type = Type { weight: 0.13, stretch: 1.0, slant: 0.0, tracking: 0.0, serif: false };
    pub const BOLD: Type = Type { weight: 0.24, stretch: 1.05, slant: 0.0, tracking: 0.0, serif: false };
    pub const LIGHT: Type = Type { weight: 0.075, stretch: 1.0, slant: 0.0, tracking: 0.12, serif: false };
    pub const SERIF: Type = Type { weight: 0.1, stretch: 1.0, slant: 0.0, tracking: 0.04, serif: true };
    pub const SCRIPT: Type = Type { weight: 0.12, stretch: 1.05, slant: 0.28, tracking: -0.02, serif: false };

    pub fn sample_display(rng: &mut Rng) -> Type {
        let base = *rng.choose(&[Type::BOLD, Type::BOLD, Type::SERIF, Type::SCRIPT, Type::SANS, Type::LIGHT]);
        Type {
            weight: base.weight * rng.range(&(0.85..1.2)),
            stretch: base.stretch * rng.range(&(0.85..1.15)),
            tracking: base.tracking + rng.range(&(-0.02..0.08)),
            ..base
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct View {
    origin: Vec2,
    basis: Mat2,
}

impl View {
    const IDENTITY: View = View { origin: Vec2::ZERO, basis: Mat2::IDENTITY };

    fn apply(&self, p: Vec2) -> Vec2 {
        self.origin + self.basis * p
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Panel {
    pub min: Vec2,
    pub size: Vec2,
    pub quarter_turns: u32,
}

impl Panel {
    pub fn new(min: Vec2, size: Vec2) -> Self {
        Self { min, size, quarter_turns: 0 }
    }

    pub fn turned(self, quarter_turns: u32) -> Self {
        Self { quarter_turns, ..self }
    }

    pub fn width(&self) -> f32 {
        if self.quarter_turns.is_multiple_of(2) { self.size.x } else { self.size.y }
    }

    pub fn height(&self) -> f32 {
        if self.quarter_turns.is_multiple_of(2) { self.size.y } else { self.size.x }
    }

    fn view(&self) -> View {
        let (basis, corner) = match self.quarter_turns % 4 {
            0 => (Mat2::from_cols(Vec2::X, Vec2::Y), Vec2::ZERO),
            1 => (Mat2::from_cols(Vec2::Y, Vec2::NEG_X), Vec2::new(self.size.x, 0.0)),
            2 => (Mat2::from_cols(Vec2::NEG_X, Vec2::NEG_Y), self.size),
            _ => (Mat2::from_cols(Vec2::NEG_Y, Vec2::X), Vec2::new(0.0, self.size.y)),
        };
        View { origin: self.min + corner, basis }
    }
}

pub struct Art {
    pub width: u32,
    pub height: u32,
    pub size: Vec2,
    scale: f32,
    pixels: Vec<Ink>,
    view: View,
}

impl Art {
    pub fn new(size: Vec2, longest_px: u32, ground: Ink) -> Self {
        let scale = longest_px as f32 / size.max_element();
        let (width, height) = ((size.x * scale).ceil().max(8.0) as u32, (size.y * scale).ceil().max(8.0) as u32);
        Self { width, height, size, scale, pixels: vec![ground; (width * height) as usize], view: View::IDENTITY }
    }

    pub fn on(&mut self, panel: Panel) -> &mut Self {
        self.view = panel.view();
        self
    }

    pub fn whole(&mut self) -> &mut Self {
        self.view = View::IDENTITY;
        self
    }

    pub fn uv(&self, sheet: Vec2) -> Vec2 {
        sheet / self.size
    }

    pub fn pixel(&self, x: u32, y: u32) -> Ink {
        self.pixels[(y * self.width + x) as usize]
    }

    pub fn is_blank_between(&self, a: Vec2, b: Vec2) -> bool {
        let ground = self.pixels[0];
        let (lo, hi) = ((a * self.scale).as_uvec2(), (b * self.scale).as_uvec2());
        (lo.y..hi.y.min(self.height)).all(|y| (lo.x..hi.x.min(self.width)).all(|x| self.pixel(x, y) == ground))
    }

    fn shade(&mut self, corners: [Vec2; 2], distance: impl Fn(Vec2) -> f32, paint: impl Fn(Vec2) -> Ink, feather: f32) {
        let v = self.view;
        let inverse = v.basis.transpose();
        let (a, b) = (v.apply(corners[0]), v.apply(corners[1]));
        let margin = feather + 1.5 / self.scale;
        let (lo, hi) = (a.min(b) - Vec2::splat(margin), a.max(b) + Vec2::splat(margin));
        let x0 = ((lo.x * self.scale).floor().max(0.0)) as u32;
        let y0 = ((lo.y * self.scale).floor().max(0.0)) as u32;
        let x1 = ((hi.x * self.scale).ceil().max(0.0) as u32).min(self.width);
        let y1 = ((hi.y * self.scale).ceil().max(0.0) as u32).min(self.height);
        let half = 0.5 / self.scale;
        let width = self.width;
        for y in y0..y1 {
            for x in x0..x1 {
                let sheet = Vec2::new((x as f32 + 0.5) / self.scale, (y as f32 + 0.5) / self.scale);
                let local = inverse * (sheet - v.origin);
                let d = distance(local);
                let edge = (half + feather).max(1e-6);
                let cover = (0.5 - d / (2.0 * edge)).clamp(0.0, 1.0);
                if cover > 0.0 {
                    let i = (y * width + x) as usize;
                    self.pixels[i] = self.pixels[i].mix(paint(local), cover);
                }
            }
        }
    }

    pub fn rect(&mut self, min: Vec2, max: Vec2, ink: Ink) {
        self.shade([min, max], |p| box_distance(p, min, max), |_| ink, 0.0);
    }

    pub fn rounded(&mut self, min: Vec2, max: Vec2, radius: f32, ink: Ink) {
        self.shade([min, max], |p| rounded_distance(p, min, max, radius), |_| ink, 0.0);
    }

    pub fn gradient(&mut self, min: Vec2, max: Vec2, from: Ink, to: Ink, direction: Vec2) {
        let d = direction.normalize_or(Vec2::Y);
        let span = (max - min).abs().dot(d.abs()).max(1e-6);
        let start = if d.x + d.y >= 0.0 { min } else { max };
        self.shade([min, max], |p| box_distance(p, min, max), |p| from.mix(to, ((p - start).dot(d) / span).clamp(0.0, 1.0)), 0.0);
    }

    pub fn ellipse(&mut self, center: Vec2, radius: Vec2, ink: Ink) {
        self.shade([center - radius, center + radius], |p| ellipse_distance(p, center, radius), |_| ink, 0.0);
    }

    pub fn soft_ellipse(&mut self, center: Vec2, radius: Vec2, feather: f32, ink: Ink) {
        self.shade([center - radius, center + radius], |p| ellipse_distance(p, center, radius), |_| ink, feather);
    }

    pub fn shaded_ellipse(&mut self, center: Vec2, radius: Vec2, paint: impl Fn(Vec2) -> Ink) {
        self.shade([center - radius, center + radius], |p| ellipse_distance(p, center, radius), paint, 0.0);
    }

    pub fn ring(&mut self, center: Vec2, radius: f32, width: f32, ink: Ink) {
        let r = Vec2::splat(radius + width);
        self.shade([center - r, center + r], |p| (p.distance(center) - radius).abs() - 0.5 * width, |_| ink, 0.0);
    }

    pub fn line(&mut self, a: Vec2, b: Vec2, width: f32, ink: Ink) {
        let r = Vec2::splat(0.5 * width);
        self.shade([a.min(b) - r, a.max(b) + r], |p| segment_distance(p, a, b) - 0.5 * width, |_| ink, 0.0);
    }

    pub fn polyline(&mut self, points: &[Vec2], width: f32, ink: Ink) {
        let r = Vec2::splat(0.5 * width);
        let (lo, hi) = points.iter().fold((Vec2::MAX, Vec2::MIN), |(l, h), &p| (l.min(p), h.max(p)));
        self.shade(
            [lo - r, hi + r],
            |p| points.windows(2).map(|s| segment_distance(p, s[0], s[1])).fold(f32::MAX, f32::min) - 0.5 * width,
            |_| ink,
            0.0,
        );
    }

    pub fn polygon(&mut self, points: &[Vec2], ink: Ink) {
        let (lo, hi) = points.iter().fold((Vec2::MAX, Vec2::MIN), |(l, h), &p| (l.min(p), h.max(p)));
        self.shade([lo, hi], |p| polygon_distance(p, points), |_| ink, 0.0);
    }

    pub fn text(&mut self, at: Vec2, height: f32, style: Type, align: Align, text: &str, ink: Ink) -> f32 {
        let unit = height / 6.0;
        let stretch = unit * style.stretch;
        let track = style.tracking * height;
        let glyphs: Vec<font::Glyph> = text.chars().map(font::glyph).collect();
        let total: f32 = glyphs.iter().map(|g| g.advance * stretch + track).sum::<f32>() - 1.5 * stretch - track;
        let mut x = at.x
            - match align {
                Align::Left => 0.0,
                Align::Center => 0.5 * total,
                Align::Right => total,
            };
        let half = 0.5 * style.weight * height;
        let lift = |q: Vec2, x: f32| Vec2::new(x + (q.x + style.slant * q.y) * stretch, at.y - q.y * unit);
        for (g, c) in glyphs.iter().zip(text.chars()) {
            let mut segments: Vec<(Vec2, Vec2)> = Vec::new();
            for line in &g.lines {
                for s in line.windows(2) {
                    segments.push((lift(s[0], x), lift(s[1], x)));
                }
                if style.serif {
                    for (end, next) in [(line[0], line[1]), (line[line.len() - 1], line[line.len() - 2])] {
                        let top_serif = end.y > 5.5 && !c.is_lowercase();
                        if (end - next).x.abs() < 0.2 * (end - next).y.abs() && (end.y < 0.2 || top_serif) {
                            let foot = lift(end, x);
                            segments.push((foot - Vec2::new(1.1 * unit, 0.0), foot + Vec2::new(1.1 * unit, 0.0)));
                        }
                    }
                }
            }
            if !segments.is_empty() {
                let (lo, hi) = segments.iter().flat_map(|s| [s.0, s.1]).fold((Vec2::MAX, Vec2::MIN), |(l, h), p| (l.min(p), h.max(p)));
                let r = Vec2::splat(half);
                self.shade(
                    [lo - r, hi + r],
                    |p| segments.iter().map(|&(a, b)| segment_distance(p, a, b)).fold(f32::MAX, f32::min) - half,
                    |_| ink,
                    0.0,
                );
            }
            x += g.advance * stretch + track;
        }
        total
    }

    #[allow(clippy::too_many_arguments)]
    pub fn fit_text(&mut self, at: Vec2, height: f32, max_width: f32, style: Type, align: Align, text: &str, ink: Ink) {
        let probe =
            (font::width(text) * style.stretch + style.tracking * 6.0 * text.chars().count().saturating_sub(1) as f32) * height / 6.0;
        let fitted = if probe > max_width { height * max_width / probe } else { height };
        self.text(at, fitted, style, align, text, ink);
    }

    pub fn crease(&mut self, a: Vec2, b: Vec2, width: f32, seed: u32) {
        let lighten = Vec3::splat(0.82);
        let v = self.view;
        let inverse = v.basis.transpose();
        let (pa, pb) = (v.apply(a), v.apply(b));
        let r = Vec2::splat(width);
        let (lo, hi) = ((pa.min(pb) - r) * self.scale, (pa.max(pb) + r) * self.scale);
        for y in lo.y.max(0.0) as u32..(hi.y.ceil() as u32).min(self.height) {
            for x in lo.x.max(0.0) as u32..(hi.x.ceil() as u32).min(self.width) {
                let sheet = Vec2::new(x as f32 + 0.5, y as f32 + 0.5) / self.scale;
                let local = inverse * (sheet - v.origin);
                let d = segment_distance(local, a, b);
                let wear = (1.0 - d / width).clamp(0.0, 1.0);
                let cell = (hash(seed, x / 3, y / 3) & 255) as f32 / 255.0;
                if cell < 0.72 * wear {
                    let i = (y * self.width + x) as usize;
                    let p = &mut self.pixels[i];
                    p.color = p.color.lerp(lighten, 0.45 * wear);
                    p.roughness = (p.roughness + 0.15 * wear).min(1.0);
                }
            }
        }
    }

    pub fn gloss(&mut self, roughness: f32) {
        for p in &mut self.pixels {
            if p.metallic < 0.5 {
                p.roughness = (p.roughness * roughness / 0.62).clamp(0.05, 1.0);
            }
        }
    }

    pub fn material(&self, part: &mut Part, finish: Material, foil: bool) -> Material {
        let n = self.pixels.len();
        let (mut color, mut mr) = (Vec::with_capacity(4 * n), Vec::with_capacity(4 * n));
        for p in &self.pixels {
            let c = linear_to_srgb8(p.color);
            color.extend([c[0], c[1], c[2], 255]);
            mr.extend([0, (p.roughness.clamp(0.0, 1.0) * 255.0) as u8, (p.metallic.clamp(0.0, 1.0) * 255.0) as u8, 255]);
        }
        let make = |data| Arc::new(Texture::from_rgba8(self.width, self.height, data).expect("art size"));
        let color_id = part.texture(make(color));
        let mr_id = part.texture(make(mr));
        let mut m = finish.tint(Vec3::ONE).base_texture(color_id).uv_scale(Vec2::ONE);
        m.metallic = if foil { 1.0 } else { 0.0 };
        m.roughness = 1.0;
        m.metallic_roughness_texture = Some(mr_id);
        m
    }
}

fn hash(seed: u32, x: u32, y: u32) -> u32 {
    let mut h = seed.wrapping_mul(0x9E37_79B1) ^ x.wrapping_mul(0x85EB_CA77) ^ y.wrapping_mul(0xC2B2_AE3D);
    h ^= h >> 15;
    h = h.wrapping_mul(0x2C1B_3C6D);
    h ^ (h >> 13)
}

pub fn box_distance(p: Vec2, min: Vec2, max: Vec2) -> f32 {
    let c = 0.5 * (min + max);
    let d = (p - c).abs() - 0.5 * (max - min);
    d.max(Vec2::ZERO).length() + d.x.max(d.y).min(0.0)
}

pub fn rounded_distance(p: Vec2, min: Vec2, max: Vec2, radius: f32) -> f32 {
    let r = radius.min(0.5 * (max - min).min_element()).max(0.0);
    box_distance(p, min + Vec2::splat(r), max - Vec2::splat(r)) - r
}

pub fn ellipse_distance(p: Vec2, c: Vec2, r: Vec2) -> f32 {
    let q = (p - c) / r;
    let k = q.length();
    if k < 1e-6 {
        return -r.min_element();
    }
    (k - 1.0) * (q * r).length() / k.max(1e-6)
}

pub fn segment_distance(p: Vec2, a: Vec2, b: Vec2) -> f32 {
    let ab = b - a;
    let t = ((p - a).dot(ab) / ab.length_squared().max(1e-16)).clamp(0.0, 1.0);
    (p - (a + ab * t)).length()
}

pub fn polygon_distance(p: Vec2, points: &[Vec2]) -> f32 {
    let mut inside = false;
    let mut nearest = f32::MAX;
    let n = points.len();
    let mut j = n - 1;
    for i in 0..n {
        let (a, b) = (points[i], points[j]);
        nearest = nearest.min(segment_distance(p, a, b));
        if (a.y > p.y) != (b.y > p.y) && p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x {
            inside = !inside;
        }
        j = i;
    }
    if inside { -nearest } else { nearest }
}

pub fn mm(x: f32, y: f32) -> Vec2 {
    Vec2::new(x, y) * MM
}
