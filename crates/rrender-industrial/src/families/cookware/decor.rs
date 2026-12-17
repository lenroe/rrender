use std::f32::consts::TAU;
use std::sync::Arc;

use glam::{Vec2, Vec3};
use rrender_model::{Rng, Texture};

fn to_srgb(x: f32) -> u8 {
    let x = x.clamp(0.0, 1.0);
    let s = if x < 0.0031308 { 12.92 * x } else { 1.055 * x.powf(1.0 / 2.4) - 0.055 };
    (255.0 * s).round() as u8
}

pub struct Painter {
    width: usize,
    height: usize,
    length: f32,
    around: Vec<f32>,
    pixels: Vec<Vec3>,
}

impl Painter {
    pub fn new(width: u32, height: u32, length: f32, circumference: &dyn Fn(f32) -> f32, base: Vec3) -> Self {
        let around = (0..height).map(|row| circumference(length * (row as f32 + 0.5) / height as f32)).collect();
        Self { width: width as usize, height: height as usize, length, around, pixels: vec![base; (width * height) as usize] }
    }

    fn metres_per_v(&self) -> f32 {
        self.length / self.height as f32
    }

    fn metres_per_u(&self, row: usize) -> f32 {
        self.around[row].max(1e-5) / self.width as f32
    }

    pub fn shade(&mut self, f: impl Fn(f32) -> f32) {
        for row in 0..self.height {
            let m = f(self.length * (row as f32 + 0.5) / self.height as f32);
            for x in 0..self.width {
                self.pixels[row * self.width + x] *= m;
            }
        }
    }

    pub fn tint(&mut self, f: impl Fn(f32, f32) -> (Vec3, f32)) {
        for row in 0..self.height {
            let v = self.length * (row as f32 + 0.5) / self.height as f32;
            for x in 0..self.width {
                let (color, alpha) = f(x as f32 / self.width as f32, v);
                let p = &mut self.pixels[row * self.width + x];
                *p = p.lerp(color, alpha.clamp(0.0, 1.0));
            }
        }
    }

    fn splat(&mut self, center: (f32, f32), reach: f32, color: Vec3, shape: &dyn Fn(Vec2) -> f32) {
        let (cu, cv) = center;
        let dv = self.metres_per_v();
        let rows = (reach / dv).ceil() as i32 + 1;
        let center_row = (cv / dv - 0.5).round() as i32;
        for row in (center_row - rows).max(0)..=(center_row + rows).min(self.height as i32 - 1) {
            let du = self.metres_per_u(row as usize);
            let cols = ((reach / du).ceil() as i32 + 1).min(self.width as i32 / 2);
            let cx = (cu.rem_euclid(1.0) * self.width as f32 - 0.5).round() as i32;
            for dx in -cols..=cols {
                let x = (cx + dx).rem_euclid(self.width as i32) as usize;
                let offset = Vec2::new(dx as f32 * du, (row as f32 + 0.5) * dv - cv);
                let d = shape(offset);
                let aa = 0.7 * dv.max(du);
                let alpha = (0.5 - d / aa).clamp(0.0, 1.0);
                if alpha > 0.0 {
                    let p = &mut self.pixels[row as usize * self.width + x];
                    *p = p.lerp(color, alpha);
                }
            }
        }
    }

    pub fn disc(&mut self, center: (f32, f32), radius: f32, color: Vec3) {
        self.splat(center, radius + self.metres_per_v(), color, &|o| o.length() - radius);
    }

    pub fn ellipse(&mut self, center: (f32, f32), half: Vec2, angle: f32, color: Vec3) {
        let (s, c) = angle.sin_cos();
        let reach = half.max_element() + self.metres_per_v();
        self.splat(center, reach, color, &|o| {
            let q = Vec2::new(c * o.x + s * o.y, -s * o.x + c * o.y);
            let norm = (q / half).length().max(1e-4);
            (norm - 1.0) * half.min_element()
        });
    }

    pub fn capsule(&mut self, a: (f32, f32), b: (f32, f32), radius: f32, color: Vec3) {
        let (cu, cv) = (a.0 + 0.5 * wrap_delta(a.0, b.0), 0.5 * (a.1 + b.1));
        let around = self.around[((cv / self.length * self.height as f32) as usize).min(self.height - 1)];
        let pa = Vec2::new(wrap_delta(cu, a.0) * around, a.1 - cv);
        let pb = Vec2::new(wrap_delta(cu, b.0) * around, b.1 - cv);
        let reach = 0.5 * pa.distance(pb) + radius + self.metres_per_v();
        self.splat((cu, cv), reach, color, &|o| {
            let d = pb - pa;
            let t = ((o - pa).dot(d) / d.length_squared().max(1e-9)).clamp(0.0, 1.0);
            (o - pa - d * t).length() - radius
        });
    }

    pub fn rect(&mut self, center: (f32, f32), half: Vec2, color: Vec3) {
        let reach = half.length() + self.metres_per_v();
        self.splat(center, reach, color, &|o| (o.abs() - half).max_element());
    }

    pub fn flip_v(&mut self) {
        self.around.reverse();
        for row in 0..self.height / 2 {
            let (a, b) = (row * self.width, (self.height - 1 - row) * self.width);
            for x in 0..self.width {
                self.pixels.swap(a + x, b + x);
            }
        }
    }

    pub fn band(&mut self, v0: f32, v1: f32, color: Vec3, wobble: f32, phase: f32) {
        let (lo, hi) = (v0.min(v1), v0.max(v1));
        let dv = self.metres_per_v();
        for row in 0..self.height {
            let v = (row as f32 + 0.5) * dv;
            for x in 0..self.width {
                let u = x as f32 / self.width as f32;
                let wave = wobble * (0.6 * (TAU * 3.0 * u + phase).sin() + 0.4 * (TAU * 7.0 * u + 1.7 * phase).sin());
                let edge = ((v - lo - wave) / dv).min((hi + wave - v) / dv).clamp(0.0, 1.0);
                if edge > 0.0 {
                    let p = &mut self.pixels[row * self.width + x];
                    *p = p.lerp(color, edge);
                }
            }
        }
    }

    pub fn texture(self) -> Arc<Texture> {
        let data = self.pixels.iter().flat_map(|c| [to_srgb(c.x), to_srgb(c.y), to_srgb(c.z), 255]).collect();
        Arc::new(Texture::from_rgba8(self.width as u32, self.height as u32, data).expect("decor texture"))
    }

    pub fn circumference_at(&self, v: f32) -> f32 {
        self.around[((v / self.length * self.height as f32) as usize).min(self.height - 1)]
    }
}

fn wrap_delta(a: f32, b: f32) -> f32 {
    let d = (b - a).rem_euclid(1.0);
    if d > 0.5 { d - 1.0 } else { d }
}

fn sprig(p: &mut Painter, at: (f32, f32), size: f32, angle: f32, ink: Vec3, accent: Vec3) {
    let around = p.circumference_at(at.1).max(1e-4);
    let (s, c) = angle.sin_cos();
    let local = |x: f32, y: f32| -> (f32, f32) {
        let (ox, oy) = (c * x - s * y, s * x + c * y);
        (at.0 + ox / around, at.1 + oy)
    };
    let stem_a = local(-0.5 * size, 0.42 * size);
    let stem_b = local(0.45 * size, -0.25 * size);
    p.capsule(stem_a, stem_b, 0.035 * size, ink);
    for (fx, side) in [(-0.25, 1.0), (0.0, -1.0), (0.2, 1.0), (0.42, -0.9)] {
        let base = local(fx * size, (0.42 - (fx + 0.5) * 0.7) * size);
        let tip = local((fx + 0.1) * size, (0.42 - (fx + 0.5) * 0.7 + side * 0.28) * size);
        p.capsule(base, tip, 0.05 * size, ink);
        p.ellipse(tip, Vec2::new(0.13 * size, 0.06 * size), angle + side * 0.6, ink);
    }
    let bloom = local(0.48 * size, -0.3 * size);
    for k in 0..5 {
        let a = TAU * k as f32 / 5.0 + 0.3;
        let at = local(0.48 * size + 0.17 * size * a.cos(), -0.3 * size + 0.17 * size * a.sin());
        p.ellipse(at, Vec2::new(0.13 * size, 0.08 * size), a + angle, accent);
    }
    p.disc(bloom, 0.07 * size, ink);
}

fn rosette(p: &mut Painter, radius: f32, ink: Vec3, accent: Vec3, petals: u32) {
    let v = p.length - 0.58 * radius;
    let wide = 0.42 * p.circumference_at(v).max(1e-4) / petals as f32;
    for k in 0..petals {
        p.ellipse((k as f32 / petals as f32, v), Vec2::new(wide, 0.42 * radius), 0.0, ink);
        let between = (k as f32 + 0.5) / petals as f32;
        p.disc((between, p.length - 1.08 * radius), 0.075 * radius, ink);
    }
    p.band(p.length - 1.3 * radius, p.length - 1.24 * radius, ink, 0.0, 0.0);
    p.band(p.length - 0.17 * radius, p.length, accent, 0.0, 0.0);
}

#[derive(Clone, Copy, Debug)]
pub struct Band {
    pub at: f32,
    pub width: f32,
    pub color: Vec3,
    pub wobble: f32,
}

#[derive(Clone, Debug)]
pub enum Pattern {
    Plain,
    Bands(Vec<Band>),
    Sprigs { ink: Vec3, accent: Vec3, count: u32, size: f32, at: f32, bands: Vec<Band> },
    Dots { color: Vec3, count: u32, rows: u32, radius: f32, spacing: f32, at: f32 },
    Scallops { color: Vec3, count: u32, depth: f32, at: f32, inner: Vec3 },
    Checks { color: Vec3, count: u32, rows: u32, height: f32, at: f32 },
    Brush { colors: Vec<Vec3>, width: f32, wobble: f32, at: f32 },
    Medallion { ink: Vec3, accent: Vec3, radius: f32, petals: u32, bands: Vec<Band> },
}

fn apply_bands(p: &mut Painter, bands: &[Band], phase: f32) {
    for (k, b) in bands.iter().enumerate() {
        p.band(b.at, b.at + b.width, b.color, b.wobble, phase + k as f32 * 2.1);
    }
}

pub fn paint(p: &mut Painter, pattern: &Pattern, rng: &mut Rng) {
    let phase = rng.range(&(0.0..TAU));
    match pattern {
        Pattern::Plain => {}
        Pattern::Bands(bands) => apply_bands(p, bands, phase),
        Pattern::Sprigs { ink, accent, count, size, at, bands } => {
            apply_bands(p, bands, phase);
            let offset = rng.f32();
            for k in 0..*count {
                let u = (offset + k as f32 / *count as f32) % 1.0;
                sprig(p, (u, *at), *size, rng.range(&(-0.25..0.25)), *ink, *accent);
            }
        }
        Pattern::Dots { color, count, rows, radius, spacing, at } => {
            let offset = rng.f32();
            for row in 0..*rows {
                let shift = if row % 2 == 1 { 0.5 / *count as f32 } else { 0.0 };
                for k in 0..*count {
                    let v = at + *spacing * row as f32;
                    p.disc(((offset + shift + k as f32 / *count as f32) % 1.0, v), *radius, *color);
                }
            }
        }
        Pattern::Scallops { color, count, depth, at, inner } => {
            let offset = rng.f32();
            for k in 0..*count {
                let u = (offset + (k as f32 + 0.5) / *count as f32) % 1.0;
                let around = p.circumference_at(*at).max(1e-4);
                let half = 0.5 * around / *count as f32;
                p.ellipse((u, *at), Vec2::new(half * 1.04, *depth), 0.0, *color);
                p.ellipse((u, *at - 0.12 * depth), Vec2::new(half * 0.72, *depth * 0.62), 0.0, *inner);
                p.disc((u, *at + 0.05 * depth), 0.14 * depth, *color);
            }
            p.band(at - 1.15 * depth, at - 0.72 * depth, *color, 0.0, 0.0);
        }
        Pattern::Checks { color, count, rows, height, at } => {
            let cell = height / *rows as f32;
            for row in 0..*rows {
                for k in (row % 2..count * 2).step_by(2) {
                    let u0 = k as f32 / (2 * count) as f32;
                    let v = at + cell * (row as f32 + 0.5);
                    let around = p.circumference_at(v).max(1e-4);
                    let half = Vec2::new(0.5 * around / (2 * count) as f32, 0.5 * cell);
                    p.rect((u0, v), half * 0.94, *color);
                }
            }
        }
        Pattern::Brush { colors, width, wobble, at } => {
            for (k, c) in colors.iter().enumerate() {
                let v = at + k as f32 * width * 1.5;
                p.band(v, v + width, *c, *wobble, phase + k as f32);
            }
        }
        Pattern::Medallion { ink, accent, radius, petals, bands } => {
            apply_bands(p, bands, phase);
            rosette(p, *radius, *ink, *accent, *petals);
        }
    }
}

pub fn pattern_name(pattern: &Pattern) -> &'static str {
    match pattern {
        Pattern::Plain => "",
        Pattern::Bands(b) if b.len() == 1 => "single band",
        Pattern::Bands(_) => "banded",
        Pattern::Sprigs { .. } => "floral sprigs",
        Pattern::Dots { .. } => "dotted",
        Pattern::Scallops { .. } => "scalloped border",
        Pattern::Checks { .. } => "checkered band",
        Pattern::Brush { .. } => "brushed stripes",
        Pattern::Medallion { .. } => "medallion",
    }
}
