use std::f32::consts::TAU;
use std::sync::Arc;

use glam::{Vec2, Vec3};
use rrender_model::{FinishLayer, Mask, Material, Rng, Texture};

use crate::Part;
use crate::mesh::Shape;
use crate::metric::MM;
use crate::text;

#[derive(Clone, Copy, Debug)]
pub struct Ink {
    pub color: [u8; 3],
    pub roughness: f32,
    pub metal: bool,
}

impl Ink {
    pub const fn flat(color: [u8; 3]) -> Self {
        Self { color, roughness: 0.55, metal: false }
    }
    pub const fn foil(color: [u8; 3]) -> Self {
        Self { color, roughness: 0.25, metal: true }
    }
}

pub struct Art {
    pub w: u32,
    pub h: u32,
    color: Vec<[u8; 3]>,
    gloss: Vec<[u8; 2]>,
}

impl Art {
    pub fn new(w: u32, h: u32, ground: Ink) -> Self {
        let n = (w * h) as usize;
        Self { w, h, color: vec![ground.color; n], gloss: vec![Self::channel(ground); n] }
    }

    fn channel(ink: Ink) -> [u8; 2] {
        [(ink.roughness * 255.0) as u8, if ink.metal { 255 } else { 0 }]
    }

    fn plot(&mut self, x: i32, y: i32, ink: Ink) {
        if x >= 0 && y >= 0 && x < self.w as i32 && y < self.h as i32 {
            let i = y as usize * self.w as usize + x as usize;
            self.color[i] = ink.color;
            self.gloss[i] = Self::channel(ink);
        }
    }

    fn sized(&self, v: f32) -> f32 {
        v * self.h as f32
    }

    pub fn band(&mut self, y0: f32, y1: f32, ink: Ink) {
        let (a, b) = (self.sized(y0) as i32, self.sized(y1) as i32);
        for y in a..b {
            for x in 0..self.w as i32 {
                self.plot(x, y, ink);
            }
        }
    }

    pub fn band_rect(&mut self, x0: f32, x1: f32, y0: f32, y1: f32, ink: Ink) {
        for y in y0 as i32..y1.ceil() as i32 {
            for x in x0 as i32..x1.ceil() as i32 {
                self.plot(x, y, ink);
            }
        }
    }

    pub fn gradient(&mut self, y0: f32, y1: f32, a: [u8; 3], b: [u8; 3], roughness: f32) {
        let (from, to) = (self.sized(y0) as i32, self.sized(y1) as i32);
        for y in from..to {
            let t = (y - from) as f32 / (to - from).max(1) as f32;
            let mix = |p: u8, q: u8| (p as f32 + (q as f32 - p as f32) * t) as u8;
            let ink = Ink { color: [mix(a[0], b[0]), mix(a[1], b[1]), mix(a[2], b[2])], roughness, metal: false };
            for x in 0..self.w as i32 {
                self.plot(x, y, ink);
            }
        }
    }

    pub fn capsule(&mut self, a: Vec2, b: Vec2, radius: f32, ink: Ink) {
        let (lo, hi) = (a.min(b) - radius - 1.0, a.max(b) + radius + 1.0);
        for y in lo.y as i32..hi.y as i32 + 1 {
            for x in lo.x as i32..hi.x as i32 + 1 {
                let p = Vec2::new(x as f32, y as f32);
                let ab = b - a;
                let t = ((p - a).dot(ab) / ab.length_squared().max(1e-6)).clamp(0.0, 1.0);
                if p.distance(a + ab * t) <= radius {
                    self.plot(x, y, ink);
                }
            }
        }
    }

    pub fn disc(&mut self, c: Vec2, r: f32, ink: Ink) {
        self.capsule(c, c, r, ink);
    }

    pub fn circle(&mut self, c: Vec2, r: f32, line: f32, ink: Ink) {
        let n = (r * 0.8) as usize + 24;
        let pts: Vec<Vec2> = (0..=n).map(|k| c + Vec2::from_angle(TAU * k as f32 / n as f32) * r).collect();
        for w in pts.windows(2) {
            self.capsule(w[0], w[1], 0.5 * line, ink);
        }
    }

    pub fn frame(&mut self, inset: f32, line: f32, ink: Ink) {
        let (x0, x1) = (inset, self.w as f32 - inset);
        let (y0, y1) = (inset, self.h as f32 - inset);
        for (a, b) in [
            (Vec2::new(x0, y0), Vec2::new(x1, y0)),
            (Vec2::new(x1, y0), Vec2::new(x1, y1)),
            (Vec2::new(x1, y1), Vec2::new(x0, y1)),
            (Vec2::new(x0, y1), Vec2::new(x0, y0)),
        ] {
            self.capsule(a, b, 0.5 * line, ink);
        }
    }

    pub fn write(&mut self, text_: &str, x: f32, y: f32, height: f32, weight: f32, ink: Ink) {
        for (a, b) in text::stroke_segments(text_, Vec2::new(x, y), height) {
            self.capsule(a, b, 0.5 * weight, ink);
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub fn write_fit(&mut self, text_: &str, x: f32, y: f32, width: f32, height: f32, weight: f32, ink: Ink) {
        let natural = text::stroke_width(text_, height);
        let scale = (width / natural.max(1.0)).min(1.0);
        self.write(text_, x, y, height * scale, weight * scale.max(0.7), ink);
    }

    #[allow(clippy::too_many_arguments)]
    pub fn lines(&mut self, x0: f32, x1: f32, y: f32, rows: usize, leading: f32, height: f32, ink: Ink, rng: &mut Rng) {
        for row in 0..rows {
            let ry = y - row as f32 * leading;
            let end = if row + 1 == rows { x0 + (x1 - x0) * rng.range(&(0.3..0.7)) } else { x1 };
            let mut x = x0;
            while x < end {
                let run = height * rng.range(&(1.5..4.5));
                let stop = (x + run).min(end);
                self.capsule(Vec2::new(x, ry), Vec2::new(stop, ry), 0.32 * height, ink);
                x = stop + height * 0.9;
            }
        }
    }

    pub fn textures(&self) -> (Texture, Texture) {
        let color: Vec<u8> = self.color.iter().flat_map(|c| [c[0], c[1], c[2], 255]).collect();
        let gloss: Vec<u8> = self.gloss.iter().flat_map(|g| [0, g[0], g[1], 255]).collect();
        (Texture::from_rgba8(self.w, self.h, color).expect("label size"), Texture::from_rgba8(self.w, self.h, gloss).expect("label size"))
    }

    pub fn material(self, part: &mut Part, grain: Option<f32>) -> Material {
        let (color, gloss) = self.textures();
        let (color, gloss) = (part.texture(Arc::new(color)), part.texture(Arc::new(gloss)));
        let mut m = Material::plastic(Vec3::ONE, 1.0).base_texture(color);
        m.metallic = 1.0;
        m.metallic_roughness_texture = Some(gloss);
        match grain {
            Some(tilt) => m.with_finish(FinishLayer { bump: tilt, ..FinishLayer::new(Mask::Noise, 0.0009) }),
            None => m,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Outline {
    Rect,
    Rounded,
    Oval,
    Shield,
    Notched,
}

impl Outline {
    fn half_width(self, v: f32) -> f32 {
        let c = (2.0 * v - 1.0).abs();
        match self {
            Outline::Rect => 1.0,
            Outline::Rounded => {
                let r = ((c - 0.86) / 0.14).max(0.0);
                0.97 + 0.03 * (1.0 - r * r).max(0.0).sqrt() - 0.03 * r
            }
            Outline::Oval => (1.0 - c * c).max(0.0).sqrt(),
            Outline::Shield => {
                if v > 0.72 {
                    let t = (v - 0.72) / 0.28;
                    1.0 - 0.12 * t
                } else {
                    (0.55 + 0.45 * (v / 0.72).powf(0.5)).min(1.0)
                }
            }
            Outline::Notched => {
                let edge = c.max(0.0);
                if edge > 0.85 { 0.82 + 0.18 * (1.0 - edge) / 0.15 } else { 1.0 }
            }
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Placement {
    pub theta: f32,
    pub width: f32,
    pub y0: f32,
    pub y1: f32,
    pub outline: Outline,
}

fn patch(radius: &impl Fn(f32, f32) -> f32, at: &Placement, proud: f32, cols: usize, rows: usize, flip: bool) -> Shape {
    let mut s = Shape::new();
    let half = 0.5 * at.width / radius(at.theta, 0.5 * (at.y0 + at.y1)).max(1e-4);
    let cols_v = cols + 1;
    for j in 0..=rows {
        let v = j as f32 / rows as f32;
        let y = at.y0 + (at.y1 - at.y0) * v;
        let w = at.outline.half_width(v);
        for i in 0..cols_v {
            let u = i as f32 / cols as f32;
            let across = (2.0 * u - 1.0) * w;
            let theta = at.theta + across * half;
            let r = radius(theta, y) + proud;
            s.vertex(Vec3::new(r * theta.cos(), y, -r * theta.sin()), Vec2::new(0.5 + 0.5 * across, v));
        }
    }
    let n = cols_v as u32;
    for j in 0..rows as u32 {
        for i in 0..cols as u32 {
            let (a, b) = (j * n + i, j * n + i + 1);
            if flip {
                s.quad(a, a + n, b + n, b);
            } else {
                s.quad(a, b, b + n, a + n);
            }
        }
    }
    s
}

pub fn add(part: &mut Part, art: Material, back: Vec3, radius: impl Fn(f32, f32) -> f32, at: Placement, thickness: f32) {
    let front = part.material(art);
    let reverse = part.material(Material::plastic(back, 0.75));
    let turn = at.width / radius(at.theta, 0.5 * (at.y0 + at.y1)).max(1e-4) / TAU;
    let cols = (16.0 + 110.0 * turn.clamp(0.0, 1.0)) as usize;
    let rows = (((at.y1 - at.y0) / (2.0 * MM)).ceil() as usize).clamp(6, 48);
    part.add(front, &patch(&radius, &at, thickness, cols, rows, false));
    part.add(reverse, &patch(&radius, &at, 0.3 * thickness, cols, rows, true));
}

pub fn disc(radius: f32, y: f32) -> Shape {
    let (rings, cols) = (10usize, 72usize);
    let mut s = Shape::new();
    for j in 0..=rings {
        let rho = j as f32 / rings as f32;
        for i in 0..=cols {
            let a = TAU * i as f32 / cols as f32;
            let (c, sn) = (a.cos(), a.sin());
            s.vertex(Vec3::new(radius * rho * c, y, -radius * rho * sn), Vec2::new(0.5 + 0.5 * rho * c, 0.5 + 0.5 * rho * sn));
        }
    }
    let n = (cols + 1) as u32;
    for j in 0..rings as u32 {
        for i in 0..cols as u32 {
            let (a, b) = (j * n + i, j * n + i + 1);
            s.quad(a, a + n, b + n, b);
        }
    }
    s
}

const ONSET: [&str; 16] = ["B", "D", "F", "G", "K", "L", "M", "N", "P", "R", "S", "T", "V", "BR", "ST", "TR"];
const VOWEL: [&str; 6] = ["A", "E", "I", "O", "U", "AU"];
const CODA: [&str; 8] = ["", "", "N", "L", "R", "S", "RN", "ND"];

pub fn invented_word(rng: &mut Rng, syllables: usize) -> String {
    let mut word = String::new();
    for k in 0..syllables {
        word.push_str(rng.choose(&ONSET));
        word.push_str(rng.choose(&VOWEL));
        if k + 1 == syllables || rng.chance(0.3) {
            word.push_str(rng.choose(&CODA));
        }
    }
    word
}
