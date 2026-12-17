use std::f32::consts::TAU;

use glam::{Vec2, Vec3};
use rrender_industrial::text::glyph5x7;
use rrender_model::{Mesh, Rng, Texture};

use super::images;
use super::materials::srgb;
use super::mesh::lathe;
use super::noise::{fbm2, hash, noise2, pfbm, smooth};

pub fn word(seed: u32, len: usize) -> String {
    const CONSONANTS: &[u8] = b"BCDFGKLMNPRSTVZ";
    const VOWELS: &[u8] = b"AEIOU";
    (0..len)
        .map(|k| {
            let set = if (k + seed as usize).is_multiple_of(2) { CONSONANTS } else { VOWELS };
            set[(hash(k as i32, 5, seed) * set.len() as f32) as usize % set.len()] as char
        })
        .collect()
}

pub fn text_width(s: &str, h: f32) -> f32 {
    (s.chars().count() as f32 * 6.0 - 1.0) * h / 7.0
}

pub fn text_hit(s: &str, x: f32, y: f32, h: f32) -> bool {
    let cell = h / 7.0;
    if x < -cell || y < -cell || y >= h + cell {
        return false;
    }
    let (px, py) = (x / cell, y / cell);
    let ci = ((px + 0.5) / 6.0).floor().max(0.0) as usize;
    let Some(c) = s.chars().nth(ci) else { return false };
    let g = glyph5x7(c);
    let on = |gx: i32, gy: i32| (0..5).contains(&gx) && (0..7).contains(&gy) && (g[gy as usize] >> (4 - gx)) & 1 == 1;
    let p = Vec2::new(px - ci as f32 * 6.0, py);
    let r = 0.56;
    let seg = |a: Vec2, b: Vec2| {
        let ab = b - a;
        let t = ((p - a).dot(ab) / ab.length_squared()).clamp(0.0, 1.0);
        (p - (a + ab * t)).length() < r
    };
    let (cx, cy) = (p.x.floor() as i32, p.y.floor() as i32);
    for gy in cy - 1..=cy + 1 {
        for gx in cx - 1..=cx + 1 {
            if !on(gx, gy) {
                continue;
            }
            let a = Vec2::new(gx as f32 + 0.5, gy as f32 + 0.5);
            if (p - a).length() < r {
                return true;
            }
            for (dx, dy) in [(1, 0), (0, 1), (1, 1), (-1, 1)] {
                if !on(gx + dx, gy + dy) {
                    continue;
                }
                if dx != 0 && dy != 0 && (on(gx + dx, gy) || on(gx, gy + dy)) {
                    continue;
                }
                if seg(a, a + Vec2::new(dx as f32, dy as f32)) {
                    return true;
                }
            }
        }
    }
    false
}

pub fn marker_hit(s: &str, x: f32, y: f32, h: f32, seed: u32) -> bool {
    let cell = h / 7.0;
    let wob = Vec2::new((y * 90.0 / h + seed as f32).sin(), (x * 70.0 / h + seed as f32 * 0.7).sin()) * cell * 0.35;
    let slant = (h - y) * 0.18;
    let (x, y) = (x + wob.x - slant, y + wob.y);
    let d = cell * 0.45;
    [(0.0, 0.0), (d, 0.0), (-d, 0.0), (0.0, d), (0.0, -d)].iter().any(|&(dx, dy)| text_hit(s, x + dx, y + dy, h))
}

pub fn fine_text(along: f32, across: f32, pitch: f32, seed: u32) -> bool {
    if !(0.0..1.0).contains(&across) || along < 0.0 {
        return false;
    }
    let k = (along / pitch).floor() as i32;
    if hash(k, 1, seed) < 0.17 {
        return false;
    }
    let col = ((along / pitch).fract() * 4.0) as i32;
    col < 3 && hash(k * 16 + col, (across * 5.0) as i32, seed ^ 0x3c) < 0.55
}

pub fn small_print(x: f32, y: f32, w: f32, rows: u32, row_h: f32, seed: u32) -> bool {
    if x < 0.0 || x > w || y < 0.0 {
        return false;
    }
    let row = (y / row_h) as u32;
    if row >= rows {
        return false;
    }
    let len = w * (0.55 + 0.45 * hash(row as i32, 99, seed));
    x < len && fine_text(x, (y / row_h).fract() / 0.62, row_h * 0.5, seed.wrapping_add(row * 31))
}

pub fn barcode(x: f32, y: f32, w: f32, h: f32, seed: u32) -> bool {
    barcode_of(x, y, w, h, 64, seed)
}

pub fn barcode_of(x: f32, y: f32, w: f32, h: f32, bars: u32, seed: u32) -> bool {
    if x < 0.0 || x > w || y < 0.0 || y > h {
        return false;
    }
    hash((x / (w / bars as f32)) as i32, 0, seed) > 0.45
}

const CELLS: u32 = 8;
const ATLAS: u32 = 1024;
const MARGIN: f32 = 0.08;

#[derive(Clone, Copy, Debug)]
pub struct Print {
    col: u32,
    row: u32,
}

pub const PAPER: Print = Print { col: 6, row: 6 };
pub const LABEL: Print = Print { col: 7, row: 6 };

impl Print {
    pub fn spine(rng: &mut Rng) -> Self {
        Self { col: rng.below(8) as u32, row: rng.below(4) as u32 }
    }

    pub fn binder(rng: &mut Rng) -> Self {
        Self { col: rng.below(8) as u32, row: 4 }
    }

    pub fn package(rng: &mut Rng) -> Self {
        Self { col: rng.below(8) as u32, row: 5 }
    }

    pub fn page(rng: &mut Rng) -> Self {
        Self { col: rng.below(6) as u32, row: 6 }
    }

    pub fn can(rng: &mut Rng) -> Self {
        Self { col: rng.below(8) as u32, row: 7 }
    }

    pub fn face(self) -> [Vec2; 2] {
        self.rect(Vec2::new(MARGIN, 0.0), Vec2::ONE)
    }

    pub fn plain(self) -> [Vec2; 2] {
        self.rect(Vec2::new(0.015, 0.4), Vec2::new(0.05, 0.6))
    }

    pub fn front(self) -> [[Vec2; 2]; 6] {
        let p = self.plain();
        [p, p, p, p, self.face(), p]
    }

    pub fn rect(self, a: Vec2, b: Vec2) -> [Vec2; 2] {
        let s = 1.0 / CELLS as f32;
        let inset = 2.0 / ATLAS as f32;
        let o = Vec2::new(self.col as f32, self.row as f32) * s + Vec2::splat(inset);
        let k = s - 2.0 * inset;
        [o + a * k, o + b * k]
    }
}

pub fn atlas_box(size: Vec3, faces: [[Vec2; 2]; 6]) -> Mesh {
    let mut m = Mesh::cuboid(size);
    for (f, rect) in faces.iter().enumerate() {
        for uv in &mut m.uvs[f * 4..f * 4 + 4] {
            *uv = rect[0] + *uv * (rect[1] - rect[0]);
        }
    }
    m
}

pub fn label_band(radius: f32, y0: f32, y1: f32, rect: [Vec2; 2], segments: u32) -> Mesh {
    let mut m = lathe(&[Vec2::new(radius, y0), Vec2::new(radius, y1)], segments);
    let len = y1 - y0;
    for uv in &mut m.uvs {
        let t = Vec2::new(uv.x, 1.0 - uv.y / len);
        *uv = rect[0] + t * (rect[1] - rect[0]);
    }
    m
}

const COVERS: &[[f32; 3]] = &[
    [0.45, 0.08, 0.08],
    [0.1, 0.14, 0.3],
    [0.1, 0.28, 0.16],
    [0.06, 0.06, 0.06],
    [0.35, 0.22, 0.12],
    [0.75, 0.65, 0.48],
    [0.9, 0.86, 0.75],
    [0.93, 0.93, 0.92],
    [0.85, 0.65, 0.15],
    [0.9, 0.45, 0.1],
    [0.1, 0.45, 0.5],
    [0.45, 0.65, 0.85],
    [0.35, 0.2, 0.45],
    [0.5, 0.5, 0.5],
    [0.8, 0.15, 0.12],
    [0.95, 0.85, 0.2],
    [0.9, 0.6, 0.65],
    [0.45, 0.45, 0.2],
    [0.3, 0.6, 0.25],
];
const BINDERS: &[[f32; 3]] =
    &[[0.1, 0.2, 0.55], [0.05, 0.05, 0.05], [0.7, 0.1, 0.1], [0.1, 0.45, 0.2], [0.9, 0.9, 0.9], [0.5, 0.5, 0.52], [0.95, 0.8, 0.1]];
const PACKAGES: &[[f32; 3]] = &[
    [0.9, 0.2, 0.1],
    [0.95, 0.8, 0.15],
    [0.15, 0.35, 0.75],
    [0.95, 0.95, 0.92],
    [0.1, 0.5, 0.25],
    [0.55, 0.15, 0.45],
    [0.95, 0.55, 0.1],
    [0.15, 0.15, 0.15],
    [0.6, 0.8, 0.9],
    [0.85, 0.75, 0.55],
];
const FOOD: &[[f32; 3]] = &[[0.85, 0.6, 0.25], [0.7, 0.25, 0.1], [0.95, 0.85, 0.5], [0.4, 0.6, 0.2], [0.6, 0.1, 0.15], [0.9, 0.7, 0.4]];
const DARK_INKS: &[[f32; 3]] = &[[0.05, 0.05, 0.05], [0.1, 0.12, 0.3], [0.4, 0.06, 0.06]];
const LIGHT_INKS: &[[f32; 3]] = &[[0.95, 0.95, 0.92], [0.85, 0.7, 0.35], [0.92, 0.88, 0.75]];

fn cell_seed(s: u32, k: u32) -> f32 {
    hash(k as i32, 7, s)
}

fn pick(palette: &[[f32; 3]], t: f32) -> Vec3 {
    Vec3::from(palette[((t * palette.len() as f32) as usize).min(palette.len() - 1)])
}

fn ink_for(bg: Vec3, t: f32) -> Vec3 {
    if bg.dot(Vec3::new(0.3, 0.59, 0.11)) > 0.5 { pick(DARK_INKS, t) } else { pick(LIGHT_INKS, t) }
}

pub fn atlas_texture(seed: u32) -> Texture {
    images::texture(ATLAS, ATLAS, |u, v| {
        let (cu, cv) = (u * CELLS as f32, v * CELLS as f32);
        let (col, row) = (cu.floor() as u32, cv.floor() as u32);
        let (x, y) = (cu.fract(), cv.fract());
        let s = seed.wrapping_add(col * 7919 + row * 104_729);
        let c = match (row, col) {
            (0..=3, _) => spine(x, y, s),
            (4, _) => binder(x, y, s),
            (5, _) => package(x, y, s),
            (6, 0..=5) => sheet(x, y, s),
            (6, 6) => paper(x, s),
            (6, _) => label(x, y, s),
            _ => can_label(x, y, s),
        };
        let grain = hash((u * ATLAS as f32) as i32, (v * ATLAS as f32) as i32, seed ^ 0x9e37);
        let c = c * (0.96 + 0.06 * grain);
        [c.x, c.y, c.z, 1.0]
    })
}

fn spine(x: f32, y: f32, s: u32) -> Vec3 {
    let r = |k| cell_seed(s, k);
    let bg = pick(COVERS, r(0));
    if x < MARGIN {
        return bg;
    }
    let x = (x - MARGIN) / (1.0 - MARGIN);
    let ink = ink_for(bg, r(1));
    if r(3) < 0.3 && y < 0.15 + 0.15 * r(4) {
        return pick(COVERS, r(2));
    }
    if r(5) < 0.55 {
        let (b0, bw) = (0.03 + 0.06 * r(6), 0.008 + 0.025 * r(7));
        let e = y.min(1.0 - y);
        if (b0..b0 + bw).contains(&e) || (r(8) < 0.5 && (b0 + bw * 2.0..b0 + bw * 2.6).contains(&e)) {
            return ink;
        }
    }
    let (t0, t1) = (0.2 + 0.12 * r(9), 0.5 + 0.2 * r(10));
    let tw = 0.35 + 0.35 * r(11);
    if (t0..t1).contains(&y) && fine_text(y - t0, (x - 0.5) / tw + 0.5, 0.03 + 0.025 * r(12), s) {
        return ink;
    }
    let a0 = t1 + 0.05;
    if (a0..a0 + 0.08 + 0.08 * r(13)).contains(&y) && fine_text(y - a0, (x - 0.5) / (tw * 0.6) + 0.5, 0.025, s ^ 77) {
        return ink;
    }
    if r(14) < 0.6 && (x - 0.5).abs() < 0.22 && (0.88..0.93).contains(&y) {
        return ink;
    }
    bg
}

fn binder(x: f32, y: f32, s: u32) -> Vec3 {
    let bg = pick(BINDERS, cell_seed(s, 0));
    if x < MARGIN {
        return bg;
    }
    let x = (x - MARGIN) / (1.0 - MARGIN);
    if (0.12..0.88).contains(&x) && (0.1..0.45).contains(&y) {
        if (x - 0.12).min(0.88 - x) < 0.03 || (y - 0.1).min(0.45 - y) < 0.005 {
            return bg * 0.75;
        }
        let line = ((y - 0.14) / 0.07).floor() as i32;
        let f = ((y - 0.14) / 0.07).fract();
        if (0..4).contains(&line) && (0.4..0.62).contains(&f) && x > 0.22 && x < 0.3 + 0.5 * hash(line, 3, s) {
            return Vec3::new(0.08, 0.1, 0.25);
        }
        return Vec3::splat(0.92);
    }
    let (dx, dy) = ((x - 0.5) / 0.27, (y - 0.78) / 0.045);
    match dx * dx + dy * dy {
        d if d < 1.0 => Vec3::splat(0.04),
        d if d < 1.7 => Vec3::splat(0.6),
        _ => bg,
    }
}

fn package(x: f32, y: f32, s: u32) -> Vec3 {
    let r = |k| cell_seed(s, k);
    let bg = pick(PACKAGES, r(0));
    if x < MARGIN {
        return bg;
    }
    let x = (x - MARGIN) / (1.0 - MARGIN);
    let ink = ink_for(bg, r(2));
    if (0.08..0.26).contains(&y) && x > 0.1 && x < 0.9 && fine_text(x - 0.1, (y - 0.09) / 0.16, 0.08 + 0.05 * r(3), s) {
        return ink;
    }
    let (dx, dy) = (x - 0.5, y - 0.58);
    let rr = 0.2 + 0.08 * r(4);
    if dx * dx + dy * dy < rr * rr {
        return pick(FOOD, r(5)) * (0.75 + 0.35 * (0.5 - dy / rr * 0.5 - dx / rr * 0.3));
    }
    if y > 0.84 {
        if y > 0.9 && fine_text(x - 0.08, (y - 0.91) / 0.04, 0.025, s ^ 5) {
            return ink;
        }
        return pick(PACKAGES, r(1));
    }
    if r(6) < 0.5 && (y - 0.32).abs() < 0.025 {
        return pick(PACKAGES, r(1));
    }
    bg
}

fn sheet(x: f32, y: f32, s: u32) -> Vec3 {
    let r = |k| cell_seed(s, k);
    let paper = Vec3::new(0.9, 0.89, 0.85);
    let ink = Vec3::splat(0.08);
    if x < MARGIN {
        return paper;
    }
    let x = (x - MARGIN) / (1.0 - MARGIN);
    let magazine = r(0) < 0.4;
    if magazine && (0.1..0.45).contains(&y) && (0.1..0.9).contains(&x) {
        let picture = pick(PACKAGES, r(1)).lerp(pick(FOOD, r(2)), smooth(0.3, 0.7, y + 0.2 * (x * 6.0 + r(3) * 9.0).sin()));
        return picture;
    }
    if (0.06..0.1).contains(&y) && x > 0.1 && x < 0.4 + 0.4 * r(4) {
        return if magazine { pick(PACKAGES, r(5)) } else { ink };
    }
    let top = if magazine { 0.5 } else { 0.14 };
    let columns = if r(6) < 0.5 { 1 } else { 2 };
    let w = 0.8 / columns as f32;
    let c = ((x - 0.1) / w).floor();
    if (0.0..columns as f32).contains(&c)
        && small_print(x - 0.1 - c * w, y - top, w - 0.04, ((0.92 - top) / 0.03) as u32, 0.03, s + c as u32)
    {
        return ink;
    }
    paper
}

fn paper(x: f32, s: u32) -> Vec3 {
    Vec3::new(0.9, 0.87, 0.78) * (0.9 + 0.1 * hash((x * 512.0) as i32, 0, s))
}

fn label(x: f32, y: f32, s: u32) -> Vec3 {
    let line = (y * 4.0).floor() as i32;
    let f = (y * 4.0).fract();
    let wobble = 0.05 * (x * 30.0 + line as f32).sin();
    if (1..3).contains(&line) && (0.4..0.6).contains(&(f + wobble)) && x > 0.12 && x < 0.3 + 0.6 * hash(line, 1, s) {
        return Vec3::new(0.05, 0.07, 0.2);
    }
    Vec3::splat(0.93)
}

fn can_label(x: f32, y: f32, s: u32) -> Vec3 {
    let r = |k| cell_seed(s, k);
    let bg = pick(PACKAGES, r(0));
    let accent = pick(PACKAGES, r(1));
    let ink = ink_for(bg, r(2));
    if !(0.12..0.88).contains(&y) {
        return accent;
    }
    if (0.2..0.4).contains(&y) && (0.25..0.75).contains(&x) && fine_text(x - 0.25, (y - 0.2) / 0.2, 0.05, s) {
        return ink;
    }
    let (dx, dy) = ((x - 0.5) / 0.12, (y - 0.64) / 0.18);
    if dx * dx + dy * dy < 1.0 {
        return pick(FOOD, r(3)) * (0.8 + 0.25 * (1.0 - dy));
    }
    bg
}

#[derive(Clone, Debug)]
pub enum Mark {
    Text { text: String, at: Vec2, height: f32, ink: Vec3 },
    Hand { text: String, at: Vec2, height: f32, ink: Vec3, seed: u32 },
    Band { y0: f32, y1: f32, ink: Vec3 },
    Arrows { at: Vec2, height: f32, ink: Vec3 },
    Stamp { center: Vec2, radius: f32, ink: Vec3, seed: u32 },
    Label { at: Vec2, size: Vec2, seed: u32 },
    Print { at: Vec2, width: f32, rows: u32, row: f32, ink: Vec3, seed: u32 },
    Bars { at: Vec2, size: Vec2, ink: Vec3, seed: u32 },
}

impl Mark {
    pub fn rect(&self) -> (Vec2, Vec2) {
        match self {
            Mark::Text { text, at, height, .. } | Mark::Hand { text, at, height, .. } => {
                (*at, *at + Vec2::new(text_width(text, *height) + height * 0.4, *height))
            }
            Mark::Band { y0, y1, .. } => (Vec2::new(-10.0, *y0), Vec2::new(10.0, *y1)),
            Mark::Arrows { at, height, .. } => (*at, *at + Vec2::new(height * 1.6, *height)),
            Mark::Stamp { center, radius, .. } => (*center - Vec2::splat(*radius), *center + Vec2::splat(*radius)),
            Mark::Label { at, size, .. } | Mark::Bars { at, size, .. } => (*at, *at + *size),
            Mark::Print { at, width, rows, row, .. } => (*at, *at + Vec2::new(*width, *rows as f32 * row)),
        }
    }

    fn ink(&self, p: Vec2) -> Option<(Vec3, f32)> {
        let (lo, hi) = self.rect();
        if p.x < lo.x - 0.01 || p.y < lo.y - 0.01 || p.x > hi.x + 0.01 || p.y > hi.y + 0.01 {
            return None;
        }
        let d = p - lo;
        match self {
            Mark::Text { text, height, ink, .. } => text_hit(text, d.x, d.y, *height).then_some((*ink, 0.7)),
            Mark::Hand { text, height, ink, seed, .. } => marker_hit(text, d.x, d.y, *height, *seed).then_some((*ink, 0.55)),
            Mark::Band { ink, .. } => Some((*ink, 0.6)),
            Mark::Arrows { height, ink, .. } => {
                let h = *height;
                let hit = [0.3, 1.1].iter().any(|&ax| {
                    let (dx, dy) = (d.x - ax * h * 0.6, d.y);
                    let head = dy < 0.35 * h && dx.abs() < dy * 0.75;
                    let shaft = dx.abs() < 0.07 * h && (0.3 * h..0.85 * h).contains(&dy);
                    head || shaft
                }) || (d.y > 0.92 * h && d.x < h * 1.6);
                hit.then_some((*ink, 0.7))
            }
            Mark::Stamp { center, radius, ink, seed } => {
                let q = p - *center;
                let r = q.length();
                let ring = (r - radius).abs() < radius * 0.05 || (r - radius * 0.8).abs() < radius * 0.025;
                let inner = small_print(q.x + radius * 0.6, q.y + radius * 0.45, radius * 1.2, 5, radius * 0.18, *seed);
                (r < radius * 1.05 && (ring || inner)).then_some((*ink, 0.7))
            }
            Mark::Label { size, seed, .. } => shipping_label(d, *size, *seed).map(|c| (c, 0.45)),
            Mark::Print { width, rows, row, ink, seed, .. } => small_print(d.x, d.y, *width, *rows, *row, *seed).then_some((*ink, 0.7)),
            Mark::Bars { size, ink, seed, .. } => {
                let bars = size.y * 0.75;
                if barcode(d.x, d.y, size.x, bars, *seed) {
                    return Some((*ink, 0.7));
                }
                small_print(d.x, d.y - bars - size.y * 0.06, size.x, 1, size.y * 0.25, seed + 1).then_some((*ink, 0.7))
            }
        }
    }
}

fn shipping_label(d: Vec2, size: Vec2, seed: u32) -> Option<Vec3> {
    if d.x < 0.0 || d.y < 0.0 || d.x > size.x || d.y > size.y {
        return None;
    }
    let ink = Vec3::splat(0.08);
    let m = size.y * 0.07;
    if d.y < m * 1.6 && d.x > m && d.x < size.x * 0.45 {
        return Some(ink);
    }
    if small_print(d.x - m, d.y - size.y * 0.16, size.x * 0.5, 4, size.y * 0.08, seed) {
        return Some(ink);
    }
    let code = ["0042", "A17", "7731", "B-3", "K09"][seed as usize % 5];
    if text_hit(code, d.x - size.x * 0.6, d.y - size.y * 0.14, size.y * 0.24) {
        return Some(ink);
    }
    if barcode(d.x - m, d.y - size.y * 0.56, size.x - 2.0 * m, size.y * 0.3, seed) {
        return Some(ink);
    }
    Some(Vec3::new(0.93, 0.93, 0.9))
}

pub const BOARD: Vec2 = Vec2::new(1.6, 2.4);
pub const BOARD_CELL: Vec2 = Vec2::new(0.8, 0.4);
pub const PRINTED_CELLS: usize = 8;

pub fn board_cell(i: usize) -> Vec2 {
    Vec2::new((i % 2) as f32, (i / 2) as f32) * BOARD_CELL
}

pub fn board_textures(marks: &[Vec<Mark>], white: bool, tint: f32, seed: u32) -> (Texture, Texture) {
    let px = |u: f32, v: f32| -> (Vec3, f32) {
        let uv = Vec2::new(u, v);
        let m = uv * BOARD;
        let n = pfbm(uv, [32, 48], 4, seed);
        let fiber = pfbm(uv, [300, 60], 2, seed + 1);
        let mut c =
            if white { Vec3::new(0.88, 0.87, 0.84) * (0.97 + 0.05 * n) } else { Vec3::new(0.64, 0.47, 0.3) * tint * (0.93 + 0.12 * n) };
        c += Vec3::splat(fiber * 0.02 - 0.01);
        let stain = pfbm(uv, [6, 8], 4, seed + 2);
        c *= 1.0 - 0.1 * smooth(0.62, 0.72, stain);
        let k = (m.x / BOARD_CELL.x).floor() as usize + 2 * (m.y / BOARD_CELL.y).floor() as usize;
        if k >= PRINTED_CELLS || k >= marks.len() {
            return (c, 0.88);
        }
        let p = m - board_cell(k);
        let flute = ((p.x * TAU / 0.008).sin() * 0.5 + 0.5).powf(6.0);
        c *= 1.0 - 0.03 * flute;
        if p.y < 0.006 {
            c *= 0.85 + 0.15 * p.y / 0.006;
        }
        let mut out = (c, 0.88);
        for mark in &marks[k] {
            if let Some((ink, r)) = mark.ink(p) {
                let streak = 0.92 + 0.1 * pfbm(uv, [8, 200], 1, seed + 3);
                out = (ink * streak + c * 0.04, r);
            }
        }
        out
    };
    let color = images::texture(1024, 1536, |u, v| px(u, v).0.extend(1.0).to_array());
    let rough = images::texture(512, 768, |u, v| [1.0, px(u, v).1, 0.0, 1.0]);
    (color, rough)
}

pub fn carton_marks(size: Vec2, wall: bool, brand: (&str, Vec3), rng: &mut Rng) -> Vec<Mark> {
    const HAND: &[&str] = &["A3", "B-07", "12", "24x", "7", "RET", "Q4", "OK", "K2", "36", "x6", "TOP", "C-14"];
    let ink = Vec3::new(0.12, 0.10, 0.09);
    let marker = *rng.choose(&[Vec3::splat(0.04), Vec3::new(0.05, 0.08, 0.3), Vec3::new(0.45, 0.04, 0.04)]);
    let mut marks: Vec<Mark> = Vec::new();
    let try_place = |mark: Mark, marks: &mut Vec<Mark>| {
        let (lo, hi) = mark.rect();
        let inside = lo.x > 0.01 && lo.y > 0.01 && hi.x < size.x - 0.01 && hi.y < size.y - 0.01;
        let free = marks.iter().all(|m| {
            let (a, b) = m.rect();
            hi.x < a.x - 0.01 || lo.x > b.x + 0.01 || hi.y < a.y - 0.01 || lo.y > b.y + 0.01
        });
        if inside && free {
            marks.push(mark);
        }
    };
    let spot = |rng: &mut Rng, extent: Vec2| {
        let free = (size - extent).max(Vec2::splat(0.0));
        Vec2::new(rng.f32() * free.x, rng.f32() * free.y)
    };
    if wall && rng.chance(0.65) {
        let (name, color) = brand;
        let h = (size.y * rng.range(&(0.15..0.3))).clamp(0.03, 0.1);
        let w = text_width(name, h);
        if w < size.x * 0.85 {
            let y = size.y * rng.range(&(0.15..0.4));
            if rng.chance(0.4) {
                marks.push(Mark::Band { y0: y - h * 0.4, y1: y + h * 1.4, ink: color });
                marks.push(Mark::Text { text: name.into(), at: Vec2::new((size.x - w) * 0.5, y), height: h, ink: Vec3::splat(0.9) });
            } else {
                try_place(
                    Mark::Text { text: name.into(), at: Vec2::new((size.x - w) * rng.range(&(0.1..0.9)), y), height: h, ink: color },
                    &mut marks,
                );
            }
        }
    }
    for _ in 0..if wall { 7 } else { 2 } {
        let mark = match rng.below(7) {
            0 if wall => {
                let h = rng.range(&(0.03..0.06));
                Mark::Arrows { at: spot(rng, Vec2::new(h * 1.6, h)), height: h, ink }
            }
            1 if wall => {
                let r = rng.range(&(0.025..0.045));
                Mark::Stamp { center: spot(rng, Vec2::splat(2.0 * r)) + Vec2::splat(r), radius: r, ink, seed: rng.below(1000) as u32 }
            }
            2 => {
                let s = Vec2::new(rng.range(&(0.08..0.15)), 0.0);
                let s = Vec2::new(s.x, s.x * rng.range(&(0.6..0.75)));
                Mark::Label { at: spot(rng, s), size: s, seed: rng.below(1000) as u32 }
            }
            3 => {
                let (w, row) = (rng.range(&(0.06..0.16)), rng.range(&(0.008..0.012)));
                let rows = 2 + rng.below(4) as u32;
                Mark::Print { at: spot(rng, Vec2::new(w, row * rows as f32)), width: w, rows, row, ink, seed: rng.below(1000) as u32 }
            }
            4 => {
                let s = Vec2::new(rng.range(&(0.05..0.09)), rng.range(&(0.025..0.04)));
                Mark::Bars { at: spot(rng, s), size: s, ink, seed: rng.below(1000) as u32 }
            }
            _ => {
                let text = rng.choose(HAND).to_string();
                let h = rng.range(&(0.03..0.07));
                let at = spot(rng, Vec2::new(text_width(&text, h) + h * 0.4, h));
                Mark::Hand { text, at, height: h, ink: marker, seed: rng.below(100) as u32 }
            }
        };
        if rng.chance(if wall { 0.7 } else { 0.35 }) {
            try_place(mark, &mut marks);
        }
    }
    marks
}

pub const BRANDS: &[(&str, Vec3)] = &[
    ("ZORVIK", Vec3::new(0.75, 0.1, 0.08)),
    ("PLONDRA", Vec3::new(0.08, 0.25, 0.62)),
    ("KWEEBO", Vec3::new(0.1, 0.5, 0.22)),
    ("SKRELBO", Vec3::new(0.12, 0.12, 0.14)),
    ("TRANSIT", Vec3::new(0.08, 0.25, 0.62)),
    ("MERIDIAN", Vec3::new(0.55, 0.12, 0.35)),
    ("VUNDRAK", Vec3::new(0.12, 0.12, 0.14)),
    ("FERRO", Vec3::new(0.85, 0.4, 0.05)),
];

pub fn bin_labels(seed: u32) -> Texture {
    const CODES: &[&str] = &["A-12-03", "B-07", "K4-118", "C-02-11", "R-305", "D-14", "M8x40", "S-2210"];
    images::texture(512, 256, move |u, v| {
        let (cu, cv) = ((u * 2.0).floor(), (v * 2.0).floor());
        let k = (cu + 2.0 * cv) as u32;
        let d = Vec2::new(u * 2.0 - cu, v * 2.0 - cv) * Vec2::new(0.1, 0.05);
        let paper = match hash(k as i32, 1, seed) {
            x if x < 0.55 => Vec3::new(0.93, 0.93, 0.9),
            x if x < 0.75 => Vec3::new(0.95, 0.85, 0.3),
            x if x < 0.88 => Vec3::new(0.6, 0.8, 0.95),
            _ => Vec3::new(0.95, 0.7, 0.75),
        };
        let ink = Vec3::splat(0.06);
        let code = CODES[(hash(k as i32, 2, seed) * CODES.len() as f32) as usize % CODES.len()];
        let h = 0.012;
        let edge = d.x < 0.002 || d.y < 0.002 || d.x > 0.098 || d.y > 0.048;
        let c = if edge {
            paper * 0.8
        } else if text_hit(code, d.x - 0.006, d.y - 0.006, h) || barcode(d.x - 0.006, d.y - 0.024, 0.06, 0.018, seed + k) {
            ink
        } else if small_print(d.x - 0.07, d.y - 0.025, 0.024, 3, 0.006, seed + k) {
            ink * 2.0
        } else {
            paper * (0.97 + 0.03 * noise2(d * 900.0, k))
        };
        c.extend(1.0).to_array()
    })
}

pub fn poster(p: [Vec3; 5], seed: u32) -> Texture {
    let headline = word(seed, 5 + (seed as usize % 4));
    let h = 0.84 / (text_width(&headline, 1.0) * 360.0 / 256.0);
    texture_srgb(256, 360, move |u, v| {
        let mut c = p[(seed as usize % 3) + 1];
        let shape = Vec2::new(u - 0.5, (v - 0.42) * 1.4).length();
        if shape < 0.3 + 0.05 * (u * 20.0 + seed as f32).sin() * hash(seed as i32, 1, 11) {
            c = p[0];
        }
        if text_hit(&headline, u - 0.08, (v - 0.06) * 360.0 / 256.0, h.min(0.14)) {
            c = p[4];
        }
        if small_print(u - 0.1, v - 0.78, 0.6, 6, 0.024, seed) {
            c = p[4].lerp(c, 0.3);
        }
        c * (0.95 + 0.06 * fbm2(Vec2::new(u, v) * 25.0, 2, seed))
    })
}

pub fn page(seed: u32) -> Texture {
    let h = |k: i32| hash(seed as i32, k, 11);
    texture_srgb(192, 272, move |u, v| {
        let paper = Vec3::new(0.86, 0.86, 0.83) * (0.98 + 0.03 * noise2(Vec2::new(u, v) * 90.0, seed));
        let ink = Vec3::splat(0.05);
        let figure = h(1) < 0.4 && (0.45..0.62).contains(&v);
        let mut c = paper;
        if (0.1..0.6).contains(&u) && (0.08..0.11).contains(&v) {
            c = paper.lerp(ink, 0.9);
        } else if figure && (0.2..0.8).contains(&u) {
            c = paper.lerp(ink, 0.25 + 0.3 * fbm2(Vec2::new(u * 8.0, v * 8.0), 2, seed));
        } else if !figure && small_print(u - 0.1, (v - 0.15) * 272.0 / 192.0, 0.8, 34, 0.022, seed) {
            c = paper.lerp(ink, 0.7);
        }
        let pen = h(2) < 0.5 && ((v - 0.3) - 0.005 * (u * 30.0).sin()).abs() < 0.003 && (0.55..0.85).contains(&u);
        if pen { Vec3::new(0.05, 0.08, 0.3) } else { c }
    })
}

pub fn product_label(paper: Vec3, ink: Vec3, accent: Vec3, lines: u32, seed: u32) -> Texture {
    texture_srgb(128, 64, move |u, v| {
        let border = u < 0.04 || u > 0.96 || v < 0.08 || v > 0.92;
        let row = 1.0 / (lines as f32 + 1.0);
        if border {
            accent
        } else if (v > row * 0.4 && v < row * 0.8 && u > 0.1 && u < 0.5)
            || small_print(u - 0.1, (v - row) / 2.0, 0.8, lines, row / 2.0, seed)
        {
            ink
        } else {
            paper
        }
    })
}

pub fn warning_sticker() -> Texture {
    texture_srgb(128, 128, |u, v| {
        let q = Vec2::new(u - 0.5, 0.62 - v);
        let edge = |n: Vec2, d: f32| n.dot(q) - d;
        let outside = edge(Vec2::new(0.0, -1.0), 0.35).max(edge(Vec2::new(0.866, 0.5), 0.17)).max(edge(Vec2::new(-0.866, 0.5), 0.17));
        let mark = (q.x.abs() < 0.03 && q.y > -0.22 && q.y < 0.05) || (q - Vec2::new(0.0, -0.28)).length() < 0.035;
        if outside > 0.0 {
            Vec3::new(0.89, 0.89, 0.86)
        } else if outside > -0.06 || mark {
            Vec3::splat(0.005)
        } else {
            Vec3::new(0.96, 0.57, 0.004)
        }
    })
}

fn texture_srgb(width: u32, height: u32, f: impl Fn(f32, f32) -> Vec3 + Sync) -> Texture {
    images::texture(width, height, |u, v| srgb(f(u, v)))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn text_marks_its_glyphs() {
        assert!(text_hit("T", 0.5, 0.05, 0.7) && text_hit("T", 0.25, 0.5, 0.7));
        assert!(!text_hit("T", 0.05, 0.5, 0.7));
        assert_eq!(word(3, 6).len(), 6);
        assert!(word(3, 6).chars().all(|c| c.is_ascii_uppercase() && glyph5x7(c) != [0; 7]));
    }
}
