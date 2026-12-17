use std::sync::Arc;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::{Rng, Texture};

use crate::mesh::{Shape, cuboid};
use crate::metric::MM;

pub fn code(rng: &mut Rng, letters: usize, digits: usize) -> String {
    const LETTERS: &[u8] = b"ABCDEFGHJKLMNPRSTUVWXYZ";
    let mut s: String = (0..letters).map(|_| LETTERS[rng.below(LETTERS.len())] as char).collect();
    s.extend((0..digits).map(|_| char::from(b'0' + rng.below(10) as u8)));
    s
}

pub fn glyph5x7(c: char) -> [u8; 7] {
    match c {
        'x' => return [0x00, 0x00, 0x11, 0x0A, 0x04, 0x0A, 0x11],
        'k' => return [0x10, 0x10, 0x12, 0x14, 0x18, 0x14, 0x12],
        'g' => return [0x00, 0x0F, 0x11, 0x11, 0x0F, 0x01, 0x0E],
        _ => {}
    }
    match c.to_ascii_uppercase() {
        '0' => [0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E],
        '1' => [0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E],
        '2' => [0x0E, 0x11, 0x01, 0x02, 0x04, 0x08, 0x1F],
        '3' => [0x1F, 0x02, 0x04, 0x02, 0x01, 0x11, 0x0E],
        '4' => [0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02],
        '5' => [0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E],
        '6' => [0x06, 0x08, 0x10, 0x1E, 0x11, 0x11, 0x0E],
        '7' => [0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08],
        '8' => [0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E],
        '9' => [0x0E, 0x11, 0x11, 0x0F, 0x01, 0x02, 0x0C],
        'A' => [0x0E, 0x11, 0x11, 0x11, 0x1F, 0x11, 0x11],
        'B' => [0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E],
        'C' => [0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E],
        'D' => [0x1C, 0x12, 0x11, 0x11, 0x11, 0x12, 0x1C],
        'E' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F],
        'F' => [0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10],
        'G' => [0x0E, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0F],
        'H' => [0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11],
        'I' => [0x0E, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0E],
        'J' => [0x07, 0x02, 0x02, 0x02, 0x02, 0x12, 0x0C],
        'K' => [0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11],
        'L' => [0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F],
        'M' => [0x11, 0x1B, 0x15, 0x15, 0x11, 0x11, 0x11],
        'N' => [0x11, 0x11, 0x19, 0x15, 0x13, 0x11, 0x11],
        'O' => [0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
        'P' => [0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10],
        'Q' => [0x0E, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0D],
        'R' => [0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11],
        'S' => [0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E],
        'T' => [0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04],
        'U' => [0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E],
        'V' => [0x11, 0x11, 0x11, 0x11, 0x11, 0x0A, 0x04],
        'W' => [0x11, 0x11, 0x11, 0x15, 0x15, 0x15, 0x0A],
        'X' => [0x11, 0x11, 0x0A, 0x04, 0x0A, 0x11, 0x11],
        'Y' => [0x11, 0x11, 0x11, 0x0A, 0x04, 0x04, 0x04],
        'Z' => [0x1F, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1F],
        '-' => [0x00, 0x00, 0x00, 0x1F, 0x00, 0x00, 0x00],
        '+' => [0x00, 0x04, 0x04, 0x1F, 0x04, 0x04, 0x00],
        '.' => [0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C],
        '/' => [0x00, 0x01, 0x02, 0x04, 0x08, 0x10, 0x00],
        ':' => [0x00, 0x0C, 0x0C, 0x00, 0x0C, 0x0C, 0x00],
        '#' => [0x0A, 0x0A, 0x1F, 0x0A, 0x1F, 0x0A, 0x0A],
        _ => [0; 7],
    }
}

pub fn marking(lines: &[String], height: f32, at: Affine3A) -> Shape {
    let dot = height / 7.0;
    let advance = 6.0 * dot;
    let lead = 9.0 * dot;
    let mut s = Shape::new();
    let total = lines.len() as f32 * lead - 2.0 * dot;
    for (l, line) in lines.iter().enumerate() {
        let width = line.chars().count() as f32 * advance - dot;
        let (x0, z0) = (-0.5 * width, -0.5 * total + l as f32 * lead);
        for (i, c) in line.chars().enumerate() {
            for (row, bits) in glyph5x7(c).iter().enumerate() {
                let mut col = 0;
                while col < 5 {
                    if bits & (0x10 >> col) == 0 {
                        col += 1;
                        continue;
                    }
                    let start = col;
                    while col < 5 && bits & (0x10 >> col) != 0 {
                        col += 1;
                    }
                    let x = x0 + i as f32 * advance + start as f32 * dot;
                    let z = z0 + row as f32 * dot;
                    let stroke =
                        cuboid(Vec3::new(x, -0.008 * MM, z), Vec3::new(x + (col - start) as f32 * dot * 0.95, 0.008 * MM, z + 0.95 * dot));
                    s.append_at(&stroke, at);
                }
            }
        }
    }
    s
}

pub fn glyph3x5(c: char) -> u16 {
    const DIGITS: [u16; 10] = [
        0b111_101_101_101_111,
        0b010_110_010_010_111,
        0b111_001_111_100_111,
        0b111_001_111_001_111,
        0b101_101_111_001_001,
        0b111_100_111_001_111,
        0b111_100_111_101_111,
        0b111_001_001_010_010,
        0b111_101_111_101_111,
        0b111_101_111_001_111,
    ];
    const LETTERS: [u16; 26] = [
        0b010_101_111_101_101,
        0b110_101_110_101_110,
        0b011_100_100_100_011,
        0b110_101_101_101_110,
        0b111_100_110_100_111,
        0b111_100_110_100_100,
        0b011_100_101_101_011,
        0b101_101_111_101_101,
        0b111_010_010_010_111,
        0b001_001_001_101_010,
        0b101_101_110_101_101,
        0b100_100_100_100_111,
        0b101_111_111_101_101,
        0b110_101_101_101_101,
        0b010_101_101_101_010,
        0b110_101_110_100_100,
        0b010_101_101_110_011,
        0b110_101_110_101_101,
        0b011_100_010_001_110,
        0b111_010_010_010_010,
        0b101_101_101_101_111,
        0b101_101_101_101_010,
        0b101_101_111_111_101,
        0b101_101_010_101_101,
        0b101_101_010_010_010,
        0b111_001_010_100_111,
    ];
    match c.to_ascii_uppercase() {
        c @ '0'..='9' => DIGITS[c as usize - '0' as usize],
        c @ 'A'..='Z' => LETTERS[c as usize - 'A' as usize],
        '-' => 0b000_000_111_000_000,
        '/' => 0b001_001_010_100_100,
        '.' => 0b000_000_000_000_010,
        ':' => 0b000_010_000_010_000,
        _ => 0,
    }
}

pub fn strokes(c: char) -> &'static [&'static [(f32, f32)]] {
    const O: &[(f32, f32)] = &[(1.0, 0.0), (3.0, 0.0), (4.0, 1.0), (4.0, 5.0), (3.0, 6.0), (1.0, 6.0), (0.0, 5.0), (0.0, 1.0), (1.0, 0.0)];
    match c {
        '0' | 'O' => &[O],
        '1' => &[&[(0.8, 4.8), (2.4, 6.0), (2.4, 0.0)]],
        '2' => &[&[(0.0, 5.0), (1.0, 6.0), (3.0, 6.0), (4.0, 5.0), (4.0, 3.8), (0.0, 0.0), (4.0, 0.0)]],
        '3' => &[
            &[(0.0, 5.0), (1.0, 6.0), (3.0, 6.0), (4.0, 5.0), (4.0, 4.0), (3.0, 3.1), (1.5, 3.1)],
            &[(3.0, 3.1), (4.0, 2.2), (4.0, 1.0), (3.0, 0.0), (1.0, 0.0), (0.0, 1.0)],
        ],
        '4' => &[&[(3.0, 0.0), (3.0, 6.0), (0.0, 2.0), (4.0, 2.0)]],
        '5' => &[&[(4.0, 6.0), (0.3, 6.0), (0.0, 3.4), (3.0, 3.6), (4.0, 2.6), (4.0, 1.0), (3.0, 0.0), (1.0, 0.0), (0.0, 1.0)]],
        '6' => &[&[(3.6, 6.0), (1.2, 6.0), (0.0, 4.6), (0.0, 1.0), (1.0, 0.0), (3.0, 0.0), (4.0, 1.0), (4.0, 2.6), (3.0, 3.6), (0.0, 3.4)]],
        '7' => &[&[(0.0, 6.0), (4.0, 6.0), (1.6, 0.0)]],
        '8' => &[
            &[(1.0, 3.2), (0.2, 4.0), (0.2, 5.1), (1.1, 6.0), (2.9, 6.0), (3.8, 5.1), (3.8, 4.0), (3.0, 3.2), (1.0, 3.2)],
            &[(1.0, 3.2), (0.0, 2.2), (0.0, 1.0), (1.0, 0.0), (3.0, 0.0), (4.0, 1.0), (4.0, 2.2), (3.0, 3.2)],
        ],
        '9' => &[&[(0.4, 0.0), (2.8, 0.0), (4.0, 1.4), (4.0, 5.0), (3.0, 6.0), (1.0, 6.0), (0.0, 5.0), (0.0, 3.4), (1.0, 2.4), (4.0, 2.6)]],
        '.' => &[&[(0.6, 0.35), (0.6, 0.4)]],
        '-' => &[&[(0.6, 3.0), (3.4, 3.0)]],
        'A' => &[&[(0.0, 0.0), (2.0, 6.0), (4.0, 0.0)], &[(0.7, 2.1), (3.3, 2.1)]],
        'B' => &[&[
            (0.0, 3.1),
            (3.0, 3.1),
            (3.8, 3.9),
            (3.8, 5.2),
            (3.0, 6.0),
            (0.0, 6.0),
            (0.0, 0.0),
            (3.0, 0.0),
            (4.0, 1.0),
            (4.0, 2.2),
            (3.0, 3.1),
        ]],
        'C' => &[&[(4.0, 5.0), (3.0, 6.0), (1.0, 6.0), (0.0, 5.0), (0.0, 1.0), (1.0, 0.0), (3.0, 0.0), (4.0, 1.0)]],
        'D' => &[&[(0.0, 0.0), (0.0, 6.0), (2.4, 6.0), (4.0, 4.4), (4.0, 1.6), (2.4, 0.0), (0.0, 0.0)]],
        'E' => &[&[(4.0, 6.0), (0.0, 6.0), (0.0, 0.0), (4.0, 0.0)], &[(0.0, 3.1), (3.0, 3.1)]],
        'F' => &[&[(4.0, 6.0), (0.0, 6.0), (0.0, 0.0)], &[(0.0, 3.1), (3.0, 3.1)]],
        'G' => &[&[(4.0, 5.0), (3.0, 6.0), (1.0, 6.0), (0.0, 5.0), (0.0, 1.0), (1.0, 0.0), (3.0, 0.0), (4.0, 1.0), (4.0, 2.8), (2.2, 2.8)]],
        'H' => &[&[(0.0, 0.0), (0.0, 6.0)], &[(4.0, 0.0), (4.0, 6.0)], &[(0.0, 3.1), (4.0, 3.1)]],
        'I' => &[&[(1.2, 0.0), (1.2, 6.0)]],
        'J' => &[&[(4.0, 6.0), (4.0, 1.0), (3.0, 0.0), (1.0, 0.0), (0.0, 1.0)]],
        'K' => &[&[(0.0, 0.0), (0.0, 6.0)], &[(4.0, 6.0), (0.0, 2.2)], &[(1.4, 3.4), (4.0, 0.0)]],
        'L' => &[&[(0.0, 6.0), (0.0, 0.0), (4.0, 0.0)]],
        'M' => &[&[(0.0, 0.0), (0.0, 6.0), (2.0, 2.8), (4.0, 6.0), (4.0, 0.0)]],
        'N' => &[&[(0.0, 0.0), (0.0, 6.0), (4.0, 0.0), (4.0, 6.0)]],
        'P' => &[&[(0.0, 0.0), (0.0, 6.0), (3.0, 6.0), (4.0, 5.0), (4.0, 3.9), (3.0, 2.9), (0.0, 2.9)]],
        'Q' => &[O, &[(2.4, 1.6), (4.0, 0.0)]],
        'R' => &[&[(0.0, 0.0), (0.0, 6.0), (3.0, 6.0), (4.0, 5.0), (4.0, 3.9), (3.0, 2.9), (0.0, 2.9)], &[(2.0, 2.9), (4.0, 0.0)]],
        'S' => &[&[
            (4.0, 5.0),
            (3.0, 6.0),
            (1.0, 6.0),
            (0.0, 5.0),
            (0.0, 4.1),
            (1.0, 3.2),
            (3.0, 2.9),
            (4.0, 2.0),
            (4.0, 1.0),
            (3.0, 0.0),
            (1.0, 0.0),
            (0.0, 1.0),
        ]],
        'T' => &[&[(0.0, 6.0), (4.0, 6.0)], &[(2.0, 6.0), (2.0, 0.0)]],
        'U' => &[&[(0.0, 6.0), (0.0, 1.0), (1.0, 0.0), (3.0, 0.0), (4.0, 1.0), (4.0, 6.0)]],
        'V' => &[&[(0.0, 6.0), (2.0, 0.0), (4.0, 6.0)]],
        'W' => &[&[(0.0, 6.0), (0.9, 0.0), (2.0, 4.0), (3.1, 0.0), (4.0, 6.0)]],
        'X' => &[&[(0.0, 0.0), (4.0, 6.0)], &[(0.0, 6.0), (4.0, 0.0)]],
        'Y' => &[&[(0.0, 6.0), (2.0, 3.0), (4.0, 6.0)], &[(2.0, 3.0), (2.0, 0.0)]],
        'Z' => &[&[(0.0, 6.0), (4.0, 6.0), (0.0, 0.0), (4.0, 0.0)]],
        'a' => {
            &[&[(0.3, 3.1), (1.5, 3.6), (2.5, 3.1), (2.6, 0.0)], &[(2.6, 2.0), (0.9, 1.9), (0.1, 1.1), (0.5, 0.1), (1.5, 0.0), (2.6, 0.7)]]
        }
        'b' => &[&[(0.2, 6.0), (0.2, 0.0)], &[(0.2, 2.4), (1.2, 3.6), (2.4, 3.3), (2.9, 1.8), (2.4, 0.3), (1.2, 0.0), (0.2, 0.9)]],
        'r' => &[&[(0.2, 3.6), (0.2, 0.0)], &[(0.2, 2.1), (1.0, 3.4), (1.9, 3.6)]],
        _ => &[],
    }
}

pub fn stroke_advance(c: char) -> f32 {
    match c {
        '.' => 2.0,
        '1' => 4.4,
        'I' | 'r' => 3.6,
        'a' | 'b' => 4.5,
        ' ' => 3.0,
        _ => 5.6,
    }
}

pub fn stroke_width(text: &str, height: f32) -> f32 {
    let units: f32 = text.chars().map(stroke_advance).sum::<f32>() - 1.6;
    units.max(0.0) * height / 6.0
}

pub fn stroke_segments(text: &str, center: Vec2, height: f32) -> Vec<(Vec2, Vec2)> {
    let unit = height / 6.0;
    let mut x = -0.5 * stroke_width(text, height);
    let mut out = Vec::new();
    for c in text.chars() {
        for s in strokes(c) {
            for pair in s.windows(2) {
                let p = |q: (f32, f32)| center + Vec2::new(x + q.0 * unit, (q.1 - 3.0) * unit);
                out.push((p(pair[0]), p(pair[1])));
            }
        }
        x += stroke_advance(c) * unit;
    }
    out
}

#[derive(Clone, Debug)]
pub struct Canvas {
    pub w: u32,
    pub h: u32,
    pixels: Vec<[u8; 3]>,
    ink: Vec<bool>,
}

impl Canvas {
    pub fn new(w: u32, h: u32, background: [u8; 3]) -> Self {
        let n = (w * h) as usize;
        Self { w, h, pixels: vec![background; n], ink: vec![false; n] }
    }

    pub fn pixel(&self, x: u32, y: u32) -> [u8; 3] {
        self.pixels[(y * self.w + x) as usize]
    }

    pub fn rect(&mut self, x0: i32, y0: i32, x1: i32, y1: i32, color: [u8; 3], ink: bool) {
        for y in y0.max(0)..y1.min(self.h as i32) {
            for x in x0.max(0)..x1.min(self.w as i32) {
                let i = (y as u32 * self.w + x as u32) as usize;
                self.pixels[i] = color;
                self.ink[i] = ink;
            }
        }
    }

    pub fn fill(&mut self, x0: f32, y0: f32, x1: f32, y1: f32, color: [u8; 3]) {
        let (ax, bx) = (x0.round() as i32, (x1.round() as i32).max(x0.round() as i32 + 1));
        let (ay, by) = (y0.round() as i32, (y1.round() as i32).max(y0.round() as i32 + 1));
        self.rect(ax, ay, bx, by, color, true);
    }

    pub fn frame(&mut self, x0: i32, y0: i32, x1: i32, y1: i32, t: i32, color: [u8; 3]) {
        self.rect(x0, y0, x1, y0 + t, color, true);
        self.rect(x0, y1 - t, x1, y1, color, true);
        self.rect(x0, y0, x0 + t, y1, color, true);
        self.rect(x1 - t, y0, x1, y1, color, true);
    }

    pub fn text(&mut self, cx: f32, cy: f32, height: f32, max_width: f32, text: &str, ink: [u8; 3]) {
        let n = text.chars().count() as f32;
        if n == 0.0 {
            return;
        }
        let mut px = height / 7.0;
        let mut sx = px;
        if (6.0 * n - 1.0) * sx > max_width {
            sx = max_width / (6.0 * n - 1.0);
            px = px.min(1.4 * sx);
        }
        let x0 = cx - 0.5 * (6.0 * n - 1.0) * sx;
        let y0 = cy - 3.5 * px;
        for (k, c) in text.chars().enumerate() {
            for (row, bits) in glyph5x7(c).iter().enumerate() {
                for col in 0..5 {
                    if bits >> (4 - col) & 1 == 1 {
                        let gx = x0 + (6.0 * k as f32 + col as f32) * sx;
                        let gy = y0 + (6 - row) as f32 * px;
                        self.fill(gx, gy, gx + sx, gy + px, ink);
                    }
                }
            }
        }
    }

    pub fn small_text(&mut self, x: i32, y: i32, s: i32, text: &str, color: [u8; 3]) -> i32 {
        let mut cx = x;
        for c in text.chars() {
            let g = glyph3x5(c);
            for row in 0..5 {
                for col in 0..3 {
                    if g >> (14 - (row * 3 + col)) & 1 == 1 {
                        let (px, py) = (cx + col * s, y + (4 - row) * s);
                        self.rect(px, py, px + s, py + s, color, true);
                    }
                }
            }
            cx += 4 * s;
        }
        cx
    }

    pub fn texture(&self) -> Arc<Texture> {
        let data = self.pixels.iter().flat_map(|c| [c[0], c[1], c[2], 255]).collect();
        Arc::new(Texture::from_rgba8(self.w, self.h, data).expect("canvas size"))
    }

    pub fn ink_texture(&self) -> Arc<Texture> {
        let data = self.pixels.iter().zip(&self.ink).flat_map(|(c, &ink)| [c[0], c[1], c[2], if ink { 255 } else { 0 }]).collect();
        Arc::new(Texture::from_rgba8(self.w, self.h, data).expect("canvas size"))
    }

    pub fn textures(&self, roughness: f32, ink_roughness: f32, metal: bool) -> (Texture, Texture) {
        let n = (self.w * self.h) as usize;
        let (mut color, mut mr) = (Vec::with_capacity(4 * n), Vec::with_capacity(4 * n));
        for i in 0..n {
            let c = self.pixels[i];
            color.extend([c[0], c[1], c[2], 255]);
            let (r, m) = if self.ink[i] { (ink_roughness, 0.0) } else { (roughness, if metal { 1.0 } else { 0.0 }) };
            mr.extend([0, (r * 255.0) as u8, (m * 255.0) as u8, 255]);
        }
        let make = |data| Texture::from_rgba8(self.w, self.h, data).expect("canvas size");
        (make(color), make(mr))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fonts_cover_what_markings_print() {
        for c in "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ-+./:#xkg".chars() {
            assert!(glyph5x7(c).iter().any(|&r| r != 0), "5×7 {c}");
        }
        assert_eq!(glyph5x7('a'), glyph5x7('A'));
        for c in "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ-/.:".chars() {
            assert_ne!(glyph3x5(c), 0, "3×5 {c}");
        }
        for c in "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ.-abr".chars() {
            assert!(!strokes(c).is_empty(), "strokes {c}");
            assert!(strokes(c).iter().flat_map(|s| s.iter()).all(|&(x, y)| (0.0..=4.0).contains(&x) && (0.0..=6.0).contains(&y)));
        }
        let segs = stroke_segments("2.5 bar", Vec2::ZERO, 6.0);
        let (lo, hi) = segs.iter().flat_map(|s| [s.0, s.1]).fold((Vec2::MAX, Vec2::MIN), |(l, h), p| (l.min(p), h.max(p)));
        assert!((lo.x + hi.x).abs() < 1.0 && (lo.y + 3.0).abs() < 1e-5 && (hi.y - 3.0).abs() < 1e-5);
    }

    #[test]
    fn canvases_print_text_and_tell_ink_from_ground() {
        let mut c = Canvas::new(64, 16, [255; 3]);
        c.text(32.0, 8.0, 7.0, 60.0, "IO", [0; 3]);
        let dark = (0..64).flat_map(|x| (0..16).map(move |y| (x, y))).filter(|&(x, y)| c.pixel(x, y) == [0; 3]).count();
        assert_eq!(dark, 11 + 16, "pixels of I and O");
        let end = c.small_text(1, 1, 1, "10", [0; 3]);
        assert_eq!(end, 9);
        c.frame(0, 0, 64, 16, 1, [10; 3]);
        assert_eq!(c.pixel(0, 0), [10; 3]);
        let (color, mr) = c.textures(0.4, 0.8, true);
        assert_eq!((color.width, mr.height), (64, 16));
        let ink = c.ink_texture();
        assert_eq!(ink.width, 64);
        let _ = marking(&["A1".to_string()], 0.002, Affine3A::IDENTITY);
    }
}
