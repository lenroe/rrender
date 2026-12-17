use std::f32::consts::{FRAC_PI_2, TAU};

use glam::{Vec2, Vec3};
use rrender_model::Rng;

use super::art::{Align, Art, Ink, Panel, Type, hsv};
use crate::metric::MM;

const STARTS: &[&str] = &[
    "Vel", "Nor", "Sol", "Mar", "Kel", "Bri", "Tal", "Oru", "Fen", "Lum", "Zan", "Hal", "Cor", "Dun", "Ever", "Mil", "Ash", "Pol", "Wren",
    "Yar",
];
const MIDDLES: &[&str] = &["a", "o", "e", "i", "ar", "el", "or", "en", "u"];
const ENDS: &[&str] = &["vyk", "quin", "zeth", "dru", "plim", "tolu", "wyx", "gru", "smo", "thio", "ovex", "ebb", "ixu", "ump", "orb"];
const WORDS: &[&str] = &[
    "whole",
    "grain",
    "natural",
    "flavour",
    "added",
    "sugar",
    "salt",
    "water",
    "contains",
    "may",
    "traces",
    "of",
    "nuts",
    "soy",
    "store",
    "in",
    "a",
    "cool",
    "dry",
    "place",
    "after",
    "opening",
    "keep",
    "best",
    "before",
    "see",
    "base",
    "pack",
    "produced",
    "for",
    "and",
    "distributed",
    "by",
];

pub fn brand(rng: &mut Rng) -> String {
    let mut s = String::from(*rng.choose(STARTS));
    if rng.chance(0.5) {
        s.push_str(rng.choose(MIDDLES));
    }
    s.push_str(rng.choose(ENDS));
    s
}

pub fn sentence(rng: &mut Rng, words: usize) -> String {
    let mut s = String::new();
    for k in 0..words {
        if k > 0 {
            s.push(' ');
        }
        s.push_str(rng.choose(WORDS));
    }
    s
}

#[derive(Clone, Copy, Debug)]
pub struct Palette {
    pub ground: Vec3,
    pub band: Vec3,
    pub accent: Vec3,
    pub ink: Vec3,
    pub paper: Vec3,
}

pub fn readable(ground: Vec3) -> Vec3 {
    let luminance = ground.dot(Vec3::new(0.2126, 0.7152, 0.0722));
    if luminance > 0.22 { Vec3::splat(0.02) } else { Vec3::splat(0.96) }
}

impl Palette {
    pub fn vivid(rng: &mut Rng) -> Self {
        let h = rng.f32();
        let ground = hsv(h, rng.range(&(0.65..0.95)), rng.range(&(0.7..0.95)));
        Self {
            ground,
            band: hsv(h + rng.range(&(0.04..0.12)), rng.range(&(0.7..1.0)), rng.range(&(0.35..0.6))),
            accent: hsv(h + rng.range(&(0.4..0.6)), rng.range(&(0.75..1.0)), rng.range(&(0.85..1.0))),
            ink: readable(ground),
            paper: hsv(h + 0.1, 0.05, 0.97),
        }
    }

    pub fn clean(rng: &mut Rng) -> Self {
        let h = rng.f32();
        Self {
            ground: hsv(h, rng.range(&(0.0..0.05)), rng.range(&(0.94..0.99))),
            band: hsv(h, rng.range(&(0.6..0.95)), rng.range(&(0.4..0.8))),
            accent: hsv(h + rng.range(&(0.05..0.5)), rng.range(&(0.6..0.9)), rng.range(&(0.7..0.95))),
            ink: hsv(h, 0.3, rng.range(&(0.08..0.2))),
            paper: hsv(h, 0.02, 0.99),
        }
    }

    pub fn dark(rng: &mut Rng) -> Self {
        let h = rng.f32();
        Self {
            ground: hsv(h, rng.range(&(0.3..0.8)), rng.range(&(0.08..0.3))),
            band: hsv(h, rng.range(&(0.4..0.8)), rng.range(&(0.2..0.45))),
            accent: hsv(h + rng.range(&(0.0..0.15)), rng.range(&(0.3..0.7)), rng.range(&(0.75..1.0))),
            ink: hsv(h, 0.05, 0.96),
            paper: hsv(h, 0.08, 0.92),
        }
    }

    pub fn earthy(rng: &mut Rng) -> Self {
        let h = rng.range(&(0.05..0.16));
        Self {
            ground: hsv(h, rng.range(&(0.15..0.45)), rng.range(&(0.72..0.9))),
            band: hsv(rng.range(&(0.25..0.42)), rng.range(&(0.4..0.75)), rng.range(&(0.25..0.5))),
            accent: hsv(rng.range(&(0.0..0.08)), rng.range(&(0.6..0.9)), rng.range(&(0.5..0.8))),
            ink: hsv(h, 0.5, 0.18),
            paper: hsv(h, 0.1, 0.94),
        }
    }
}

pub fn matte(c: Vec3) -> Ink {
    Ink::new(c, 0.62)
}

pub fn ean13(art: &mut Art, at: Vec2, size: Vec2, rng: &mut Rng, ground: Vec3, ink: Vec3) {
    const L: [u8; 10] = [0b0001101, 0b0011001, 0b0010011, 0b0111101, 0b0100011, 0b0110001, 0b0101111, 0b0111011, 0b0110111, 0b0001011];
    const G: [u8; 10] = [0b0100111, 0b0110011, 0b0011011, 0b0100001, 0b0011101, 0b0111001, 0b0000101, 0b0010001, 0b0001001, 0b0010111];
    const PARITY: [u8; 10] = [0, 0b001011, 0b001101, 0b001110, 0b010011, 0b011001, 0b011100, 0b010101, 0b010110, 0b011010];
    let digits: Vec<usize> = (0..12).map(|_| rng.below(10)).collect();
    let sum: usize = digits.iter().enumerate().map(|(i, d)| d * if i % 2 == 0 { 1 } else { 3 }).sum();
    let check = (10 - sum % 10) % 10;
    let mut bits = vec![1u8, 0, 1];
    for (i, &d) in digits[1..7].iter().enumerate() {
        let code = if PARITY[digits[0]] >> (5 - i) & 1 == 1 { G[d] } else { L[d] };
        bits.extend((0..7).rev().map(|b| code >> b & 1));
    }
    bits.extend([0, 1, 0, 1, 0]);
    for &d in digits[7..].iter().chain([check].iter()) {
        bits.extend((0..7).rev().map(|b| (L[d] ^ 0x7F) >> b & 1));
    }
    bits.extend([1, 0, 1]);
    art.rect(at, at + size, matte(ground));
    let quiet = 0.1 * size.x;
    let module = (size.x - 2.0 * quiet) / bits.len() as f32;
    let bar_bottom = at.y + 0.8 * size.y;
    for (k, &b) in bits.iter().enumerate() {
        if b == 1 {
            let x = at.x + quiet + k as f32 * module;
            art.rect(Vec2::new(x, at.y + 0.05 * size.y), Vec2::new(x + module, bar_bottom), matte(ink));
        }
    }
    let number: String = digits.iter().chain([check].iter()).map(|d| char::from(b'0' + *d as u8)).collect();
    art.text(Vec2::new(at.x + 0.5 * size.x, at.y + 0.97 * size.y), 0.13 * size.y, Type::SANS, Align::Center, &number, matte(ink));
}

pub fn recycle(art: &mut Art, center: Vec2, size: f32, ink: Ink) {
    let width = 0.15 * size;
    for k in 0..3 {
        let a = TAU * k as f32 / 3.0 - FRAC_PI_2;
        let (u, v) = (Vec2::from_angle(a), Vec2::from_angle(a + TAU / 3.0));
        let (p, q) = (center + u * 0.42 * size, center + v * 0.42 * size);
        let tail = p.lerp(q, 0.12);
        let head = p.lerp(q, 0.78);
        art.line(tail, head, width, ink);
        let dir = (q - p).normalize();
        let side = dir.perp();
        art.polygon(&[head + dir * 0.17 * size, head + side * 0.17 * size, head - side * 0.17 * size], ink);
    }
}

pub fn inkjet_code(art: &mut Art, at: Vec2, height: f32, text: &str, ink: Ink, rng: &mut Rng) {
    let dot = height / 7.0;
    let advance = 6.0 * dot;
    for (i, c) in text.chars().enumerate() {
        for (row, bits) in crate::text::glyph5x7(c).iter().enumerate() {
            for col in 0..5 {
                if bits >> (4 - col) & 1 == 1 && rng.chance(0.97) {
                    let p = at + Vec2::new(i as f32 * advance + col as f32 * dot, row as f32 * dot);
                    art.ellipse(p + Vec2::splat(0.5 * dot), Vec2::splat(0.46 * dot), ink);
                }
            }
        }
    }
}

pub fn text_block(art: &mut Art, min: Vec2, max: Vec2, size: f32, ink: Ink, rng: &mut Rng) {
    let lead = 1.5 * size;
    let mut y = min.y + size;
    while y < max.y {
        let width = max.x - min.x;
        let words = ((width / (size * 3.2)) as usize).max(2);
        art.fit_text(Vec2::new(min.x, y), size, width, Type::SANS, Align::Left, &sentence(rng, words), ink);
        y += lead;
    }
}

pub fn nutrition_table(art: &mut Art, min: Vec2, max: Vec2, ink: Ink, rng: &mut Rng) {
    const ROWS: &[&str] = &["Energy", "Fat", "of which saturates", "Carbohydrate", "of which sugars", "Fibre", "Protein", "Salt"];
    let (w, h) = (max.x - min.x, max.y - min.y);
    art.frame_rect(min, max, 0.012 * w.max(4.0 * MM), ink);
    let header = 0.16 * h;
    art.rect(min, Vec2::new(max.x, min.y + header), ink);
    art.fit_text(
        Vec2::new(min.x + 0.05 * w, min.y + 0.72 * header),
        0.45 * header,
        0.6 * w,
        Type::BOLD,
        Align::Left,
        "Nutrition",
        Ink::new(Vec3::ONE, 0.6),
    );
    art.fit_text(
        Vec2::new(max.x - 0.05 * w, min.y + 0.72 * header),
        0.32 * header,
        0.35 * w,
        Type::SANS,
        Align::Right,
        "per 100 g",
        Ink::new(Vec3::ONE, 0.6),
    );
    let row = (h - header) / ROWS.len() as f32;
    for (k, name) in ROWS.iter().enumerate() {
        let y = min.y + header + (k as f32 + 0.72) * row;
        art.fit_text(Vec2::new(min.x + 0.05 * w, y), 0.48 * row, 0.62 * w, Type::SANS, Align::Left, name, ink);
        let value = format!("{:.1} g", rng.range(&(0.2..64.0)));
        art.fit_text(Vec2::new(max.x - 0.05 * w, y), 0.48 * row, 0.3 * w, Type::SANS, Align::Right, &value, ink);
        if k + 1 < ROWS.len() {
            let line_y = min.y + header + (k as f32 + 1.0) * row;
            art.rect(Vec2::new(min.x, line_y), Vec2::new(max.x, line_y + 0.008 * w.max(5.0 * MM)), ink);
        }
    }
}

pub fn bowl_hero(art: &mut Art, center: Vec2, radius: f32, flake: Vec3, rng: &mut Rng) {
    art.soft_ellipse(
        center + Vec2::new(0.06, 0.34) * radius,
        Vec2::new(1.12, 0.42) * radius,
        0.24 * radius,
        Ink::new(Vec3::splat(0.04), 0.7),
    );
    let rim = Vec2::new(radius, 0.46 * radius);
    let body = |p: Vec2| {
        let t = ((p.y - center.y) / radius + 0.2).clamp(0.0, 1.0);
        Ink::new(Vec3::splat(0.86).lerp(Vec3::splat(0.5), t), 0.35)
    };
    art.shaded_ellipse(center + Vec2::new(0.0, 0.2 * radius), Vec2::new(radius, 0.7 * radius), body);
    art.ellipse(center, rim, Ink::new(Vec3::splat(0.93), 0.3));
    art.ellipse(center + Vec2::new(0.0, 0.01 * radius), rim * 0.92, Ink::new(Vec3::new(0.82, 0.8, 0.74), 0.5));
    let count = (260.0 * rng.range(&(0.7..1.3))) as usize;
    for _ in 0..count {
        let a = rng.f32() * TAU;
        let r = rng.f32().sqrt() * 0.88;
        let p = center + Vec2::new(a.cos() * r * rim.x, a.sin() * r * rim.y - 0.02 * radius);
        let size = radius * rng.range(&(0.04..0.1));
        let tone = rng.range(&(0.55..1.15));
        let color = (flake * tone).min(Vec3::ONE);
        let spin = rng.f32() * TAU;
        let flat = rng.range(&(0.5..0.9));
        let outline: Vec<Vec2> = (0..9)
            .map(|k| {
                let t = TAU * k as f32 / 9.0;
                let bump = 1.0 + 0.25 * (3.0 * t + spin).sin();
                p + Vec2::from_angle(spin).rotate(Vec2::new(t.cos(), t.sin() * flat)) * size * bump
            })
            .collect();
        art.polygon(&outline, Ink::new(color, 0.5));
        art.polygon(
            &outline.iter().map(|q| *q + Vec2::new(-0.18, -0.2) * size).collect::<Vec<_>>(),
            Ink::new((color * 1.25).min(Vec3::ONE), 0.45),
        );
    }
    art.ellipse(center + Vec2::new(0.55 * rim.x, -0.25 * rim.y), Vec2::new(0.09, 0.05) * radius, Ink::new(Vec3::splat(0.97), 0.25));
}

pub fn leaf(art: &mut Art, at: Vec2, length: f32, angle: f32, ink: Ink, vein: Ink) {
    let dir = Vec2::from_angle(angle);
    let side = dir.perp();
    let mut outline = Vec::with_capacity(20);
    for k in 0..=9 {
        let t = k as f32 / 9.0;
        outline.push(at + dir * t * length + side * (t * std::f32::consts::PI).sin() * 0.24 * length);
    }
    for k in (1..9).rev() {
        let t = k as f32 / 9.0;
        outline.push(at + dir * t * length - side * (t * std::f32::consts::PI).sin() * 0.24 * length);
    }
    art.polygon(&outline, ink);
    art.line(at, at + dir * length, 0.02 * length, vein);
}

pub fn leaf_spray(art: &mut Art, center: Vec2, size: f32, ground: Vec3, rng: &mut Rng) {
    let count = rng.count(&(7..14));
    for _ in 0..count {
        let a = rng.f32() * TAU;
        let at = center + Vec2::from_angle(a) * rng.range(&(0.0..0.45)) * size;
        let color = hsv(rng.range(&(0.2..0.36)), rng.range(&(0.5..0.9)), rng.range(&(0.3..0.7)));
        leaf(
            art,
            at,
            size * rng.range(&(0.35..0.65)),
            a + rng.range(&(-0.5..0.5)),
            Ink::new(color, 0.55),
            Ink::new(ground.lerp(color, 0.3), 0.55),
        );
    }
}

pub fn cup(art: &mut Art, center: Vec2, width: f32, tint: Vec3) {
    let h = 0.7 * width;
    let body = [
        center + Vec2::new(-0.5 * width, -0.25 * h),
        center + Vec2::new(0.5 * width, -0.25 * h),
        center + Vec2::new(0.42 * width, 0.42 * h),
        center + Vec2::new(0.22 * width, 0.55 * h),
        center + Vec2::new(-0.22 * width, 0.55 * h),
        center + Vec2::new(-0.42 * width, 0.42 * h),
    ];
    art.ring(center + Vec2::new(0.57 * width, 0.05 * h), 0.2 * width, 0.07 * width, Ink::new(Vec3::splat(0.92), 0.3));
    art.polygon(&body, Ink::new(Vec3::splat(0.95), 0.3));
    art.ellipse(center + Vec2::new(0.0, -0.25 * h), Vec2::new(0.5 * width, 0.12 * h), Ink::new(Vec3::splat(0.98), 0.3));
    art.ellipse(center + Vec2::new(0.0, -0.24 * h), Vec2::new(0.43 * width, 0.09 * h), Ink::new(tint, 0.2));
}

pub fn sunburst(art: &mut Art, center: Vec2, radius: f32, rays: u32, ink: Ink, phase: f32) {
    for k in 0..rays {
        let a0 = phase + TAU * k as f32 / rays as f32;
        let a1 = a0 + 0.5 * TAU / rays as f32;
        art.polygon(&[center, center + Vec2::from_angle(a0) * radius, center + Vec2::from_angle(a1) * radius], ink);
    }
}

pub fn waves(art: &mut Art, min: Vec2, max: Vec2, count: u32, ink: Ink, rng: &mut Rng) {
    let (w, h) = (max.x - min.x, max.y - min.y);
    for k in 0..count {
        let phase = rng.f32() * TAU;
        let (amp, freq) = (h * rng.range(&(0.02..0.09)), rng.range(&(1.2..3.2)));
        let y0 = min.y + h * (k as f32 + rng.range(&(0.2..0.8))) / count as f32;
        let points: Vec<Vec2> = (0..=40)
            .map(|i| {
                let t = i as f32 / 40.0;
                Vec2::new(min.x + t * w, y0 + amp * (t * TAU * freq + phase).sin())
            })
            .collect();
        art.polyline(&points, h * rng.range(&(0.008..0.03)), ink);
    }
}

pub fn flower_tile(art: &mut Art, center: Vec2, radius: f32, petals: u32, petal: Ink, core: Ink, phase: f32) {
    for k in 0..petals {
        let a = phase + TAU * k as f32 / petals as f32;
        art.ellipse(center + Vec2::from_angle(a) * 0.55 * radius, Vec2::splat(0.46 * radius), petal);
    }
    art.ellipse(center, Vec2::splat(0.3 * radius), core);
}

pub fn pattern_field(art: &mut Art, panel: Panel, pitch: f32, mut stamp: impl FnMut(&mut Art, Vec2, usize)) {
    let (w, h) = (panel.width(), panel.height());
    let (cols, rows) = ((w / pitch).ceil() as i32 + 2, (h / pitch).ceil() as i32 + 2);
    let mut k = 0usize;
    for row in -1..rows {
        for col in -1..cols {
            let x = (col as f32 + if row % 2 == 0 { 0.0 } else { 0.5 }) * pitch;
            stamp(art, Vec2::new(x, row as f32 * pitch), k);
            k += 1;
        }
    }
}

pub fn citrus(art: &mut Art, center: Vec2, radius: f32, peel: Vec3, flesh: Vec3, rng: &mut Rng) {
    art.ellipse(center, Vec2::splat(radius), Ink::new(peel, 0.4));
    art.ellipse(center, Vec2::splat(0.9 * radius), Ink::new(Vec3::new(0.95, 0.92, 0.78), 0.5));
    let n = rng.count(&(8..12));
    for k in 0..n {
        let a0 = TAU * (k as f32 + 0.08) / n as f32;
        let a1 = TAU * (k as f32 + 0.92) / n as f32;
        let inner = 0.12 * radius;
        let outer = 0.84 * radius;
        let wedge = [
            center + Vec2::from_angle(0.5 * (a0 + a1)) * inner,
            center + Vec2::from_angle(a0) * outer,
            center + Vec2::from_angle(0.5 * (a0 + a1)) * (outer * 1.04),
            center + Vec2::from_angle(a1) * outer,
        ];
        art.polygon(&wedge, Ink::new(flesh * rng.range(&(0.85..1.1)), 0.45));
    }
}

pub fn apple(art: &mut Art, center: Vec2, radius: f32, skin: Vec3, leaf_tone: Vec3) {
    let shade = |q: Vec2, c: Vec2, r: f32| {
        let t = ((q - c).dot(Vec2::new(-0.5, -0.7)) / r + 1.0) * 0.5;
        Ink::new((skin * (0.55 + 0.75 * t)).min(Vec3::ONE), 0.32)
    };
    for side in [-1.0f32, 1.0] {
        let c = center + Vec2::new(side * 0.42 * radius, 0.0);
        let r = 0.78 * radius;
        art.shaded_ellipse(c, Vec2::new(r, 1.1 * r), |q| shade(q, c, r));
    }
    art.line(
        center + Vec2::new(0.0, -0.74 * radius),
        center + Vec2::new(0.1, -1.15) * radius,
        0.08 * radius,
        Ink::new(Vec3::new(0.2, 0.12, 0.06), 0.6),
    );
    leaf(art, center + Vec2::new(0.08, -1.0) * radius, 0.6 * radius, -0.5, Ink::new(leaf_tone, 0.5), Ink::new(leaf_tone * 0.6, 0.5));
}

pub fn tomato(art: &mut Art, center: Vec2, radius: f32, skin: Vec3) {
    art.shaded_ellipse(center, Vec2::new(1.05 * radius, 0.92 * radius), |q| {
        let t = ((q - center).dot(Vec2::new(-0.5, -0.7)) / radius + 1.0) * 0.5;
        Ink::new((skin * (0.5 + 0.8 * t)).min(Vec3::ONE), 0.3)
    });
    let calyx = Ink::new(Vec3::new(0.08, 0.3, 0.06), 0.5);
    for k in 0..5 {
        let a = TAU * k as f32 / 5.0 - FRAC_PI_2;
        art.line(
            center + Vec2::new(0.0, -0.78 * radius),
            center + Vec2::new(0.0, -0.78 * radius) + Vec2::from_angle(a) * 0.32 * radius,
            0.09 * radius,
            calyx,
        );
    }
}

pub fn milk_glass(art: &mut Art, center: Vec2, radius: f32) {
    let (w, h) = (0.72 * radius, 1.5 * radius);
    let glass = [
        center + Vec2::new(-w, -h * 0.5),
        center + Vec2::new(w, -h * 0.5),
        center + Vec2::new(0.82 * w, h * 0.5),
        center + Vec2::new(-0.82 * w, h * 0.5),
    ];
    art.polygon(&glass, Ink::new(Vec3::splat(0.97), 0.25));
    art.ellipse(center + Vec2::new(0.0, -0.5 * h), Vec2::new(w, 0.14 * h), Ink::new(Vec3::splat(0.99), 0.22));
    let shade = [
        center + Vec2::new(0.4 * w, -0.45 * h),
        center + Vec2::new(0.78 * w, -0.45 * h),
        center + Vec2::new(0.68 * w, 0.48 * h),
        center + Vec2::new(0.34 * w, 0.48 * h),
    ];
    art.polygon(&shade, Ink::new(Vec3::splat(0.86), 0.3));
}

pub fn roundel(art: &mut Art, center: Vec2, radius: f32, fill: Ink, ink: Ink, lines: &[&str]) {
    art.ellipse(center, Vec2::splat(radius), fill);
    art.ring(center, 0.86 * radius, 0.04 * radius, ink);
    let lead = 0.56 * radius;
    let top = -0.5 * (lines.len() as f32 - 1.0) * lead + 0.2 * radius;
    for (k, line) in lines.iter().enumerate() {
        let size = if k == 0 && lines.len() > 1 { 0.5 * radius } else { 0.34 * radius };
        art.fit_text(center + Vec2::new(0.0, top + k as f32 * lead), size, 1.5 * radius, Type::BOLD, Align::Center, line, ink);
    }
}

pub fn star_badge(art: &mut Art, center: Vec2, radius: f32, points: u32, fill: Ink) {
    let outline: Vec<Vec2> = (0..2 * points)
        .map(|k| {
            let r = if k % 2 == 0 { radius } else { 0.82 * radius };
            center + Vec2::from_angle(TAU * k as f32 / (2.0 * points as f32)) * r
        })
        .collect();
    art.polygon(&outline, fill);
}

#[allow(clippy::too_many_arguments)]
pub fn ribbon(art: &mut Art, center: Vec2, width: f32, height: f32, fill: Ink, text: &str, ink: Ink, style: Type) {
    let (w, h) = (0.5 * width, 0.5 * height);
    art.polygon(
        &[
            center + Vec2::new(-w, -h),
            center + Vec2::new(w, -h),
            center + Vec2::new(w + 0.5 * h, 0.0),
            center + Vec2::new(w, h),
            center + Vec2::new(-w, h),
            center + Vec2::new(-w - 0.5 * h, 0.0),
        ],
        fill,
    );
    art.fit_text(center + Vec2::new(0.0, 0.3 * height), 0.62 * height, 0.92 * width, style, Align::Center, text, ink);
}

pub fn pill_row(art: &mut Art, center: Vec2, count: u32, size: f32, ink: Ink) {
    for k in 0..count {
        let x = (k as f32 - 0.5 * (count - 1) as f32) * 1.4 * size;
        art.ellipse(center + Vec2::new(x, 0.0), Vec2::splat(0.5 * size), ink);
    }
}

impl Art {
    pub fn frame_rect(&mut self, min: Vec2, max: Vec2, t: f32, ink: Ink) {
        self.rect(min, Vec2::new(max.x, min.y + t), ink);
        self.rect(Vec2::new(min.x, max.y - t), max, ink);
        self.rect(min, Vec2::new(min.x + t, max.y), ink);
        self.rect(Vec2::new(max.x - t, min.y), max, ink);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const KNOWN_NAMES: &[&str] = &[
        "norton",
        "milton",
        "ashton",
        "everton",
        "fenton",
        "fenwick",
        "halton",
        "kelton",
        "dunton",
        "marton",
        "corton",
        "halstead",
        "ashfield",
        "ashbury",
        "ashdale",
        "ashbrook",
        "marbury",
        "norbury",
        "milbrook",
        "everbrook",
        "marline",
        "luminova",
        "fentora",
        "marumi",
        "solvio",
        "velora",
        "solara",
        "corona",
        "dunlop",
        "polaroid",
        "brita",
        "milo",
        "polo",
        "solo",
        "halo",
    ];
    const NAME_LIKE_ENDINGS: &[&str] =
        &["ton", "field", "wick", "bury", "stead", "brook", "dale", "lyn", "line", "mere", "nova", "tora", "ora"];

    #[test]
    fn brand_names_are_invented() {
        for start in STARTS {
            for middle in std::iter::once(&"").chain(MIDDLES) {
                for end in ENDS {
                    let name = format!("{start}{middle}{end}").to_lowercase();
                    assert!(!KNOWN_NAMES.contains(&name.as_str()), "{name}");
                    assert!(NAME_LIKE_ENDINGS.iter().all(|e| !name.ends_with(e)), "{name}");
                }
            }
        }
    }
}
