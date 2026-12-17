use std::f32::consts::FRAC_PI_2;

use glam::{Affine2, Vec2};
use rrender_model::Rng;

use crate::mesh::{Shape, plate, slot};
use crate::text::{stroke_advance, stroke_width, strokes};

pub fn maker(rng: &mut Rng) -> &'static str {
    rng.choose(&[
        "TH", "HT", "KM", "SW", "BUL", "FUL", "ZK", "GW", "LH", "RK", "TW", "MB", "FKS", "UNB", "NF", "WS", "XL", "KAM", "HS", "BF",
    ])
}

pub fn emboss(text: &str, height: f32, relief: f32, base: f32, place: impl Fn(f32) -> Affine2) -> Shape {
    let unit = height / 6.0;
    let half_stroke = 0.48 * unit;
    let total = stroke_width(text, height);
    let mut s = Shape::new();
    let mut pen = -0.5 * total;
    for c in text.chars() {
        let glyph_width = (stroke_advance(c) - 1.6) * unit;
        let frame = place(pen + 0.5 * glyph_width) * Affine2::from_translation(Vec2::new(-0.5 * glyph_width, -0.5 * height));
        for stroke in strokes(c) {
            for w in stroke.windows(2) {
                let (a, b) = (frame.transform_point2(Vec2::from(w[0]) * unit), frame.transform_point2(Vec2::from(w[1]) * unit));
                s.append(&plate(&slot(a, b, half_stroke, 4), &[], base - relief, base + relief, 0.7 * relief));
            }
        }
        pen += stroke_advance(c) * unit;
    }
    s
}

pub fn line(center: Vec2, angle: f32) -> impl Fn(f32) -> Affine2 {
    move |x| Affine2::from_angle_translation(angle, center + Vec2::from_angle(angle) * x)
}

pub fn around(radius: f32, at: f32) -> impl Fn(f32) -> Affine2 {
    move |x| {
        let a = at - x / radius;
        Affine2::from_angle_translation(a - FRAC_PI_2, Vec2::from_angle(a) * radius)
    }
}
