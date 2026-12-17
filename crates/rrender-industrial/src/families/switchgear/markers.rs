use std::f32::consts::FRAC_PI_2;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::color::linear_to_srgb8;

use crate::families::electrical::{TERMINAL_SIZES, TerminalBlock, decal, ral};
use crate::mesh::{cuboid, rounded_box};
use crate::metric::{self, MM};
use crate::text::Canvas;
use crate::{Part, finish, hull};

const INK: Vec3 = Vec3::new(0.012, 0.012, 0.014);

const GROOVE: f32 = 1.2 * MM;

#[derive(Clone, Debug)]
pub struct TerminalMarker {
    pub pitch: f32,
    pub labels: Vec<String>,
    pub color: Vec3,
    pub tag_length: f32,
    pub tag_height: f32,
}

impl TerminalMarker {
    pub fn sample(rng: &mut Rng) -> Self {
        let pitch = TERMINAL_SIZES[[0, 1, 1, 2, 3, 4][rng.below(6)]].1 * MM;
        let count = if rng.chance(0.6) { 10 } else { 5 };
        Self::for_blocks(pitch, count, rng)
    }

    pub fn for_blocks(pitch: f32, count: usize, rng: &mut Rng) -> Self {
        let first = if rng.chance(0.5) { 1 } else { 1 + 10 * rng.below(10) };
        let labels = Self::numbers(first, count, rng);
        let color = if rng.chance(0.8) { ral::WHITE } else { ral::YELLOW };
        Self { pitch, labels, color, tag_length: rng.range(&(8.0..10.5)) * MM, tag_height: rng.range(&(2.5..4.0)) * MM }
    }

    pub fn numbers(first: usize, count: usize, rng: &mut Rng) -> Vec<String> {
        let prefix = if rng.chance(0.3) { format!("X{}:", 1 + rng.below(4)) } else { String::new() };
        (first..first + count).map(|n| format!("{prefix}{n}")).collect()
    }

    pub fn width(&self) -> f32 {
        self.pitch * self.labels.len() as f32
    }

    pub fn tag_x(&self, k: usize) -> f32 {
        -0.5 * self.width() + (k as f32 + 0.5) * self.pitch
    }

    pub fn seat_on(&self, block: &TerminalBlock) -> Vec3 {
        Vec3::new(0.0, 0.0, block.height - GROOVE)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        terminal_marker_part(self, rng)
    }
}

pub fn terminal_marker(rng: &mut Rng) -> Part {
    TerminalMarker::sample(rng).build(rng)
}

fn terminal_marker_part(s: &TerminalMarker, rng: &mut Rng) -> Part {
    let n = s.labels.len();
    let mut part =
        Part::new("terminal_marker", format!("Marker strip {} mm, {n} tags, {}–{}", metric::mm(s.pitch, 1), s.labels[0], s.labels[n - 1]));
    let color = s.color * rng.range(&(0.92..1.0));
    let body = part.material(finish::molded(rng, color));
    let (p, l, h) = (s.pitch, 0.5 * s.tag_length, s.tag_height);
    let gap = 0.2 * MM;
    let (pl, pw) = (s.tag_length - 1.6 * MM, p - 1.6 * MM);
    let px = 32.0 / pw.min(pl);
    let (cw, ch) = ((pl * px).round().max(8.0) as u32, (pw * px).round().max(6.0) as u32);
    let mut print = Canvas::new(cw * n as u32, ch, linear_to_srgb8(color));
    for (k, label) in s.labels.iter().enumerate() {
        let cx = (k as f32 + 0.5) * cw as f32;
        print.text(cx, 0.5 * ch as f32, 0.62 * ch as f32, 0.88 * cw as f32, label, linear_to_srgb8(INK));
    }
    let texture = part.texture(print.texture());
    let ink = part.material(Material::plastic(Vec3::ONE, rng.range(&(0.35..0.5))).base_texture(texture));
    let top = GROOVE + h;
    for k in 0..n {
        let x = s.tag_x(k);
        let half = 0.5 * p - gap;
        part.add(body, &rounded_box(Vec3::new(x - half, -l, GROOVE - 0.05 * MM), Vec3::new(x + half, l, top), 0.5 * MM));
        part.add(body, &cuboid(Vec3::new(x - half + 0.2 * MM, -2.6 * MM, 0.0), Vec3::new(x + half - 0.2 * MM, 2.6 * MM, GROOVE)));
        let uv0 = Vec2::new(k as f32 / n as f32, 0.0);
        let uv1 = Vec2::new((k + 1) as f32 / n as f32, 1.0);
        let face = decal(Vec3::new(-0.5 * pl, -0.5 * pw, top - 0.05 * MM), Vec3::new(0.5 * pl, 0.5 * pw, top + 0.015 * MM), uv0, uv1);
        part.add(ink, &face.transformed(Affine3A::from_translation(Vec3::new(x, 0.0, 0.0)) * Affine3A::from_rotation_z(FRAC_PI_2)));
    }
    part.add(
        body,
        &cuboid(
            Vec3::new(-0.5 * s.width() + 0.4 * MM, -0.6 * MM, GROOVE - 0.4 * MM),
            Vec3::new(0.5 * s.width() - 0.4 * MM, 0.6 * MM, GROOVE + 0.2 * MM),
        ),
    );
    part.hull(hull::cuboid(Vec3::new(-0.5 * s.width(), -l, GROOVE), Vec3::new(0.5 * s.width(), l, top)));
    part.hull(hull::cuboid(Vec3::new(-0.5 * s.width(), -2.6 * MM, 0.0), Vec3::new(0.5 * s.width(), 2.6 * MM, GROOVE)));
    part
}
