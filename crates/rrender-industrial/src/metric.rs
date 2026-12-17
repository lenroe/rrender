use glam::{Vec2, Vec3};
use rrender_model::Rng;

use crate::mesh::{Shape, helical, revolve, segments_for};
use crate::sdf::Sdf;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Metric {
    pub name: &'static str,
    pub d: f32,
    pub pitch: f32,
    pub fine_pitch: f32,
    pub hex: f32,
    pub hex_head: f32,
    pub nut: f32,
    pub thin_nut: f32,
    pub socket_head: f32,
    pub socket_height: f32,
    pub key: f32,
    pub washer_inner: f32,
    pub washer_outer: f32,
    pub washer_thickness: f32,
}

impl Metric {
    pub fn name(&self) -> &'static str {
        self.name
    }

    pub fn unified_inch(&self) -> bool {
        UNIFIED.iter().any(|u| u.name == self.name)
    }

    pub fn sample_pitch(&self, rng: &mut Rng) -> f32 {
        if rng.chance(0.15) { self.fine_pitch } else { self.pitch }
    }
}

#[allow(clippy::too_many_arguments)]
const fn m(
    name: &'static str,
    d: f32,
    pitch: f32,
    fine: f32,
    hex: f32,
    hex_head: f32,
    nut: f32,
    thin: f32,
    sh: f32,
    sk: f32,
    key: f32,
    wi: f32,
    wo: f32,
    wt: f32,
) -> Metric {
    Metric {
        name,
        d,
        pitch,
        fine_pitch: fine,
        hex,
        hex_head,
        nut,
        thin_nut: thin,
        socket_head: sh,
        socket_height: sk,
        key,
        washer_inner: wi,
        washer_outer: wo,
        washer_thickness: wt,
    }
}

pub const SIZES: &[Metric] = &[
    m("M2", 2.0, 0.4, 0.25, 4.0, 1.4, 1.6, 1.2, 3.8, 2.0, 1.5, 2.2, 5.0, 0.3),
    m("M2.5", 2.5, 0.45, 0.35, 5.0, 1.7, 2.0, 1.6, 4.5, 2.5, 2.0, 2.7, 6.0, 0.5),
    m("M3", 3.0, 0.5, 0.35, 5.5, 2.0, 2.4, 1.8, 5.5, 3.0, 2.5, 3.2, 7.0, 0.5),
    m("M4", 4.0, 0.7, 0.5, 7.0, 2.8, 3.2, 2.2, 7.0, 4.0, 3.0, 4.3, 9.0, 0.8),
    m("M5", 5.0, 0.8, 0.5, 8.0, 3.5, 4.7, 2.7, 8.5, 5.0, 4.0, 5.3, 10.0, 1.0),
    m("M6", 6.0, 1.0, 0.75, 10.0, 4.0, 5.2, 3.2, 10.0, 6.0, 5.0, 6.4, 12.0, 1.6),
    m("M8", 8.0, 1.25, 1.0, 13.0, 5.3, 6.8, 4.0, 13.0, 8.0, 6.0, 8.4, 16.0, 1.6),
    m("M10", 10.0, 1.5, 1.25, 16.0, 6.4, 8.4, 5.0, 16.0, 10.0, 8.0, 10.5, 20.0, 2.0),
    m("M12", 12.0, 1.75, 1.5, 18.0, 7.5, 10.8, 6.0, 18.0, 12.0, 10.0, 13.0, 24.0, 2.5),
    m("M14", 14.0, 2.0, 1.5, 21.0, 8.8, 12.8, 7.0, 21.0, 14.0, 12.0, 15.0, 28.0, 2.5),
    m("M16", 16.0, 2.0, 1.5, 24.0, 10.0, 14.8, 8.0, 24.0, 16.0, 14.0, 17.0, 30.0, 3.0),
    m("M20", 20.0, 2.5, 1.5, 30.0, 12.5, 18.0, 10.0, 30.0, 20.0, 17.0, 21.0, 37.0, 3.0),
    m("M24", 24.0, 3.0, 2.0, 36.0, 15.0, 21.5, 12.0, 36.0, 24.0, 19.0, 25.0, 44.0, 4.0),
    m("M30", 30.0, 3.5, 2.0, 46.0, 18.7, 25.6, 15.0, 45.0, 30.0, 22.0, 31.0, 56.0, 4.0),
];

pub const UNIFIED: &[Metric] = &[
    m("4-40 UNC", 2.845, 0.635, 0.635, 6.35, 2.0, 2.38, 1.6, 4.65, 2.84, 2.38, 3.2, 7.9, 0.8),
    m("6-32 UNC", 3.505, 0.794, 0.794, 7.94, 2.4, 2.78, 2.0, 5.74, 3.51, 2.78, 4.0, 9.5, 1.2),
    m("10-32 UNF", 4.826, 0.794, 0.794, 9.53, 3.3, 3.18, 2.4, 7.92, 4.83, 3.97, 5.1, 11.1, 1.2),
    m("12-24 UNC", 5.486, 1.058, 1.058, 11.11, 3.6, 3.97, 3.2, 9.07, 5.49, 3.97, 5.8, 12.7, 1.2),
];

pub fn size(d: f32) -> Option<&'static Metric> {
    SIZES.iter().find(|s| s.d == d)
}

pub fn sample_size(rng: &mut Rng, min: f32, max: f32) -> &'static Metric {
    let fits: Vec<&Metric> = SIZES.iter().filter(|s| s.d >= min && s.d <= max).collect();
    let weight = |s: &Metric| if (5.0..=16.0).contains(&s.d) { 3.0 } else { 1.0 };
    let total: f32 = fits.iter().map(|s| weight(s)).sum();
    let mut pick = rng.f32() * total;
    for s in &fits {
        pick -= weight(s);
        if pick < 0.0 {
            return s;
        }
    }
    fits.last().copied().unwrap_or(&SIZES[6])
}

pub fn lengths(min: f32, max: f32) -> Vec<f32> {
    const L: [f32; 33] = [
        3.0, 4.0, 5.0, 6.0, 8.0, 10.0, 12.0, 14.0, 16.0, 20.0, 25.0, 30.0, 35.0, 40.0, 45.0, 50.0, 55.0, 60.0, 65.0, 70.0, 80.0, 90.0,
        100.0, 110.0, 120.0, 130.0, 140.0, 150.0, 160.0, 180.0, 200.0, 220.0, 240.0,
    ];
    L.iter().copied().filter(|&l| l >= min && l <= max).collect()
}

pub fn inch_lengths(min: f32, max: f32) -> Vec<f32> {
    const SIXTEENTHS: [u32; 13] = [3, 4, 5, 6, 8, 10, 12, 14, 16, 20, 24, 32, 40];
    SIXTEENTHS.iter().map(|&n| n as f32 * INCH / MM / 16.0).filter(|&l| l >= min && l <= max).collect()
}

pub const INCH: f32 = 0.0254;

pub fn inches(mm: f32) -> String {
    let sixteenths = (mm * MM / INCH * 16.0).round() as u32;
    let (whole, mut num, mut den) = (sixteenths / 16, sixteenths % 16, 16);
    while num > 0 && num % 2 == 0 {
        num /= 2;
        den /= 2;
    }
    match (whole, num) {
        (0, _) => format!("{num}/{den}\""),
        (w, 0) => format!("{w}\""),
        (w, _) => format!("{w}-{num}/{den}\""),
    }
}

pub fn profile(phase: f32, minor: f32, major: f32) -> f32 {
    let u = (phase.rem_euclid(1.0) - 0.5).abs() * 2.0;
    let (root, crest) = (0.25, 1.0 - 0.125);
    let t = ((u - root) / (crest - root)).clamp(0.0, 1.0);
    minor + (major - minor) * t
}

pub fn external_depth(pitch: f32) -> f32 {
    0.6134 * pitch
}

pub fn internal_depth(pitch: f32) -> f32 {
    0.5413 * pitch
}

pub fn external_thread(d: f32, pitch: f32, y0: f32, y1: f32, shape: impl Fn(f32, f32) -> f32) -> Shape {
    let major = 0.5 * d;
    let minor = major - external_depth(pitch.abs());
    helical(pitch, y0, y1, rows_per_pitch(), segments_for(major), false, |phase, y| shape(profile(phase, minor, major), y))
}

pub fn internal_thread(d: f32, pitch: f32, y0: f32, y1: f32, shape: impl Fn(f32, f32) -> f32) -> Shape {
    let major = 0.5 * d;
    let minor = major - internal_depth(pitch.abs());
    helical(pitch, y0, y1, rows_per_pitch(), segments_for(major), true, |phase, y| shape(major + minor - profile(phase, minor, major), y))
}

pub fn external_minor(d: f32, pitch: f32) -> f32 {
    0.5 * d - external_depth(pitch.abs())
}

pub fn internal_minor(d: f32, pitch: f32) -> f32 {
    0.5 * d - internal_depth(pitch.abs())
}

fn rows_per_pitch() -> u32 {
    10
}

pub fn annulus(r0: f32, r1: f32, y: f32, up: bool, segments: u32) -> Shape {
    let (a, b) = (Vec2::new(r0, y), Vec2::new(r1, y));
    if up { revolve(&[b, a], segments) } else { revolve(&[a, b], segments) }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fit {
    Fine,
    Medium,
    Coarse,
}

type HoleRow = (f32, [f32; 3], (f32, f32));
const HOLES: &[HoleRow] = &[
    (2.0, [2.2, 2.4, 2.6], (4.3, 2.3)),
    (2.5, [2.7, 2.9, 3.1], (5.0, 2.9)),
    (3.0, [3.2, 3.4, 3.6], (6.5, 3.4)),
    (4.0, [4.3, 4.5, 4.8], (8.0, 4.4)),
    (5.0, [5.3, 5.5, 5.8], (10.0, 5.4)),
    (6.0, [6.4, 6.6, 7.0], (11.0, 6.4)),
    (8.0, [8.4, 9.0, 10.0], (15.0, 8.6)),
    (10.0, [10.5, 11.0, 12.0], (18.0, 10.6)),
    (12.0, [13.0, 13.5, 14.5], (20.0, 12.6)),
    (14.0, [15.0, 15.5, 16.5], (24.0, 14.6)),
    (16.0, [17.0, 17.5, 18.5], (26.0, 16.6)),
    (20.0, [21.0, 22.0, 24.0], (33.0, 20.6)),
    (24.0, [25.0, 26.0, 28.0], (40.0, 24.8)),
    (30.0, [31.0, 33.0, 35.0], (48.0, 30.8)),
    (2.845, [3.0, 3.3, 3.6], (5.5, 3.0)),
    (3.505, [3.7, 3.8, 4.1], (6.9, 3.7)),
    (4.826, [5.0, 5.2, 5.6], (9.5, 5.0)),
    (5.486, [5.7, 5.9, 6.4], (10.3, 5.7)),
];

impl Metric {
    pub fn of(d: f32) -> &'static Metric {
        size(d).unwrap_or_else(|| panic!("M{d} is not in the ISO coarse series of metric::SIZES"))
    }

    pub fn unified(size: &str) -> &'static Metric {
        UNIFIED
            .iter()
            .find(|u| u.name.split(' ').next() == Some(size))
            .unwrap_or_else(|| panic!("{size} is not among the unified sizes of metric::UNIFIED"))
    }

    fn holes(&self) -> &'static HoleRow {
        HOLES.iter().find(|h| h.0 == self.d).expect("every size has its holes")
    }

    pub fn clearance_hole(&self, fit: Fit) -> f32 {
        let i = match fit {
            Fit::Fine => 0,
            Fit::Medium => 1,
            Fit::Coarse => 2,
        };
        self.holes().1[i] * 0.001
    }

    pub fn counterbore(&self) -> (f32, f32) {
        let (d, t) = self.holes().2;
        (d * 0.001, t * 0.001)
    }

    pub fn tap_drill(&self) -> f32 {
        (self.d - self.pitch) * 0.001
    }

    pub fn nut_height(&self) -> f32 {
        self.nut * 0.001
    }

    pub fn across_flats(&self) -> f32 {
        self.hex * 0.001
    }

    pub fn washer(&self) -> (f32, f32, f32) {
        (self.washer_thickness * 0.001, self.washer_inner * 0.001, self.washer_outer * 0.001)
    }
}

pub const MM: f32 = 0.001;

pub fn at_most(d: f32) -> &'static Metric {
    SIZES.iter().rev().find(|m| m.d <= d + 1e-4).unwrap_or(&SIZES[0])
}

pub fn half_mm(m: f32) -> f32 {
    (m / (0.5 * MM)).round() * 0.5 * MM
}

pub fn round_mm(m: f32) -> f32 {
    (m / MM).round() * MM
}

pub fn range_mm(rng: &mut Rng, lo: f32, hi: f32) -> f32 {
    rng.range(&(lo..hi)) * MM
}

pub fn mm(m: f32, decimals: u32) -> String {
    decimal(m / MM, decimals)
}

pub fn decimal(v: f32, decimals: u32) -> String {
    let scale = 10f32.powi(decimals as i32);
    let v = (v * scale).round() / scale;
    if v.fract() == 0.0 { format!("{}", v as i64) } else { format!("{v}") }
}

pub fn thread_insert(d: f32, pitch: f32, y0: f32, y1: f32, overlap: f32) -> Shape {
    let (inner, outer) = (0.5 * d - 0.65 * pitch, 0.5 * d + overlap);
    let segments = segments_for(0.5 * d);
    let mut s = internal_thread(d, pitch, y0, y1, |r, _| r);
    s.append(&annulus(inner, outer, y1, true, segments));
    s.append(&annulus(inner, outer, y0, false, segments));
    s.append(&revolve(&[Vec2::new(outer, y0), Vec2::new(outer, y1)], segments));
    s
}

pub fn tapped_void(at: Vec3, into: Vec3, screw: &Metric, depth: f32) -> (Sdf, Shape) {
    let (d, pitch) = (screw.d * MM, screw.pitch * MM);
    let n = into.normalize();
    let minor = internal_minor(d, pitch);
    let core = depth + 2.5 * pitch;
    let void = Sdf::cylinder(at - n * MM, at + n * depth, 0.5 * d)
        | Sdf::cylinder(at, at + n * core, minor)
        | Sdf::cone(at + n * core, at + n * (core + 0.6 * minor), minor, 0.0)
        | Sdf::cone(at - n * 0.2 * MM, at + n * (0.05 * d + 0.1 * MM), 0.58 * d, 0.5 * d);
    let thread = thread_insert(d, pitch, -depth, -0.05 * d, 0.6 * MM);
    (void, thread.transformed(crate::mesh::along(at, -n)))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn millimeters_round_and_print_as_designations_do() {
        assert_eq!(mm(0.008, 2), "8");
        assert_eq!(mm(0.0025, 1), "2.5");
        assert_eq!(mm(0.00075, 2), "0.75");
        assert_eq!(mm(0.012_34, 1), "12.3");
        assert_eq!(decimal(-0.001, 2), "0");
        assert!((half_mm(0.01226) - 0.0125).abs() < 1e-7 && (round_mm(0.0126) - 0.013).abs() < 1e-7);
        assert_eq!((at_most(7.0).d, at_most(8.0).d, at_most(1.0).d), (6.0, 8.0, 2.0));
    }

    #[test]
    fn sizes_carry_their_designations_and_holes() {
        assert_eq!((Metric::of(8.0).name(), Metric::of(2.5).name()), ("M8", "M2.5"));
        let rack = Metric::unified("10-32");
        assert_eq!(rack.name(), "10-32 UNF");
        assert!(rack.unified_inch() && !Metric::of(5.0).unified_inch());
        for size in SIZES.iter().chain(UNIFIED) {
            assert!(size.clearance_hole(Fit::Fine) > size.d * MM && size.counterbore().0 > size.socket_head * MM);
        }
        assert!((Metric::unified("6-32").tap_drill() - 2.71 * MM).abs() < 0.1 * MM);
        for (size, across_flats) in [("4-40", 1.0 / 4.0), ("6-32", 5.0 / 16.0), ("10-32", 3.0 / 8.0), ("12-24", 7.0 / 16.0)] {
            assert!((Metric::unified(size).hex - 25.4 * across_flats).abs() < 0.01, "{size} nut across flats (ASME B18.6.3)");
        }
        assert_eq!([inches(12.7), inches(15.875), inches(25.4), inches(31.75)], ["1/2\"", "5/8\"", "1\"", "1-1/4\""]);
        assert_eq!(inch_lengths(6.0, 13.0).len(), 4);
    }

    #[test]
    fn tapped_voids_reach_their_depth_and_hold_their_thread() {
        let m6 = Metric::of(6.0);
        let (void, thread) = tapped_void(Vec3::ZERO, Vec3::NEG_Y, m6, 0.012);
        assert!(void.eval(Vec3::new(0.0, -0.011, 0.0)) < 0.0 && void.eval(Vec3::new(0.0, 0.002, 0.0)) > 0.0);
        let b = thread.bounds();
        assert!(b.min.y > -0.0125 && b.max.y < 0.0 && b.max.x < 0.0035 + 0.0007);
        assert!(thread_insert(0.006, 0.001, 0.0, 0.01, 0.0006).signed_volume() > 0.0);
    }
}
