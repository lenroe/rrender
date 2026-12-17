use std::f32::consts::PI;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;

use super::shape::{Curve, Surface, rounded_end};
use crate::mesh::smoothstep;
use crate::mesh::{self, Shape};
use crate::metric::{MM, range_mm};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pattern {
    Modern,
    Bistro,
    OldEnglish,
    Fiddle,
    Thread,
    Reed,
    Beaded,
    Shell,
    Hammered,
}

impl Pattern {
    pub fn name(self) -> &'static str {
        match self {
            Self::Modern => "modern plain",
            Self::Bistro => "heavy bistro",
            Self::OldEnglish => "Old English",
            Self::Fiddle => "fiddle",
            Self::Thread => "fiddle and thread",
            Self::Reed => "reed",
            Self::Beaded => "beaded",
            Self::Shell => "shell",
            Self::Hammered => "hammered",
        }
    }

    pub fn sample(rng: &mut Rng) -> Self {
        rng.weighted(&[
            (Self::Modern, 4.0),
            (Self::Bistro, 2.0),
            (Self::OldEnglish, 2.0),
            (Self::Fiddle, 1.5),
            (Self::Thread, 2.0),
            (Self::Reed, 1.5),
            (Self::Beaded, 2.0),
            (Self::Shell, 1.5),
            (Self::Hammered, 1.0),
        ])
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Border {
    Plain,
    Thread { inset: f32, width: f32, height: f32 },
    Groove { inset: f32, width: f32, depth: f32, second: bool },
    Beads { inset: f32, radius: f32, pitch: f32 },
}

#[derive(Clone, Copy, Debug)]
struct Proportions {
    end: f32,
    end_round: f32,
    end_power: f32,
    waist: f32,
    waist_at: f32,
    neck: f32,
    shoulder: f32,
    shoulder_at: f32,
    thick: (f32, f32, f32),
    lift: f32,
    crown: f32,
    edge: f32,
}

fn proportions(rng: &mut Rng, pattern: Pattern, s: f32) -> Proportions {
    match pattern {
        Pattern::Modern => Proportions {
            end: range_mm(rng, 17.0, 24.0) * s,
            end_round: range_mm(rng, 14.0, 26.0),
            end_power: rng.range(&(1.9..2.6)),
            waist: range_mm(rng, 6.5, 9.5) * s,
            waist_at: rng.range(&(0.58..0.76)),
            neck: range_mm(rng, 5.0, 7.5) * s,
            shoulder: 0.0,
            shoulder_at: 0.86,
            thick: (range_mm(rng, 1.8, 2.8), range_mm(rng, 2.3, 3.3), range_mm(rng, 2.8, 4.2)),
            lift: range_mm(rng, 2.0, 7.0),
            crown: rng.range(&(0.08..0.25)),
            edge: range_mm(rng, 0.7, 1.3),
        },
        Pattern::Bistro => Proportions {
            end: range_mm(rng, 21.0, 28.0) * s,
            end_round: range_mm(rng, 11.0, 19.0),
            end_power: rng.range(&(2.2..3.0)),
            waist: range_mm(rng, 9.0, 13.0) * s,
            waist_at: rng.range(&(0.55..0.72)),
            neck: range_mm(rng, 6.5, 9.0) * s,
            shoulder: 0.0,
            shoulder_at: 0.86,
            thick: (range_mm(rng, 2.8, 4.2), range_mm(rng, 3.2, 4.6), range_mm(rng, 3.4, 5.0)),
            lift: range_mm(rng, 3.0, 7.0),
            crown: rng.range(&(0.2..0.45)),
            edge: range_mm(rng, 1.3, 2.2),
        },
        Pattern::OldEnglish | Pattern::Beaded => Proportions {
            end: range_mm(rng, 21.0, 27.0) * s,
            end_round: range_mm(rng, 13.0, 21.0),
            end_power: rng.range(&(1.9..2.3)),
            waist: range_mm(rng, 7.0, 10.0) * s,
            waist_at: rng.range(&(0.6..0.74)),
            neck: range_mm(rng, 5.5, 7.5) * s,
            shoulder: 0.0,
            shoulder_at: 0.86,
            thick: (range_mm(rng, 1.5, 2.3), range_mm(rng, 2.3, 3.2), range_mm(rng, 3.0, 4.2)),
            lift: if rng.chance(0.3) { range_mm(rng, 3.0, 7.0) } else { -range_mm(rng, 2.0, 5.5) },
            crown: rng.range(&(0.05..0.2)),
            edge: range_mm(rng, 0.5, 1.1),
        },
        Pattern::Fiddle | Pattern::Thread | Pattern::Shell => Proportions {
            end: range_mm(rng, 22.0, 29.0) * s,
            end_round: range_mm(rng, 10.0, 17.0),
            end_power: rng.range(&(2.2..3.1)),
            waist: range_mm(rng, 7.5, 10.0) * s,
            waist_at: rng.range(&(0.48..0.6)),
            neck: range_mm(rng, 6.0, 8.0) * s,
            shoulder: range_mm(rng, 1.2, 3.4) * s,
            shoulder_at: rng.range(&(0.82..0.92)),
            thick: (range_mm(rng, 1.8, 2.6), range_mm(rng, 2.3, 3.3), range_mm(rng, 3.0, 4.4)),
            lift: if rng.chance(0.5) { -range_mm(rng, 2.0, 5.0) } else { range_mm(rng, 1.0, 4.0) },
            crown: rng.range(&(0.05..0.15)),
            edge: range_mm(rng, 0.5, 1.0),
        },
        Pattern::Reed => Proportions {
            end: range_mm(rng, 16.0, 22.0) * s,
            end_round: range_mm(rng, 5.0, 11.0),
            end_power: rng.range(&(3.5..6.0)),
            waist: range_mm(rng, 10.0, 15.0) * s,
            waist_at: rng.range(&(0.65..0.85)),
            neck: range_mm(rng, 6.0, 8.5) * s,
            shoulder: 0.0,
            shoulder_at: 0.86,
            thick: (range_mm(rng, 2.0, 2.8), range_mm(rng, 2.4, 3.2), range_mm(rng, 3.0, 4.2)),
            lift: range_mm(rng, 1.0, 4.5),
            crown: rng.range(&(0.02..0.12)),
            edge: range_mm(rng, 0.5, 0.9),
        },
        Pattern::Hammered => Proportions {
            end: range_mm(rng, 19.0, 26.0) * s,
            end_round: range_mm(rng, 12.0, 22.0),
            end_power: rng.range(&(2.0..2.8)),
            waist: range_mm(rng, 8.0, 12.0) * s,
            waist_at: rng.range(&(0.58..0.74)),
            neck: range_mm(rng, 5.5, 8.0) * s,
            shoulder: 0.0,
            shoulder_at: 0.86,
            thick: (range_mm(rng, 2.0, 3.0), range_mm(rng, 2.5, 3.5), range_mm(rng, 3.0, 4.4)),
            lift: range_mm(rng, 2.0, 6.0),
            crown: rng.range(&(0.08..0.22)),
            edge: range_mm(rng, 0.7, 1.4),
        },
    }
}

#[derive(Clone, Debug)]
pub struct Handle {
    pub pattern: Pattern,
    pub length: f32,
    pub end: f32,
    pub end_round: f32,
    pub end_power: f32,
    pub waist: f32,
    pub waist_at: f32,
    pub neck: f32,
    pub shoulder: f32,
    pub shoulder_at: f32,
    pub thick_end: f32,
    pub thick_waist: f32,
    pub thick_neck: f32,
    pub lift: f32,
    pub crown: f32,
    pub edge: f32,
    pub border: Border,
    pub rib: f32,
    pub shell: Option<(f32, f32)>,
    pub facets: Option<(f32, f32)>,
    pub seed: u32,
    plan: Curve,
    outline: Vec<Vec2>,
}

impl Handle {
    pub fn sample(rng: &mut Rng, pattern: Pattern, length: f32, scale: f32) -> Self {
        let s = scale.sqrt();
        let Proportions { end, end_round, end_power, waist, waist_at, neck, shoulder, shoulder_at, thick, lift, crown, edge } =
            proportions(rng, pattern, s);
        let border = match pattern {
            Pattern::Thread | Pattern::Shell => {
                Border::Thread { inset: range_mm(rng, 0.9, 1.5), width: range_mm(rng, 0.35, 0.6), height: range_mm(rng, 0.14, 0.3) }
            }
            Pattern::Reed => Border::Groove {
                inset: range_mm(rng, 1.2, 2.2),
                width: range_mm(rng, 0.25, 0.5),
                depth: range_mm(rng, 0.1, 0.22),
                second: rng.chance(0.6),
            },
            Pattern::Beaded => {
                Border::Beads { inset: range_mm(rng, 1.3, 2.2), radius: range_mm(rng, 0.45, 0.8), pitch: range_mm(rng, 1.7, 2.6) }
            }
            _ => Border::Plain,
        };
        let rib = if pattern == Pattern::OldEnglish && lift > 0.0 { range_mm(rng, 0.25, 0.5) } else { 0.0 };
        let shell = (pattern == Pattern::Shell).then(|| (range_mm(rng, 6.5, 9.5) * s, range_mm(rng, 0.4, 0.8)));
        let facets = (pattern == Pattern::Hammered).then(|| (range_mm(rng, 2.4, 4.5), range_mm(rng, 0.22, 0.45)));
        let (thick_end, thick_waist, thick_neck) = thick;
        let mut handle = Self {
            pattern,
            length,
            end,
            end_round,
            end_power,
            waist,
            waist_at,
            neck,
            shoulder,
            shoulder_at,
            thick_end,
            thick_waist,
            thick_neck,
            lift,
            crown,
            edge,
            border,
            rib,
            shell,
            facets,
            seed: rng.below(1 << 20) as u32,
            plan: Curve::new(&[(0.0, 0.0), (1.0, 0.0)]),
            outline: Vec::new(),
        };
        handle.rebuild();
        handle
    }

    pub fn rebuild(&mut self) {
        self.plan = Curve::new(&self.keys());
        self.outline = self.trace();
    }

    pub fn has_relief(&self) -> bool {
        self.border != Border::Plain || self.shell.is_some() || self.facets.is_some() || self.rib > 0.0
    }

    pub fn keys(&self) -> Vec<(f32, f32)> {
        let l = self.length;
        let e = self.end;
        match self.pattern {
            Pattern::Fiddle | Pattern::Thread | Pattern::Shell => vec![
                (0.0, e),
                (self.end_round, e),
                (0.26 * l, 0.62 * e),
                (self.waist_at * l, self.waist),
                (self.shoulder_at * l, self.waist + self.shoulder),
                (0.98 * l, 1.1 * self.neck),
                (l, self.neck),
            ],
            Pattern::Reed => {
                vec![(0.0, e), (self.end_round, 0.98 * e), (self.waist_at * l, self.waist), (0.95 * l, 1.05 * self.neck), (l, self.neck)]
            }
            _ => vec![(0.0, e), (0.2 * l, 0.96 * e), (self.waist_at * l, self.waist), (0.95 * l, 1.05 * self.neck), (l, self.neck)],
        }
    }

    pub fn tail_keys(&self) -> Vec<(f32, f32)> {
        let n = self.keys();
        let k = n.len();
        vec![n[k - 2], n[k - 1]]
    }

    pub fn half_width(&self, x: f32) -> f32 {
        0.5 * self.plan.at(x) * rounded_end(x, self.end_round, self.end_power).max(0.02)
    }

    fn trace(&self) -> Vec<Vec2> {
        let steps = 240;
        let mut pts: Vec<Vec2> = (0..=steps)
            .map(|k| {
                let t = (k as f32 / steps as f32).powf(1.8);
                let x = t * 1.02 * self.length;
                Vec2::new(x, self.half_width(x))
            })
            .collect();
        pts.insert(0, Vec2::new(0.0, 0.0));
        pts
    }

    pub fn edge_distance(&self, x: f32, z: f32) -> f32 {
        let p = Vec2::new(x, z.abs());
        let mut best = f32::MAX;
        for w in self.outline.windows(2) {
            let (a, b) = (w[0], w[1]);
            let ab = b - a;
            let t = ((p - a).dot(ab) / ab.length_squared().max(1e-12)).clamp(0.0, 1.0);
            best = best.min(p.distance_squared(a + ab * t));
        }
        best.sqrt()
    }

    pub fn relief(&self, x: f32, z: f32) -> f32 {
        if x >= self.length {
            return 0.0;
        }
        let along = 1.0 - smoothstep(0.82 * self.length, 0.97 * self.length, x);
        let mut h = 0.0;
        if self.border != Border::Plain && !matches!(self.border, Border::Beads { .. }) {
            let d = self.edge_distance(x, z);
            match self.border {
                Border::Thread { inset, width, height } => {
                    h += height * (-((d - inset) / width).powi(2)).exp();
                }
                Border::Groove { inset, width, depth, second } => {
                    h -= depth * (-((d - inset) / width).powi(2)).exp();
                    if second {
                        h -= 0.7 * depth * (-((d - inset - 2.2 * width) / width).powi(2)).exp();
                    }
                }
                _ => {}
            }
        }
        if let Some((radius, height)) = self.shell {
            h += self.shell_relief(x, z, radius, height);
        }
        if let Some((size, depth)) = self.facets {
            h -= depth * dimple(x / size, z / size, self.seed);
        }
        if self.rib > 0.0 {
            let w = 0.5 * self.neck.max(4.0 * MM);
            h += self.rib * (-(z / w).powi(2)).exp() * smoothstep(0.25 * self.length, 0.6 * self.length, x);
        }
        h * along
    }

    fn shell_relief(&self, x: f32, z: f32, radius: f32, height: f32) -> f32 {
        let hinge = Vec2::new(1.25 * radius, 0.0);
        let p = Vec2::new(x, z) - hinge;
        let r = p.length();
        let t = (r / radius).clamp(0.0, 1.0);
        let envelope = smoothstep(1.0, 0.8, t) * smoothstep(0.0, 0.25, t);
        let angle = z.atan2(hinge.x - x);
        let lobes = 0.55 + 0.45 * (angle * (8.0 / PI) * PI * 1.5).cos();
        height * envelope * lobes
    }

    pub fn bead_points(&self) -> Vec<Vec2> {
        let Border::Beads { inset, pitch, .. } = self.border else {
            return Vec::new();
        };
        let (mut out, mut carry) = (Vec::new(), 0.0);
        let inner: Vec<Vec2> = (1..self.outline.len() - 1)
            .map(|i| {
                let d = (self.outline[i + 1] - self.outline[i - 1]).normalize_or(Vec2::X);
                self.outline[i] - d.perp() * inset
            })
            .collect();
        for w in inner.windows(2) {
            let (a, b) = (w[0], w[1]);
            if a.x < 0.0 || a.y < 0.0 || a.x > 0.82 * self.length {
                continue;
            }
            let (segment, dir) = (a.distance(b), (b - a).normalize_or(Vec2::X));
            let mut walked = carry;
            while walked < segment {
                let p = a + dir * walked;
                if self.edge_distance(p.x, p.y) > 0.7 * inset {
                    out.push(p);
                    out.push(Vec2::new(p.x, -p.y));
                }
                walked += pitch;
            }
            carry = walked - segment;
        }
        out
    }
}

fn cell_hash(i: i32, j: i32, seed: u32) -> (f32, f32) {
    let h = (i as u32).wrapping_mul(0x9E37_79B9) ^ (j as u32).wrapping_mul(0x85EB_CA77) ^ seed.wrapping_mul(0xC2B2_AE3D);
    let h = (h ^ (h >> 15)).wrapping_mul(0x2C1B_3C6D);
    let h = (h ^ (h >> 13)).wrapping_mul(0x2975_0E69);
    ((h & 0xFFFF) as f32 / 65535.0, (h >> 16) as f32 / 65535.0)
}

fn dimple(x: f32, y: f32, seed: u32) -> f32 {
    let (cx, cy) = (x.floor() as i32, y.floor() as i32);
    let mut near = f32::MAX;
    for i in cx - 1..=cx + 1 {
        for j in cy - 1..=cy + 1 {
            let (a, b) = cell_hash(i, j, seed);
            let d = (Vec2::new(i as f32 + 0.2 + 0.6 * a, j as f32 + 0.2 + 0.6 * b) - Vec2::new(x, y)).length();
            near = near.min(d);
        }
    }
    (1.0 - (near * near).min(1.0)).max(0.0)
}

pub fn domes(points: &[Vec2], surface: &dyn Surface, radius: f32, height: f32) -> Shape {
    let mut s = Shape::new();
    let dome = mesh::sphere(1.0, 10);
    for p in points {
        let y = surface.mid(p.x, p.y) + 0.5 * surface.thick(p.x, p.y) + surface.relief(p.x, p.y);
        let t = Affine3A::from_translation(Vec3::new(p.x, y, p.y)) * Affine3A::from_scale(Vec3::new(radius, height, radius));
        s.append_at(&dome, t);
    }
    s
}
