mod coils;
mod discs;
mod gas;
mod strip;

pub use coils::{CompressionSpring, DieLoad, DieSpring, ExtensionSpring, Hook, LegEnd, TorsionLeg, TorsionSpring};
pub use discs::{DiscFinish, DiscSpring, TurnEnds, WaveSpring, WaveStyle};
pub use gas::{Fitting, GasSpring, GasTube, PlungerDrive, PlungerFinish, PlungerNose, SpringPlunger};
pub use strip::{ConstantForceSpring, FlatSpring, FlatStyle};

use std::f32::consts::TAU;

use glam::{Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;

use crate::Kind;
use crate::finish::{self, Grain};
use crate::hull::Hull;
use crate::mesh::{Shape, grid};
use crate::metric::MM;

pub const KINDS: &[Kind] = &[
    Kind {
        name: "compression_spring",
        description: "Helical compression spring (EN 13906-1, EN 15800), closed and ground or closed ends, cylindrical or conical",
        generate: coils::compression_spring,
    },
    Kind {
        name: "extension_spring",
        description: "Helical extension spring (EN 13906-2, DIN 2097): loops over center, side loops or extended hooks",
        generate: coils::extension_spring,
    },
    Kind {
        name: "torsion_spring",
        description: "Helical torsion spring (EN 13906-3), single or double, with tangential legs",
        generate: coils::torsion_spring,
    },
    Kind {
        name: "disc_spring",
        description: "Disc spring (EN 16983, formerly DIN 2093), series A, B, C, single or stacked",
        generate: discs::disc_spring,
    },
    Kind { name: "die_spring", description: "Die spring (ISO 10243), rectangular wire, color-coded by load", generate: coils::die_spring },
    Kind {
        name: "wave_spring",
        description: "Wave spring: crest-to-crest (with or without shim ends) or single turn",
        generate: discs::wave_spring,
    },
    Kind {
        name: "gas_spring",
        description: "Gas spring: tube, chromed rod, end fittings (eyes, ball sockets, clevises, studs)",
        generate: gas::gas_spring,
    },
    Kind {
        name: "constant_force_spring",
        description: "Constant force spring: a prestressed coil of stainless strip with a mounting tab",
        generate: strip::constant_force_spring,
    },
    Kind { name: "flat_spring", description: "Flat spring: leaf springs and bent spring clips from strip", generate: strip::flat_spring },
    Kind {
        name: "spring_plunger",
        description: "Spring and ball plungers: threaded body with hex socket or slot, ball or pin",
        generate: gas::spring_plunger,
    },
];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SpringFinish {
    Bright,
    Black,
    Blued,
    Stainless,
    StainlessPh,
    Zinc,
    Phosphated,
}

impl SpringFinish {
    pub fn sample(rng: &mut Rng) -> Self {
        match rng.below(20) {
            0..=5 => Self::Bright,
            6..=8 => Self::Black,
            9..=10 => Self::Blued,
            11..=15 => Self::Stainless,
            16..=17 => Self::Zinc,
            _ => Self::Phosphated,
        }
    }

    pub fn sample_stainless(rng: &mut Rng, p: f32, stainless: Self) -> Self {
        if rng.chance(p) { stainless } else { Self::sample(rng) }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Bright => "bright",
            Self::Black => "black",
            Self::Blued => "blued",
            Self::Stainless => "stainless 1.4310",
            Self::StainlessPh => "stainless 17-7 PH",
            Self::Zinc => "zinc plated",
            Self::Phosphated => "phosphated",
        }
    }

    pub fn material(self, rng: &mut Rng, grain: Grain) -> Material {
        match self {
            Self::Bright => {
                let m = Material::metal(finish::f0::STEEL * rng.range(&(0.88..0.98)), rng.range(&(0.15..0.3)));
                finish::grained(m, grain, 0.6).clearcoat(rng.range(&(0.2..0.6)), 0.1)
            }
            Self::Black => finish::black_oxide(rng),
            Self::Blued => {
                let blue = Vec3::new(0.1, 0.13, 0.22) * rng.range(&(0.8..1.2));
                finish::grained(Material::metal(blue, rng.range(&(0.2..0.35))), grain, 0.5)
            }
            Self::Stainless | Self::StainlessPh => finish::stainless(rng, grain),
            Self::Zinc => finish::zinc_plated(rng),
            Self::Phosphated => finish::phosphated(rng),
        }
    }
}

pub const WIRES: &[f32] =
    &[0.5, 0.6, 0.7, 0.8, 1.0, 1.1, 1.2, 1.4, 1.5, 1.6, 1.8, 2.0, 2.2, 2.5, 2.8, 3.0, 3.2, 3.5, 4.0, 4.5, 5.0, 5.5, 6.0];

pub fn wire(radius: f32) -> Vec<Vec2> {
    let sides = (10.0 + radius * 1000.0 * 4.0).clamp(10.0, 24.0) as u32;
    crate::mesh::circle(radius, sides)
}

pub fn flat_wire(width: f32, height: f32, radius: f32) -> Vec<Vec2> {
    let (w, h) = (0.5 * width - radius, 0.5 * height - radius);
    let mut section = Vec::with_capacity(16);
    for (k, center) in [Vec2::new(w, -h), Vec2::new(w, h), Vec2::new(-w, h), Vec2::new(-w, -h)].into_iter().enumerate() {
        let start = -std::f32::consts::FRAC_PI_2 + std::f32::consts::FRAC_PI_2 * k as f32;
        section.extend(crate::mesh::arc(center, radius, start, start + std::f32::consts::FRAC_PI_2, 3));
    }
    section
}

pub fn on_coil(theta: f32, r: f32, y: f32) -> Vec3 {
    Vec3::new(r * theta.cos(), y, -r * theta.sin())
}

pub fn coil(section: &[Vec2], path: &[(f32, f32, f32)]) -> Shape {
    let n = path.len();
    let rows: Vec<Vec<Vec3>> = (0..n)
        .map(|i| {
            let (a, b) = (path[i.saturating_sub(1)], path[(i + 1).min(n - 1)]);
            let run = (0.5 * (a.1 + b.1) * (b.0 - a.0)).abs().max(1e-9);
            let stretch = (1.0 + ((b.2 - a.2) / run).powi(2)).sqrt();
            let (theta, r, y) = path[i];
            section.iter().map(|s| on_coil(theta, r + s.x, y + s.y * stretch)).collect()
        })
        .collect();
    let mut s = grid(&rows, true);
    s.fan(&rows[0], true);
    s.fan(&rows[n - 1], false);
    if n > 1 && path[1].0 < path[0].0 { s.flipped() } else { s }
}

pub fn hermite(p0: Vec3, t0: Vec3, p1: Vec3, t1: Vec3, n: u32) -> Vec<Vec3> {
    (1..=n)
        .map(|k| {
            let s = k as f32 / n as f32;
            let (s2, s3) = (s * s, s * s * s);
            p0 * (2.0 * s3 - 3.0 * s2 + 1.0) + t0 * (s3 - 2.0 * s2 + s) + p1 * (-2.0 * s3 + 3.0 * s2) + t1 * (s3 - s2)
        })
        .collect()
}

pub fn coil_hulls(r0: (f32, f32), y0: f32, r1: (f32, f32), y1: f32, pieces: u32) -> Vec<Hull> {
    let step = TAU / pieces as f32;
    let grow = 1.0 / (0.25 * step).cos();
    (0..pieces)
        .map(|k| {
            let mut h = Vec::with_capacity(12);
            for a in [step * k as f32, step * (k as f32 + 0.5), step * (k + 1) as f32] {
                h.extend([on_coil(a, r0.0, y0), on_coil(a, r0.1 * grow, y0), on_coil(a, r1.0, y1), on_coil(a, r1.1 * grow, y1)]);
            }
            h
        })
        .collect()
}
