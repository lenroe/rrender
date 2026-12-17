mod gaskets;
mod hydraulic;
mod rings;
mod shaft;

pub use gaskets::{Bellows, BellowsMaterial, Cuff, FlatGasket, GasketSheet, GasketStyle, Grommet, GrommetMaterial, GrommetStyle};
pub use hydraulic::{Groove, PistonSeal, PistonStyle, RodSeal, RodStyle, UCupMaterial, WiperSeal, WiperStyle};
pub use rings::{BackupMaterial, BackupRing, BackupStyle, BondedSeal, ORing, SealingMaterial, SealingRing, WearMaterial, WearRing};
pub use shaft::{LabyrinthMaterial, LabyrinthSeal, RadialShaftSeal, VRing};

use std::f32::consts::TAU;

use glam::{Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;

use crate::Kind;
use crate::finish;
use crate::hull::Hull;
use crate::mesh::{Shape, convex_hull, grid};
use crate::metric::MM;

pub const KINDS: &[Kind] = &[
    Kind { name: "o_ring", description: "O-ring (ISO 3601-1) or X-ring in NBR, FKM, EPDM or silicone", generate: rings::o_ring },
    Kind {
        name: "backup_ring",
        description: "Back-up ring for O-rings: solid, scarf-cut, spiral or contoured, PTFE or PA",
        generate: rings::backup_ring,
    },
    Kind {
        name: "radial_shaft_seal",
        description: "Radial shaft seal (DIN 3760 / ISO 6194) types A, AS, B, BS with garter spring",
        generate: shaft::radial_shaft_seal,
    },
    Kind { name: "v_ring", description: "V-ring axial shaft seal, types VA and VS", generate: shaft::v_ring },
    Kind {
        name: "rod_seal",
        description: "Hydraulic rod seal: U-cup or PTFE step seal with O-ring energizer",
        generate: hydraulic::rod_seal,
    },
    Kind {
        name: "piston_seal",
        description: "Hydraulic piston seal: U-cup, compact seal with guide rings, PTFE seal with O-ring",
        generate: hydraulic::piston_seal,
    },
    Kind {
        name: "wiper_seal",
        description: "Hydraulic rod wiper: snap-in single or double lip, metal-cased",
        generate: hydraulic::wiper_seal,
    },
    Kind { name: "wear_ring", description: "Guide ring / wear band, split: fabric resin, filled PTFE or POM", generate: rings::wear_ring },
    Kind {
        name: "flat_gasket",
        description: "Flat gasket: EN 1514-1 flange (IBC or full face), cover and oval flange gaskets",
        generate: gaskets::flat_gasket,
    },
    Kind {
        name: "sealing_ring",
        description: "Sealing ring DIN 7603: form A (copper, aluminium, fibre) or form C (filled copper)",
        generate: rings::sealing_ring,
    },
    Kind {
        name: "bonded_seal",
        description: "Bonded sealing washer: a steel ring with a bonded rubber lip, plain or self-centering",
        generate: rings::bonded_seal,
    },
    Kind { name: "grommet", description: "Rubber grommet: open, membrane or with a cable sleeve", generate: gaskets::grommet },
    Kind {
        name: "bellows",
        description: "Protective bellows / boot: cylindrical or conical, convoluted, with cuffs",
        generate: gaskets::bellows,
    },
    Kind {
        name: "labyrinth_seal",
        description: "Labyrinth seal ring, machined: radial fins in the bore or axial on a face",
        generate: shaft::labyrinth_seal,
    },
];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Elastomer {
    Nbr,
    FkmBrown,
    FkmGreen,
    FkmBlack,
    Epdm,
    VmqRed,
    VmqWhite,
    Hnbr,
}

impl Elastomer {
    pub fn sample(rng: &mut Rng) -> Self {
        match rng.below(20) {
            0..=9 => Self::Nbr,
            10..=11 => Self::FkmBrown,
            12 => Self::FkmGreen,
            13 => Self::FkmBlack,
            14..=15 => Self::Epdm,
            16..=17 => Self::VmqRed,
            18 => Self::VmqWhite,
            _ => Self::Hnbr,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Nbr => "NBR 70, black",
            Self::FkmBrown => "FKM 75, brown",
            Self::FkmGreen => "FKM 75, green",
            Self::FkmBlack => "FKM 75, black",
            Self::Epdm => "EPDM 70, black",
            Self::VmqRed => "VMQ 70, red",
            Self::VmqWhite => "VMQ 60, white",
            Self::Hnbr => "HNBR 75, black",
        }
    }

    pub fn material(self, rng: &mut Rng) -> Material {
        let color = match self {
            Self::FkmBrown => Vec3::new(0.13, 0.055, 0.025),
            Self::FkmGreen => Vec3::new(0.035, 0.1, 0.045),
            Self::VmqRed => Vec3::new(0.5, 0.05, 0.035),
            Self::VmqWhite => Vec3::new(0.78, 0.76, 0.72),
            _ => Vec3::splat(rng.range(&(0.017..0.03))),
        };
        finish::rubber(rng, color).roughness(rng.range(&(0.38..0.62)))
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Ptfe {
    Virgin,
    Bronze,
    Carbon,
    Glass,
}

impl Ptfe {
    pub fn sample(rng: &mut Rng, filled: bool) -> Self {
        if !filled {
            return Self::Virgin;
        }
        match rng.below(4) {
            0 | 1 => Self::Bronze,
            2 => Self::Carbon,
            _ => Self::Glass,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Virgin => "PTFE",
            Self::Bronze => "PTFE bronze",
            Self::Carbon => "PTFE carbon",
            Self::Glass => "PTFE glass",
        }
    }

    pub fn material(self, rng: &mut Rng) -> Material {
        let color = match self {
            Self::Virgin => Vec3::new(0.84, 0.84, 0.82),
            Self::Bronze => Vec3::new(0.32, 0.2, 0.1),
            Self::Carbon => Vec3::splat(0.025),
            Self::Glass => Vec3::new(0.62, 0.62, 0.58),
        };
        Material::plastic(color * rng.range(&(0.95..1.03)), rng.range(&(0.4..0.6)))
    }
}

pub fn revolved_hulls(section: &[Vec2], pieces: u32) -> Vec<Hull> {
    let outline = coarse(&convex_hull(section), 15f32.to_radians());
    let r_min = outline.iter().map(|p| p.x).fold(f32::MAX, f32::min);
    let step = TAU / pieces.max(3) as f32;
    let grow = 1.0 / (0.25 * step).cos();
    (0..pieces.max(3))
        .map(|k| {
            let a0 = step * k as f32;
            let mut h = Vec::with_capacity(outline.len() * 3);
            for p in &outline {
                let r = if p.x > r_min + 1e-6 { p.x * grow } else { p.x };
                for a in [a0, a0 + 0.5 * step, a0 + step] {
                    h.push(Vec3::new(r * a.cos(), p.y, -r * a.sin()));
                }
            }
            h
        })
        .collect()
}

fn coarse(outline: &[Vec2], angle: f32) -> Vec<Vec2> {
    if outline.len() <= 8 {
        return outline.to_vec();
    }
    let mut out = thin_out(&[outline, &outline[..1]].concat(), angle);
    out.pop();
    out
}

pub fn split_ring(section: &[Vec2], gap: f32, slope: f32, y_mid: f32, segments: u32) -> Shape {
    let n = segments.max(8);
    let span = TAU - gap;
    let rows: Vec<Vec<Vec3>> = (0..=n)
        .map(|i| {
            let theta = 0.5 * gap + span * i as f32 / n as f32;
            section
                .iter()
                .map(|p| {
                    let a = theta + slope * (p.y - y_mid) / p.x;
                    Vec3::new(p.x * a.cos(), p.y, -p.x * a.sin())
                })
                .collect()
        })
        .collect();
    let mut s = grid(&rows, true);
    s.fan(&rows[0], true);
    s.fan(&rows[n as usize], false);
    s
}

pub fn thin_out(line: &[Vec2], angle: f32) -> Vec<Vec2> {
    let n = line.len();
    if n < 3 {
        return line.to_vec();
    }
    let mut out = vec![line[0]];
    for i in 1..n - 1 {
        let last = *out.last().unwrap_or(&line[0]);
        let (a, b) = ((line[i] - last).normalize_or_zero(), (line[i + 1] - line[i]).normalize_or_zero());
        if a.dot(b).clamp(-1.0, 1.0).acos() >= angle {
            out.push(line[i]);
        }
    }
    out.push(line[n - 1]);
    out
}

fn snap(value: f32, step: f32) -> f32 {
    (value / step).round() * step
}
