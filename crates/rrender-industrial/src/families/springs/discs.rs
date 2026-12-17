use std::f32::consts::TAU;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::{MM, SpringFinish, coil, coil_hulls, flat_wire};
use crate::finish::{self, Grain};
use crate::mesh::{Corner, revolve_closed, rounded, segments_for};
use crate::metric;
use crate::{Part, hull};

type DiscSizes = &'static [(f32, f32, f32, f32)];

const SERIES: [(&str, DiscSizes); 3] = [
    (
        "A",
        &[
            (8.0, 4.2, 0.4, 0.6),
            (10.0, 5.2, 0.5, 0.75),
            (12.5, 6.2, 0.7, 1.0),
            (14.0, 7.2, 0.8, 1.1),
            (16.0, 8.2, 0.9, 1.25),
            (18.0, 9.2, 1.0, 1.4),
            (20.0, 10.2, 1.1, 1.55),
            (22.5, 11.2, 1.25, 1.75),
            (25.0, 12.2, 1.5, 2.05),
            (28.0, 14.2, 1.5, 2.15),
            (31.5, 16.3, 1.75, 2.45),
            (35.5, 18.3, 2.0, 2.8),
            (40.0, 20.4, 2.25, 3.15),
            (45.0, 22.4, 2.5, 3.5),
            (50.0, 25.4, 3.0, 4.1),
            (56.0, 28.5, 3.0, 4.3),
            (63.0, 31.0, 3.5, 4.9),
            (71.0, 36.0, 4.0, 5.6),
            (80.0, 41.0, 5.0, 6.7),
            (100.0, 51.0, 6.0, 8.2),
            (125.0, 64.0, 8.0, 10.6),
        ],
    ),
    (
        "B",
        &[
            (8.0, 4.2, 0.3, 0.55),
            (10.0, 5.2, 0.4, 0.7),
            (12.5, 6.2, 0.5, 0.85),
            (14.0, 7.2, 0.5, 0.9),
            (16.0, 8.2, 0.6, 1.05),
            (18.0, 9.2, 0.7, 1.2),
            (20.0, 10.2, 0.8, 1.35),
            (22.5, 11.2, 0.8, 1.45),
            (25.0, 12.2, 0.9, 1.6),
            (28.0, 14.2, 1.0, 1.8),
            (31.5, 16.3, 1.25, 2.15),
            (35.5, 18.3, 1.25, 2.25),
            (40.0, 20.4, 1.5, 2.65),
            (45.0, 22.4, 1.75, 3.05),
            (50.0, 25.4, 2.0, 3.4),
            (56.0, 28.5, 2.0, 3.6),
            (63.0, 31.0, 2.5, 4.25),
            (71.0, 36.0, 2.5, 4.5),
            (80.0, 41.0, 3.0, 5.3),
            (100.0, 51.0, 3.5, 6.3),
            (125.0, 64.0, 5.0, 8.5),
        ],
    ),
    (
        "C",
        &[
            (8.0, 4.2, 0.2, 0.45),
            (10.0, 5.2, 0.25, 0.55),
            (12.5, 6.2, 0.35, 0.8),
            (14.0, 7.2, 0.35, 0.8),
            (16.0, 8.2, 0.4, 0.9),
            (18.0, 9.2, 0.45, 1.05),
            (20.0, 10.2, 0.5, 1.15),
            (22.5, 11.2, 0.6, 1.4),
            (25.0, 12.2, 0.7, 1.6),
            (28.0, 14.2, 0.8, 1.8),
            (31.5, 16.3, 0.8, 1.85),
            (35.5, 18.3, 0.9, 2.05),
            (40.0, 20.4, 1.0, 2.3),
            (45.0, 22.4, 1.25, 2.85),
            (50.0, 25.4, 1.25, 2.85),
            (56.0, 28.5, 1.5, 3.45),
            (63.0, 31.0, 1.8, 4.15),
            (71.0, 36.0, 2.0, 4.6),
            (80.0, 41.0, 2.25, 5.2),
            (100.0, 51.0, 2.7, 6.2),
            (125.0, 64.0, 3.5, 8.0),
        ],
    ),
];

pub(super) fn disc_spring(rng: &mut Rng) -> Part {
    DiscSpring::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DiscFinish {
    Phosphated,
    BlackOxide,
    Bright,
    Stainless,
    ZincFlake,
}

impl DiscFinish {
    fn sample(rng: &mut Rng) -> Self {
        match rng.below(10) {
            0..=4 => Self::Phosphated,
            5..=6 => Self::BlackOxide,
            7 => Self::Bright,
            8 => Self::Stainless,
            _ => Self::ZincFlake,
        }
    }
}

#[derive(Clone, Debug)]
pub struct DiscSpring {
    pub series: &'static str,
    pub outer: f32,
    pub inner: f32,
    pub thickness: f32,
    pub free_height: f32,
    pub stack: u32,
    pub parallel: bool,
    pub finish: DiscFinish,
}

impl DiscSpring {
    pub fn sample(rng: &mut Rng) -> Self {
        let (series, sizes) = SERIES[rng.below(3)];
        let &(outer, inner, thickness, free_height) = rng.choose(&sizes[2..]);
        let stack = if rng.chance(0.2) { rng.count(&(2..7)) } else { 1 };
        let parallel = stack >= 4 && rng.chance(0.4);
        Self { series, outer, inner, thickness, free_height, stack, parallel, finish: DiscFinish::sample(rng) }
    }

    pub fn with_outer(series: &str, outer: f32, rng: &mut Rng) -> Option<Self> {
        Self::from_row(series, rng, |s| s.0 == outer)
    }

    pub fn for_rod(series: &str, rod: f32, rng: &mut Rng) -> Option<Self> {
        Self::from_row(series, rng, |s| s.1 >= rod + 0.1)
    }

    fn from_row(series: &str, rng: &mut Rng, fits: impl Fn(&(f32, f32, f32, f32)) -> bool) -> Option<Self> {
        let (name, sizes) = SERIES.iter().find(|(n, _)| *n == series)?;
        let &(outer, inner, thickness, free_height) = sizes.iter().find(|s| fits(s))?;
        Some(Self { series: name, outer, inner, thickness, free_height, stack: 1, parallel: false, finish: DiscFinish::sample(rng) })
    }

    fn discs(&self) -> (Vec<(f32, bool)>, f32) {
        let (t, l0) = (self.thickness * MM, self.free_height * MM);
        let mut y = 0.0;
        let mut discs = Vec::with_capacity(self.stack as usize);
        for k in 0..self.stack {
            let group = if self.parallel { k / 2 } else { k };
            discs.push((y, group % 2 == 0));
            y += if self.parallel && k % 2 == 0 && k + 1 < self.stack { t } else { l0 };
        }
        (discs, if self.stack == 1 { l0 } else { y })
    }

    pub fn inner_diameter(&self) -> f32 {
        self.inner * MM
    }

    pub fn outer_diameter(&self) -> f32 {
        self.outer * MM
    }

    pub fn height(&self) -> f32 {
        self.discs().1
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (series, de, di, t, l0) = (self.series, self.outer, self.inner, self.thickness, self.free_height);
        let (stack, parallel) = (self.stack, self.parallel);
        let (finish_name, material) = match self.finish {
            DiscFinish::Phosphated => ("phosphated, oiled", finish::phosphated(rng)),
            DiscFinish::BlackOxide => ("black oxide", finish::black_oxide(rng)),
            DiscFinish::Bright => ("bright", finish::ground_steel(rng, Grain::U)),
            DiscFinish::Stainless => ("stainless 1.4310", finish::stainless(rng, Grain::U)),
            DiscFinish::ZincFlake => ("zinc flake", finish::zinc_flake(rng)),
        };
        let what = match (stack, parallel) {
            (1, _) => String::new(),
            (n, false) => format!(", stack of {n} in series"),
            (n, true) => format!(", stack of {n} in parallel pairs"),
        };
        let mut part = Part::new(
            "disc_spring",
            format!(
                "EN 16983 {series} {}×{}×{}{what}, {finish_name}",
                metric::decimal(de, 2),
                metric::decimal(di, 2),
                metric::decimal(t, 2)
            ),
        );
        let slot = part.material(material);

        let (ro, ri, t, l0) = (0.5 * de * MM, 0.5 * di * MM, t * MM, l0 * MM);
        let h0 = l0 - t;
        let edge = Corner::Fillet(0.12 * t);
        let section = rounded(&[Vec2::new(ri, h0), Vec2::new(ro, 0.0), Vec2::new(ro, t), Vec2::new(ri, l0)], &[edge; 4], true);
        let segments = segments_for(ro) + 32;
        let disc = revolve_closed(&section, segments);
        let flipped =
            disc.clone().transformed(Affine3A::from_translation(Vec3::new(0.0, l0, 0.0)) * Affine3A::from_rotation_x(std::f32::consts::PI));
        let (discs, height) = self.discs();
        for (y, up) in discs {
            let at = Affine3A::from_translation(Vec3::new(0.0, y, 0.0));
            part.add(slot, &(if up { disc.clone() } else { flipped.clone() }).transformed(at));
        }
        part.hulls(if stack == 1 { disc_hulls(ri, ro, t, h0) } else { hull::ring(ri, ro, 0.0, height, 8) });
        let symmetric = stack > 1 && !parallel && stack % 2 == 0;
        part.symmetry(if symmetric {
            Symmetry::revolution_flip(Vec3::Y, Vec3::X).transformed(Affine3A::from_translation(Vec3::new(0.0, 0.5 * height, 0.0)))
        } else {
            Symmetry::revolution(Vec3::Y)
        });
        part
    }
}

fn disc_hulls(ri: f32, ro: f32, t: f32, h0: f32) -> Vec<hull::Hull> {
    let pieces = 8;
    let step = TAU / pieces as f32;
    let grow = 1.0 / (0.25 * step).cos();
    (0..pieces)
        .map(|k| {
            let mut h = Vec::new();
            for a in [step * k as f32, step * (k as f32 + 0.5), step * (k + 1) as f32] {
                let dir = Vec3::new(a.cos(), 0.0, -a.sin());
                h.extend([dir * ri + Vec3::Y * h0, dir * ri + Vec3::Y * (h0 + t), dir * ro * grow, dir * ro * grow + Vec3::Y * t]);
            }
            h
        })
        .collect()
}

pub(super) fn wave_spring(rng: &mut Rng) -> Part {
    WaveSpring::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum TurnEnds {
    Gap(f32),
    Overlap(f32),
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum WaveStyle {
    CrestToCrest { turns: u32, waves: f32, shims: bool },
    SingleTurn { waves: u32, ends: TurnEnds },
}

#[derive(Clone, Debug)]
pub struct WaveSpring {
    pub outer: f32,
    pub width: f32,
    pub thickness: f32,
    pub amplitude: f32,
    pub style: WaveStyle,
    pub finish: SpringFinish,
}

impl WaveSpring {
    pub fn sample(rng: &mut Rng) -> Self {
        let outer = rng.log_range(&(12.0..120.0)).round();
        let width = (outer * rng.range(&(0.07..0.13))).clamp(1.5, 8.0);
        let thickness = (width * rng.range(&(0.07..0.12))).clamp(0.15, 0.8);
        let style = rng.below(10);
        let finish = SpringFinish::sample_stainless(rng, 0.5, SpringFinish::StainlessPh);
        let amplitude = (0.5 * outer - 0.5 * width) * rng.range(&(0.025..0.05)) + 0.5 * thickness;
        let style = if style < 6 {
            let waves = rng.count(&(2..6)) as f32 + 0.5;
            WaveStyle::CrestToCrest { turns: rng.count(&(3..9)), waves, shims: style < 4 }
        } else {
            let waves = rng.count(&(3..6));
            let ends = if style >= 8 { TurnEnds::Overlap(rng.range(&(1.08..1.2))) } else { TurnEnds::Gap(rng.range(&(1.5..4.0))) };
            WaveStyle::SingleTurn { waves, ends }
        };
        Self { outer, width, thickness, amplitude, style, finish }
    }

    fn path(&self) -> Vec<(f32, f32, f32)> {
        let (od, b, t, amplitude) = (self.outer * MM, self.width * MM, self.thickness * MM, self.amplitude * MM);
        let rm = 0.5 * od - 0.5 * b;
        match self.style {
            WaveStyle::CrestToCrest { turns: wavy, waves, shims } => {
                let turns = wavy as f32 + if shims { 2.0 } else { 0.0 };
                let per_turn = (waves * 16.0) as usize;
                let n = (turns * per_turn as f32) as usize;
                let envelope = |turn: f32| if shims { ((turn - 0.75).min(turns - 0.75 - turn) * 2.0).clamp(0.0, 1.0) } else { 1.0 };
                let mut base = 0.5 * t + amplitude * envelope(0.0);
                let mut path = Vec::with_capacity(n + 1);
                for k in 0..=n {
                    let turn = turns * k as f32 / n as f32;
                    if k > 0 {
                        let e = envelope(turn);
                        base += (1.02 * t + 2.0 * amplitude * e) * turns / n as f32;
                    }
                    let theta = TAU * turn;
                    path.push((theta, rm, base + amplitude * envelope(turn) * (waves * theta).cos()));
                }
                path
            }
            WaveStyle::SingleTurn { waves, ends } => {
                let waves = waves as f32;
                let n = (waves * 24.0) as usize;
                let (start, span, rise) = match ends {
                    TurnEnds::Overlap(turns) => (0.0, TAU * turns, 1.03 * t / TAU),
                    TurnEnds::Gap(gap) => {
                        let gap = gap * MM / rm;
                        (0.5 * gap, TAU - gap, 0.0)
                    }
                };
                (0..=n)
                    .map(|k| {
                        let theta = start + span * k as f32 / n as f32;
                        (theta, rm, amplitude + 0.5 * t + amplitude * (waves * theta).cos() + rise * (theta - start))
                    })
                    .collect()
            }
        }
    }

    fn extent(&self, path: &[(f32, f32, f32)]) -> (f32, f32) {
        let t = self.thickness * MM;
        let top = path.iter().map(|p| p.2).fold(0.0, f32::max) + 0.5 * t;
        let bottom = path.iter().map(|p| p.2).fold(f32::MAX, f32::min) - 0.5 * t;
        (bottom, top)
    }

    pub fn outer_diameter(&self) -> f32 {
        self.outer * MM
    }

    pub fn inner_diameter(&self) -> f32 {
        (self.outer - 2.0 * self.width) * MM
    }

    pub fn free_height(&self) -> f32 {
        self.extent(&self.path()).1
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (od, b, t) = (self.outer * MM, self.width * MM, self.thickness * MM);
        let rm = 0.5 * od - 0.5 * b;
        let section = flat_wire(b, t, 0.3 * t);
        let (finish_name, material) = (self.finish.name(), self.finish.material(rng, Grain::U));
        let name = match self.style {
            WaveStyle::CrestToCrest { turns, waves, shims } => {
                let ends = if shims { ", shim ends" } else { "" };
                format!(
                    "Wave spring crest-to-crest {}×{}, {} turns, {} waves{ends}, {finish_name}",
                    metric::mm(od, 1),
                    metric::mm(od - 2.0 * b, 1),
                    turns,
                    waves
                )
            }
            WaveStyle::SingleTurn { waves, ends } => {
                let form = if matches!(ends, TurnEnds::Overlap(_)) { "overlapping ends" } else { "gap" };
                format!(
                    "Wave spring single turn {}×{}, {} waves, {form}, {finish_name}",
                    metric::mm(od, 1),
                    metric::mm(od - 2.0 * b, 1),
                    waves
                )
            }
        };
        let path = self.path();
        let mut part = Part::new("wave_spring", name);
        let slot = part.material(material);
        let (bottom, top) = self.extent(&path);
        part.add(slot, &coil(&section, &path));
        part.hulls(coil_hulls((rm - 0.5 * b, rm + 0.5 * b), bottom, (rm - 0.5 * b, rm + 0.5 * b), top, 8));
        part
    }
}
