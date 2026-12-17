use std::f32::consts::{PI, TAU};

use glam::{Vec2, Vec3};
use rrender_model::{Material, Rng, Symmetry};

use super::lathe::{self, Body, Decor, Lip, Motif, Paint, Relief, Seams, Tint, Turned, Wall, Wobble};
use crate::metric::MM;
use crate::{Part, mesh};

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum TumblerForm {
    Water,
    Rocks,
    CutCrystal,
    Highball,
    ShakerPint,
    NonicPint,
    Becher,
    CafePanel,
    Faceted,
    Fluted,
    Ringed,
    Hobnail,
    Hammered,
    Blown,
    JamJar,
    Printed,
    ShotStraight,
    ShotTapered,
    ShotPaneled,
    ShotHeavy,
    ShotPrinted,
    ShotMeasured,
    ShotTall,
    ShotSquare,
    Tucked,
    Bodega,
    Weave,
}

impl TumblerForm {
    pub const DRINKING: [Self; 19] = [
        Self::Tucked,
        Self::Bodega,
        Self::Weave,
        Self::Water,
        Self::Rocks,
        Self::CutCrystal,
        Self::Highball,
        Self::ShakerPint,
        Self::NonicPint,
        Self::Becher,
        Self::CafePanel,
        Self::Faceted,
        Self::Fluted,
        Self::Ringed,
        Self::Hobnail,
        Self::Hammered,
        Self::Blown,
        Self::JamJar,
        Self::Printed,
    ];

    pub const SHOTS: [Self; 8] = [
        Self::ShotStraight,
        Self::ShotTapered,
        Self::ShotPaneled,
        Self::ShotHeavy,
        Self::ShotPrinted,
        Self::ShotMeasured,
        Self::ShotTall,
        Self::ShotSquare,
    ];

    pub fn name(self) -> &'static str {
        match self {
            Self::Water => "Water tumbler",
            Self::Rocks => "Rocks glass",
            Self::CutCrystal => "Cut crystal tumbler",
            Self::Highball => "Highball glass",
            Self::ShakerPint => "Shaker pint",
            Self::NonicPint => "Nonic pint",
            Self::Becher => "Beaker tumbler",
            Self::CafePanel => "Paneled cafe tumbler",
            Self::Faceted => "Faceted tumbler",
            Self::Fluted => "Fluted tumbler",
            Self::Ringed => "Ringed tumbler",
            Self::Tucked => "Tucked-heel tumbler",
            Self::Bodega => "Bodega tumbler",
            Self::Weave => "Basket-cut highball",
            Self::Hobnail => "Hobnail tumbler",
            Self::Hammered => "Hammered tumbler",
            Self::Blown => "Hand-blown tumbler",
            Self::JamJar => "Jar tumbler",
            Self::Printed => "Printed tumbler",
            Self::ShotStraight => "Straight shot glass",
            Self::ShotTapered => "Tapered shot glass",
            Self::ShotPaneled => "Paneled shot glass",
            Self::ShotHeavy => "Heavy shooter",
            Self::ShotPrinted => "Printed shot glass",
            Self::ShotMeasured => "Measured shot glass",
            Self::ShotTall => "Tall caballito shot glass",
            Self::ShotSquare => "Square shot glass",
        }
    }

    fn is_shot(self) -> bool {
        Self::SHOTS.contains(&self)
    }

    fn ranges(self) -> Ranges {
        let r = |height, rim, base, wall_rim, wall_low, sham, heel| Ranges { height, rim, base, wall_rim, wall_low, sham, heel };
        match self {
            Self::Water | Self::Printed => r((100.0, 128.0), (70.0, 84.0), (56.0, 70.0), (1.2, 1.9), (1.6, 2.6), (5.0, 11.0), (2.5, 5.0)),
            Self::Rocks => r((78.0, 98.0), (78.0, 94.0), (68.0, 86.0), (1.8, 3.0), (2.4, 4.0), (12.0, 26.0), (3.0, 7.0)),
            Self::CutCrystal => r((82.0, 104.0), (76.0, 92.0), (70.0, 88.0), (2.4, 3.4), (4.0, 6.0), (14.0, 26.0), (1.8, 3.5)),
            Self::Highball => r((138.0, 168.0), (60.0, 74.0), (54.0, 66.0), (1.3, 2.2), (1.8, 3.0), (7.0, 16.0), (2.5, 4.5)),
            Self::ShakerPint => r((146.0, 162.0), (85.0, 92.0), (56.0, 66.0), (2.4, 3.2), (2.6, 3.6), (5.0, 10.0), (3.0, 5.0)),
            Self::NonicPint => r((143.0, 158.0), (80.0, 88.0), (60.0, 68.0), (2.4, 3.2), (2.6, 3.6), (6.0, 11.0), (3.0, 5.0)),
            Self::Becher => r((135.0, 182.0), (60.0, 74.0), (50.0, 62.0), (1.4, 2.2), (2.0, 3.2), (7.0, 13.0), (2.5, 4.5)),
            Self::CafePanel => r((82.0, 108.0), (72.0, 88.0), (54.0, 66.0), (2.0, 3.0), (2.4, 3.6), (7.0, 12.0), (2.0, 4.0)),
            Self::Faceted => r((100.0, 118.0), (68.0, 80.0), (56.0, 66.0), (1.8, 2.6), (2.2, 3.2), (9.0, 15.0), (2.0, 4.0)),
            Self::Fluted => r((95.0, 160.0), (68.0, 86.0), (58.0, 74.0), (1.8, 2.6), (2.6, 3.8), (6.0, 13.0), (2.5, 4.5)),
            Self::Ringed => r((88.0, 142.0), (70.0, 88.0), (60.0, 76.0), (1.6, 2.6), (2.2, 3.4), (6.0, 13.0), (2.5, 5.0)),
            Self::Tucked => r((88.0, 126.0), (66.0, 86.0), (58.0, 78.0), (1.4, 2.2), (2.2, 3.4), (10.0, 20.0), (8.0, 16.0)),
            Self::Bodega => r((60.0, 84.0), (74.0, 94.0), (64.0, 82.0), (1.5, 2.5), (2.0, 3.2), (5.0, 11.0), (3.0, 6.0)),
            Self::Weave => r((132.0, 168.0), (58.0, 72.0), (54.0, 66.0), (2.0, 2.8), (2.6, 3.8), (9.0, 17.0), (2.0, 4.0)),
            Self::Hobnail => r((92.0, 132.0), (72.0, 88.0), (60.0, 74.0), (2.2, 3.2), (3.0, 4.2), (8.0, 14.0), (2.5, 4.5)),
            Self::Hammered => r((92.0, 130.0), (72.0, 88.0), (60.0, 76.0), (2.0, 3.0), (2.6, 3.8), (7.0, 13.0), (3.0, 5.0)),
            Self::Blown => r((84.0, 126.0), (72.0, 92.0), (58.0, 80.0), (2.4, 3.8), (3.0, 5.0), (6.0, 13.0), (5.0, 10.0)),
            Self::JamJar => r((104.0, 132.0), (66.0, 78.0), (66.0, 78.0), (2.2, 3.0), (2.6, 3.6), (6.0, 11.0), (5.0, 9.0)),
            Self::ShotStraight | Self::ShotPrinted | Self::ShotMeasured => {
                r((55.0, 72.0), (42.0, 54.0), (39.0, 50.0), (2.0, 3.2), (2.6, 4.0), (10.0, 20.0), (1.5, 3.0))
            }
            Self::ShotTapered => r((58.0, 80.0), (45.0, 58.0), (31.0, 42.0), (1.8, 2.8), (2.6, 4.0), (10.0, 22.0), (1.5, 3.0)),
            Self::ShotPaneled => r((55.0, 74.0), (44.0, 56.0), (36.0, 48.0), (2.2, 3.2), (5.0, 10.0), (11.0, 21.0), (1.5, 3.0)),
            Self::ShotTall => r((88.0, 112.0), (36.0, 46.0), (29.0, 38.0), (1.8, 2.8), (2.6, 4.0), (14.0, 28.0), (1.5, 3.0)),
            Self::ShotSquare => r((56.0, 76.0), (44.0, 56.0), (42.0, 54.0), (2.6, 3.6), (3.2, 4.6), (12.0, 20.0), (1.5, 3.0)),
            Self::ShotHeavy => r((46.0, 62.0), (46.0, 58.0), (44.0, 56.0), (3.0, 4.6), (3.6, 5.2), (17.0, 30.0), (1.5, 3.5)),
        }
    }
}

struct Ranges {
    height: (f32, f32),
    rim: (f32, f32),
    base: (f32, f32),
    wall_rim: (f32, f32),
    wall_low: (f32, f32),
    sham: (f32, f32),
    heel: (f32, f32),
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum WallShape {
    Straight,
    Flared(f32),
    Nonic { at: f32, bulge: f32, width: f32 },
    Shoulder { at: f32, step: f32 },
    Barrel(f32),
    Belly { at: f32, bulge: f32 },
}

#[derive(Clone, Debug, PartialEq)]
pub enum Label {
    Word { text: String, height: f32, ink: Vec3 },
    FillLines { lines: Vec<(f32, String)>, ink: Vec3, full: bool },
}

#[derive(Clone, Debug)]
pub struct Tumbler {
    pub form: TumblerForm,
    pub height: f32,
    pub rim: f32,
    pub base: f32,
    pub wall_rim: f32,
    pub wall_low: f32,
    pub sham: f32,
    pub heel: f32,
    pub kick: f32,
    pub ring: f32,
    pub fillet: f32,
    pub dome: f32,
    pub shape: WallShape,
    pub lip: Lip,
    pub relief: Relief,
    pub decors: Vec<Decor>,
    pub tint: Tint,
    pub wobble: Option<Wobble>,
    pub seams: Option<Seams>,
    pub label: Option<Label>,
}

fn pick(rng: &mut Rng, range: (f32, f32)) -> f32 {
    rng.range(&(range.0..range.1)) * MM
}

fn enamel(rng: &mut Rng) -> Vec3 {
    *rng.choose(&[
        Vec3::new(0.84, 0.84, 0.8),
        Vec3::new(0.62, 0.05, 0.04),
        Vec3::new(0.04, 0.1, 0.42),
        Vec3::new(0.86, 0.55, 0.08),
        Vec3::new(0.05, 0.3, 0.16),
        Vec3::splat(0.03),
    ])
}

fn motif(rng: &mut Rng) -> Motif {
    match rng.below(6) {
        0 => Motif::Dots(rng.count(&(18..40))),
        1 => Motif::Stripes(rng.count(&(16..48))),
        2 => Motif::Zigzag(rng.count(&(10..26))),
        3 => Motif::Scales(rng.count(&(14..30))),
        4 => Motif::Checks(rng.count(&(24..56)), rng.count(&(2..5))),
        _ => Motif::Leaves(rng.count(&(10..24))),
    }
}

impl Tumbler {
    pub fn sample(rng: &mut Rng) -> Self {
        let form = *rng.choose(&TumblerForm::DRINKING);
        Self::new(form, rng)
    }

    pub fn sample_shot(rng: &mut Rng) -> Self {
        let form = *rng.choose(&TumblerForm::SHOTS);
        Self::new(form, rng)
    }

    pub fn new(form: TumblerForm, rng: &mut Rng) -> Self {
        let ranges = form.ranges();
        let height = pick(rng, ranges.height);
        let rim = pick(rng, ranges.rim);
        let base = pick(rng, ranges.base).min(rim);
        let wall_rim = pick(rng, ranges.wall_rim);
        let wall_low = pick(rng, ranges.wall_low).max(wall_rim);
        let sham = pick(rng, ranges.sham).min(0.5 * height);
        let heel = pick(rng, ranges.heel);
        let mut s = Self {
            form,
            height,
            rim,
            base,
            wall_rim,
            wall_low,
            sham,
            heel,
            kick: rng.range(&(0.3..1.4)) * MM,
            ring: rng.range(&(2.0..5.0)) * MM,
            fillet: (rng.range(&(0.25..0.5)) * sham).min(7.0 * MM),
            dome: rng.range(&(0.0..0.9)) * MM,
            shape: WallShape::Straight,
            lip: if rng.chance(0.75) { Lip::FirePolished } else { Lip::Cut },
            relief: Relief::Plain,
            decors: Vec::new(),
            tint: if form == TumblerForm::CutCrystal { Tint::Crystal } else { Tint::tableware(rng) },
            wobble: None,
            seams: None,
            label: None,
        };
        s.apply_style(rng);
        s
    }

    fn apply_style(&mut self, rng: &mut Rng) {
        let h = self.height;
        match self.form {
            TumblerForm::Tucked => {
                self.shape = WallShape::Belly { at: rng.range(&(0.16..0.34)), bulge: rng.range(&(5.0..12.0)) * MM };
                self.lip = Lip::FirePolished;
            }
            TumblerForm::Bodega => {
                self.lip = Lip::FirePolished;
                if rng.chance(0.3) {
                    self.shape = WallShape::Barrel(rng.range(&(1.0..4.0)) * MM);
                }
            }
            TumblerForm::Weave => {
                let (y0, y1) = (rng.range(&(5.0..12.0)) * MM, h * rng.range(&(0.72..0.9)));
                let count = rng.count(&(6..11));
                let cell = TAU * 0.5 * self.rim / count as f32;
                self.relief = Relief::Weave { count, rows: (((y1 - y0) / cell) as u32).max(3), y0, y1, depth: rng.range(&(0.6..1.2)) * MM };
                self.lip = Lip::Cut;
            }
            TumblerForm::Water => self.water(rng),
            TumblerForm::Rocks => self.lip = *rng.choose(&[Lip::Cut, Lip::FirePolished]),
            TumblerForm::CutCrystal => {
                self.lip = Lip::Cut;
                let top = h * rng.range(&(0.68..0.86));
                self.relief = Relief::Diamonds {
                    count: rng.count(&(11..20)),
                    y0: rng.range(&(5.0..10.0)) * MM,
                    y1: top,
                    depth: rng.range(&(1.2..2.2)) * MM,
                };
            }
            TumblerForm::Highball => {
                self.shape = if rng.chance(0.4) { WallShape::Flared(rng.range(&(1.2..1.7))) } else { WallShape::Straight };
            }
            TumblerForm::ShakerPint => self.lip = Lip::FirePolished,
            TumblerForm::NonicPint => {
                if rng.chance(0.3) {
                    self.height = rng.range(&(110.0..122.0)) * MM;
                    self.rim = rng.range(&(68.0..77.0)) * MM;
                    self.base = rng.range(&(52.0..60.0)) * MM;
                }
                self.shape =
                    WallShape::Nonic { at: rng.range(&(0.78..0.88)), bulge: rng.range(&(2.2..4.5)) * MM, width: rng.range(&(0.05..0.09)) };
                self.lip = Lip::FirePolished;
                self.seams = self.moulded_seams(rng);
            }
            TumblerForm::Becher => {
                self.shape = WallShape::Belly { at: rng.range(&(0.62..0.8)), bulge: rng.range(&(3.0..7.5)) * MM };
                self.lip = Lip::FirePolished;
            }
            TumblerForm::CafePanel => {
                self.relief = Relief::Panels {
                    count: rng.count(&(10..18)),
                    y0: rng.range(&(3.0..8.0)) * MM,
                    y1: h * rng.range(&(0.62..0.82)),
                    arch: rng.range(&(0.0..7.0)) * MM,
                    soft: rng.range(&(0.1..0.5)) * MM,
                };
                self.seams = self.moulded_seams(rng);
                if rng.chance(0.4) {
                    self.shape = WallShape::Flared(rng.range(&(1.1..1.5)));
                }
            }
            TumblerForm::Faceted => {
                self.relief = Relief::Panels {
                    count: rng.count(&(14..22)),
                    y0: rng.range(&(3.0..7.0)) * MM,
                    y1: h * rng.range(&(0.7..0.86)),
                    arch: 0.0,
                    soft: rng.range(&(0.03..0.25)) * MM,
                };
                self.seams = self.moulded_seams(rng);
            }
            TumblerForm::Fluted => {
                let y1 = h * rng.range(&(0.72..0.98));
                let y0 = rng.range(&(3.0..12.0)) * MM;
                self.relief = if rng.chance(0.25) {
                    Relief::Swirl {
                        count: rng.count(&(14..26)),
                        y0,
                        y1,
                        depth: rng.range(&(0.7..1.3)) * MM,
                        turns: rng.range(&(0.12..0.4)),
                    }
                } else {
                    Relief::Flutes { count: rng.count(&(18..38)), y0, y1, depth: rng.range(&(0.8..1.7)) * MM }
                };
            }
            TumblerForm::Ringed => {
                let y0 = rng.range(&(6.0..14.0)) * MM;
                self.relief = Relief::Rings {
                    pitch: rng.range(&(3.5..8.0)) * MM,
                    y0,
                    y1: h * rng.range(&(0.6..0.92)),
                    depth: rng.range(&(0.6..1.4)) * MM,
                };
            }
            TumblerForm::Hobnail => {
                let (y0, y1) = (rng.range(&(5.0..10.0)) * MM, h * rng.range(&(0.72..0.88)));
                let count = rng.count(&(12..20));
                let pitch = TAU * 0.5 * self.base / count as f32;
                self.relief = Relief::Hobnails {
                    count,
                    rows: (((y1 - y0) / (pitch * 0.85)) as u32).max(3),
                    y0,
                    y1,
                    height: rng.range(&(1.3..2.6)) * MM,
                };
                self.seams = self.moulded_seams(rng);
                self.tint = rng.weighted(&[
                    (Tint::Clear, 2.0),
                    (Tint::Amber, 2.0),
                    (Tint::Rose, 2.0),
                    (Tint::Emerald, 1.5),
                    (Tint::Cobalt, 1.5),
                    (Tint::Smoke, 1.0),
                ]);
            }
            TumblerForm::Hammered => {
                let (y0, y1) = (rng.range(&(3.0..8.0)) * MM, h * rng.range(&(0.82..0.98)));
                let depth = rng.range(&(0.5..1.1)) * MM;
                self.relief = Relief::hammered(rng, 0.5 * self.rim, y0, y1, depth);
            }
            TumblerForm::Blown => self.blown(rng),
            TumblerForm::JamJar => self.jam_jar(rng),
            TumblerForm::Printed => self.printed(rng),
            TumblerForm::ShotStraight => self.shot_common(rng),
            TumblerForm::ShotTapered => self.shape = WallShape::Flared(rng.range(&(1.0..1.4))),
            TumblerForm::ShotPaneled => {
                let band = if rng.chance(0.5) { rng.range(&(0.3..0.48)) } else { rng.range(&(0.68..0.9)) };
                self.relief = Relief::Panels {
                    count: *rng.choose(&[6, 8, 10, 12, 14, 16]),
                    y0: rng.range(&(3.0..6.0)) * MM,
                    y1: h * band,
                    arch: rng.range(&(0.0..3.0)) * MM,
                    soft: rng.range(&(0.05..0.3)) * MM,
                };
            }
            TumblerForm::ShotHeavy => self.lip = *rng.choose(&[Lip::Cut, Lip::FirePolished]),
            TumblerForm::ShotPrinted => self.shot_printed(rng),
            TumblerForm::ShotMeasured => self.shot_measured(rng),
            TumblerForm::ShotTall => self.shape = WallShape::Flared(rng.range(&(0.9..1.3))),
            TumblerForm::ShotSquare => self.lip = Lip::FirePolished,
        }
    }

    fn moulded_seams(&self, rng: &mut Rng) -> Option<Seams> {
        rng.chance(0.5).then(|| {
            let a = rng.range(&(0.0..PI));
            Seams { angles: [a, a + PI], height: rng.range(&(0.08..0.22)) * MM, width: rng.range(&(0.4..0.9)) * MM }
        })
    }

    fn water(&mut self, rng: &mut Rng) {
        if rng.chance(0.35) {
            self.shape = WallShape::Barrel(rng.range(&(1.0..3.5)) * MM);
        }
        if rng.chance(0.2) {
            self.decors.push(gilt(self.height, rng));
        } else if rng.chance(0.15) {
            let y0 = self.height * rng.range(&(0.5..0.75));
            self.decors.push(Decor::band(y0, y0 + rng.range(&(8.0..24.0)) * MM, Paint::Frost));
        }
    }

    fn blown(&mut self, rng: &mut Rng) {
        self.lip = Lip::Bead(rng.range(&(0.2..0.8)) * MM);
        self.tint = rng.weighted(&[(Tint::Aqua, 4.0), (Tint::Clear, 1.0), (Tint::Amber, 1.0), (Tint::Cobalt, 1.0), (Tint::Olive, 1.0)]);
        self.shape = WallShape::Barrel(rng.range(&(0.0..5.0)) * MM);
        let strength = rng.range(&(0.7..1.5));
        self.wobble = Some(Wobble::sample(rng, strength, self.height));
        if rng.chance(0.4) {
            let color = *rng.choose(&[Vec3::new(0.05, 0.12, 0.6), Vec3::new(0.05, 0.32, 0.5), Vec3::new(0.6, 0.12, 0.08)]);
            let band = rng.range(&(2.0..5.0)) * MM;
            self.decors.push(Decor::band(self.height - band, self.height + 3.0 * MM, Paint::Enamel(color)));
        }
    }

    fn jam_jar(&mut self, rng: &mut Rng) {
        let at = rng.range(&(0.78..0.88));
        self.shape = WallShape::Shoulder { at, step: -rng.range(&(2.0..4.5)) * MM };
        self.lip = Lip::Bead(rng.range(&(0.3..0.9)) * MM);
        let y0 = (at + 0.05) * self.height;
        self.relief =
            Relief::Rings { pitch: rng.range(&(3.2..5.0)) * MM, y0, y1: self.height - 2.5 * MM, depth: rng.range(&(0.7..1.3)) * MM };
        self.seams = Some(Seams { angles: [0.6, 0.6 + PI], height: rng.range(&(0.12..0.3)) * MM, width: rng.range(&(0.5..1.0)) * MM });
        self.tint = rng.weighted(&[(Tint::Clear, 4.0), (Tint::Aqua, 1.5), (Tint::Smoke, 0.6)]);
    }

    fn printed(&mut self, rng: &mut Rng) {
        self.tint = Tint::Clear;
        let color = enamel(rng);
        let y0 = self.height * rng.range(&(0.25..0.55));
        let band = rng.range(&(14.0..42.0)) * MM;
        let chosen = motif(rng);
        self.decors.push(Decor { y0, y1: y0 + band, paint: Paint::Enamel(color), motif: chosen });
        if rng.chance(0.5) {
            let gap = rng.range(&(1.5..4.0)) * MM;
            let line = rng.range(&(1.0..2.5)) * MM;
            self.decors.push(Decor::band(y0 - gap - line, y0 - gap, Paint::Enamel(color)));
            self.decors.push(Decor::band(y0 + band + gap, y0 + band + gap + line, Paint::Enamel(color)));
        }
        if rng.chance(0.3) {
            self.decors.push(gilt(self.height, rng));
        }
    }

    fn shot_common(&mut self, rng: &mut Rng) {
        if rng.chance(0.3) {
            self.decors.push(gilt(self.height, rng));
        }
    }

    fn shot_printed(&mut self, rng: &mut Rng) {
        let ink = enamel(rng);
        let y0 = self.height * rng.range(&(0.4..0.55));
        let word = rng.choose(&["CHEERS", "SALUD", "PROST", "SKOL", "SLAINTE", "TO YOU", "ONE MORE", "BOTTOMS UP"]);
        self.label = Some(Label::Word { text: (*word).to_string(), height: rng.range(&(5.0..9.0)) * MM, ink });
        let line = rng.range(&(0.9..2.2)) * MM;
        self.decors.push(Decor::band(y0 - rng.range(&(8.0..12.0)) * MM, y0 - 7.0 * MM + line, Paint::Enamel(ink)));
    }

    fn shot_measured(&mut self, rng: &mut Rng) {
        let ink = *rng.choose(&[Vec3::new(0.84, 0.84, 0.8), Vec3::new(0.6, 0.08, 0.05), Vec3::splat(0.03)]);
        let mut lines = vec![(20.0e-6, "2CL".to_string())];
        if rng.chance(0.7) {
            lines.push((40.0e-6, "4CL".to_string()));
        }
        self.label = Some(Label::FillLines { lines, ink, full: rng.chance(0.4) });
    }

    fn radius_at(&self, t: f32) -> f32 {
        let (rb, rr) = (0.5 * self.base, 0.5 * self.rim);
        let lin = |t: f32| rb + (rr - rb) * t;
        match self.shape {
            WallShape::Straight => lin(t),
            WallShape::Flared(p) => rb + (rr - rb) * t.powf(p),
            WallShape::Nonic { at, bulge, width } => lin(t) + bulge * (-((t - at) / width).powi(2)).exp(),
            WallShape::Shoulder { at, step } => lin(t) + step * crate::mesh::ease((t - at) / 0.05),
            WallShape::Barrel(b) => lin(t) + b * (PI * t).sin(),
            WallShape::Belly { at, bulge } => {
                let d = if t < at { t / at } else { (1.0 - t) / (1.0 - at) };
                lin(t) + bulge * (0.5 * PI * d).sin()
            }
        }
    }

    pub fn wall_at(&self, y: f32) -> f32 {
        self.wall_rim + (self.wall_low - self.wall_rim) * crate::mesh::ease(1.0 - y / self.height)
    }

    fn outer(&self) -> Vec<Vec2> {
        let start = (2.4 * self.heel).max(3.0 * MM);
        let (mut points, mut corners) = lathe::base_points(self.radius_at(0.0), self.ring, self.heel, self.kick);
        let n = 48;
        for k in 0..=n {
            let y = start + (self.height - start) * k as f32 / n as f32;
            points.push(Vec2::new(self.radius_at(y / self.height), y));
            corners.push(mesh::Corner::Sharp);
        }
        mesh::rounded(&points, &corners, false)
    }

    fn fine_band(&self) -> Option<(f32, f32)> {
        let decorated = self.decors.iter().filter(|d| d.motif != Motif::Solid).map(|d| (d.y0, d.y1));
        self.relief.band().into_iter().chain(decorated).reduce(|a, b| (a.0.min(b.0), a.1.max(b.1)))
    }

    fn fine_step(&self) -> f32 {
        match self.relief {
            Relief::Plain => 0.8 * MM,
            Relief::Rings { pitch, .. } => (0.1 * pitch).clamp(0.3 * MM, 0.7 * MM),
            Relief::Diamonds { .. } => 0.65 * MM,
            Relief::Hammered { .. } => 1.0 * MM,
            Relief::Weave { .. } => 0.55 * MM,
            Relief::Dimples { .. } | Relief::Hobnails { .. } => 0.55 * MM,
            Relief::Panels { .. } | Relief::Flutes { .. } | Relief::Swirl { .. } => 1.0 * MM,
        }
    }

    pub fn turned(&self) -> Turned {
        let outer = lathe::refine(&self.outer(), self.fine_band(), self.fine_step(), 3.0 * MM);
        let wall = lathe::inner_wall(&outer, self.sham + self.fillet, |y| self.wall_at(y));
        let inner = lathe::cup_floor(wall, self.sham, self.fillet, self.dome);
        Turned { outer, inner, lip: self.lip }
    }

    pub fn capacity(&self) -> f32 {
        self.turned().capacity()
    }

    fn symmetry(&self) -> Symmetry {
        if self.form == TumblerForm::ShotSquare {
            return Symmetry::cyclic(Vec3::Y, 4);
        }
        let patterned = self.decors.iter().any(|d| d.motif != Motif::Solid);
        if self.wobble.is_some() || self.label.is_some() || patterned || self.relief.irregular() {
            return Symmetry::none();
        }
        match self.relief.repeats() {
            Some(n) => Symmetry::cyclic(Vec3::Y, n),
            None => Symmetry::revolution(Vec3::Y),
        }
    }

    fn name(&self, ml: f32) -> String {
        let relief = if self.relief == Relief::Plain { String::new() } else { format!(", {}", self.relief.name()) };
        format!("{} {ml:.0} ml, {}{relief}", self.form.name(), self.tint.name())
    }

    fn add_label(&self, part: &mut Part, turned: &Turned, rng: &mut Rng) {
        let wall = Wall { turned, lift: 0.05 * MM, base: -0.02 * MM };
        let reference = 0.5 * self.rim;
        let mut ink_shape = crate::mesh::Shape::new();
        let ink = match &self.label {
            None => return,
            Some(Label::Word { text, height, ink }) => {
                let y = self.height * 0.56;
                wall.text(&mut ink_shape, text, Vec2::new(0.0, y), *height, (0.13 * *height).max(0.5 * MM), reference);
                *ink
            }
            Some(Label::FillLines { lines, ink, full }) => {
                let span = if *full { PI * reference } else { (rng.range(&(0.25..0.5)) * reference).min(9.0 * MM) };
                for (volume, text) in lines {
                    let y = turned.level(*volume);
                    wall.arc(&mut ink_shape, -span, span, y, 0.5 * MM, reference);
                    wall.text(&mut ink_shape, text, Vec2::new(0.0, y + 3.2 * MM), 3.6 * MM, 0.3 * MM, reference);
                }
                *ink
            }
        };
        lathe::with_ink(part, Material::plastic(ink, rng.range(&(0.25..0.4))), &ink_shape);
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let turned = self.turned();
        let ml = turned.capacity() * 1e6;
        let kind = if self.form.is_shot() { "shot_glass" } else { "tumbler" };
        let mut part = Part::new(kind, self.name(ml));
        let slot = part.material(lathe::glass(rng, self.tint));
        let radius = 0.5 * self.rim.max(self.base);
        let base_segments = mesh::segments_for(radius).max(96);
        let sharp = matches!(self.relief, Relief::Diamonds { .. } | Relief::Panels { .. } | Relief::Weave { .. });
        let reliefs = [self.relief];
        let body = Body {
            turned: &turned,
            reliefs: &reliefs,
            decors: &self.decors,
            tint: self.tint,
            wobble: self.wobble,
            seams: self.seams,
            warp: (self.form == TumblerForm::ShotSquare).then_some(&square_section as &dyn Fn(f32, Vec2) -> Vec2),
            crease: if sharp { 35.0 } else { 75.0 },
            segments: lathe::decor_segments(&self.decors, radius, self.relief.segments(radius, base_segments)),
        };
        body.add_to(&mut part, slot, rng);
        self.add_label(&mut part, &turned, rng);
        part.hulls(turned.hulls(self.sham, 1.2 * self.wall_rim, 3, 8));
        part.symmetry(self.symmetry());
        part
    }
}

fn square_section(theta: f32, p: Vec2) -> Vec2 {
    const POWER: f32 = 8.0;
    let (c, s) = (theta.cos().abs(), theta.sin().abs());
    Vec2::new(p.x * (c.powf(POWER) + s.powf(POWER)).powf(-1.0 / POWER), p.y)
}

fn gilt(height: f32, rng: &mut Rng) -> Decor {
    Decor::band(height - rng.range(&(1.5..4.0)) * MM, height + 3.0 * MM, Paint::Gold)
}

pub fn tumbler(rng: &mut Rng) -> Part {
    Tumbler::sample(rng).build(rng)
}

pub fn shot_glass(rng: &mut Rng) -> Part {
    if rng.chance(0.2) {
        super::wines::WineGlass::new(super::wines::WineForm::Cordial, rng).build_as(rng, "shot_glass")
    } else {
        Tumbler::sample_shot(rng).build(rng)
    }
}
