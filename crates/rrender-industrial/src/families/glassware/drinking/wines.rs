use glam::{Vec2, Vec3};
use rrender_model::{Rng, Symmetry};

use super::lathe::{self, Body, Decor, Lip, Motif, Paint, Relief, Tint, Turned};
use crate::metric::MM;
use crate::{Part, hull, mesh, vessel};

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum WineForm {
    Bordeaux,
    Burgundy,
    White,
    Flute,
    Trumpet,
    Coupe,
    Tulip,
    Goblet,
    Port,
    Martini,
    Roemer,
    Stemless,
    Cordial,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum StemStyle {
    Pulled,
    Knop,
    Baluster,
    Twist,
    Facet,
    Short,
    Prunted,
    None,
}

struct Form {
    stem: (f32, f32),
    bowl_height: (f32, f32),
    bowl: (f32, f32),
    rim: (f32, f32),
    foot: (f32, f32),
    keys: &'static [(f32, f32)],
}

impl WineForm {
    pub const ALL: [Self; 12] = [
        Self::Bordeaux,
        Self::Burgundy,
        Self::White,
        Self::Flute,
        Self::Trumpet,
        Self::Coupe,
        Self::Tulip,
        Self::Goblet,
        Self::Port,
        Self::Martini,
        Self::Roemer,
        Self::Stemless,
    ];

    pub fn name(self) -> &'static str {
        match self {
            Self::Bordeaux => "Bordeaux wine glass",
            Self::Burgundy => "Burgundy balloon",
            Self::White => "White wine glass",
            Self::Flute => "Champagne flute",
            Self::Trumpet => "Trumpet flute",
            Self::Coupe => "Champagne coupe",
            Self::Tulip => "Tulip sherry glass",
            Self::Goblet => "Pressed goblet",
            Self::Port => "Port glass",
            Self::Martini => "Cocktail glass",
            Self::Roemer => "Roemer",
            Self::Stemless => "Stemless wine glass",
            Self::Cordial => "Cordial glass",
        }
    }

    fn data(self) -> Form {
        let f = |stem, bowl_height, bowl, rim, foot, keys| Form { stem, bowl_height, bowl, rim, foot, keys };
        match self {
            Self::Bordeaux => f(
                (70.0, 105.0),
                (100.0, 130.0),
                (90.0, 108.0),
                (62.0, 80.0),
                (72.0, 90.0),
                &[(0.0, 0.1), (0.07, 0.42), (0.2, 0.78), (0.4, 1.0), (0.62, 0.97), (0.85, 0.86), (1.0, 0.76)],
            ),
            Self::Burgundy => f(
                (60.0, 95.0),
                (92.0, 120.0),
                (104.0, 122.0),
                (66.0, 82.0),
                (76.0, 94.0),
                &[(0.0, 0.09), (0.07, 0.48), (0.19, 0.86), (0.38, 1.0), (0.6, 0.96), (0.84, 0.76), (1.0, 0.64)],
            ),
            Self::White => f(
                (60.0, 95.0),
                (98.0, 128.0),
                (70.0, 84.0),
                (54.0, 66.0),
                (66.0, 82.0),
                &[(0.0, 0.12), (0.09, 0.52), (0.26, 0.85), (0.5, 1.0), (0.76, 0.97), (1.0, 0.84)],
            ),
            Self::Flute => f(
                (55.0, 110.0),
                (120.0, 150.0),
                (50.0, 62.0),
                (44.0, 54.0),
                (62.0, 78.0),
                &[(0.0, 0.14), (0.06, 0.48), (0.2, 0.84), (0.46, 1.0), (0.76, 0.97), (1.0, 0.86)],
            ),
            Self::Trumpet => f(
                (60.0, 110.0),
                (110.0, 150.0),
                (58.0, 78.0),
                (58.0, 78.0),
                (62.0, 80.0),
                &[(0.0, 0.1), (0.08, 0.32), (0.3, 0.52), (0.6, 0.74), (1.0, 1.0)],
            ),
            Self::Coupe => f(
                (70.0, 120.0),
                (36.0, 56.0),
                (100.0, 124.0),
                (96.0, 122.0),
                (68.0, 88.0),
                &[(0.0, 0.08), (0.14, 0.6), (0.42, 0.91), (0.74, 1.0), (1.0, 0.98)],
            ),
            Self::Tulip => f(
                (45.0, 80.0),
                (65.0, 90.0),
                (56.0, 70.0),
                (40.0, 52.0),
                (56.0, 72.0),
                &[(0.0, 0.14), (0.16, 0.72), (0.42, 1.0), (0.72, 0.9), (1.0, 0.7)],
            ),
            Self::Goblet => f(
                (12.0, 40.0),
                (70.0, 100.0),
                (76.0, 98.0),
                (66.0, 90.0),
                (66.0, 88.0),
                &[(0.0, 0.16), (0.14, 0.7), (0.42, 0.98), (0.7, 1.0), (1.0, 0.94)],
            ),
            Self::Port => f(
                (35.0, 65.0),
                (58.0, 76.0),
                (56.0, 68.0),
                (40.0, 52.0),
                (52.0, 66.0),
                &[(0.0, 0.16), (0.14, 0.7), (0.4, 1.0), (0.74, 0.9), (1.0, 0.72)],
            ),
            Self::Martini => f(
                (75.0, 120.0),
                (66.0, 96.0),
                (100.0, 124.0),
                (100.0, 124.0),
                (70.0, 90.0),
                &[(0.0, 0.05), (0.08, 0.12), (0.5, 0.56), (1.0, 1.0)],
            ),
            Self::Roemer => f(
                (28.0, 55.0),
                (68.0, 96.0),
                (72.0, 92.0),
                (58.0, 80.0),
                (64.0, 84.0),
                &[(0.0, 0.3), (0.16, 0.76), (0.42, 1.0), (0.74, 0.94), (1.0, 0.78)],
            ),
            Self::Stemless => f(
                (0.0, 0.0),
                (95.0, 130.0),
                (80.0, 102.0),
                (60.0, 82.0),
                (0.0, 0.0),
                &[(0.0, 0.62), (0.22, 0.92), (0.5, 1.0), (0.8, 0.92), (1.0, 0.8)],
            ),
            Self::Cordial => f(
                (18.0, 46.0),
                (30.0, 52.0),
                (30.0, 42.0),
                (26.0, 40.0),
                (36.0, 54.0),
                &[(0.0, 0.16), (0.18, 0.72), (0.5, 1.0), (1.0, 0.86)],
            ),
        }
    }

    fn stem_styles(self) -> &'static [(StemStyle, f32)] {
        match self {
            Self::Goblet => &[(StemStyle::Short, 3.0), (StemStyle::Knop, 2.0), (StemStyle::Facet, 1.0)],
            Self::Roemer => &[(StemStyle::Prunted, 1.0)],
            Self::Stemless => &[(StemStyle::None, 1.0)],
            Self::Cordial => &[(StemStyle::Pulled, 2.0), (StemStyle::Knop, 2.0), (StemStyle::Facet, 1.0)],
            Self::Port | Self::Tulip => &[(StemStyle::Pulled, 3.0), (StemStyle::Knop, 1.0), (StemStyle::Baluster, 1.0)],
            _ => &[
                (StemStyle::Pulled, 6.0),
                (StemStyle::Knop, 1.0),
                (StemStyle::Baluster, 0.6),
                (StemStyle::Twist, 0.8),
                (StemStyle::Facet, 0.8),
            ],
        }
    }
}

#[derive(Clone, Debug)]
pub struct WineGlass {
    pub form: WineForm,
    pub foot: f32,
    pub foot_thickness: f32,
    pub foot_rise: f32,
    pub stem: f32,
    pub stem_radius: f32,
    pub stem_style: StemStyle,
    pub knop_at: f32,
    pub knop: f32,
    pub bowl_height: f32,
    pub bowl: f32,
    pub rim: f32,
    pub wall: f32,
    pub wall_low: f32,
    pub gather: f32,
    pub keys: Vec<(f32, f32)>,
    pub lip: Lip,
    pub tint: Tint,
    pub relief: Vec<Relief>,
    pub decors: Vec<Decor>,
}

impl WineGlass {
    pub fn sample(rng: &mut Rng) -> Self {
        let form = *rng.choose(&WineForm::ALL);
        Self::new(form, rng)
    }

    pub fn new(form: WineForm, rng: &mut Rng) -> Self {
        let f = form.data();
        let pick = |rng: &mut Rng, r: (f32, f32)| if r.1 > r.0 { rng.range(&(r.0..r.1)) * MM } else { r.0 * MM };
        let stem_style = rng.weighted(form.stem_styles());
        let bowl = pick(rng, f.bowl);
        let rim = pick(rng, f.rim).min(bowl);
        let keys = jitter_keys(f.keys, rim / bowl, rng);
        let heavy = matches!(form, WineForm::Goblet | WineForm::Roemer);
        let mut glass = Self {
            form,
            foot: pick(rng, f.foot),
            foot_thickness: if heavy { rng.range(&(3.0..6.5)) } else { rng.range(&(1.8..3.8)) } * MM,
            foot_rise: rng.range(&(2.5..10.0)) * MM,
            stem: pick(rng, f.stem),
            stem_radius: match stem_style {
                StemStyle::Short => rng.range(&(5.0..9.0)),
                StemStyle::Prunted => rng.range(&(13.0..20.0)),
                StemStyle::Baluster | StemStyle::Facet => rng.range(&(3.6..5.5)),
                _ => rng.range(&(2.6..4.4)),
            } * MM,
            stem_style,
            knop_at: rng.range(&(0.25..0.75)),
            knop: rng.range(&(2.5..7.0)) * MM,
            bowl_height: pick(rng, f.bowl_height),
            bowl,
            rim,
            wall: if heavy { rng.range(&(1.4..2.6)) } else { rng.range(&(0.8..1.5)) } * MM,
            wall_low: rng.range(&(1.8..3.4)) * MM,
            gather: if form == WineForm::Stemless { rng.range(&(7.0..17.0)) } else { rng.range(&(4.0..11.0)) } * MM,
            keys,
            lip: if rng.chance(0.55) { Lip::Cut } else { Lip::FirePolished },
            tint: Tint::Clear,
            relief: Vec::new(),
            decors: Vec::new(),
        };
        glass.apply_tint(rng);
        glass.apply_decoration(rng);
        glass.apply_stem_relief(rng);
        glass
    }

    fn apply_tint(&mut self, rng: &mut Rng) {
        self.tint = match self.form {
            WineForm::Roemer => rng.weighted(&[(Tint::Olive, 4.0), (Tint::Emerald, 2.0), (Tint::Amber, 1.0)]),
            WineForm::Goblet => rng.weighted(&[
                (Tint::Clear, 3.0),
                (Tint::Cobalt, 1.5),
                (Tint::Rose, 1.5),
                (Tint::Amber, 1.5),
                (Tint::Emerald, 1.5),
                (Tint::Smoke, 1.0),
            ]),
            _ => rng.weighted(&[(Tint::Clear, 7.0), (Tint::Crystal, 3.0), (Tint::Smoke, 0.4), (Tint::Rose, 0.4), (Tint::Cobalt, 0.3)]),
        };
        if self.form == WineForm::Goblet {
            self.lip = Lip::Bead(rng.range(&(0.15..0.5)) * MM);
        }
    }

    fn apply_decoration(&mut self, rng: &mut Rng) {
        let (y0, h) = (self.bowl_start(), self.bowl_height);
        let top = y0 + h;
        if self.form == WineForm::Roemer {
            return;
        }
        match rng.below(10) {
            0 | 1 => self.decors.push(Decor::band(top - rng.range(&(1.2..3.5)) * MM, top + 3.0 * MM, Paint::Gold)),
            2 | 3 => {
                let a = y0 + h * rng.range(&(0.45..0.72));
                let motif = match rng.below(4) {
                    0 => Motif::Leaves(rng.count(&(14..30))),
                    1 => Motif::Scales(rng.count(&(18..36))),
                    2 => Motif::Zigzag(rng.count(&(14..30))),
                    _ => Motif::Solid,
                };
                self.decors.push(Decor { y0: a, y1: a + rng.range(&(6.0..18.0)) * MM, paint: Paint::Frost, motif });
            }
            4 => self.relief.push(Relief::Swirl {
                count: rng.count(&(14..28)),
                y0: y0 + 6.0 * MM,
                y1: y0 + 0.82 * h,
                depth: rng.range(&(0.2..0.5)) * MM,
                turns: rng.range(&(0.0..0.35)),
            }),
            5 => self.relief.push(Relief::Diamonds {
                count: rng.count(&(14..26)),
                y0: y0 + 0.12 * h,
                y1: y0 + rng.range(&(0.5..0.75)) * h,
                depth: rng.range(&(0.4..0.8)) * MM,
            }),
            _ => {}
        }
    }

    fn apply_stem_relief(&mut self, rng: &mut Rng) {
        let (a, b) = (self.foot_thickness + self.foot_rise, self.bowl_start());
        match self.stem_style {
            StemStyle::Twist => self.relief.push(Relief::Swirl {
                count: rng.count(&(4..9)),
                y0: a + 4.0 * MM,
                y1: b - 4.0 * MM,
                depth: rng.range(&(0.7..1.3)) * MM,
                turns: rng.range(&(1.0..3.0)),
            }),
            StemStyle::Facet => self.relief.push(Relief::Panels {
                count: *rng.choose(&[6, 8, 10]),
                y0: a + 3.0 * MM,
                y1: b - 3.0 * MM,
                arch: 0.0,
                soft: rng.range(&(0.05..0.25)) * MM,
            }),
            StemStyle::Prunted => {
                self.relief.push(Relief::Hobnails {
                    count: rng.count(&(6..11)),
                    rows: rng.count(&(2..4)),
                    y0: a + 3.0 * MM,
                    y1: b - 2.0 * MM,
                    height: rng.range(&(2.0..4.0)) * MM,
                });
                self.relief.push(Relief::Rings {
                    pitch: rng.range(&(2.6..4.2)) * MM,
                    y0: 0.2 * MM,
                    y1: self.foot_thickness + self.foot_rise,
                    depth: rng.range(&(0.4..0.9)) * MM,
                });
            }
            _ => {}
        }
    }

    pub fn bowl_start(&self) -> f32 {
        if self.form == WineForm::Stemless { 0.0 } else { self.foot_thickness + self.foot_rise + self.stem }
    }

    pub fn bowl_bottom(&self) -> f32 {
        self.bowl_start() + self.gather
    }

    fn bowl_key(&self, t: f32, frac: f32) -> Vec2 {
        Vec2::new(0.5 * self.bowl * frac, self.bowl_start() + self.bowl_height * t)
    }

    fn stem_radius_at(&self, t: f32) -> f32 {
        let rs = self.stem_radius;
        let flare = (1.0 - 2.0 * t).powi(4);
        match self.stem_style {
            StemStyle::Pulled | StemStyle::Twist | StemStyle::Facet => rs * (1.0 + 0.32 * flare),
            StemStyle::Knop => rs * (1.0 + 0.3 * flare) + self.knop * (-((t - self.knop_at) / 0.08).powi(2)).exp(),
            StemStyle::Baluster => rs * (1.5 - 0.65 * t) + 0.4 * self.knop * (-((t - 0.78) / 0.07).powi(2)).exp(),
            StemStyle::Short | StemStyle::Prunted => rs * (1.0 + 0.2 * flare),
            StemStyle::None => 0.0,
        }
    }

    fn foot_points(&self) -> Vec<Vec2> {
        let (rf, tf, rise, base) = (0.5 * self.foot, self.foot_thickness, self.foot_rise, self.stem_radius_at(0.0));
        let kick = (0.35 * tf).min(1.2 * MM);
        mesh::rounded(
            &[
                Vec2::new(0.0, kick),
                Vec2::new(0.6 * rf, 0.75 * kick),
                Vec2::new(rf - 2.5 * MM, 0.0),
                Vec2::new(rf, 0.35 * tf),
                Vec2::new(rf - 1.2 * MM, tf),
                Vec2::new(rf * 0.42, tf + 0.32 * rise),
                Vec2::new(base * 1.25, tf + 0.92 * rise),
                Vec2::new(base, tf + rise),
            ],
            &[
                mesh::Corner::Sharp,
                mesh::Corner::Fillet(4.0 * MM),
                mesh::Corner::Fillet(1.0 * MM),
                mesh::Corner::Fillet(0.7 * MM),
                mesh::Corner::Fillet(0.8 * MM),
                mesh::Corner::Fillet(0.3 * rf),
                mesh::Corner::Fillet(0.5 * base),
                mesh::Corner::Sharp,
            ],
            false,
        )
    }

    fn outer(&self) -> Vec<Vec2> {
        if self.form == WineForm::Stemless {
            return self.stemless_outer();
        }
        let foot = self.foot_points();
        let (ya, yb) = (self.foot_thickness + self.foot_rise, self.bowl_start());
        let mut keys: Vec<Vec2> = (0..=24)
            .map(|k| {
                let t = k as f32 / 24.0;
                Vec2::new(self.stem_radius_at(t), ya + (yb - ya) * t)
            })
            .collect();
        keys.extend(self.keys.iter().map(|&(t, frac)| self.bowl_key(t, frac)));
        let mut out = foot;
        out.pop();
        out.extend(lathe::spline(&keys, 6));
        out
    }

    fn stemless_outer(&self) -> Vec<Vec2> {
        let r0 = 0.5 * self.bowl * self.keys[0].1;
        let (points, corners) = lathe::base_points(r0, 3.0 * MM, 4.0 * MM, 1.0 * MM);
        let mut out = mesh::rounded(&points, &corners, false);
        out.pop();
        let keys: Vec<Vec2> = self.keys.iter().map(|&(t, frac)| self.bowl_key(t, frac)).collect();
        out.extend(lathe::spline(&keys, 8));
        out
    }

    fn inner(&self, outer: &[Vec2]) -> Vec<Vec2> {
        let floor = self.bowl_bottom();
        let (y0, h) = (self.bowl_start(), self.bowl_height);
        let wall = |y: f32| self.wall + (self.wall_low - self.wall) * crate::mesh::ease(1.0 - (y - y0) / h);
        let n = outer.len();
        let offset: Vec<Vec2> = (0..n)
            .rev()
            .filter_map(|i| {
                let p = outer[i];
                if p.y < floor + 0.5 * MM {
                    return None;
                }
                let d = (outer[(i + 1).min(n - 1)] - outer[i.saturating_sub(1)]).normalize_or(Vec2::Y);
                Some(p + d.perp() * wall(p.y))
            })
            .filter(|p| p.x > 0.4 * MM)
            .collect();
        let radius = offset.last().map_or(1.0 * MM, |p| p.x);
        lathe::cup_floor(offset, floor, 0.7 * radius, 0.0)
    }

    pub fn turned(&self) -> Turned {
        let outer = lathe::refine(&self.outer(), self.fine_band(), self.fine_step(), 2.0 * MM);
        let inner = self.inner(&outer);
        Turned { outer, inner, lip: self.lip }
    }

    fn fine_band(&self) -> Option<(f32, f32)> {
        let decor = self.decors.iter().filter(|d| d.motif != Motif::Solid).map(|d| (d.y0, d.y1));
        self.relief.iter().filter_map(|r| r.band()).chain(decor).reduce(|a, b| (a.0.min(b.0), a.1.max(b.1)))
    }

    fn fine_step(&self) -> f32 {
        let of = |r: &Relief| match r {
            Relief::Diamonds { .. } => 0.7,
            Relief::Hobnails { .. } => 0.6,
            Relief::Swirl { .. } | Relief::Flutes { .. } => 1.2,
            _ => 1.0,
        };
        let motif = self.decors.iter().any(|d| d.motif != Motif::Solid);
        self.relief.iter().map(of).fold(if motif { 1.0f32 } else { 1.2 }, f32::min) * MM
    }

    pub fn capacity(&self) -> f32 {
        self.turned().capacity()
    }

    fn symmetry(&self) -> Symmetry {
        if self.decors.iter().any(|d| d.motif != Motif::Solid) {
            return Symmetry::none();
        }
        let repeats = self.relief.iter().filter_map(|r| r.repeats()).reduce(mesh::gcd);
        match repeats {
            Some(1) => Symmetry::none(),
            Some(n) => Symmetry::cyclic(Vec3::Y, n),
            None => Symmetry::revolution(Vec3::Y),
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        self.build_as(rng, "wine_glass")
    }

    pub fn build_as(&self, rng: &mut Rng, kind: &'static str) -> Part {
        let turned = self.turned();
        let ml = turned.capacity() * 1e6;
        let extra = self.relief.first().map_or(String::new(), |r| format!(", {}", r.name()));
        let mut part = Part::new(kind, format!("{} {ml:.0} ml, {}{extra}", self.form.name(), self.tint.name()));
        let slot = part.material(lathe::glass(rng, self.tint));
        let radius = 0.5 * self.bowl.max(self.foot);
        let base = mesh::segments_for(radius).max(96);
        let segments =
            lathe::decor_segments(&self.decors, radius, self.relief.iter().map(|r| r.segments(radius, base)).max().unwrap_or(base));
        let sharp = self.relief.iter().any(|r| matches!(r, Relief::Diamonds { .. } | Relief::Panels { .. }));
        let body = Body {
            turned: &turned,
            reliefs: &self.relief,
            decors: &self.decors,
            tint: self.tint,
            wobble: None,
            seams: None,
            warp: None,
            crease: if sharp { 35.0 } else { 75.0 },
            segments,
        };
        body.add_to(&mut part, slot, rng);
        self.add_hulls(&mut part, &turned);
        part.symmetry(self.symmetry());
        part
    }

    fn add_hulls(&self, part: &mut Part, turned: &Turned) {
        let outer = &turned.outer;
        let top = turned.rim() + self.wall;
        if self.form == WineForm::Stemless {
            part.hulls(turned.hulls(self.bowl_bottom(), 1.5 * self.wall_low, 4, 8));
            return;
        }
        let (rf, foot_top, y0) = (0.5 * self.foot, self.foot_thickness + self.foot_rise, self.bowl_start());
        part.hull(hull::cylinder(rf, 0.0, self.foot_thickness));
        let stem_max = (0..=12).map(|k| self.stem_radius_at(k as f32 / 12.0)).fold(self.stem_radius, f32::max);
        part.hull(hull::frustum(stem_max.max(rf * 0.3), self.foot_thickness, stem_max, foot_top + 2.0 * MM));
        part.hull(hull::cylinder(stem_max, foot_top, y0 + 0.5 * self.gather));
        let start = y0 + 0.5 * self.gather;
        let bands = 5;
        for k in 0..bands {
            let a = start + (top - start) * k as f32 / bands as f32;
            let b = start + (top - start) * (k + 1) as f32 / bands as f32;
            let at = |y: f32| vessel::radius_at(outer, y.min(turned.rim()));
            part.hulls(vessel::ring_band(at(a), at(b), 1.4 * self.wall_low, a, b, 8));
        }
    }
}

fn jitter_keys(table: &[(f32, f32)], rim_frac: f32, rng: &mut Rng) -> Vec<(f32, f32)> {
    let n = table.len();
    table
        .iter()
        .enumerate()
        .map(|(i, &(t, frac))| {
            if i == n - 1 {
                (1.0, rim_frac)
            } else if i == 0 {
                (0.0, frac * rng.range(&(0.9..1.15)))
            } else {
                let spread = 0.012 * (1.0 + frac);
                (t * rng.range(&(0.97..1.03)), (frac + rng.range(&(-spread..spread))).min(1.0))
            }
        })
        .collect()
}

pub fn wine_glass(rng: &mut Rng) -> Part {
    WineGlass::sample(rng).build(rng)
}
