use std::f32::consts::FRAC_PI_2;

use glam::{Affine3A, Mat3, Vec2, Vec3};
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::build::{Frame, Sheet};
use super::spec::{BoltHole, Cut, Finish, maps_onto};
use super::{clearance, sheet_finish};
use crate::Part;
use crate::mesh::{Corner, Shape, prism, rect, rounded};
use crate::metric::MM;

fn flange(len: f32, width: f32, bent_start: bool, bent_end: bool, corner: f32) -> Vec<Vec2> {
    let c = |bent: bool| if bent || corner <= 0.0 { Corner::Sharp } else { Corner::Fillet(corner) };
    let pts = rect(Vec2::ZERO, Vec2::new(len, width));
    rounded(&pts, &[c(bent_start), c(bent_end), c(bent_end), c(bent_start)], true)
}

fn hole_pattern(rng: &mut Rng, from: f32, to: f32, width: f32, bolt: f32) -> Vec<Cut> {
    let d = clearance(bolt) * MM;
    let r = 0.5 * d;
    let (from, to) = (from + r, to - r);
    if to < from {
        return Vec::new();
    }
    let mid = 0.5 * (from + to);
    let wc = 0.5 * width;
    let pair = width > 7.0 * r && rng.chance(0.6);
    let spread = 0.5 * width * rng.range(&(0.4..0.6));
    let across: Vec<f32> = if pair { vec![wc - spread, wc + spread] } else { vec![wc] };
    let slot = |a: Vec2, b: Vec2| Cut::Slot { a, b, width: d };
    match rng.below(5) {
        0 if to - from > 3.0 * r => {
            let len = (to - from).min(rng.range(&(2.0..6.0)) * r);
            across.iter().map(|&w| slot(Vec2::new(mid - 0.5 * len, w), Vec2::new(mid + 0.5 * len, w))).collect()
        }
        1 if !pair && width > 6.0 * r => {
            let len = rng.range(&(0.3..0.55)) * width;
            vec![slot(Vec2::new(mid, wc - 0.5 * len), Vec2::new(mid, wc + 0.5 * len))]
        }
        2 if to - from > 5.0 * r => {
            let off = 0.5 * (to - from) * rng.range(&(0.6..1.0));
            across.iter().flat_map(|&w| [Cut::hole(Vec2::new(mid - off, w), d), Cut::hole(Vec2::new(mid + off, w), d)]).collect()
        }
        _ => across.iter().map(|&w| Cut::hole(Vec2::new(mid, w), d)).collect(),
    }
}

fn gusset(sheet: &Sheet, frame: &Frame, at: f32, g: f32, w0: f32, w1: f32, relief: f32) -> Shape {
    let (t, r) = (sheet.thickness, sheet.radius);
    let sink = 0.3 * t;
    let center = Vec2::new(at, r + t);
    let mut outline = vec![Vec2::new(at - g, t - sink)];
    outline.extend(crate::mesh::arc(center, r + sink, -FRAC_PI_2, 0.0, 8));
    outline.push(Vec2::new(at + r + sink, r + t + g));
    let place = Affine3A::from_mat3_translation(Mat3::from_cols(frame.u, frame.n, frame.w), frame.origin + frame.w * w0);
    prism(&outline, &[], 0.0, w1 - w0, relief).transformed(place)
}

fn pressed_rib(sheet: &Sheet, frame: &Frame, at: f32, g: f32, w: f32, r: f32) -> Shape {
    let (t, radius) = (sheet.thickness, sheet.radius);
    let mut s = gusset(sheet, frame, at, g, w - 0.55 * r, w + 0.55 * r, 0.0);
    let a = frame.at(Vec2::new(at - g, w), t);
    let b = frame.origin + frame.u * (at + radius) + frame.n * (radius + t + g) + frame.w * w;
    let up = (frame.u * -1.0 + frame.n).normalize();
    let steps = 24;
    let rows: Vec<Vec<Vec3>> = (0..=steps)
        .map(|k| {
            let f = k as f32 / steps as f32;
            let rr = r * (std::f32::consts::PI * f).sin().max(0.0).sqrt();
            let c = a.lerp(b, f);
            (0..16)
                .map(|j| {
                    let angle = std::f32::consts::TAU * j as f32 / 16.0;
                    c + (frame.w * angle.cos() + up * angle.sin()) * rr
                })
                .collect()
        })
        .collect();
    let mut bead = crate::mesh::grid(&rows, true);
    if bead.signed_volume() < 0.0 {
        bead = bead.flipped();
    }
    s.append(&bead);
    s
}

#[derive(Clone, Debug, PartialEq)]
pub enum BracketStyle {
    Angle { angle: f32 },
    Gusseted { welded: bool, ribs: Vec<f32> },
    U,
    Hat,
    Z,
}

#[derive(Clone, Copy, Debug)]
pub struct SheetFlange {
    pub frame: Frame,
    pub length: f32,
    pub width: f32,
    pub reversed: bool,
}

impl SheetFlange {
    pub fn at(&self, p: Vec2, depth: f32) -> Vec3 {
        self.frame.at(self.uw(p), depth)
    }

    fn uw(&self, p: Vec2) -> Vec2 {
        if self.reversed { Vec2::new(self.length - p.x, p.y) } else { p }
    }
}

#[derive(Clone, Debug)]
pub struct SheetBracket {
    pub style: BracketStyle,
    pub thickness: f32,
    pub radius: f32,
    pub width: f32,
    pub a: f32,
    pub b: f32,
    pub web: f32,
    pub lip: f32,
    pub corner: f32,
    pub finish: Finish,
    pub cuts: Vec<Vec<Cut>>,
}

impl SheetBracket {
    pub fn sample(rng: &mut Rng) -> Self {
        let style = rng.below(10);
        let t = *rng.choose(&[1.0, 1.5, 2.0, 2.0, 2.5, 3.0, 3.0, 4.0, 5.0]) * MM;
        let r = t * rng.range(&(0.7..2.0));
        let width = rng.log_range(&(20.0..110.0)) * MM;
        let bolts: Vec<f32> = [4.0, 5.0, 6.0, 6.0, 8.0, 8.0, 10.0, 12.0].into_iter().filter(|&b| b * MM < 0.3 * width).collect();
        let bolt = if bolts.is_empty() { 4.0 } else { *rng.choose(&bolts) };
        let corner = if rng.chance(0.6) { 0.5 * width * rng.range(&(0.1..0.9)) } else { 0.0 };
        let finish = Finish::from(sheet_finish(rng));
        let leg = |rng: &mut Rng| rng.log_range(&(20.0..120.0)) * MM;
        let equal = rng.chance(0.5);
        let a = leg(rng);
        let b = if equal { a } else { leg(rng) };
        let bend_room = r + t;
        let clear = r + t + (1.5 * t).max(2.0 * MM);
        let mut spec =
            Self { style: BracketStyle::U, thickness: t, radius: r, width, a, b, web: 0.0, lip: 0.0, corner, finish, cuts: Vec::new() };
        let (flat_a, flat_b) = spec.flats();
        let end_margin = (2.0 * t).max(corner);
        let pattern_a = hole_pattern(rng, clear, flat_a - end_margin, width, bolt);
        let pattern_b = if equal { pattern_a.clone() } else { hole_pattern(rng, clear, flat_b - end_margin, width, bolt) };
        match style {
            0..=4 => {
                let gusseted = style >= 3;
                let angle = if !gusseted && rng.chance(0.15) { rng.range(&(30.0f32..135.0)).to_radians() } else { FRAC_PI_2 };
                if gusseted {
                    let from = spec.gusset_reach() + 2.0 * MM;
                    let pattern_a = hole_pattern(rng, from, flat_a - end_margin, width, bolt);
                    let welded = rng.chance(0.4);
                    let ribs = if welded {
                        Vec::new()
                    } else if width > 16.0 * spec.rib() && rng.chance(0.5) {
                        vec![0.3, 0.7]
                    } else {
                        vec![0.5]
                    };
                    spec.style = BracketStyle::Gusseted { welded, ribs };
                    spec.cuts = vec![pattern_a, Vec::new()];
                } else {
                    spec.style = BracketStyle::Angle { angle };
                    spec.cuts = vec![pattern_a, pattern_b];
                }
            }
            5..=7 => {
                let hat = style == 7;
                spec.web = (rng.log_range(&(20.0..100.0)) * MM - 2.0 * bend_room).max(4.0 * t);
                let web_pattern = hole_pattern(rng, clear, spec.web - clear, width, bolt);
                spec.lip = (rng.range(&(10.0..30.0)) * MM).max(clear + 2.0 * bolt * MM);
                if hat {
                    let lip = spec.lip;
                    let mut lip_holes = || hole_pattern(rng, clear, lip - end_margin, width, bolt).into_iter().take(2).collect::<Vec<_>>();
                    let (lip1, lip2) = (lip_holes(), lip_holes());
                    spec.style = BracketStyle::Hat;
                    spec.cuts = vec![web_pattern, Vec::new(), lip1, Vec::new(), lip2];
                } else {
                    spec.cuts = vec![web_pattern, pattern_b.clone(), pattern_b];
                }
            }
            _ => {
                spec.web = (rng.log_range(&(15.0..80.0)) * MM - 2.0 * bend_room).max(3.0 * t);
                spec.style = BracketStyle::Z;
                spec.cuts = vec![pattern_a, Vec::new(), pattern_b];
            }
        }
        spec
    }

    fn flats(&self) -> (f32, f32) {
        let room = self.radius + self.thickness;
        ((self.a - room).max(4.0 * self.thickness), (self.b - room).max(4.0 * self.thickness))
    }

    pub fn gusset_reach(&self) -> f32 {
        let (fa, fb) = self.flats();
        (0.45 * fa.min(fb)).max(self.radius + 3.0 * self.thickness)
    }

    fn rib(&self) -> f32 {
        (2.5 * self.thickness).max(3.0 * MM).min(0.12 * self.width)
    }

    fn sheet(&self) -> (Sheet, Vec<SheetFlange>) {
        let (t, width, corner) = (self.thickness, self.width, self.corner);
        let (flat_a, flat_b) = self.flats();
        let mut sheet = Sheet::new(t, self.radius);
        let mut flanges: Vec<SheetFlange> = Vec::new();
        let base = Frame::flat(Vec3::ZERO);
        let mut add = |sheet: &mut Sheet, frame: Frame, length: f32, outline: &[Vec2], reversed: bool| {
            let f = SheetFlange { frame, length, width, reversed };
            let holes: Vec<Vec<Vec2>> = self.cuts_of(flanges.len()).iter().map(|c| c.mapped(|p| f.uw(p)).outline()).collect();
            sheet.flange(&frame, outline, &holes);
            flanges.push(f);
        };
        match &self.style {
            BracketStyle::Angle { .. } | BracketStyle::Gusseted { .. } => {
                let angle = if let BracketStyle::Angle { angle } = self.style { angle } else { FRAC_PI_2 };
                add(&mut sheet, base, flat_a, &flange(flat_a, width, false, true, corner), true);
                let up = sheet.bend(&base, Vec2::new(flat_a, 0.0), Vec2::new(flat_a, width), angle);
                add(&mut sheet, up, flat_b, &flange(flat_b, width, true, false, corner), false);
                if let BracketStyle::Gusseted { welded, ribs } = &self.style {
                    let g = self.gusset_reach();
                    let pieces: Vec<Shape> = if *welded {
                        [(0.0, t), (width - t, width)].iter().map(|&(w0, w1)| gusset(&sheet, &base, flat_a, g, w0, w1, 0.0)).collect()
                    } else {
                        let g = g.min(25.0 * MM);
                        ribs.iter().map(|&w| pressed_rib(&sheet, &base, flat_a, g, w * width, self.rib())).collect()
                    };
                    for piece in pieces {
                        sheet.hulls.push(piece.positions.clone());
                        sheet.shape.append(&piece);
                    }
                }
            }
            BracketStyle::U | BracketStyle::Hat => {
                let hat = self.style == BracketStyle::Hat;
                let web = self.web;
                add(&mut sheet, base, web, &rect(Vec2::ZERO, Vec2::new(web, width)), false);
                for (p, q) in [(Vec2::new(web, 0.0), Vec2::new(web, width)), (Vec2::new(0.0, width), Vec2::new(0.0, 0.0))] {
                    let up = sheet.bend(&base, p, q, FRAC_PI_2);
                    if hat {
                        add(&mut sheet, up, flat_b, &rect(Vec2::ZERO, Vec2::new(flat_b, width)), false);
                        let out = sheet.bend(&up, Vec2::new(flat_b, 0.0), Vec2::new(flat_b, width), -FRAC_PI_2);
                        add(&mut sheet, out, self.lip, &flange(self.lip, width, true, false, corner), false);
                    } else {
                        add(&mut sheet, up, flat_b, &flange(flat_b, width, true, false, corner), false);
                    }
                }
            }
            BracketStyle::Z => {
                let web = self.web;
                add(&mut sheet, base, flat_a, &flange(flat_a, width, false, true, corner), true);
                let up = sheet.bend(&base, Vec2::new(flat_a, 0.0), Vec2::new(flat_a, width), FRAC_PI_2);
                add(&mut sheet, up, web, &rect(Vec2::ZERO, Vec2::new(web, width)), false);
                let top = sheet.bend(&up, Vec2::new(web, 0.0), Vec2::new(web, width), -FRAC_PI_2);
                add(&mut sheet, top, flat_b, &flange(flat_b, width, true, false, corner), false);
            }
        }
        (sheet, flanges)
    }

    fn cuts_of(&self, i: usize) -> &[Cut] {
        self.cuts.get(i).map(Vec::as_slice).unwrap_or(&[])
    }

    pub fn flanges(&self) -> Vec<SheetFlange> {
        self.sheet().1
    }

    pub fn holes(&self) -> Vec<BoltHole> {
        let t = self.thickness;
        let mut out = Vec::new();
        for (i, f) in self.flanges().iter().enumerate() {
            for c in self.cuts_of(i) {
                let d = match *c {
                    Cut::Hole { d, .. } => d,
                    Cut::Slot { width, .. } => width,
                    _ => continue,
                };
                out.push(BoltHole { at: f.at(c.center(), t), axis: -f.frame.n, d, depth: t, thread: None });
            }
        }
        out
    }

    pub fn build(&self, _rng: &mut Rng) -> Part {
        let (t, width) = (self.thickness, self.width);
        let (flat_a, flat_b) = self.flats();
        let (sheet, flanges) = self.sheet();
        let mirror = |p: Vec2| Vec2::new(p.x, width - p.y);
        let mut symmetry = Symmetry::none();
        let kind_name = match &self.style {
            BracketStyle::Angle { angle } => {
                if *angle == FRAC_PI_2 && flat_a == flat_b && maps_onto(self.cuts_of(0), self.cuts_of(1), mirror) {
                    symmetry = self.diagonal(flat_a);
                }
                if *angle == FRAC_PI_2 { "L bracket" } else { "angle bracket" }
            }
            BracketStyle::Gusseted { welded, ribs } => {
                let ribs_even = ribs.iter().all(|&w| ribs.iter().any(|&v| (v - (1.0 - w)).abs() < 1e-6));
                if flat_a == flat_b && ribs_even && maps_onto(self.cuts_of(0), self.cuts_of(1), mirror) {
                    symmetry = self.diagonal(flat_a);
                }
                if *welded { "gusseted angle, welded" } else { "gusseted angle, pressed ribs" }
            }
            BracketStyle::U | BracketStyle::Hat => {
                let web = self.web;
                let hat = self.style == BracketStyle::Hat;
                let sides: &[(usize, usize)] = if hat { &[(1, 3), (2, 4)] } else { &[(1, 2)] };
                let web_turns = maps_onto(self.cuts_of(0), self.cuts_of(0), |p| Vec2::new(web - p.x, width - p.y));
                if web_turns && sides.iter().all(|&(i, j)| maps_onto(self.cuts_of(i), self.cuts_of(j), |p| p)) {
                    let at = Frame::flat(Vec3::ZERO).at(Vec2::new(0.5 * web, 0.5 * width), 0.5 * t);
                    symmetry = Symmetry::cyclic(Vec3::Y, 2).transformed(Affine3A::from_translation(at));
                }
                if hat { "hat channel" } else { "U bracket" }
            }
            BracketStyle::Z => {
                if flat_a == flat_b && maps_onto(self.cuts_of(0), self.cuts_of(2), |p| p) {
                    let up = flanges[1].frame;
                    let at = up.at(Vec2::new(0.5 * self.web, 0.5 * width), 0.5 * t);
                    symmetry = Symmetry::cyclic(up.w, 2).transformed(Affine3A::from_translation(at));
                }
                "Z bracket"
            }
        };
        let bounds = sheet.shape.bounds();
        let size = (bounds.max - bounds.min) / MM;
        let mut part = Part::new(
            "sheet_bracket",
            format!(
                "{kind_name} {}×{}×{}, {} mm sheet, {}",
                size.x.round(),
                size.y.round(),
                (width / MM).round(),
                t / MM,
                self.finish.name
            ),
        );
        let m = part.material(self.finish.material.clone());
        part.add(m, &sheet.shape);
        part.hulls(sheet.hulls);
        part.symmetry(symmetry);
        part
    }

    fn diagonal(&self, flat: f32) -> Symmetry {
        let axis = Vec3::new(-1.0, 1.0, 0.0).normalize();
        let at = Vec3::new(flat, self.radius + self.thickness, -0.5 * self.width);
        Symmetry::cyclic(axis, 2).transformed(Affine3A::from_translation(at))
    }
}

pub fn bracket(rng: &mut Rng) -> Part {
    SheetBracket::sample(rng).build(rng)
}
