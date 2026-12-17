use std::f32::consts::{FRAC_PI_2, PI};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;

use super::{INK, Print, earth_stripes, housing, ink_on, ral, slotted_head, type_code, winding};
use crate::cabling::path as route;
use crate::finish::{self, Grain};
use crate::mesh::{Corner, Shape, cuboid, cylinder, extrude_x, prism, rect, rounded, rounded_box};
use crate::metric::MM;
use crate::{Joint, Part, hull};

#[derive(Clone, Copy, Default)]
struct Cuts {
    entries: bool,
    wells: bool,
    recess: bool,
    vents: bool,
    hat_vents: bool,
}

#[derive(Clone, Copy)]
struct Modular {
    h: f32,
    ds: f32,
    fh: f32,
    df: f32,
    entry: (f32, f32, f32),
    well: (f32, f32),
    recess: (f32, f32, f32),
    round: f32,
    at: Vec2,
}

impl Modular {
    fn new(h: f32, ds: f32, fh: f32, df: f32, rng: &mut Rng) -> Self {
        let shoulder = 0.5 * (h - fh);
        let well_depth = (0.2 * ds).clamp(5.0 * MM, 10.0 * MM);
        let entry_depth = (0.6 * shoulder).min(14.0 * MM);
        let z1 = ds - well_depth - 2.5 * MM;
        Self {
            h,
            ds,
            fh,
            df,
            entry: ((z1 - rng.range(&(7.0..10.0)) * MM).max(3.0 * MM), z1, entry_depth),
            well: ((0.25 * shoulder).clamp(2.5 * MM, 4.0 * MM), well_depth),
            recess: (-0.25 * fh, 0.12 * fh, 0.15 * (df - ds)),
            round: rng.range(&(1.0..3.0)) * MM,
            at: Vec2::ZERO,
        }
    }

    fn placed(self, z: f32, y: f32) -> Self {
        Self { at: Vec2::new(z, y), ..self }
    }

    fn outline(&self, cuts: Cuts) -> Vec<Vec2> {
        let (h, fh, ds, df) = (0.5 * self.h, 0.5 * self.fh, self.ds, self.df);
        let s = Corner::Sharp;
        let edge = Corner::Fillet(0.8 * MM);
        let mut pts: Vec<(Vec2, Corner)> = Vec::new();
        let mut at = |z: f32, y: f32, c: Corner| pts.push((Vec2::new(z, y), c));
        let (z0, z1, de) = self.entry;
        let (hw, wd) = self.well;
        let hat_vents = cuts.hat_vents && df - ds > 12.0 * MM;
        let (va, vb) = (df - 4.0 * MM, ds + 4.0 * MM);
        at(0.0, -h, edge);
        if cuts.entries {
            at(z0, -h, s);
            at(z0, -h + de, s);
            at(z1, -h + de, s);
            at(z1, -h, s);
        }
        if cuts.vents {
            let (a, b) = (0.25 * ds, 0.75 * ds);
            at(a, -h, s);
            at(a, -h + 2.5 * MM, s);
            at(b, -h + 2.5 * MM, s);
            at(b, -h, s);
        }
        at(ds, -h, edge);
        let yc = -0.5 * (h + fh);
        if cuts.wells {
            at(ds, yc - hw, s);
            at(ds - wd, yc - hw, s);
            at(ds - wd, yc + hw, s);
            at(ds, yc + hw, s);
        }
        at(ds, -fh, Corner::Fillet(0.5 * MM));
        if hat_vents {
            at(vb, -fh, s);
            at(vb, -fh + 2.5 * MM, s);
            at(va, -fh + 2.5 * MM, s);
            at(va, -fh, s);
        }
        at(df, -fh, Corner::Fillet(self.round));
        if cuts.recess {
            let (y0, y1, d) = self.recess;
            at(df, y0, s);
            at(df - d, y0, s);
            at(df - d, y1, s);
            at(df, y1, s);
        }
        at(df, fh, Corner::Fillet(self.round));
        if hat_vents {
            at(va, fh, s);
            at(va, fh - 2.5 * MM, s);
            at(vb, fh - 2.5 * MM, s);
            at(vb, fh, s);
        }
        at(ds, fh, Corner::Fillet(0.5 * MM));
        if cuts.wells {
            at(ds, -yc - hw, s);
            at(ds - wd, -yc - hw, s);
            at(ds - wd, -yc + hw, s);
            at(ds, -yc + hw, s);
        }
        at(ds, h, edge);
        if cuts.vents {
            let (a, b) = (0.25 * ds, 0.75 * ds);
            at(b, h, s);
            at(b, h - 2.5 * MM, s);
            at(a, h - 2.5 * MM, s);
            at(a, h, s);
        }
        if cuts.entries {
            at(z1, h, s);
            at(z1, h - de, s);
            at(z0, h - de, s);
            at(z0, h, s);
        }
        at(0.0, h, edge);
        if h > 20.0 * MM && self.at == Vec2::ZERO {
            let ry = 18.0 * MM;
            at(0.0, ry, s);
            at(1.0 * MM, ry, s);
            at(1.0 * MM, -ry, s);
            at(0.0, -ry, s);
        }
        let (points, corners): (Vec<Vec2>, Vec<Corner>) = pts.into_iter().unzip();
        rounded(&points, &corners, true).into_iter().map(|p| p + self.at).collect()
    }

    fn well_y(&self) -> f32 {
        0.25 * (self.h + self.fh)
    }

    fn number_y(&self) -> f32 {
        0.5 * (0.5 * self.fh + self.well_y() - self.well.0)
    }

    fn terminal(&self, part: &mut Part, screw: usize, clamp: usize, x0: f32, x1: f32, combi: bool) {
        let x = 0.5 * (x0 + x1);
        let r = (0.5 * (x1 - x0)).min(self.well.0) * 0.85;
        let (bz, by) = (self.at.x, self.at.y);
        for s in [-1.0, 1.0] {
            if self.well.1 > 0.0 {
                let at = Vec3::new(x, by + s * self.well_y(), bz + self.ds - 0.7 * self.well.1);
                part.add(
                    screw,
                    &slotted_head(r, 1.8 * MM, combi).transformed(Affine3A::from_translation(at) * Affine3A::from_rotation_x(PI / 2.0)),
                );
            }
            let (z0, z1, de) = self.entry;
            let y = s * (0.5 * self.h - de);
            let (ya, yb) = (y.min(y - s * 3.0 * MM), y.max(y - s * 3.0 * MM));
            part.add(
                clamp,
                &cuboid(Vec3::new(x0 + 0.1 * MM, by + ya, bz + z0 + 0.2 * MM), Vec3::new(x1 - 0.1 * MM, by + yb, bz + z1 - 0.2 * MM)),
            );
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn numbers(&self, part: &mut Part, rng: &mut Rng, x0: f32, x1: f32, xs: &[f32], top: &[&str], bottom: &[&str], ink: Vec3) {
        let shoulder = 0.5 * (self.h - self.fh);
        let size = Vec2::new(x1 - x0, shoulder - 0.6 * MM);
        let pitch = if xs.len() > 1 { xs[1] - xs[0] } else { x1 - x0 };
        let height = (0.6 * (self.well_y() - self.well.0 - 0.5 * self.fh)).clamp(1.0 * MM, 2.2 * MM);
        for (s, labels) in [(1.0f32, top), (-1.0, bottom)] {
            let yc = s * (0.5 * self.fh + 0.5 * shoulder);
            let mut print = Print::new(size);
            for (&x, label) in xs.iter().zip(labels) {
                print.text(Vec2::new(x - 0.5 * (x0 + x1), s * self.number_y() - yc), height, 0.9 * pitch, label, ink);
            }
            let at = Vec3::new(0.5 * (x0 + x1), self.at.y + yc, self.at.x + self.ds);
            print.add(part, Affine3A::from_translation(at), rng);
        }
    }

    fn hulls(&self, x0: f32, x1: f32) -> [hull::Hull; 2] {
        let o = Vec3::new(0.0, self.at.y, self.at.x);
        [
            hull::cuboid(o + Vec3::new(x0, -0.5 * self.h, 0.0), o + Vec3::new(x1, 0.5 * self.h, self.ds)),
            hull::cuboid(o + Vec3::new(x0, -0.5 * self.fh, self.ds), o + Vec3::new(x1, 0.5 * self.fh, self.df)),
        ]
    }
}

fn sliced(full: &[Vec2], x0: f32, x1: f32, pockets: &[(f32, f32, Vec<Vec2>)], edge: f32) -> Shape {
    let mut s = Shape::new();
    let mut x = x0;
    let mut slices: Vec<(f32, f32, &[Vec2])> = Vec::new();
    for (a, b, outline) in pockets {
        if *a > x {
            slices.push((x, *a, full));
        }
        slices.push((*a, *b, outline));
        x = *b;
    }
    if x < x1 {
        slices.push((x, x1, full));
    }
    let n = slices.len();
    for (i, &(a, b, outline)) in slices.iter().enumerate() {
        let (a, b, c) = match (i == 0, i + 1 == n) {
            (true, true) => (a, b, edge),
            (true, false) => (a, b + edge, edge),
            (false, true) => (a - edge, b, edge),
            _ => (a, b, 0.0),
        };
        s.append(&extrude_x(outline, &[], a, b, c));
    }
    s
}

fn latch(part: &mut Part, slot: usize, x0: f32, x1: f32, h: f32) {
    let w = (x1 - x0).min(12.0 * MM) - 1.0 * MM;
    let c = 0.5 * (x0 + x1);
    let y = -0.5 * h;
    let r = Corner::Fillet(0.8 * MM);
    let outline = rounded(
        &[
            Vec2::new(c - 0.5 * w, y - 4.5 * MM),
            Vec2::new(c + 0.5 * w, y - 4.5 * MM),
            Vec2::new(c + 0.5 * w, y + 1.0 * MM),
            Vec2::new(c - 0.5 * w, y + 1.0 * MM),
        ],
        &[r, r, Corner::Sharp, Corner::Sharp],
        true,
    );
    let eye =
        if w > 5.0 * MM { vec![rect(Vec2::new(c - 0.3 * w, y - 3.5 * MM), Vec2::new(c + 0.3 * w, y - 1.6 * MM))] } else { Vec::new() };
    part.add(slot, &prism(&outline, &eye, 0.5 * MM, 7.0 * MM, 0.3 * MM));
    part.hull(hull::cuboid(Vec3::new(c - 0.5 * w, y - 4.5 * MM, 0.5 * MM), Vec3::new(c + 0.5 * w, y, 7.0 * MM)));
}

fn rivets(part: &mut Part, slot: usize, x0: f32, x1: f32, at: &[Vec2]) {
    let head = cylinder(1.6 * MM, -0.05 * MM, 0.02 * MM, 0.0, 20);
    for p in at {
        for (x, turn) in [(x0, FRAC_PI_2), (x1, -FRAC_PI_2)] {
            part.add(slot, &head.clone().transformed(Affine3A::from_translation(Vec3::new(x, p.y, p.x)) * Affine3A::from_rotation_z(turn)));
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn side_print(
    part: &mut Part,
    rng: &mut Rng,
    x: f32,
    ds: f32,
    h: f32,
    lines: &[String],
    sticker: bool,
    ink: Vec3,
    symbol_of: Option<(u32, u32, bool, bool)>,
) {
    let size = Vec2::new(0.72 * ds, 0.5 * h);
    let mut print = Print::new(size);
    if sticker {
        print.rect(-0.5 * size, 0.5 * size, Vec3::splat(0.8));
        print.frame(-0.5 * size + Vec2::splat(0.6 * MM), 0.5 * size - Vec2::splat(0.6 * MM), 0.2 * MM, ink);
    }
    let line = (0.08 * size.y).min(0.1 * size.x).clamp(1.0 * MM, 2.2 * MM);
    for (k, text) in lines.iter().enumerate() {
        let y = 0.5 * size.y - (1.4 + 1.6 * k as f32) * line;
        print.text(Vec2::new(0.0, y), if k == 0 { 1.3 * line } else { 0.8 * line }, 0.88 * size.x, text, ink);
    }
    if let Some((poles, breaks, coil, trip)) = symbol_of {
        let sym = (0.25 * size.y).min(0.3 * size.x);
        symbol(&mut print, Vec2::new(0.0, -0.5 * size.y + 0.75 * sym), sym, poles, breaks, coil, trip, ink);
    }
    let at = Affine3A::from_translation(Vec3::new(x, 0.0, 0.5 * ds)) * Affine3A::from_rotation_y(FRAC_PI_2);
    print.add(part, at, rng);
}

fn label(part: &mut Part, slot: usize, min: Vec2, max: Vec2, z: f32) {
    part.add(slot, &rounded_box(min.extend(z - 0.3 * MM), max.extend(z + 0.15 * MM), 0.3 * MM));
}

fn leds(part: &mut Part, rng: &mut Rng, x: f32, top: f32, z: f32, count: u32, size: f32) {
    let colors = [Vec3::new(0.2, 0.95, 0.25), Vec3::new(0.95, 0.75, 0.15), Vec3::new(0.95, 0.15, 0.1)];
    for k in 0..count {
        let c = colors[if k == 0 { 0 } else { rng.below(3) }];
        let m = part.material(finish::clear_pc(rng, c));
        let y = top - k as f32 * 2.0 * size;
        part.add(
            m,
            &rounded_box(
                Vec3::new(x - 0.5 * size, y - 0.4 * size, z - 0.5 * MM),
                Vec3::new(x + 0.5 * size, y + 0.4 * size, z + 0.3 * MM),
                0.2 * size,
            ),
        );
    }
}

#[allow(clippy::too_many_arguments)]
fn symbol(print: &mut Print, at: Vec2, size: f32, poles: u32, breaks: u32, coil: bool, trip: bool, ink: Vec3) {
    let t = (0.07 * size).max(0.12 * MM);
    let pitch = 0.45 * size;
    let x0 = at.x - 0.5 * pitch * (poles as f32 - 1.0) + if coil { 0.3 * size } else { 0.0 };
    let (bottom, low, high, top) = (at.y - 0.5 * size, at.y - 0.15 * size, at.y + 0.2 * size, at.y + 0.5 * size);
    for k in 0..poles {
        let x = x0 + k as f32 * pitch;
        print.line(Vec2::new(x, bottom), Vec2::new(x, low), t, ink);
        print.line(Vec2::new(x, high), Vec2::new(x, top), t, ink);
        if k >= poles - breaks {
            print.line(Vec2::new(x, low), Vec2::new(x + 0.2 * size, high + 0.05 * size), t, ink);
            print.line(Vec2::new(x, high), Vec2::new(x + 0.22 * size, high), t, ink);
        } else {
            print.line(Vec2::new(x, low), Vec2::new(x - 0.2 * size, high), t, ink);
        }
        if trip {
            let c = Vec2::new(x, high);
            let d = 0.08 * size;
            print.line(c - Vec2::splat(d), c + Vec2::splat(d), t, ink);
            print.line(c + Vec2::new(-d, d), c + Vec2::new(d, -d), t, ink);
        }
    }
    let (xa, xb) = (if coil { at.x - 0.5 * size } else { x0 - 0.3 * size }, x0 + (poles as f32 - 1.0) * pitch - 0.1 * size);
    let y = 0.5 * (low + high);
    let dash = 0.08 * size;
    let mut x = xa;
    while x < xb {
        print.line(Vec2::new(x, y), Vec2::new((x + dash).min(xb), y), 0.7 * t, ink);
        x += 2.0 * dash;
    }
    if coil {
        let c = Vec2::new(at.x - 0.6 * size, at.y);
        print.frame(c - Vec2::new(0.13 * size, 0.18 * size), c + Vec2::new(0.13 * size, 0.18 * size), t, ink);
        print.line(Vec2::new(c.x, bottom), Vec2::new(c.x, c.y - 0.18 * size), t, ink);
        print.line(Vec2::new(c.x, c.y + 0.18 * size), Vec2::new(c.x, top), t, ink);
    }
}

pub fn terminal_block(rng: &mut Rng) -> Part {
    TerminalBlock::sample(rng).build(rng)
}

pub const TERMINAL_SIZES: [(f32, f32); 6] = [(1.5, 4.2), (2.5, 5.2), (4.0, 6.2), (6.0, 8.2), (10.0, 10.2), (16.0, 12.2)];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TerminalFunction {
    FeedThrough,
    Neutral,
    Earth,
}

#[derive(Clone, Copy, Debug)]
pub struct TerminalBlock {
    pub size: usize,
    pub push_in: bool,
    pub function: TerminalFunction,
    pub color: Vec3,
    pub length: f32,
    pub height: f32,
    pub step: f32,
}

impl TerminalBlock {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = [0, 1, 1, 2, 3, 4, 5][rng.below(7)];
        Self::with_size(size, rng)
    }

    pub fn for_section(section: f32, rng: &mut Rng) -> Self {
        let size = TERMINAL_SIZES.iter().position(|&(s, _)| s >= section - 1e-3).unwrap_or(TERMINAL_SIZES.len() - 1);
        Self::with_size(size, rng)
    }

    fn with_size(size: usize, rng: &mut Rng) -> Self {
        let push_in = rng.chance(0.45);
        let function = match rng.below(10) {
            0..=5 => TerminalFunction::FeedThrough,
            6 | 7 => TerminalFunction::Neutral,
            _ => TerminalFunction::Earth,
        };
        let color = *rng.choose(&[ral::LIGHT_GRAY, Vec3::new(0.5, 0.5, 0.46), ral::GRAY, ral::BLACK, ral::ORANGE * 0.8]);
        let scale = Self::scale_of(size);
        let length = (40.0 + 3.0 * scale + rng.range(&(0.0..12.0))) * MM;
        let height = (40.0 + 4.0 * scale + rng.range(&(0.0..8.0))) * MM;
        let step = height * rng.range(&(0.62..0.72));
        Self { size, push_in, function, color, length, height, step }
    }

    fn scale_of(size: usize) -> f32 {
        TERMINAL_SIZES[size].0.sqrt().clamp(1.0, 3.0)
    }

    pub fn width(&self) -> f32 {
        TERMINAL_SIZES[self.size].1 * MM
    }

    pub fn entries(&self) -> [Vec3; 2] {
        let scale = Self::scale_of(self.size);
        let z = 0.25 * self.height + 0.5 * (3.0 + scale) * MM;
        [-1.0, 1.0].map(|s| Vec3::new(0.0, s * 0.5 * self.length, z))
    }

    pub fn screws(&self) -> [Vec3; 2] {
        let w = self.width();
        let l = 0.5 * self.length;
        let well_y = 0.5 * (0.32 * self.length + l);
        [-1.0, 1.0].map(|s| Vec3::new(0.09 * w, s * well_y, 0.7 * self.step))
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        terminal(self, rng)
    }
}

fn terminal(s: &TerminalBlock, rng: &mut Rng) -> Part {
    let (section, w) = TERMINAL_SIZES[s.size];
    let push_in = s.push_in;
    let kind = match s.function {
        TerminalFunction::FeedThrough => "feed-through",
        TerminalFunction::Neutral => "neutral",
        TerminalFunction::Earth => "protective earth",
    };
    let mut part = Part::new(
        "terminal_block",
        format!("Terminal block {section} mm², {} clamp, {kind}, {w} mm", if push_in { "push-in" } else { "screw" }),
    );
    let housing = match kind {
        "protective earth" => {
            let stripes = earth_stripes(rng, &mut part);
            part.material(stripes)
        }
        "neutral" => part.material(housing(rng, ral::BLUE)),
        _ => part.material(housing(rng, s.color)),
    };
    let metal = part.material(if rng.chance(0.6) { finish::tin(rng) } else { finish::nickel(rng) });
    let screw_m = part.material(if rng.chance(0.6) { finish::zinc_plated(rng) } else { finish::nickel(rng) });
    let mm = MM;
    let w = w * mm;
    let scale = TerminalBlock::scale_of(s.size);
    let (length, height, step) = (s.length, s.height, s.step);
    let l = 0.5 * length;
    let ridge = 0.32 * length;
    let entry = (0.25 * height, 0.25 * height + (3.0 + scale) * mm, (8.0 + 2.0 * scale) * mm);
    let well = ((1.4 + 0.5 * scale) * mm, 0.3 * step);
    let well_y = 0.5 * (ridge + l);
    let (s, f) = (Corner::Sharp, Corner::Fillet(1.0 * mm));
    let outline = |cut: bool| {
        let mut pts: Vec<(Vec2, Corner)> = Vec::new();
        let mut at = |z: f32, y: f32, c: Corner| pts.push((Vec2::new(z, y), c));
        at(0.0, -17.0 * mm, Corner::Fillet(0.6 * mm));
        at(0.0, 17.0 * mm, Corner::Fillet(0.6 * mm));
        at(5.0 * mm, 17.0 * mm, s);
        at(5.0 * mm, l - 4.0 * mm, f);
        at(9.0 * mm, l, f);
        if cut {
            at(entry.0, l, s);
            at(entry.0, l - entry.2, s);
            at(entry.1, l - entry.2, s);
            at(entry.1, l, s);
        }
        at(step - 4.0 * mm, l, f);
        at(step, l - 3.0 * mm, f);
        if cut {
            at(step, well_y + well.0, s);
            at(step - well.1, well_y + well.0, s);
            at(step - well.1, well_y - well.0, s);
            at(step, well_y - well.0, s);
        }
        at(step, ridge, Corner::Fillet(0.5 * mm));
        at(height, 0.6 * ridge, f);
        let shafts = cut && 0.6 * ridge > 9.0 * mm;
        if shafts {
            at(height, 7.0 * mm, s);
            at(height - 4.0 * mm, 7.0 * mm, s);
            at(height - 4.0 * mm, 4.6 * mm, s);
            at(height, 4.6 * mm, s);
        }
        if cut {
            at(height, 3.0 * mm, s);
            at(height - 1.2 * mm, 3.0 * mm, s);
            at(height - 1.2 * mm, -3.0 * mm, s);
            at(height, -3.0 * mm, s);
        }
        if shafts {
            at(height, -4.6 * mm, s);
            at(height - 4.0 * mm, -4.6 * mm, s);
            at(height - 4.0 * mm, -7.0 * mm, s);
            at(height, -7.0 * mm, s);
        }
        at(height, -0.6 * ridge, f);
        at(step, -ridge, Corner::Fillet(0.5 * mm));
        if cut {
            at(step, -well_y + well.0, s);
            at(step - well.1, -well_y + well.0, s);
            at(step - well.1, -well_y - well.0, s);
            at(step, -well_y - well.0, s);
        }
        at(step, -l + 3.0 * mm, f);
        at(step - 4.0 * mm, -l, f);
        if cut {
            at(entry.1, -l, s);
            at(entry.1, -l + entry.2, s);
            at(entry.0, -l + entry.2, s);
            at(entry.0, -l, s);
        }
        at(9.0 * mm, -l, f);
        at(5.0 * mm, -l + 4.0 * mm, f);
        at(5.0 * mm, -17.0 * mm, s);
        let (points, corners): (Vec<Vec2>, Vec<Corner>) = pts.into_iter().unzip();
        rounded(&points, &corners, true)
    };
    let wall = 0.18 * w;
    let (x0, x1) = (-0.5 * w, 0.5 * w);
    let full = outline(false);
    part.add(housing, &extrude_x(&full, &[], x0, x0 + wall + 0.3 * mm, 0.3 * mm));
    part.add(housing, &extrude_x(&outline(true), &[], x0 + wall, x1, 0.0));
    let bar_z = entry.0 - 1.5 * mm;
    part.add(
        metal,
        &crate::mesh::cuboid(Vec3::new(x1 - 0.4 * w, -l + 4.0 * mm, bar_z - 1.2 * mm), Vec3::new(x1 + 0.05 * mm, l - 4.0 * mm, bar_z)),
    );
    for side in [-1.0f32, 1.0] {
        let y_in = side * (l - entry.2);
        let (ya, yb) = (y_in.min(y_in + side * 3.5 * mm), y_in.max(y_in + side * 3.5 * mm));
        part.add(
            metal,
            &crate::mesh::cuboid(Vec3::new(x0 + wall + 0.1 * mm, ya, entry.0 + 0.2 * mm), Vec3::new(x1 - 0.1 * mm, yb, entry.1 - 0.2 * mm)),
        );
        let at = Vec3::new(0.5 * (x0 + wall + x1), side * well_y, step - well.1);
        if push_in {
            let pusher_color = ral::ORANGE * rng.range(&(0.7..1.0));
            let pusher = part.material(finish::molded_batch(rng, pusher_color));
            let r = 0.42 * (x1 - x0 - wall);
            part.add(
                pusher,
                &rounded_box(
                    at + Vec3::new(-r, -well.0 + 0.2 * mm, 0.0),
                    at + Vec3::new(r, well.0 - 0.2 * mm, well.1 - 0.6 * mm),
                    0.3 * mm,
                ),
            );
        } else {
            let r = (0.42 * (x1 - x0 - wall)).min(well.0 * 0.95);
            part.add(
                screw_m,
                &slotted_head(r, 2.0 * mm, rng.chance(0.6))
                    .transformed(Affine3A::from_translation(at) * Affine3A::from_rotation_x(PI / 2.0)),
            );
        }
    }
    if kind == "protective earth" {
        let foot = crate::mesh::cuboid(Vec3::new(x0 + 0.3 * mm, -19.0 * mm, -0.4 * mm), Vec3::new(x1 - 0.3 * mm, 19.0 * mm, 3.0 * mm));
        part.add(metal, &foot);
    }
    part.hull(hull::cuboid(Vec3::new(x0, -l, 0.0), Vec3::new(x1, l, step)));
    part.hull(hull::cuboid(Vec3::new(x0, -ridge, step), Vec3::new(x1, ridge, height)));
    part
}

pub fn circuit_breaker(rng: &mut Rng) -> Part {
    CircuitBreaker::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug)]
pub struct CircuitBreaker {
    pub rcd: bool,
    pub poles: u32,
    pub curve: &'static str,
    pub rating: u32,
    pub white: bool,
    pub module: f32,
    pub height: f32,
    pub depth: f32,
    pub on: bool,
    pub auxiliary: bool,
}

const AUXILIARY: f32 = 9.0 * MM;

impl CircuitBreaker {
    pub fn sample(rng: &mut Rng) -> Self {
        let rcd = rng.chance(0.2);
        let poles = if rcd { *rng.choose(&[2u32, 4]) } else { [1u32, 1, 1, 2, 3, 3, 4][rng.below(7)] };
        let auxiliary = !rcd && rng.chance(0.2);
        Self { auxiliary, ..Self::with_poles(rcd, poles, rng) }
    }

    pub fn with_poles(rcd: bool, poles: u32, rng: &mut Rng) -> Self {
        let curve = *rng.choose(&["B", "C", "C", "D"]);
        let rating = *rng.choose(&[6, 10, 13, 16, 16, 20, 25, 32, 40, 63]);
        let white = rng.chance(0.55);
        let module = *rng.choose(&[17.5, 18.0]) * MM;
        let height = rng.range(&(83.0..90.0)) * MM;
        let depth = rng.range(&(66.0..78.0)) * MM;
        Self { rcd, poles, curve, rating, white, module, height, depth, on: rng.chance(0.5), auxiliary: false }
    }

    pub fn width(&self) -> f32 {
        self.module * self.poles as f32 + if self.auxiliary { AUXILIARY } else { 0.0 }
    }

    pub fn front_height(&self) -> f32 {
        45.0 * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        breaker(self, rng)
    }
}

fn breaker(s: &CircuitBreaker, rng: &mut Rng) -> Part {
    let CircuitBreaker { rcd, poles, curve, rating, auxiliary, .. } = *s;
    let name = if rcd {
        format!("Residual current breaker {poles}P {rating} A 30 mA, IEC 61008")
    } else {
        format!("Circuit breaker {poles}P {curve}{rating}, IEC 60898-1{}", if auxiliary { ", auxiliary contact" } else { "" })
    };
    let mut part = Part::new("circuit_breaker", name);
    let color = if s.white { ral::WHITE } else { ral::LIGHT_GRAY };
    let housing_m = part.material(housing(rng, color));
    let toggle_color = *rng.choose(&[ral::BLACK, Vec3::splat(0.1), ral::BLUE, ral::LIGHT_GRAY * 0.8, Vec3::new(0.6, 0.6, 0.62)]);
    let toggle_finish = housing(rng, toggle_color);
    let screw = part.material(finish::zinc_plated(rng));
    let clamp = part.material(finish::tin(rng));
    let rivet = part.material(finish::nickel(rng));
    let mm = MM;
    let (module, h, df) = (s.module, s.height, s.depth);
    let ds = df - rng.range(&(20.0..28.0)) * mm;
    let fh = s.front_height();
    let m = Modular::new(h, ds, fh, df, rng);
    let width = s.width();
    let (x0, x1) = (-0.5 * width, 0.5 * width);
    let xp = if auxiliary { x0 + AUXILIARY } else { x0 };
    let pole_x = |k: u32| xp + (k as f32 + 0.5) * module;
    let toggled = |k: u32| !rcd || k == poles / 2 - 1 || poles == 1;
    let pocket_w = 0.55 * module;
    let mut pockets: Vec<(f32, f32, Vec<Vec2>)> = Vec::new();
    if auxiliary {
        let c = x0 + 0.5 * AUXILIARY;
        pockets.push((c - 2.5 * mm, c + 2.5 * mm, m.outline(Cuts { entries: true, wells: true, ..Default::default() })));
    }
    for k in 0..poles {
        let c = pole_x(k);
        let cuts = Cuts { entries: true, wells: true, recess: toggled(k) && !rcd, ..Default::default() };
        pockets.push((c - 0.5 * pocket_w, c + 0.5 * pocket_w, m.outline(cuts)));
    }
    part.add(housing_m, &sliced(&m.outline(Cuts::default()), x0, x1, &pockets, 0.5 * mm));
    for (a, b, _) in &pockets {
        m.terminal(&mut part, screw, clamp, *a, *b, true);
    }
    rivets(
        &mut part,
        rivet,
        x0,
        x1,
        &[Vec2::new(0.3 * ds, 0.33 * h), Vec2::new(0.3 * ds, -0.33 * h), Vec2::new(0.5 * (ds + df), -0.32 * fh)],
    );
    let on = s.on;
    let tilt = if on { -0.35 } else { 0.35 };
    let (y0, y1) = (m.recess.0, m.recess.1);
    let pivot_y = 0.5 * (y0 + y1);
    let z = df - m.recess.2;
    let limits = if on { 0.0..0.7 } else { -0.7..0.0 };
    let toggle = part.joint("toggle", Joint::revolute("toggle", 0, 0, Vec3::X, Vec3::new(0.0, pivot_y, z), limits).held());
    let toggle_m = part.material_on(toggle, toggle_finish);
    let r = |v: f32| Corner::Fillet(v * mm);
    let lever_outline = rounded(
        &[
            Vec2::new(-2.0 * mm, -3.0 * mm),
            Vec2::new(9.0 * mm, -2.3 * mm),
            Vec2::new(12.3 * mm, -3.1 * mm),
            Vec2::new(13.5 * mm, -2.4 * mm),
            Vec2::new(13.5 * mm, 2.4 * mm),
            Vec2::new(12.3 * mm, 3.1 * mm),
            Vec2::new(9.0 * mm, 2.3 * mm),
            Vec2::new(-2.0 * mm, 3.0 * mm),
        ],
        &[Corner::Sharp, r(2.0), r(0.6), r(0.9), r(0.9), r(0.6), r(2.0), Corner::Sharp],
        true,
    );
    let swing = Affine3A::from_translation(Vec3::new(0.0, pivot_y, z)) * Affine3A::from_rotation_x(tilt);
    let lever = |part: &mut Part, a: f32, b: f32| {
        part.add(toggle_m, &extrude_x(&lever_outline, &[], a, b, 0.4 * mm).transformed(swing));
    };
    if rcd {
        lever(&mut part, -0.45 * module, 0.45 * module);
        let test_color = if rng.chance(0.5) { ral::YELLOW } else { Vec3::splat(0.5) };
        let test = part.material(finish::molded_batch(rng, test_color));
        let c = Vec3::new(pole_x(0), 0.3 * fh, df);
        part.add(
            test,
            &cylinder(3.0 * mm, -0.5 * mm, 1.5 * mm, 0.5 * mm, 24)
                .transformed(Affine3A::from_translation(c) * Affine3A::from_rotation_x(PI / 2.0)),
        );
    } else {
        for k in 0..poles {
            let c = pole_x(k);
            lever(&mut part, c - 0.5 * pocket_w + 0.4 * mm, c + 0.5 * pocket_w - 0.4 * mm);
        }
        if poles > 1 {
            let bar = cylinder(1.0 * mm, 0.0, width - module + pocket_w - if auxiliary { AUXILIARY } else { 0.0 }, 0.2 * mm, 12);
            let at = swing
                * Affine3A::from_translation(Vec3::new(pole_x(0) - 0.5 * pocket_w, 0.0, 11.0 * mm))
                * Affine3A::from_rotation_z(-PI / 2.0);
            part.add(toggle_m, &bar.transformed(at));
        }
    }
    let top = 0.5 * fh;
    let label_m = part.material(housing(rng, color * 0.86));
    let (lmin, lmax) = (Vec2::new(x0 + 1.0 * mm, top - 5.5 * mm), Vec2::new(x1 - 1.0 * mm, top - 1.2 * mm));
    label(&mut part, label_m, lmin, lmax, df);
    let mut tag = Print::new(lmax - lmin);
    tag.text(Vec2::ZERO, 2.2 * mm, 0.8 * (lmax.x - lmin.x), &format!("{}{}", if rcd { "Q" } else { "F" }, 1 + rng.below(40)), INK);
    tag.add(&mut part, Affine3A::from_translation(Vec3::new(0.5 * (lmin.x + lmax.x), 0.5 * (lmin.y + lmax.y), df + 0.15 * mm)), rng);
    let flag = part.material(finish::molded_batch(rng, if on { ral::RED } else { ral::GREEN }));
    let fx = pole_x(if rcd { poles / 2 - 1 } else { 0 });
    let window = part.material(Material::plastic(Vec3::splat(0.03), 0.4));
    label(&mut part, window, Vec2::new(fx - 2.6 * mm, y1 + 0.8 * mm), Vec2::new(fx + 2.6 * mm, y1 + 3.4 * mm), df);
    label(&mut part, flag, Vec2::new(fx - 2.0 * mm, y1 + 1.2 * mm), Vec2::new(fx + 2.0 * mm, y1 + 3.0 * mm), df + 0.05 * mm);
    let ink = ink_on(color);
    let brand = *rng.choose(&[ral::BLUE, ral::RED, INK, Vec3::new(0.0, 0.25, 0.12), ral::ORANGE * 0.7]);
    let series = type_code(rng, 2, 1);
    let mut print = Print::new(Vec2::new(width - 0.6 * mm, fh - 0.6 * mm));
    let local = |x: f32, y: f32| Vec2::new(x, y);
    let (fit, small) = (0.85 * module, 1.05 * mm);
    let volts = *rng.choose(&["230/400V", "240/415V", "230V"]);
    let capacity = *rng.choose(&["6000", "6000", "10000", "4500"]);
    let logo_pole = if rcd { poles - 1 } else { 0 };
    for k in 0..poles {
        let x = pole_x(k);
        if k == logo_pole {
            print.logo(local(x, y1 + 9.1 * mm), 2.0 * mm, &series[..2], brand, color, rng);
        }
        if rcd {
            if k == 0 {
                print.text(local(x + 4.6 * mm, 0.3 * fh), 1.6 * mm, 3.0 * mm, "T", ink);
                print.text(local(x, y0 - 2.5 * mm), 1.6 * mm, fit, "30mA", ink);
                print.text(local(x, y0 - 5.0 * mm), small, fit, "TYPE A", ink);
            }
            if k == poles - 1 {
                print.text(local(x, y1 + 5.3 * mm), 2.6 * mm, fit, &format!("{rating}A"), ink);
                print.text(local(x, y0 - 2.5 * mm), small, fit, volts, ink);
                symbol(&mut print, local(x, y0 - 7.5 * mm), 3.4 * mm, 2, 0, false, false, ink);
            }
            if toggled(k) {
                let side = 0.45 * module + 1.6 * mm;
                print.text(local(side, y1 - 1.6 * mm), 1.4 * mm, 2.4 * mm, "I", ink);
                print.text(local(side, y0 + 1.6 * mm), 1.4 * mm, 2.4 * mm, "O", ink);
            }
            continue;
        }
        print.text(local(x, y1 + 5.3 * mm), 3.0 * mm, fit, &format!("{curve}{rating}"), ink);
        let side = x + 0.5 * pocket_w + 1.6 * mm;
        print.text(local(side, y1 - 1.6 * mm), 1.4 * mm, 2.4 * mm, "I", ink);
        print.text(local(side, y0 + 1.6 * mm), 1.4 * mm, 2.4 * mm, "O", ink);
        print.text(local(x, y0 - 2.2 * mm), small, fit, volts, ink);
        let by = y0 - 5.4 * mm;
        let (bw, bh) = (0.5 * module, 2.3 * mm);
        let bx = x - 0.12 * module;
        print.frame(Vec2::new(bx - 0.5 * bw, by - 0.5 * bh), Vec2::new(bx + 0.5 * bw, by + 0.5 * bh), 0.18 * mm, ink);
        print.text(local(bx, by), 1.2 * mm, 0.8 * bw, capacity, ink);
        let cx = x + 0.3 * module;
        print.frame(Vec2::new(cx - 1.3 * mm, by - 0.5 * bh), Vec2::new(cx + 1.3 * mm, by + 0.5 * bh), 0.18 * mm, ink);
        print.text(local(cx, by), 1.2 * mm, 2.0 * mm, "3", ink);
        symbol(&mut print, local(x, y0 - 9.6 * mm), 3.2 * mm, 1, 0, false, true, ink);
    }
    if auxiliary {
        let x = x0 + 0.5 * AUXILIARY;
        print.text(local(x, 0.0), 1.2 * mm, 0.8 * AUXILIARY, "AUX", ink);
        symbol(&mut print, local(x, -6.0 * mm), 3.4 * mm, 1, 0, false, false, ink);
    }
    print.add(&mut part, Affine3A::from_translation(Vec3::new(0.0, 0.0, df)), rng);
    let mut xs = Vec::new();
    let (mut top_labels, mut bottom_labels) = (Vec::new(), Vec::new());
    if auxiliary {
        xs.push(x0 + 0.5 * AUXILIARY);
        top_labels.push("13".to_string());
        bottom_labels.push("14".to_string());
    }
    for k in 0..poles {
        xs.push(pole_x(k));
        if rcd && k == poles - 1 {
            top_labels.push("N".into());
            bottom_labels.push("N".into());
        } else {
            top_labels.push(format!("{}", 2 * k + 1));
            bottom_labels.push(format!("{}", 2 * k + 2));
        }
    }
    let top_labels: Vec<&str> = top_labels.iter().map(String::as_str).collect();
    let bottom_labels: Vec<&str> = bottom_labels.iter().map(String::as_str).collect();
    m.numbers(&mut part, rng, x0, x1, &xs, &top_labels, &bottom_labels, ink);
    let standard = if rcd { "IEC/EN 61008-1" } else { "IEC/EN 60898-1" };
    let lines =
        [format!("{series}{}", type_code(rng, 0, 2)), standard.to_string(), format!("{volts}~ 50/60HZ"), format!("ICN {capacity}A")];
    side_print(&mut part, rng, x1, ds, h, &lines, false, ink, Some((poles.min(2), 0, false, !rcd)));
    for k in 0..poles {
        latch(&mut part, housing_m, pole_x(k) - 0.5 * module, pole_x(k) + 0.5 * module, h);
    }
    part.hulls(m.hulls(x0, x1));
    part.hull_on(toggle, hull::cuboid(Vec3::new(xp, pivot_y - 8.0 * mm, df - 2.0 * mm), Vec3::new(x1, pivot_y + 8.0 * mm, df + 12.0 * mm)));
    part
}

pub fn contactor(rng: &mut Rng) -> Part {
    Contactor::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug)]
pub struct Contactor {
    pub rating: u32,
    pub coil: &'static str,
    pub color: Vec3,
    pub width: f32,
    pub height: f32,
    pub depth: f32,
    pub auxiliary: bool,
}

impl Contactor {
    pub fn sample(rng: &mut Rng) -> Self {
        let wide = rng.chance(0.4);
        let rating = if wide { *rng.choose(&[25, 32, 38]) } else { *rng.choose(&[9, 12, 18]) };
        let auxiliary = rng.chance(0.3);
        Self { auxiliary, ..Self::rated(rating, rng) }
    }

    pub fn rated(rating: u32, rng: &mut Rng) -> Self {
        let coil = *rng.choose(&["24 V DC", "230 V AC", "24 V AC", "110 V AC"]);
        let color = *rng.choose(&[ral::LIGHT_GRAY, ral::GRAY, ral::ANTHRACITE, Vec3::new(0.3, 0.32, 0.34), ral::WHITE]);
        let width = if rating > 18 { rng.range(&(54.0..56.0)) } else { 45.0 } * MM;
        let height = rng.range(&(74.0..90.0)) * MM;
        let depth = rng.range(&(75.0..100.0)) * MM;
        Self { rating, coil, color, width, height, depth, auxiliary: false }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        contactor_part(self, rng)
    }
}

fn contactor_part(s: &Contactor, rng: &mut Rng) -> Part {
    let Contactor { rating, coil, color, auxiliary, .. } = *s;
    let mut part = Part::new(
        "contactor",
        format!("Contactor 3P {rating} A AC-3, coil {coil}{}, IEC 60947-4-1", if auxiliary { ", auxiliary block 1 NO + 1 NC" } else { "" }),
    );
    let housing_m = part.material(housing(rng, color));
    let light = color.max_element() > 0.3;
    let front_color = if light { color * rng.range(&(0.82..0.95)) } else { color * rng.range(&(1.2..1.8)) + Vec3::splat(0.01) };
    let front = part.material(housing(rng, front_color));
    let screw = part.material(finish::zinc_plated(rng));
    let clamp = part.material(finish::tin(rng));
    let dark = part.material(Material::plastic(Vec3::splat(0.02), 0.6));
    let mm = MM;
    let (width, h, df) = (s.width, s.height, s.depth);
    let ds = df * rng.range(&(0.55..0.68));
    let fh = h * rng.range(&(0.45..0.6));
    let m = Modular::new(h, ds, fh, df, rng);
    let (x0, x1) = (-0.5 * width, 0.5 * width);
    let pitch = width / 4.0;
    let pocket_w = 0.62 * pitch;
    let xs: Vec<f32> = (0..4).map(|k| x0 + (k as f32 + 0.5) * pitch).collect();
    let pockets: Vec<(f32, f32, Vec<Vec2>)> = xs
        .iter()
        .map(|&c| (c - 0.5 * pocket_w, c + 0.5 * pocket_w, m.outline(Cuts { entries: true, wells: true, ..Default::default() })))
        .collect();
    part.add(housing_m, &sliced(&m.outline(Cuts::default()), x0, x1, &pockets, 0.8 * mm));
    for (a, b, _) in &pockets {
        m.terminal(&mut part, screw, clamp, *a, *b, true);
    }
    let ink = ink_on(color);
    m.numbers(&mut part, rng, x0, x1, &xs, &["1/L1", "3/L2", "5/L3", "A1"], &["2/T1", "4/T2", "6/T3", "A2"], ink);
    let fy = 0.5 * fh;
    let rise = rng.range(&(4.0..8.0)) * mm;
    let half = 0.32 * width;
    let face_z = df + rise;
    part.add(front, &rounded_box(Vec3::new(-half, -fy + 1.5 * mm, df - 1.0 * mm), Vec3::new(half, fy - 1.5 * mm, face_z), 1.6 * mm));
    part.hull(hull::cuboid(Vec3::new(-half, -fy + 1.5 * mm, df), Vec3::new(half, fy - 1.5 * mm, face_z)));
    for y in [fy - 5.0 * mm, fy - 9.0 * mm] {
        part.add(
            dark,
            &cuboid(
                Vec3::new(-half + 3.0 * mm, y - 1.0 * mm, face_z - 0.2 * mm),
                Vec3::new(half - 3.0 * mm, y + 1.0 * mm, face_z + 0.02 * mm),
            ),
        );
    }
    let (wy0, wy1) = (fy - 12.0 * mm - 0.2 * fh, fy - 12.0 * mm);
    let cw = 0.45 * half;
    part.add(dark, &rounded_box(Vec3::new(-cw, wy0, face_z - 0.2 * mm), Vec3::new(cw, wy1, face_z + 0.3 * mm), 0.6 * mm));
    let carrier_color = if rng.chance(0.5) { Vec3::splat(0.05) } else { ral::ORANGE * 0.7 };
    let carrier = part.material(housing(rng, carrier_color));
    part.add(
        carrier,
        &rounded_box(Vec3::new(-0.6 * cw, wy0 + 1.0 * mm, face_z), Vec3::new(0.6 * cw, wy1 - 1.0 * mm, face_z + 1.8 * mm), 0.5 * mm),
    );
    let block_h = 0.62 * fh;
    let print_top = if auxiliary { fy - 1.0 * mm - block_h - 1.0 * mm } else { wy0 - 1.0 * mm };
    let (pmin, pmax) = (Vec2::new(-half + 1.2 * mm, -fy + 2.7 * mm), Vec2::new(half - 1.2 * mm, print_top));
    let front_ink = ink_on(front_color);
    let brand = *rng.choose(&[ral::BLUE, ral::RED, Vec3::new(0.0, 0.25, 0.12), ral::ORANGE * 0.7, front_ink]);
    let size = pmax - pmin;
    let mut print = Print::new(size);
    let (pw, ph) = (size.x, size.y);
    let line = (0.11 * ph).clamp(1.2 * mm, 2.0 * mm);
    let code = format!("{}-{}{:02}", type_code(rng, 2, 1), type_code(rng, 1, 0), rating);
    print.logo(Vec2::new(-0.5 * pw + 0.17 * pw, 0.5 * ph - 0.9 * line), 1.4 * line, &code[..2], brand, front_color, rng);
    print.text(Vec2::new(0.2 * pw, 0.5 * ph - 0.9 * line), 1.0 * line, 0.55 * pw, &code, front_ink);
    let kw = match rating {
        0..=9 => "4KW",
        10..=12 => "5.5KW",
        13..=18 => "7.5KW",
        19..=25 => "11KW",
        26..=32 => "15KW",
        _ => "18.5KW",
    };
    let rows = [format!("{rating}A"), format!("AC-3 400V {kw}"), format!("ITH {}A UI 690V", rating + rating / 2 + 7)];
    for (k, row) in rows.iter().enumerate() {
        let y = 0.5 * ph - (2.8 + 1.7 * k as f32) * line;
        if y < -0.5 * ph + 3.0 * line {
            break;
        }
        print.text(Vec2::new(0.0, y), if k == 0 { 1.6 * line } else { 0.8 * line }, 0.9 * pw, row, front_ink);
    }
    let coil_label = format!("UC {}", coil.replace(' ', ""));
    let (cy, ch) = (-0.5 * ph + 1.2 * line, 1.9 * line);
    print.frame(Vec2::new(-0.5 * pw + 0.3 * mm, cy - 0.5 * ch), Vec2::new(-0.5 * pw + 0.55 * pw, cy + 0.5 * ch), 0.2 * mm, front_ink);
    print.text(Vec2::new(-0.5 * pw + 0.3 * mm + 0.275 * pw, cy), 0.9 * line, 0.5 * pw, &coil_label, front_ink);
    let sym = (0.3 * ph).min(0.2 * pw).min(2.4 * line);
    symbol(&mut print, Vec2::new(0.5 * pw - 0.95 * sym, cy), sym, 3, 0, true, false, front_ink);
    print.add(&mut part, Affine3A::from_translation(Vec3::new(0.5 * (pmin.x + pmax.x), 0.5 * (pmin.y + pmax.y), face_z)), rng);
    let mut corners = Print::new(Vec2::new(width - 2.0 * mm, fh - 2.0 * mm));
    let cx = 0.5 * (half + x1);
    for (y, name) in [(fy - 5.0 * mm, "A1"), (-fy + 5.0 * mm, "A2")] {
        corners.text(Vec2::new(cx, y), 1.8 * mm, x1 - half - 2.0 * mm, name, ink);
    }
    corners.add(&mut part, Affine3A::from_translation(Vec3::new(0.0, 0.0, df)), rng);
    if auxiliary {
        let bw = (width - 3.0 * mm).min(45.0 * MM);
        let depth = rng.range(&(28.0..36.0)) * mm;
        let block = Modular::new(block_h, 0.55 * depth, 0.5 * block_h, depth, rng).placed(face_z, fy - 1.0 * mm - 0.5 * block_h);
        let (bx0, bx1) = (-0.5 * bw, 0.5 * bw);
        let bxs = [-0.25 * bw, 0.25 * bw];
        let bpw = 0.3 * bw;
        let bpockets: Vec<(f32, f32, Vec<Vec2>)> = bxs
            .iter()
            .map(|&c| (c - 0.5 * bpw, c + 0.5 * bpw, block.outline(Cuts { entries: true, wells: true, ..Default::default() })))
            .collect();
        part.add(housing_m, &sliced(&block.outline(Cuts::default()), bx0, bx1, &bpockets, 0.6 * mm));
        for (a, b, _) in &bpockets {
            block.terminal(&mut part, screw, clamp, *a, *b, true);
        }
        block.numbers(&mut part, rng, bx0, bx1, &bxs, &["53", "61"], &["54", "62"], ink);
        let face = Vec2::new(bw - 2.0 * mm, 0.5 * block_h - 1.0 * mm);
        let mut print = Print::new(face);
        print.text(Vec2::new(0.0, 0.3 * face.y), 0.16 * face.y, 0.8 * face.x, &format!("{}-11", type_code(rng, 2, 1)), ink);
        symbol(&mut print, Vec2::new(0.1 * face.x, -0.15 * face.y), 0.45 * face.y, 2, 1, false, false, ink);
        print.add(&mut part, Affine3A::from_translation(Vec3::new(0.0, block.at.y, face_z + depth)), rng);
        part.hulls(block.hulls(bx0, bx1));
    }
    let lines = [
        code.clone(),
        "IEC/EN 60947-4-1".to_string(),
        format!("AC-3 220V {:.1}KW", rating as f32 * 0.25),
        format!("AC-3 400V {kw}"),
        format!("AC-3 690V {:.1}KW", rating as f32 * 0.75),
        format!("COIL {coil_label}"),
    ];
    side_print(&mut part, rng, x1, ds, h, &lines, false, ink, Some((3, 0, true, false)));
    latch(&mut part, housing_m, -6.0 * mm, 6.0 * mm, h);
    part.hulls(m.hulls(x0, x1));
    part
}

pub fn relay(rng: &mut Rng) -> Part {
    Relay::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug)]
pub struct Relay {
    pub slim: bool,
    pub coil: &'static str,
    pub contacts: &'static str,
    pub socket_color: Vec3,
    pub width: f32,
    pub height: f32,
}

impl Relay {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::new(rng.chance(0.35), rng)
    }

    pub fn new(slim: bool, rng: &mut Rng) -> Self {
        let coil = *rng.choose(&["24 V DC", "230 V AC", "24 V AC/DC", "12 V DC"]);
        let contacts = if slim { "1 CO" } else { *rng.choose(&["2 CO", "2 CO", "4 CO", "3 CO"]) };
        let socket_color = *rng.choose(&[ral::LIGHT_GRAY, ral::BLACK, ral::GRAY, Vec3::new(0.5, 0.5, 0.46)]);
        let width = if slim { 6.2 * MM } else { rng.range(&(15.5..31.0)) * MM };
        let height = if slim { rng.range(&(78.0..96.0)) } else { rng.range(&(68.0..82.0)) } * MM;
        Self { slim, coil, contacts, socket_color, width, height }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        relay_part(self, rng)
    }
}

fn relay_part(s: &Relay, rng: &mut Rng) -> Part {
    let Relay { slim, coil, contacts, socket_color, width, height: h } = *s;
    let mut part = Part::new("relay", format!("{} relay {contacts} {coil} on socket", if slim { "Slim interface" } else { "Plug-in" }));
    let socket_m = part.material(housing(rng, socket_color));
    let screw = part.material(finish::zinc_plated(rng));
    let clamp = part.material(finish::tin(rng));
    let mm = MM;
    let ds = rng.range(&(24.0..34.0)) * mm;
    let fh = h * if slim { rng.range(&(0.42..0.55)) } else { rng.range(&(0.45..0.55)) };
    let df = ds + rng.range(&(2.0..5.0)) * mm;
    let m = Modular::new(h, ds, fh, df, rng);
    let (x0, x1) = (-0.5 * width, 0.5 * width);
    let terminals = if slim { 1 } else { ((width / (7.5 * mm)) as u32).clamp(2, 4) };
    let pitch = width / terminals as f32;
    let xs: Vec<f32> = (0..terminals).map(|k| x0 + (k as f32 + 0.5) * pitch).collect();
    let pockets: Vec<(f32, f32, Vec<Vec2>)> = xs
        .iter()
        .map(|&c| {
            let half = if slim { 0.5 * width - 0.8 * mm } else { 0.32 * pitch };
            (c - half, c + half, m.outline(Cuts { entries: true, wells: true, ..Default::default() }))
        })
        .collect();
    part.add(socket_m, &sliced(&m.outline(Cuts::default()), x0, x1, &pockets, 0.4 * mm));
    for (a, b, _) in &pockets {
        m.terminal(&mut part, screw, clamp, *a, *b, rng.chance(0.5));
    }
    let n = terminals as usize;
    let (top, bottom): (&[&str], &[&str]) =
        if slim { (&["A1"], &["11"]) } else { (&["A1", "14", "24", "34"][..n], &["A2", "11", "21", "31"][..n]) };
    m.numbers(&mut part, rng, x0, x1, &xs, top, bottom, ink_on(socket_color));
    latch(&mut part, socket_m, x0, x1, h);
    part.hulls(m.hulls(x0, x1));
    let (rw, rh, rd) = if slim {
        (5.0 * mm, fh * rng.range(&(0.8..0.95)), rng.range(&(14.0..18.0)) * mm)
    } else {
        ((width - 2.0 * mm).min(28.0 * mm), (fh - 2.0 * mm).min(40.0 * mm), rng.range(&(28.0..38.0)) * mm)
    };
    let base_z = df;
    let clear_cover = !slim && rng.chance(0.6);
    let (cmin, cmax) = (Vec3::new(-0.5 * rw, -0.5 * rh, base_z), Vec3::new(0.5 * rw, 0.5 * rh, base_z + rd));
    let code = format!("{}{}", type_code(rng, 1, 2), if slim { ".1" } else { ".2" });
    let coil_label = coil.replace(' ', "");
    let ratings = if slim { "6A 250V" } else { *rng.choose(&["10A 250V", "6A 250V", "16A 250V"]) };
    let cover_ink = if clear_cover {
        let cover = part.material(finish::clear_pc(rng, Vec3::new(0.95, 0.96, 0.97)));
        part.add(cover, &rounded_box(cmin, cmax, 1.2 * mm));
        let base_m = part.material(housing(rng, ral::BLACK));
        part.add(base_m, &cuboid(cmin + Vec3::splat(0.6 * mm), Vec3::new(cmax.x - 0.6 * mm, cmax.y - 0.6 * mm, base_z + 4.0 * mm)));
        let copper = part.material(winding(rng));
        let coil_r = 0.3 * rw.min(rh);
        let coil_len = 0.55 * rd;
        let coil_at = Vec3::new(0.0, -0.18 * rh, base_z + 4.0 * mm);
        part.add(
            copper,
            &cylinder(coil_r, 0.0, coil_len, 0.6 * mm, 32)
                .transformed(Affine3A::from_translation(coil_at) * Affine3A::from_rotation_x(PI / 2.0)),
        );
        let steel = part.material(finish::zinc_plated(rng));
        part.add(
            steel,
            &cuboid(
                Vec3::new(-0.6 * coil_r, coil_at.y + coil_r, base_z + 4.0 * mm),
                Vec3::new(0.6 * coil_r, coil_at.y + coil_r + 1.5 * mm, base_z + coil_len + 6.0 * mm),
            ),
        );
        let contact = part.material(finish::tin(rng));
        for k in 0..2 {
            let x = (k as f32 - 0.5) * 0.45 * rw;
            part.add(
                contact,
                &cuboid(Vec3::new(x - 0.4 * mm, 0.12 * rh, base_z + 4.0 * mm), Vec3::new(x + 0.4 * mm, 0.4 * rh, base_z + 0.75 * rd)),
            );
        }
        INK
    } else {
        let color = if slim { Vec3::splat(0.03) } else { *rng.choose(&[ral::BLACK, ral::GRAY, Vec3::new(0.1, 0.12, 0.25)]) };
        let cover = part.material(housing(rng, color));
        part.add(cover, &rounded_box(cmin, cmax, 0.8 * mm));
        ink_on(color)
    };
    part.hull(hull::cuboid(cmin, cmax));
    if !slim {
        let face = Vec2::new(rw - 2.0 * mm, rh - 10.0 * mm);
        let mut print = Print::new(face);
        let line = (0.09 * face.y).min(0.13 * face.x).clamp(1.0 * mm, 1.8 * mm);
        print.text(Vec2::new(0.0, 0.5 * face.y - line), 1.2 * line, 0.9 * face.x, &code, cover_ink);
        print.text(Vec2::new(0.0, 0.5 * face.y - 2.8 * line), line, 0.9 * face.x, &coil_label, cover_ink);
        print.text(Vec2::new(0.0, 0.5 * face.y - 4.3 * line), 0.8 * line, 0.9 * face.x, ratings, cover_ink);
        let poles = contacts[..1].parse::<u32>().unwrap_or(2).min(((face.x / (0.45 * 0.3 * face.y)) as u32).max(1));
        symbol(&mut print, Vec2::new(0.1 * face.x, -0.25 * face.y), (0.3 * face.y).min(0.5 * face.x), poles, 0, false, false, cover_ink);
        print.add(&mut part, Affine3A::from_translation(Vec3::new(0.0, -4.0 * mm, cmax.z)), rng);
        let test_color = *rng.choose(&[ral::ORANGE * 0.8, ral::YELLOW, ral::BLUE, ral::RED]);
        let test = part.material(finish::molded_batch(rng, test_color));
        part.add(
            test,
            &rounded_box(
                Vec3::new(-2.5 * mm, 0.5 * rh - 7.0 * mm, cmax.z - 0.5 * mm),
                Vec3::new(2.5 * mm, 0.5 * rh - 3.0 * mm, cmax.z + 1.2 * mm),
                0.6 * mm,
            ),
        );
        leds(&mut part, rng, 0.5 * rw - 2.2 * mm, 0.5 * rh - 4.0 * mm, cmax.z, 1, 1.5 * mm);
        let clip_finish = if rng.chance(0.5) { finish::stainless(rng, Grain::U) } else { finish::molded_batch(rng, socket_color * 0.8) };
        let wire_r = 0.6 * mm;
        let path = [
            Vec3::new(0.0, -0.5 * fh + 1.0 * mm, base_z + 1.0 * mm),
            Vec3::new(0.0, -0.5 * rh - 1.0 * mm, cmax.z - 2.0 * mm),
            Vec3::new(0.0, -0.5 * rh + 2.0 * mm, cmax.z + 0.8 * mm),
        ];
        let loop_w = 0.6 * rw;
        let clip: Vec<Vec3> = [-1.0, 1.0].iter().flat_map(|&s| path.iter().map(move |p| Vec3::new(s * 0.5 * loop_w, p.y, p.z))).collect();
        let clip = [clip[0], clip[1], clip[2], clip[5], clip[4], clip[3]];
        let swing = Joint::revolute("clip", 0, 0, Vec3::X, path[0], 0.0..1.3).spread(0.5).held();
        let link = part.joint("clip", swing);
        let clip_m = part.material_on(link, clip_finish);
        part.add(clip_m, &route::round(&clip, wire_r));
        part.hull_on(
            link,
            clip.iter()
                .flat_map(|&p| [-1.0, 1.0].into_iter().flat_map(move |s| [Vec3::X, Vec3::Y, Vec3::Z].map(|d| p + d * s * wire_r)))
                .collect(),
        );
    } else {
        let lever = part.material(housing(rng, Vec3::splat(0.05)));
        part.add(
            lever,
            &rounded_box(
                Vec3::new(-0.5 * rw, cmax.y - 1.0 * mm, base_z),
                Vec3::new(0.5 * rw, cmax.y + 4.0 * mm, cmax.z - 2.0 * mm),
                0.8 * mm,
            ),
        );
        leds(&mut part, rng, 0.0, 0.5 * rh - 6.0 * mm, cmax.z, 1, 1.6 * mm);
        let face = Vec2::new(rh - 4.0 * mm, rd - 3.0 * mm);
        for side in [-1.0f32, 1.0] {
            let mut print = Print::new(face);
            print.text(Vec2::new(0.0, 0.2 * face.y), 0.22 * face.y, 0.8 * face.x, &code, cover_ink);
            print.text(Vec2::new(0.0, -0.2 * face.y), 0.17 * face.y, 0.8 * face.x, &format!("{coil_label} {ratings}"), cover_ink);
            let at = Affine3A::from_translation(Vec3::new(side * 0.5 * rw, 0.0, base_z + 0.5 * rd))
                * Affine3A::from_rotation_y(side * FRAC_PI_2)
                * Affine3A::from_rotation_z(side * FRAC_PI_2);
            print.add(&mut part, at, rng);
        }
    }
    part
}

pub fn plc_module(rng: &mut Rng) -> Part {
    PlcModule::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug)]
pub struct PlcModule {
    pub cpu: bool,
    pub function: &'static str,
    pub channels: u32,
    pub color: Vec3,
    pub width: f32,
    pub height: f32,
    pub depth: f32,
}

impl PlcModule {
    pub fn sample(rng: &mut Rng) -> Self {
        let cpu = rng.chance(0.3);
        let width = if cpu { rng.range(&(70.0..130.0)) } else { *rng.choose(&[12.5, 15.0, 20.0, 25.0, 35.0, 45.0]) } * MM;
        let channels = if cpu { 14 } else { *rng.choose(&[4, 8, 8, 16]) };
        let function = if cpu { "CPU" } else { *rng.choose(&["digital input", "digital output", "analog input", "analog output"]) };
        let color = *rng.choose(&[ral::ANTHRACITE, ral::LIGHT_GRAY, ral::GRAY, Vec3::new(0.2, 0.22, 0.24), ral::WHITE]);
        let height = rng.range(&(95.0..130.0)) * MM;
        let depth = rng.range(&(60.0..80.0)) * MM;
        Self { cpu, function, channels, color, width, height, depth }
    }

    pub fn io_module(&self, rng: &mut Rng) -> Self {
        let width = *rng.choose(&[12.5, 15.0, 20.0, 25.0, 35.0, 45.0]) * MM;
        let channels = *rng.choose(&[4, 8, 8, 16]);
        let function = *rng.choose(&["digital input", "digital output", "analog input", "analog output"]);
        Self { cpu: false, function, channels, width, ..*self }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        plc(self, rng)
    }
}

fn matrix_code(print: &mut Print, at: Vec2, size: f32, ink: Vec3, rng: &mut Rng) {
    let n = 12;
    let cell = size / n as f32;
    let o = at - Vec2::splat(0.5 * size);
    for i in 0..n {
        for j in 0..n {
            let on = if i == 0 || j == 0 {
                true
            } else if i == n - 1 {
                j % 2 == 0
            } else if j == n - 1 {
                i % 2 == 1
            } else {
                rng.chance(0.5)
            };
            if on {
                let p = o + Vec2::new(i as f32, j as f32) * cell;
                print.rect(p, p + Vec2::splat(cell), ink);
            }
        }
    }
}

fn plc(s: &PlcModule, rng: &mut Rng) -> Part {
    let PlcModule { cpu, channels, color, width, .. } = *s;
    let short = match s.function {
        "digital input" => "DI",
        "digital output" => "DQ",
        "analog input" => "AI",
        "analog output" => "AQ",
        _ => "CPU",
    };
    let kind = if cpu { "CPU".to_string() } else { format!("{} {channels}×24 V DC", s.function) };
    let mut part = Part::new("plc_module", format!("PLC {kind} module, {:.1} mm", width / MM));
    let housing_m = part.material(housing(rng, color));
    let plug_color = if rng.chance(0.5) { Vec3::new(0.08, 0.3, 0.12) } else { color * 0.7 };
    let plug_m = part.material(housing(rng, plug_color));
    let hole_m = part.material(Material::plastic(Vec3::splat(0.015), 0.8));
    let tab_color = if rng.chance(0.6) { ral::ORANGE * 0.8 } else { Vec3::splat(0.6) };
    let tab_m = part.material(finish::molded_batch(rng, tab_color));
    let mm = MM;
    let (h, df) = (s.height, s.depth);
    let ds = df - rng.range(&(10.0..25.0)) * mm;
    let fh = h * rng.range(&(0.55..0.7));
    let m = Modular::new(h, ds, fh, df, rng);
    let (x0, x1) = (-0.5 * width, 0.5 * width);
    let vents: Vec<(f32, f32, Vec<Vec2>)> = {
        let n = ((width - 6.0 * mm) / (3.0 * mm)) as u32;
        (0..n)
            .map(|k| {
                let a = x0 + 3.0 * mm + k as f32 * 3.0 * mm;
                (a, a + 1.4 * mm, m.outline(Cuts { vents: true, ..Default::default() }))
            })
            .collect()
    };
    part.add(housing_m, &sliced(&m.outline(Cuts::default()), x0, x1, &vents, 0.6 * mm));
    let shoulder = 0.5 * (h - fh);
    let plug_h = shoulder - 3.0 * mm;
    let plug_d = rng.range(&(10.0..16.0)) * mm;
    let per_row = ((width - 2.0 * mm) / (5.0 * mm)).floor().max(1.0) as u32;
    let plug_ink = ink_on(plug_color);
    for s in [-1.0f32, 1.0] {
        let yc = s * (0.5 * fh + 0.5 * shoulder);
        let (min, max) =
            (Vec3::new(x0 + 0.8 * mm, yc - 0.5 * plug_h, ds - 0.5 * mm), Vec3::new(x1 - 0.8 * mm, yc + 0.5 * plug_h, ds + plug_d));
        part.add(plug_m, &rounded_box(min, max, 1.0 * mm));
        let pitch = (max.x - min.x) / per_row as f32;
        let mut print = Print::new(Vec2::new(max.x - min.x - 1.0 * mm, plug_h - 1.0 * mm));
        for k in 0..per_row {
            let x = min.x + (k as f32 + 0.5) * pitch;
            let hw = (0.3 * pitch).min(1.6 * mm);
            let (y_hole, y_tab) = (yc + s * 0.18 * plug_h, yc - s * 0.22 * plug_h);
            part.add(
                hole_m,
                &cuboid(Vec3::new(x - hw, y_hole - 1.4 * mm, max.z - 0.6 * mm), Vec3::new(x + hw, y_hole + 1.4 * mm, max.z + 0.02 * mm)),
            );
            part.add(
                tab_m,
                &rounded_box(
                    Vec3::new(x - 0.7 * hw, y_tab - 1.2 * mm, max.z - 0.6 * mm),
                    Vec3::new(x + 0.7 * hw, y_tab + 1.2 * mm, max.z + 0.6 * mm),
                    0.3 * mm,
                ),
            );
            let number = if s > 0.0 { k + 1 } else { per_row + k + 1 };
            print.text(
                Vec2::new(x, s * 0.4 * plug_h),
                (0.11 * plug_h).clamp(0.9 * mm, 1.4 * mm),
                0.9 * pitch,
                &number.to_string(),
                plug_ink,
            );
        }
        print.add(&mut part, Affine3A::from_translation(Vec3::new(0.0, yc, max.z)), rng);
        part.hull(hull::cuboid(min, max));
    }
    let fy = 0.5 * fh;
    let ink = ink_on(color);
    let led_count = if cpu { 3 } else { (channels as f32 * if width < 20.0 * mm { 0.5 } else { 1.0 }).min(16.0) as u32 };
    let led_size = (0.12 * width).clamp(1.2 * mm, 2.0 * mm);
    let led_x = x0 + 0.25 * width.min(25.0 * mm);
    let led_top = fy - 5.0 * mm;
    let led_count = led_count.min(((fh - 10.0 * mm) / (2.0 * led_size)) as u32);
    leds(&mut part, rng, led_x, led_top, df, led_count, led_size);
    let plate_x0 = x0 + 0.45 * width.min(25.0 * mm);
    let plate_y0 = if cpu { -fy + 20.0 * mm } else { -fy + 4.0 * mm };
    let (pmin, pmax) = (Vec2::new(plate_x0, plate_y0), Vec2::new(x1 - 1.5 * mm, fy - 4.0 * mm));
    let label_m = part.material(housing(rng, Vec3::splat(0.85)));
    label(&mut part, label_m, pmin, pmax, df);
    let mut face = Print::new(Vec2::new(width - 1.0 * mm, fh - 1.0 * mm));
    let gap = plate_x0 - led_x - 0.5 * led_size;
    if gap > 1.4 * mm && !cpu {
        for k in 0..led_count {
            let at = Vec2::new(led_x + 0.5 * led_size + 0.5 * gap, led_top - k as f32 * 2.0 * led_size);
            face.text(at, (0.7 * led_size).min(1.2 * mm), 0.9 * gap, &k.to_string(), ink);
        }
    }
    let brand = *rng.choose(&[ral::BLUE, Vec3::new(0.0, 0.3, 0.3), ral::ORANGE * 0.7, ral::RED]);
    if cpu {
        let dark = part.material(Material::plastic(Vec3::splat(0.015), 0.6));
        part.add(
            dark,
            &cuboid(Vec3::new(x1 - 26.0 * mm, -fy + 17.2 * mm, df - 0.3 * mm), Vec3::new(x1 - 6.0 * mm, -fy + 18.6 * mm, df + 0.05 * mm)),
        );
        let shell = part.material(finish::tin(rng));
        for k in 0..rng.count(&(1..3)) {
            let c = Vec3::new(x1 - 12.0 * mm - k as f32 * 18.0 * mm, -fy + 7.5 * mm, df);
            part.add(shell, &cuboid(c + Vec3::new(-8.0 * mm, -6.5 * mm, -10.0 * mm), c + Vec3::new(8.0 * mm, 6.5 * mm, 0.4 * mm)));
            part.add(hole_m, &cuboid(c + Vec3::new(-6.0 * mm, -4.0 * mm, 0.0), c + Vec3::new(6.0 * mm, 4.5 * mm, 0.45 * mm)));
            part.add(hole_m, &cuboid(c + Vec3::new(-2.5 * mm, -5.5 * mm, 0.0), c + Vec3::new(2.5 * mm, -3.9 * mm, 0.45 * mm)));
            face.text(Vec2::new(c.x, c.y + 7.6 * mm), 1.1 * mm, 12.0 * mm, &format!("X1 P{}", k + 1), ink);
        }
    }
    face.add(&mut part, Affine3A::from_translation(Vec3::new(0.0, 0.0, df)), rng);
    let size = pmax - pmin - Vec2::splat(1.0 * mm);
    let along = size.x < 18.0 * mm;
    let (pw, ph) = if along { (size.y, size.x) } else { (size.x, size.y) };
    let mut print = Print::new(Vec2::new(pw, ph));
    let line = (0.12 * ph).clamp(1.0 * mm, 2.4 * mm);
    let code = format!("{}{}-{}", type_code(rng, 2, 3), if cpu { "C" } else { "" }, type_code(rng, 1, 2));
    let title = if cpu { format!("CPU {}", type_code(rng, 0, 4)) } else { format!("{short} {channels}X24VDC") };
    if along {
        print.text(Vec2::new(0.5 * pw - 0.25 * pw, 0.15 * ph), line, 0.45 * pw, &title, INK);
        print.text(Vec2::new(0.5 * pw - 0.25 * pw, -0.25 * ph), 0.7 * line, 0.45 * pw, &code, INK);
        let q = (0.85 * ph).min(8.0 * mm);
        matrix_code(&mut print, Vec2::new(-0.5 * pw + 0.7 * q, 0.0), q, INK, rng);
        print.rect(
            Vec2::new(-0.5 * pw + 1.5 * q, -0.5 * ph + 0.3 * mm),
            Vec2::new(-0.5 * pw + 1.5 * q + 0.6 * mm, 0.5 * ph - 0.3 * mm),
            brand,
        );
    } else {
        print.logo(Vec2::new(-0.25 * pw, 0.5 * ph - 1.5 * line), 1.4 * line, &code[..2], brand, Vec3::splat(0.85), rng);
        print.text(Vec2::new(0.0, 0.5 * ph - 3.6 * line), 1.2 * line, 0.9 * pw, &title, INK);
        print.text(Vec2::new(0.0, 0.5 * ph - 5.2 * line), 0.7 * line, 0.9 * pw, &code, INK);
        if cpu {
            for (k, name) in ["RUN/STOP", "ERROR", "MAINT"].iter().enumerate() {
                let y = led_top - k as f32 * 2.0 * led_size - 0.5 * (pmin.y + pmax.y);
                if y.abs() < 0.5 * ph - line {
                    print.text(Vec2::new(-0.5 * pw + 0.2 * pw, y), 0.6 * line, 0.38 * pw, name, INK);
                }
            }
        }
        let q = (0.3 * pw).min(0.25 * ph).min(10.0 * mm);
        matrix_code(&mut print, Vec2::new(0.5 * pw - 0.7 * q, -0.5 * ph + 0.7 * q), q, INK, rng);
    }
    let turn = if along { Affine3A::from_rotation_z(FRAC_PI_2) } else { Affine3A::IDENTITY };
    print.add(
        &mut part,
        Affine3A::from_translation(Vec3::new(0.5 * (pmin.x + pmax.x), 0.5 * (pmin.y + pmax.y), df + 0.15 * mm)) * turn,
        rng,
    );
    let lines = [code.clone(), title.clone(), "24V DC".to_string(), format!("FS:{:02}", rng.below(20)), "IEC 61131-2".to_string()];
    side_print(&mut part, rng, x1, ds, h, &lines, true, INK, None);
    latch(&mut part, housing_m, x0, x1, h);
    part.hulls(m.hulls(x0, x1));
    part
}

pub fn power_supply(rng: &mut Rng) -> Part {
    PowerSupply::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug)]
pub struct PowerSupply {
    pub watts: u32,
    pub volts: u32,
    pub metal: bool,
    pub color: Vec3,
    pub width: f32,
    pub height: f32,
    pub depth: f32,
}

impl PowerSupply {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::rated(*rng.choose(&[15, 30, 60, 60, 100, 120, 240, 480]), rng)
    }

    pub fn rated(watts: u32, rng: &mut Rng) -> Self {
        let volts = *rng.choose(&[5, 12, 24, 24, 24, 48]);
        let metal = watts >= 120 && rng.chance(0.6);
        let color = *rng.choose(&[ral::LIGHT_GRAY, ral::GRAY, ral::ANTHRACITE, ral::WHITE]);
        let modules = match watts {
            0..=30 => rng.count(&(1..3)),
            31..=100 => rng.count(&(2..5)),
            _ => rng.count(&(3..6)),
        };
        let width = modules as f32 * 18.0 * MM + if metal { rng.range(&(10.0..25.0)) * MM } else { 0.0 };
        let height = rng.range(&(90.0..125.0)) * MM;
        let depth = rng.range(&(55.0..125.0)) * MM;
        Self { watts, volts, metal, color, width, height, depth }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        supply(self, rng)
    }
}

fn supply(s: &PowerSupply, rng: &mut Rng) -> Part {
    let PowerSupply { watts, volts, metal, width, .. } = *s;
    let mut part = Part::new(
        "power_supply",
        format!("Power supply {volts} V DC {watts} W, DIN rail, {} housing", if metal { "aluminium" } else { "plastic" }),
    );
    let color = if metal { Vec3::splat(0.55) } else { s.color };
    let housing_m = part.material(if metal { finish::blasted_aluminium(rng) } else { housing(rng, color) });
    let front_color = if metal { Vec3::splat(0.04) } else { color * 0.75 };
    let front_m = part.material(housing(rng, front_color));
    let screw = part.material(finish::zinc_plated(rng));
    let clamp = part.material(finish::tin(rng));
    let mm = MM;
    let (h, df) = (s.height, s.depth);
    let ds = df - rng.range(&(12.0..28.0)) * mm;
    let fh = if metal { h * rng.range(&(0.7..0.85)) } else { 45.0 * mm };
    let m = Modular::new(h, ds, fh, df, rng);
    let (x0, x1) = (-0.5 * width, 0.5 * width);
    let terminals = ((width / (7.5 * mm)) as u32).clamp(2, 6);
    let pitch = width / terminals as f32;
    let xs: Vec<f32> = (0..terminals).map(|k| x0 + (k as f32 + 0.5) * pitch).collect();
    let pockets: Vec<(f32, f32, Vec<Vec2>)> = xs
        .iter()
        .map(|&c| (c - 0.3 * pitch, c + 0.3 * pitch, m.outline(Cuts { entries: true, wells: true, ..Default::default() })))
        .collect();
    let full = m.outline(Cuts { vents: true, hat_vents: !metal, ..Default::default() });
    part.add(housing_m, &sliced(&full, x0, x1, &pockets, 0.6 * mm));
    for (a, b, _) in &pockets {
        m.terminal(&mut part, screw, clamp, *a, *b, rng.chance(0.5));
    }
    let n = terminals as usize;
    let top: Vec<&str> = (0..n).map(|k| if k < n / 2 { "+" } else { "-" }).collect();
    let bottom: Vec<&str> = (0..n).map(|k| ["L", "N", "PE"].get(k).copied().unwrap_or("")).collect();
    m.numbers(&mut part, rng, x0, x1, &xs, &top, &bottom, if metal { INK } else { ink_on(color) });
    let fy = 0.5 * fh;
    let (fmin, fmax) = (Vec2::new(x0 + 1.5 * mm, -fy + 2.0 * mm), Vec2::new(x1 - 1.5 * mm, fy - 2.0 * mm));
    part.add(front_m, &rounded_box(fmin.extend(df - 1.0 * mm), fmax.extend(df + 0.6 * mm), 0.8 * mm));
    let pot_color = if rng.chance(0.5) { ral::BLUE } else { Vec3::splat(0.65) };
    let pot = part.material(finish::molded_batch(rng, pot_color));
    let pot_at = Vec3::new(x0 + 0.3 * width, fy - 8.0 * mm, df + 0.4 * mm);
    part.add(
        pot,
        &slotted_head(2.2 * mm, 1.2 * mm, false).transformed(Affine3A::from_translation(pot_at) * Affine3A::from_rotation_x(PI / 2.0)),
    );
    let led_y = fy - 14.0 * mm;
    leds(&mut part, rng, x0 + 0.3 * width, led_y, df + 0.6 * mm, 1, 1.8 * mm);
    let (lmin, lmax) = (Vec2::new(x0 + 3.0 * mm, -fy + 4.0 * mm), Vec2::new(x1 - 3.0 * mm, -fy + 4.0 * mm + 0.3 * fh));
    let label_m = part.material(housing(rng, Vec3::splat(0.8)));
    label(&mut part, label_m, lmin, lmax, df + 0.6 * mm);
    let front_ink = ink_on(front_color);
    let amps = watts as f32 / volts as f32;
    let output = format!("{volts}V {}A", if amps < 10.0 { format!("{amps:.1}") } else { format!("{amps:.0}") });
    let size = fmax - fmin;
    let mut print = Print::new(size);
    let o = 0.5 * (fmin + fmax);
    let side = x0 + 0.3 * width + 3.0 * mm;
    let room = x1 - 2.0 * mm - side;
    let small = 1.1 * mm;
    if room > 3.0 * mm {
        print.text(Vec2::new(side + 0.5 * room, pot_at.y) - o, small, room, "ADJ", front_ink);
        print.text(Vec2::new(side + 0.5 * room, led_y) - o, small, room, "DC OK", front_ink);
    }
    let brand = *rng.choose(&[ral::BLUE, ral::RED, Vec3::new(0.0, 0.3, 0.12), ral::ORANGE * 0.7, front_ink]);
    let code = type_code(rng, 3, 3);
    let mid = 0.5 * (led_y - 3.0 * mm + lmax.y);
    let line = (0.12 * (led_y - lmax.y)).clamp(1.0 * mm, 2.4 * mm);
    print.text(Vec2::new(0.0, mid + 0.9 * line - o.y), 1.3 * line, 0.85 * size.x, &output, front_ink);
    print.logo(Vec2::new(0.0, mid - 1.1 * line - o.y), line, &code[..2], brand, front_color, rng);
    print.add(&mut part, Affine3A::from_translation(o.extend(df + 0.6 * mm)), rng);
    let size = lmax - lmin - Vec2::splat(1.0 * mm);
    let mut label_print = Print::new(size);
    let line = (0.2 * size.y).min(1.6 * mm);
    let rows = [code.clone(), format!("IN 100-240VAC {:.1}A", watts as f32 / 100.0 + 0.3), format!("OUT {volts}VDC {watts}W")];
    for (k, row) in rows.iter().enumerate() {
        label_print.text(Vec2::new(0.0, (1.0 - k as f32) * 1.5 * line), line, 0.92 * size.x, row, INK);
    }
    label_print.add(&mut part, Affine3A::from_translation((0.5 * (lmin + lmax)).extend(df + 0.75 * mm)), rng);
    let lines = [
        code.clone(),
        "INPUT 100-240V AC 50/60HZ".to_string(),
        format!("{:.1}A", watts as f32 / 100.0 + 0.3),
        format!("OUTPUT {output} DC"),
        format!("{watts}W TA -25 TO +70C"),
        "IEC/EN 62368-1".to_string(),
    ];
    side_print(&mut part, rng, x1, ds, h, &lines, true, INK, None);
    latch(&mut part, if metal { front_m } else { housing_m }, -9.0 * mm, 9.0 * mm, h);
    part.hulls(m.hulls(x0, x1));
    part
}
