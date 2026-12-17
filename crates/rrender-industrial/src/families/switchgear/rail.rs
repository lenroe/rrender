use std::f32::consts::FRAC_PI_2;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;

use crate::families::electrical::{INK, Print, TerminalBlock, TerminalFunction, ink_on, ral, slotted_head};
use crate::mesh::{Corner, Shape, cylinder, extrude_x, rounded, rounded_box, tube};
use crate::metric::{self, MM};
use crate::{Joint, Part, finish, hull};

const FLANGE_EDGE: f32 = 17.5 * MM;
const HOOK_OUT: f32 = 18.6 * MM;
const HOOK_IN: f32 = 16.0 * MM;
const LIP_TOP: f32 = -1.6 * MM;
const LIP_BOTTOM: f32 = -2.6 * MM;

#[derive(Default)]
struct Outline(Vec<(Vec2, Corner)>);

impl Outline {
    fn at(&mut self, z: f32, y: f32, c: Corner) -> &mut Self {
        self.0.push((Vec2::new(z, y), c));
        self
    }

    fn hook(&mut self, s: f32) -> &mut Self {
        let sharp = Corner::Sharp;
        let round = Corner::Fillet(0.3 * MM);
        if s < 0.0 {
            self.at(0.0, -HOOK_OUT, round)
                .at(LIP_BOTTOM, -HOOK_OUT, round)
                .at(LIP_BOTTOM, -HOOK_IN, Corner::Chamfer(0.4 * MM))
                .at(LIP_TOP, -HOOK_IN, sharp)
                .at(LIP_TOP, -FLANGE_EDGE - 0.3 * MM, sharp)
                .at(0.0, -FLANGE_EDGE - 0.3 * MM, sharp)
        } else {
            self.at(0.0, FLANGE_EDGE + 0.3 * MM, sharp)
                .at(LIP_TOP, FLANGE_EDGE + 0.3 * MM, sharp)
                .at(LIP_TOP, HOOK_IN, Corner::Chamfer(0.4 * MM))
                .at(LIP_BOTTOM, HOOK_IN, round)
                .at(LIP_BOTTOM, HOOK_OUT, round)
                .at(0.0, HOOK_OUT, round)
        }
    }

    fn notch(&mut self, a: Vec2, b: Vec2, inward: Vec2, depth: f32) -> &mut Self {
        let s = Corner::Sharp;
        let (ia, ib) = (a + inward * depth, b + inward * depth);
        self.at(a.x, a.y, s).at(ia.x, ia.y, s).at(ib.x, ib.y, s).at(b.x, b.y, s)
    }

    fn points(&self) -> Vec<Vec2> {
        let (p, c): (Vec<Vec2>, Vec<Corner>) = self.0.iter().copied().unzip();
        rounded(&p, &c, true)
    }
}

fn block_outline(length: f32, height: f32, step: f32) -> Vec<Vec2> {
    let (l, ridge) = (0.5 * length, 0.32 * length);
    let (f, s) = (Corner::Fillet(1.0 * MM), Corner::Sharp);
    let mut o = Outline::default();
    o.at(0.0, -17.0 * MM, Corner::Fillet(0.6 * MM))
        .at(0.0, 17.0 * MM, Corner::Fillet(0.6 * MM))
        .at(5.0 * MM, 17.0 * MM, s)
        .at(5.0 * MM, l - 4.0 * MM, f)
        .at(9.0 * MM, l, f)
        .at(step - 4.0 * MM, l, f)
        .at(step, l - 3.0 * MM, f)
        .at(step, ridge, Corner::Fillet(0.5 * MM))
        .at(height, 0.6 * ridge, f)
        .at(height, -0.6 * ridge, f)
        .at(step, -ridge, Corner::Fillet(0.5 * MM))
        .at(step, -l + 3.0 * MM, f)
        .at(step - 4.0 * MM, -l, f)
        .at(9.0 * MM, -l, f)
        .at(5.0 * MM, -l + 4.0 * MM, f)
        .at(5.0 * MM, -17.0 * MM, s);
    o.points()
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EndBracketStyle {
    Screw,
    Snap,
    Steel,
}

#[derive(Clone, Copy, Debug)]
pub struct EndBracket {
    pub style: EndBracketStyle,
    pub width: f32,
    pub length: f32,
    pub height: f32,
    pub color: Vec3,
    pub marker_groove: bool,
}

impl EndBracket {
    pub fn sample(rng: &mut Rng) -> Self {
        let style = match rng.below(10) {
            0..=3 => EndBracketStyle::Screw,
            4..=7 => EndBracketStyle::Snap,
            _ => EndBracketStyle::Steel,
        };
        Self::new(style, rng)
    }

    pub fn new(style: EndBracketStyle, rng: &mut Rng) -> Self {
        let color = *rng.choose(&[ral::LIGHT_GRAY, Vec3::new(0.5, 0.5, 0.46), ral::GRAY, ral::BLACK]);
        let (width, length, height) = match style {
            EndBracketStyle::Screw => (rng.range(&(8.0..10.0)), rng.range(&(44.0..52.0)), rng.range(&(30.0..38.0))),
            EndBracketStyle::Snap => (rng.range(&(8.0..10.0)), rng.range(&(42.0..56.0)), rng.range(&(32.0..45.0))),
            EndBracketStyle::Steel => (*rng.choose(&[1.5, 2.0]), rng.range(&(42.0..46.0)), rng.range(&(26.0..34.0))),
        };
        Self { style, width: width * MM, length: length * MM, height: height * MM, color, marker_groove: rng.chance(0.6) }
    }

    pub fn width(&self) -> f32 {
        match self.style {
            EndBracketStyle::Steel => self.width + self.foot(),
            _ => self.width,
        }
    }

    fn foot(&self) -> f32 {
        7.0 * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        match self.style {
            EndBracketStyle::Steel => steel_bracket(self, rng),
            _ => molded_bracket(self, rng),
        }
    }
}

pub fn end_bracket(rng: &mut Rng) -> Part {
    EndBracket::sample(rng).build(rng)
}

fn molded_bracket(s: &EndBracket, rng: &mut Rng) -> Part {
    let screw = s.style == EndBracketStyle::Screw;
    let mut part = Part::new(
        "end_bracket",
        format!("End bracket TS35, {}, {} mm wide", if screw { "screw clamp" } else { "screwless snap-on" }, metric::mm(s.width, 1)),
    );
    let body = part.material(finish::molded_batch(rng, s.color));
    let (w, l, h) = (s.width, 0.5 * s.length, s.height);
    let (f, sharp) = (Corner::Fillet(1.0 * MM), Corner::Sharp);
    let low = if screw { 0.4 * h } else { 0.3 * h };
    let top = if screw { 0.3 * l } else { 0.22 * l };
    let well_y = -0.62 * l;
    let well = (2.3 * MM, 0.32 * h);
    let outline = |cut: bool| {
        let mut o = Outline::default();
        o.at(0.0, -l, Corner::Fillet(0.8 * MM));
        o.hook(-1.0);
        if !screw && cut {
            o.notch(Vec2::new(0.0, -3.0 * MM), Vec2::new(0.0, 3.0 * MM), Vec2::X, 2.0 * MM);
        }
        o.hook(1.0);
        o.at(0.0, l, Corner::Fillet(0.8 * MM));
        if screw {
            o.at(low, l, f);
            o.at(low + 0.15 * h, top + 2.0 * MM, f).at(h, top, f);
        } else {
            o.at(0.85 * h, l, f).at(h, l - 3.0 * MM, f);
        }
        if s.marker_groove && cut {
            o.notch(Vec2::new(h, 3.0 * MM), Vec2::new(h, -3.0 * MM), Vec2::NEG_X, 1.2 * MM);
        }
        if screw {
            o.at(h, -top, f).at(low + 0.3 * h, well_y + well.0 + 2.5 * MM, f);
            let z = low + 0.3 * h - 2.0 * MM;
            if cut {
                o.notch(Vec2::new(z, well_y + well.0), Vec2::new(z, well_y - well.0), Vec2::NEG_X, well.1);
            } else {
                o.at(z, well_y + well.0, sharp).at(z, well_y - well.0, sharp);
            }
            o.at(z - 3.0 * MM, -l, f);
        } else {
            o.at(h, -top, f).at(low, -l, f);
        }
        o.points()
    };
    let wall = 0.2 * w;
    let (x0, x1) = (-0.5 * w, 0.5 * w);
    let full = outline(false);
    let cut = outline(true);
    let window = (!screw).then(|| {
        let mut o = Outline::default();
        let r = Corner::Fillet(2.0 * MM);
        o.at(low * 0.55, -0.55 * l, r).at(low * 0.55, 0.45 * l, r).at(0.78 * h, -0.05 * l, r);
        o.points()
    });
    let holes: Vec<Vec<Vec2>> = window.into_iter().collect();
    part.add(body, &extrude_x(&full, &holes, x0, x0 + wall + 0.3 * MM, 0.3 * MM));
    part.add(body, &extrude_x(&cut, &holes, x0 + wall, x1 - wall, 0.0));
    part.add(body, &extrude_x(&full, &holes, x1 - wall - 0.3 * MM, x1, 0.3 * MM));
    if screw {
        let metal = part.material(finish::zinc_plated(rng));
        let z = low + 0.3 * h - 2.0 * MM - well.1;
        let head = slotted_head(0.85 * (0.5 * w - wall).min(well.0), 2.0 * MM, rng.chance(0.5));
        part.add(metal, &head.transformed(Affine3A::from_translation(Vec3::new(0.0, well_y, z)) * Affine3A::from_rotation_x(FRAC_PI_2)));
    }
    let across = |pts: Vec<Vec2>| pts.into_iter().flat_map(|p| [Vec3::new(x0, p.y, p.x), Vec3::new(x1, p.y, p.x)]).collect::<Vec<_>>();
    part.hull(hull::cuboid(Vec3::new(x0, -l, LIP_BOTTOM), Vec3::new(x1, l, low)));
    part.hull(across(full.iter().copied().filter(|p| p.x >= low - 1e-4).chain([Vec2::new(low, -l), Vec2::new(low, l)]).collect()));
    part
}

fn steel_bracket(s: &EndBracket, rng: &mut Rng) -> Part {
    let mut part = Part::new("end_bracket", format!("End bracket TS35, steel, {} mm sheet, M4 clamping screw", metric::mm(s.width, 1)));
    let (name, steel_m) = if rng.chance(0.7) { ("zinc", finish::zinc_plated(rng)) } else { ("yellow", finish::yellow_zinc(rng)) };
    let steel = part.material(steel_m);
    let screw_m = part.material(if name == "zinc" { finish::zinc_plated(rng) } else { finish::yellow_zinc(rng) });
    let (t, l, h, foot) = (s.width, 0.5 * s.length, s.height, s.foot());
    let total = t + foot;
    let x0 = -0.5 * total;
    let f = Corner::Fillet(1.5 * MM);
    let mut o = Outline::default();
    o.at(0.0, -l, Corner::Fillet(0.5 * MM));
    o.hook(-1.0);
    o.hook(1.0);
    o.at(0.0, l, Corner::Fillet(0.5 * MM)).at(0.35 * h, l, f).at(h, 0.15 * l, f).at(h, -0.35 * l, f).at(0.5 * h, -l, f);
    let hole = {
        let mut o = Outline::default();
        let r = Corner::Fillet(2.5 * MM);
        o.at(0.3 * h, -0.55 * l, r).at(0.3 * h, 0.45 * l, r).at(0.75 * h, -0.1 * l, r);
        o.points()
    };
    part.add(steel, &extrude_x(&o.points(), &[hole], x0, x0 + t, 0.15 * MM));
    let tab = 6.0 * MM;
    let foot_shape = rounded_box(Vec3::new(x0 + 0.5 * t, -tab, 0.2 * MM), Vec3::new(x0 + total, tab, 0.2 * MM + t), 0.4 * MM);
    part.add(steel, &foot_shape);
    let bend = crate::mesh::cuboid(Vec3::new(x0, -tab, 0.2 * MM), Vec3::new(x0 + t + 1.0 * MM, tab, 2.5 * MM));
    part.add(steel, &bend);
    let at = Vec3::new(x0 + t + 0.5 * foot, 0.0, 0.2 * MM + t);
    let head = slotted_head(3.5 * MM, 2.8 * MM, true);
    part.add(screw_m, &head.transformed(Affine3A::from_translation(at) * Affine3A::from_rotation_x(FRAC_PI_2)));
    part.add(
        screw_m,
        &cylinder(2.0 * MM, 0.0, 6.5 * MM, 0.3 * MM, 20)
            .transformed(Affine3A::from_translation(at) * Affine3A::from_rotation_x(-FRAC_PI_2)),
    );
    part.hull(hull::cuboid(Vec3::new(x0, -l, LIP_BOTTOM), Vec3::new(x0 + t, l, 0.35 * h)));
    part.hull(hull::cuboid(Vec3::new(x0, -0.35 * l, 0.35 * h), Vec3::new(x0 + t, 0.15 * l, h)));
    part.hull(hull::cuboid(Vec3::new(x0, -tab, -6.5 * MM), Vec3::new(x0 + total, tab, 3.0 * MM + t)));
    part
}

#[derive(Clone, Copy, Debug)]
pub struct EndPlate {
    pub length: f32,
    pub height: f32,
    pub step: f32,
    pub thickness: f32,
    pub color: Vec3,
}

impl EndPlate {
    pub fn sample(rng: &mut Rng) -> Self {
        let block = TerminalBlock::sample(rng);
        Self::for_block(&block, rng)
    }

    pub fn for_block(block: &TerminalBlock, rng: &mut Rng) -> Self {
        let color = if block.function == TerminalFunction::Neutral { ral::BLUE } else { block.color };
        let thickness = *rng.choose(&[0.8, 1.5, 2.2, 2.2]) * MM;
        Self { length: block.length, height: block.height, step: block.step, thickness, color }
    }

    pub fn width(&self) -> f32 {
        self.thickness
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let mut part = Part::new(
            "end_plate",
            format!("End plate for terminal blocks, {} mm, {} mm long", metric::mm(self.thickness, 1), metric::mm(self.length, 0)),
        );
        let m = part.material(finish::molded_batch(rng, self.color));
        let t = 0.5 * self.thickness;
        part.add(m, &extrude_x(&block_outline(self.length, self.height, self.step), &[], -t, t, 0.25 * self.thickness));
        let (l, ridge) = (0.5 * self.length, 0.32 * self.length);
        part.hull(hull::cuboid(Vec3::new(-t, -l, 0.0), Vec3::new(t, l, self.step)));
        part.hull(hull::cuboid(Vec3::new(-t, -ridge, self.step), Vec3::new(t, ridge, self.height)));
        part
    }
}

pub fn end_plate(rng: &mut Rng) -> Part {
    EndPlate::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FuseStyle {
    Lever,
    Carrier,
}

#[derive(Clone, Copy, Debug)]
pub struct FuseTerminal {
    pub style: FuseStyle,
    pub width: f32,
    pub length: f32,
    pub height: f32,
    pub color: Vec3,
    pub led: bool,
}

impl FuseTerminal {
    pub fn sample(rng: &mut Rng) -> Self {
        let style = if rng.chance(0.6) { FuseStyle::Lever } else { FuseStyle::Carrier };
        Self::new(style, rng)
    }

    pub fn new(style: FuseStyle, rng: &mut Rng) -> Self {
        let color = *rng.choose(&[ral::LIGHT_GRAY, Vec3::new(0.5, 0.5, 0.46), ral::GRAY, ral::BLACK]);
        let (width, length, height) = match style {
            FuseStyle::Lever => (*rng.choose(&[6.2, 8.2, 8.2, 10.2]), rng.range(&(60.0..72.0)), rng.range(&(52.0..62.0))),
            FuseStyle::Carrier => (*rng.choose(&[17.5, 18.0]), rng.range(&(81.0..90.0)), rng.range(&(60.0..68.0))),
        };
        Self { style, width: width * MM, length: length * MM, height: height * MM, color, led: rng.chance(0.4) }
    }

    pub fn width(&self) -> f32 {
        self.width
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        match self.style {
            FuseStyle::Lever => lever_terminal(self, rng),
            FuseStyle::Carrier => carrier_holder(self, rng),
        }
    }
}

pub fn fuse_terminal(rng: &mut Rng) -> Part {
    FuseTerminal::sample(rng).build(rng)
}

fn fuse(part: &mut Part, rng: &mut Rng, at: Vec3, radius: f32, length: f32, glass: bool) {
    let cap_m = part.material(finish::nickel(rng));
    let cap = if glass { 5.2 * MM } else { 9.0 * MM };
    let place = |s: Shape| s.transformed(Affine3A::from_translation(at));
    let half = 0.5 * length;
    if glass {
        let glass_m = part.material(finish::clear_pc(rng, Vec3::splat(0.95)));
        part.add(glass_m, &place(tube(radius - 0.5 * MM, radius - 0.05 * MM, -half + cap - 0.2 * MM, half - cap + 0.2 * MM, 0.0, 32)));
        let wire = part.material(finish::tin(rng));
        part.add(wire, &place(cylinder(0.12 * MM, -half + cap, half - cap, 0.0, 8)));
    } else {
        let body = part.material(finish::molded_batch(rng, Vec3::new(0.82, 0.8, 0.74)).roughness(0.75));
        part.add(body, &place(cylinder(radius - 0.15 * MM, -half + cap - 0.2 * MM, half - cap + 0.2 * MM, 0.0, 40)));
    }
    for s in [-1.0, 1.0] {
        let (a, b) = if s < 0.0 { (-half, -half + cap) } else { (half - cap, half) };
        part.add(cap_m, &place(cylinder(radius, a, b, 0.3 * MM, 40)));
    }
}

fn fuse_symbol(print: &mut Print, at: Vec2, length: f32, ink: Vec3) {
    let (t, half) = (0.06 * length, Vec2::new(0.3 * length, 0.13 * length));
    print.frame(at - half, at + half, t, ink);
    print.line(at - Vec2::new(0.5 * length, 0.0), at + Vec2::new(0.5 * length, 0.0), t, ink);
}

fn lever_terminal(s: &FuseTerminal, rng: &mut Rng) -> Part {
    let mut part = Part::new(
        "fuse_terminal",
        format!("Fuse terminal block 5×20 mm, {} mm{}", metric::mm(s.width, 1), if s.led { ", blown fuse LED" } else { "" }),
    );
    let housing = part.material(finish::molded_batch(rng, s.color));
    let metal = part.material(finish::tin(rng));
    let screw_m = part.material(finish::zinc_plated(rng));
    let (w, l, height) = (s.width, 0.5 * s.length, s.height);
    let ridge = 0.36 * s.length;
    let step = 0.66 * height;
    let bed = step + 3.0 * MM;
    let entry = (0.22 * height, 0.22 * height + 4.5 * MM, 10.0 * MM);
    let well = (2.2 * MM, 0.3 * step);
    let well_y = 0.5 * (ridge + l);
    let (f, sharp) = (Corner::Fillet(1.0 * MM), Corner::Sharp);
    let outline = |cut: bool| {
        let mut o = Outline::default();
        o.at(0.0, -17.0 * MM, Corner::Fillet(0.6 * MM)).at(0.0, 17.0 * MM, Corner::Fillet(0.6 * MM));
        o.at(5.0 * MM, 17.0 * MM, sharp).at(5.0 * MM, l - 4.0 * MM, f).at(9.0 * MM, l, f);
        if cut {
            o.notch(Vec2::new(entry.0, l), Vec2::new(entry.1, l), Vec2::NEG_Y, entry.2);
        }
        o.at(step - 4.0 * MM, l, f).at(step, l - 3.0 * MM, f);
        if cut {
            o.notch(Vec2::new(step, well_y + well.0), Vec2::new(step, well_y - well.0), Vec2::NEG_X, well.1);
        }
        o.at(step, ridge, Corner::Fillet(0.5 * MM)).at(bed, ridge - 1.0 * MM, Corner::Fillet(0.5 * MM));
        o.at(bed, -ridge + 1.0 * MM, Corner::Fillet(0.5 * MM)).at(step, -ridge, Corner::Fillet(0.5 * MM));
        if cut {
            o.notch(Vec2::new(step, -well_y + well.0), Vec2::new(step, -well_y - well.0), Vec2::NEG_X, well.1);
        }
        o.at(step, -l + 3.0 * MM, f).at(step - 4.0 * MM, -l, f);
        if cut {
            o.notch(Vec2::new(entry.1, -l), Vec2::new(entry.0, -l), Vec2::Y, entry.2);
        }
        o.at(9.0 * MM, -l, f).at(5.0 * MM, -l + 4.0 * MM, f).at(5.0 * MM, -17.0 * MM, sharp);
        o.points()
    };
    let wall = 0.18 * w;
    let (x0, x1) = (-0.5 * w, 0.5 * w);
    let full = outline(false);
    part.add(housing, &extrude_x(&full, &[], x0, x0 + wall + 0.3 * MM, 0.3 * MM));
    part.add(housing, &extrude_x(&outline(true), &[], x0 + wall, x1 - wall, 0.0));
    part.add(housing, &extrude_x(&full, &[], x1 - wall - 0.3 * MM, x1, 0.3 * MM));
    for side in [-1.0f32, 1.0] {
        let y_in = side * (l - entry.2);
        let (ya, yb) = (y_in.min(y_in + side * 3.5 * MM), y_in.max(y_in + side * 3.5 * MM));
        part.add(
            metal,
            &crate::mesh::cuboid(
                Vec3::new(x0 + wall + 0.1 * MM, ya, entry.0 + 0.2 * MM),
                Vec3::new(x1 - wall - 0.1 * MM, yb, entry.1 - 0.2 * MM),
            ),
        );
        let r = (0.42 * (w - 2.0 * wall)).min(0.95 * well.0);
        let head = slotted_head(r, 2.0 * MM, true);
        part.add(
            screw_m,
            &head.transformed(
                Affine3A::from_translation(Vec3::new(0.0, side * well_y, step - well.1)) * Affine3A::from_rotation_x(FRAC_PI_2),
            ),
        );
        let (ca, cb) = (side * 7.5 * MM, side * 10.5 * MM);
        part.add(
            metal,
            &crate::mesh::cuboid(Vec3::new(-1.2 * MM, ca.min(cb), bed - 0.5 * MM), Vec3::new(1.2 * MM, ca.max(cb), bed + 2.2 * MM)),
        );
    }
    part.hull(hull::cuboid(Vec3::new(x0, -l, 0.0), Vec3::new(x1, l, step)));
    part.hull(hull::cuboid(Vec3::new(x0, -ridge, step), Vec3::new(x1, ridge, bed)));

    let pivot = Vec3::new(0.0, -ridge + 2.5 * MM, bed + 2.0 * MM);
    let link = part.joint("lever", Joint::revolute("lever", 0, 0, Vec3::X, pivot, 0.0..1.3).spread(0.5).held());
    let lever_color = if rng.chance(0.8) { ral::BLACK } else { s.color * 0.7 };
    let lever_m = part.material_on(link, finish::molded_batch(rng, lever_color));
    let (ya, yb) = (-ridge + 0.5 * MM, ridge - 0.5 * MM);
    let lever_outline = |cut: bool| {
        let mut o = Outline::default();
        let r = Corner::Fillet(1.5 * MM);
        o.at(bed + 0.2 * MM, ya, Corner::Fillet(2.5 * MM));
        if cut {
            o.notch(Vec2::new(bed + 0.2 * MM, -11.5 * MM), Vec2::new(bed + 0.2 * MM, 11.5 * MM), Vec2::X, 6.0 * MM);
        }
        o.at(bed + 0.2 * MM, yb, Corner::Fillet(0.5 * MM)).at(height + 1.5 * MM, yb + 1.0 * MM, r).at(height + 1.5 * MM, yb - 4.0 * MM, r);
        o.at(height, yb - 6.0 * MM, r).at(height, ya + 3.0 * MM, r);
        o.points()
    };
    let lw = 0.15 * w;
    let (lx0, lx1) = (x0 + 0.2 * MM, x1 - 0.2 * MM);
    let lever_full = lever_outline(false);
    part.add(lever_m, &extrude_x(&lever_full, &[], lx0, lx0 + lw + 0.3 * MM, 0.3 * MM));
    part.add(lever_m, &extrude_x(&lever_outline(true), &[], lx0 + lw, lx1 - lw, 0.0));
    part.add(lever_m, &extrude_x(&lever_full, &[], lx1 - lw - 0.3 * MM, lx1, 0.3 * MM));
    if s.led {
        let window = part.material_on(link, finish::clear_pc(rng, Vec3::new(0.95, 0.2, 0.1)));
        part.add(
            window,
            &rounded_box(
                Vec3::new(-0.3 * w, yb - 13.0 * MM, height - 0.4 * MM),
                Vec3::new(0.3 * w, yb - 9.0 * MM, height + 0.3 * MM),
                0.4 * MM,
            ),
        );
    }
    let before = part.pieces.len();
    let y_hi = if s.led { yb - 14.0 * MM } else { yb - 6.0 * MM };
    let top = Vec2::new(y_hi - ya - 4.0 * MM, w - 1.0 * MM);
    let mut print = Print::new(top);
    let ink = ink_on(lever_color);
    print.text(Vec2::new(0.22 * top.x, 0.0), (0.55 * top.y).min(2.2 * MM), 0.45 * top.x, "5X20", ink);
    fuse_symbol(&mut print, Vec2::new(-0.25 * top.x, 0.0), (0.4 * top.x).min(9.0 * MM), ink);
    let at = Vec3::new(0.0, 0.5 * (ya + 3.0 * MM + y_hi) - 0.5 * MM, height);
    print.add(&mut part, Affine3A::from_translation(at) * Affine3A::from_rotation_z(FRAC_PI_2), rng);
    fuse(&mut part, rng, Vec3::new(0.0, 0.0, bed + 2.8 * MM), 2.5 * MM, 20.0 * MM, true);
    part.relink(before, link);
    part.hull_on(link, hull::cuboid(Vec3::new(x0, ya, bed + 0.2 * MM), Vec3::new(x1, yb + 1.0 * MM, height + 1.5 * MM)));
    part
}

fn carrier_holder(s: &FuseTerminal, rng: &mut Rng) -> Part {
    let mut part = Part::new(
        "fuse_terminal",
        format!("Fuse holder 10×38 mm, 1 module {} mm{}", metric::mm(s.width, 1), if s.led { ", blown fuse LED" } else { "" }),
    );
    let housing = part.material(finish::molded_batch(rng, s.color));
    let metal = part.material(finish::tin(rng));
    let screw_m = part.material(finish::zinc_plated(rng));
    let (w, h, df) = (s.width, s.length, s.height);
    let ds = df - rng.range(&(18.0..24.0)) * MM;
    let fh = 45.0 * MM;
    let shoulder = 0.5 * (h - fh);
    let well = ((0.25 * shoulder).clamp(2.5 * MM, 4.0 * MM), (0.2 * ds).clamp(5.0 * MM, 10.0 * MM));
    let well_y = 0.25 * (h + fh);
    let entry = ((ds - well.1 - 10.0 * MM).max(4.0 * MM), ds - well.1 - 2.5 * MM, (0.6 * shoulder).min(14.0 * MM));
    let cavity = (ds - 11.5 * MM, 0.5 * fh - 2.0 * MM);
    let (edge, sharp) = (Corner::Fillet(0.8 * MM), Corner::Sharp);
    let outline = |cut: bool| {
        let (hh, fh2) = (0.5 * h, 0.5 * fh);
        let mut o = Outline::default();
        o.at(0.0, -hh, edge);
        if cut {
            o.notch(Vec2::new(entry.0, -hh), Vec2::new(entry.1, -hh), Vec2::Y, entry.2);
        }
        o.at(ds, -hh, edge);
        if cut {
            o.notch(Vec2::new(ds, -well_y - well.0), Vec2::new(ds, -well_y + well.0), Vec2::NEG_X, well.1);
        }
        o.at(ds, -fh2, sharp);
        if cut {
            o.notch(Vec2::new(ds, -cavity.1), Vec2::new(ds, cavity.1), Vec2::NEG_X, ds - cavity.0);
        }
        o.at(ds, fh2, sharp);
        if cut {
            o.notch(Vec2::new(ds, well_y - well.0), Vec2::new(ds, well_y + well.0), Vec2::NEG_X, well.1);
        }
        o.at(ds, hh, edge);
        if cut {
            o.notch(Vec2::new(entry.1, hh), Vec2::new(entry.0, hh), Vec2::NEG_Y, entry.2);
        }
        o.at(0.0, hh, edge);
        o.notch(Vec2::new(0.0, 18.0 * MM), Vec2::new(0.0, -18.0 * MM), Vec2::X, 1.0 * MM);
        o.points()
    };
    let wall = 1.4 * MM;
    let (x0, x1) = (-0.5 * w, 0.5 * w);
    let full = outline(false);
    part.add(housing, &extrude_x(&full, &[], x0, x0 + wall + 0.5 * MM, 0.5 * MM));
    part.add(housing, &extrude_x(&outline(true), &[], x0 + wall, x1 - wall, 0.0));
    part.add(housing, &extrude_x(&full, &[], x1 - wall - 0.5 * MM, x1, 0.5 * MM));
    for side in [-1.0f32, 1.0] {
        let head = slotted_head(0.85 * well.0.min(0.5 * w - wall), 1.8 * MM, true);
        part.add(
            screw_m,
            &head
                .transformed(Affine3A::from_translation(Vec3::new(0.0, side * well_y, ds - well.1)) * Affine3A::from_rotation_x(FRAC_PI_2)),
        );
        let y = side * (0.5 * h - entry.2);
        let (ya, yb) = (y.min(y - side * 3.0 * MM), y.max(y - side * 3.0 * MM));
        part.add(
            metal,
            &crate::mesh::cuboid(
                Vec3::new(x0 + wall + 0.1 * MM, ya, entry.0 + 0.2 * MM),
                Vec3::new(x1 - wall - 0.1 * MM, yb, entry.1 - 0.2 * MM),
            ),
        );
        let (ca, cb) = (side * 15.0 * MM, side * 19.5 * MM);
        part.add(
            metal,
            &crate::mesh::cuboid(Vec3::new(-3.0 * MM, ca.min(cb), cavity.0), Vec3::new(3.0 * MM, ca.max(cb), cavity.0 + 4.0 * MM)),
        );
    }
    let latch_w = (w - 1.0 * MM).min(11.0 * MM);
    part.add(
        housing,
        &rounded_box(
            Vec3::new(-0.5 * latch_w, -0.5 * h - 4.0 * MM, 0.5 * MM),
            Vec3::new(0.5 * latch_w, -0.5 * h + 2.0 * MM, 7.0 * MM),
            0.8 * MM,
        ),
    );
    part.hull(hull::cuboid(Vec3::new(x0, -0.5 * h - 4.0 * MM, 0.0), Vec3::new(x1, 0.5 * h, ds)));

    let pivot = Vec3::new(0.0, -0.5 * fh + 1.5 * MM, ds - 1.0 * MM);
    let link = part.joint("carrier", Joint::revolute("carrier", 0, 0, Vec3::X, pivot, 0.0..0.75).spread(0.5).held());
    let carrier_color = if rng.chance(0.5) { s.color } else { ral::BLACK };
    let carrier_m = part.material_on(link, finish::molded_batch(rng, carrier_color));
    let r = rng.range(&(1.5..3.0)) * MM;
    part.add(
        carrier_m,
        &rounded_box(Vec3::new(x0 + 0.25 * MM, -0.5 * fh + 0.3 * MM, ds - 0.6 * MM), Vec3::new(x1 - 0.25 * MM, 0.5 * fh - 0.3 * MM, df), r),
    );
    part.add(
        carrier_m,
        &rounded_box(
            Vec3::new(x0 + 1.0 * MM, 0.5 * fh - 6.0 * MM, df - 0.5 * MM),
            Vec3::new(x1 - 1.0 * MM, 0.5 * fh - 1.0 * MM, df + 2.5 * MM),
            0.8 * MM,
        ),
    );
    for sy in [-1.0f32, 1.0] {
        let (a, b) = (sy * 13.0 * MM, sy * 14.5 * MM);
        part.add(carrier_m, &crate::mesh::cuboid(Vec3::new(-4.0 * MM, a.min(b), cavity.0 + 1.0 * MM), Vec3::new(4.0 * MM, a.max(b), ds)));
    }
    let label_m = part.material_on(link, finish::molded_batch(rng, ral::WHITE));
    part.add(
        label_m,
        &rounded_box(Vec3::new(x0 + 1.5 * MM, 2.0 * MM, df - 0.3 * MM), Vec3::new(x1 - 1.5 * MM, 12.0 * MM, df + 0.15 * MM), 0.3 * MM),
    );
    if s.led {
        let window = part.material_on(link, finish::clear_pc(rng, Vec3::new(0.95, 0.2, 0.1)));
        part.add(
            window,
            &cylinder(2.0 * MM, -0.5 * MM, 0.4 * MM, 0.3 * MM, 20)
                .transformed(Affine3A::from_translation(Vec3::new(0.0, -8.0 * MM, df)) * Affine3A::from_rotation_x(FRAC_PI_2)),
        );
    }
    let before = part.pieces.len();
    let ink = ink_on(carrier_color);
    let face = Vec2::new(w - 3.0 * MM, 0.5 * fh - 6.0 * MM);
    let mut print = Print::new(face);
    let rating = *rng.choose(&["2A", "4A", "6A", "10A", "16A", "25A", "32A"]);
    print.text(Vec2::new(0.0, 0.35 * face.y), 1.4 * MM, 0.9 * face.x, "10X38", ink);
    print.text(Vec2::new(0.0, -0.05 * face.y), 1.1 * MM, 0.9 * face.x, &format!("{rating} 400V"), ink);
    fuse_symbol(&mut print, Vec2::new(0.0, -0.35 * face.y), 0.6 * face.x, ink);
    print.add(&mut part, Affine3A::from_translation(Vec3::new(0.0, -0.25 * fh + 0.5 * MM, df)), rng);
    let mut tag = Print::new(Vec2::new(w - 4.0 * MM, 9.0 * MM));
    tag.text(Vec2::ZERO, 2.4 * MM, w - 5.0 * MM, &format!("F{}", 1 + rng.below(30)), INK);
    tag.add(&mut part, Affine3A::from_translation(Vec3::new(0.0, 7.0 * MM, df + 0.15 * MM)), rng);
    fuse(&mut part, rng, Vec3::new(0.0, 0.0, cavity.0 + 5.3 * MM), 5.15 * MM, 38.0 * MM, false);
    part.relink(before, link);
    part.hull_on(link, hull::cuboid(Vec3::new(x0, -0.5 * fh, cavity.0 + 1.0 * MM), Vec3::new(x1, 0.5 * fh, df + 2.5 * MM)));
    part
}
