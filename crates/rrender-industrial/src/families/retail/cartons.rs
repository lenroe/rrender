use glam::{Vec2, Vec3};
use rrender_model::{Joint, Material, Rng, Symmetry};

use super::art::{Art, Panel};
use super::board::{self, Frame, Layer, Section, SweepFrame, rounded_section};
use super::carton_labels;
use crate::mesh::{self, Shape};
use crate::metric::MM;
use crate::{Part, hull};

const GAP: f32 = 0.06 * MM;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CartonStyle {
    Cereal,
    Tea,
    Medicine,
    Cosmetic,
    TissueFlat,
    TissueCube,
    GableTop,
    AsepticBrick,
    SleeveTray,
}

impl CartonStyle {
    pub const ALL: [CartonStyle; 9] = [
        CartonStyle::Cereal,
        CartonStyle::Tea,
        CartonStyle::Medicine,
        CartonStyle::Cosmetic,
        CartonStyle::TissueFlat,
        CartonStyle::TissueCube,
        CartonStyle::GableTop,
        CartonStyle::AsepticBrick,
        CartonStyle::SleeveTray,
    ];

    pub fn name(self) -> &'static str {
        match self {
            CartonStyle::Cereal => "cereal carton",
            CartonStyle::Tea => "tea carton",
            CartonStyle::Medicine => "medicine carton",
            CartonStyle::Cosmetic => "cosmetics carton",
            CartonStyle::TissueFlat => "flat tissue box",
            CartonStyle::TissueCube => "cube tissue box",
            CartonStyle::GableTop => "gable-top carton",
            CartonStyle::AsepticBrick => "aseptic brick carton",
            CartonStyle::SleeveTray => "sleeve-and-tray box",
        }
    }

    pub fn closure(self) -> Closure {
        match self {
            CartonStyle::Tea | CartonStyle::Medicine | CartonStyle::Cosmetic => Closure::ReverseTuck,
            CartonStyle::Cereal | CartonStyle::TissueFlat | CartonStyle::TissueCube => Closure::Glued,
            CartonStyle::GableTop => Closure::Gable,
            CartonStyle::AsepticBrick => Closure::Brick,
            CartonStyle::SleeveTray => Closure::Sleeve,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Closure {
    ReverseTuck,
    Glued,
    Gable,
    Brick,
    Sleeve,
}

#[derive(Clone, Debug)]
pub struct FoldingCarton {
    pub style: CartonStyle,
    pub size: Vec3,
    pub board: f32,
    pub crease: f32,
    pub tuck: f32,
    pub dust: f32,
    pub overlap: f32,
    pub roof: f32,
    pub fin: f32,
    pub opening: Vec2,
    pub torn: bool,
    pub cap: f32,
    pub straw: bool,
    pub bow: f32,
    pub roughness: f32,
    pub clearcoat: f32,
    pub kraft: bool,
    pub band: f32,
    pub label_seed: u64,
}

impl FoldingCarton {
    pub fn sample(rng: &mut Rng) -> Self {
        let style = *rng.choose(&CartonStyle::ALL);
        Self::of_style(style, rng)
    }

    pub fn of_style(style: CartonStyle, rng: &mut Rng) -> Self {
        let mm = |rng: &mut Rng, a: f32, b: f32| rng.range(&(a..b)) * MM;
        let (size, board) = match style {
            CartonStyle::Cereal => (Vec3::new(mm(rng, 140.0, 230.0), mm(rng, 200.0, 335.0), mm(rng, 45.0, 80.0)), mm(rng, 0.42, 0.6)),
            CartonStyle::Tea => {
                let upright = rng.chance(0.55);
                let (a, b) = (mm(rng, 68.0, 95.0), mm(rng, 105.0, 150.0));
                (Vec3::new(if upright { a } else { b }, if upright { b } else { a }, mm(rng, 55.0, 80.0)), mm(rng, 0.38, 0.55))
            }
            CartonStyle::Medicine => (Vec3::new(mm(rng, 45.0, 75.0), mm(rng, 85.0, 135.0), mm(rng, 16.0, 42.0)), mm(rng, 0.3, 0.45)),
            CartonStyle::Cosmetic => {
                let d = mm(rng, 30.0, 70.0);
                (Vec3::new(d * rng.range(&(0.9..1.3)), mm(rng, 90.0, 190.0), d), mm(rng, 0.4, 0.6))
            }
            CartonStyle::TissueFlat => (Vec3::new(mm(rng, 210.0, 255.0), mm(rng, 62.0, 112.0), mm(rng, 105.0, 128.0)), mm(rng, 0.38, 0.5)),
            CartonStyle::TissueCube => {
                let s = mm(rng, 108.0, 122.0);
                (Vec3::new(s, mm(rng, 115.0, 138.0), s), mm(rng, 0.38, 0.5))
            }
            CartonStyle::GableTop => {
                let w = mm(rng, 55.0, 95.0);
                (Vec3::new(w, mm(rng, 118.0, 265.0), w * rng.range(&(0.92..1.05))), mm(rng, 0.38, 0.5))
            }
            CartonStyle::AsepticBrick => (Vec3::new(mm(rng, 40.0, 95.0), mm(rng, 80.0, 195.0), mm(rng, 30.0, 62.0)), mm(rng, 0.3, 0.42)),
            CartonStyle::SleeveTray => (Vec3::new(mm(rng, 60.0, 140.0), mm(rng, 16.0, 45.0), mm(rng, 40.0, 95.0)), mm(rng, 0.4, 0.7)),
        };
        let kraft = style == CartonStyle::SleeveTray && rng.chance(0.4) || style == CartonStyle::Tea && rng.chance(0.2);
        let (roughness, clearcoat) = match style {
            CartonStyle::Cosmetic => (rng.range(&(0.18..0.4)), rng.range(&(0.4..0.95))),
            CartonStyle::GableTop | CartonStyle::AsepticBrick => (rng.range(&(0.2..0.38)), rng.range(&(0.3..0.7))),
            CartonStyle::Medicine => (rng.range(&(0.5..0.78)), rng.range(&(0.0..0.15))),
            _ if kraft => (rng.range(&(0.7..0.92)), 0.0),
            _ => (rng.range(&(0.32..0.68)), rng.range(&(0.0..0.5))),
        };
        let edge = size.min_element();
        let tissue = matches!(style, CartonStyle::TissueFlat | CartonStyle::TissueCube);
        let opening = if style == CartonStyle::TissueFlat {
            Vec2::new(size.x * rng.range(&(0.48..0.72)), size.z * rng.range(&(0.18..0.34)))
        } else {
            Vec2::splat(size.x * rng.range(&(0.3..0.46)))
        };
        Self {
            style,
            size,
            board,
            crease: board * rng.range(&(1.8..3.2)),
            tuck: (rng.range(&(0.28..0.5)) * size.z).clamp(9.0 * MM, 26.0 * MM),
            dust: (size.z * rng.range(&(0.6..0.92))).min(0.5 * size.x),
            overlap: size.z * rng.range(&(0.12..0.3)),
            roof: size.z * rng.range(&(0.42..0.6)),
            fin: rng.range(&(7.0..12.0)) * MM,
            opening,
            torn: tissue && rng.chance(0.7),
            cap: if style == CartonStyle::GableTop && rng.chance(0.55) { rng.range(&(0.34..0.62)) * size.x.min(62.0 * MM) } else { 0.0 },
            straw: style == CartonStyle::AsepticBrick && rng.chance(0.4),
            bow: (0.0035 * edge + rng.range(&(0.0..0.45)) * MM).min(1.4 * MM),
            roughness,
            clearcoat,
            kraft,
            band: if style == CartonStyle::SleeveTray && rng.chance(0.4) { rng.range(&(0.35..0.68)) } else { 1.0 },
            label_seed: rng.next_u64(),
        }
    }

    pub fn body_height(&self) -> f32 {
        match self.style.closure() {
            Closure::Gable => self.size.y - self.roof - self.fin,
            _ => self.size.y,
        }
    }

    pub fn net(&self) -> Net {
        let (l, d) = (self.size.x, self.size.z);
        let r = self.crease;
        let arc = std::f32::consts::FRAC_PI_2 * r;
        if self.style.closure() == Closure::Sleeve {
            let perimeter = 2.0 * (d + self.size.y) - 8.0 * r + 4.0 * arc;
            return Net { columns: [l * self.band, 0.0, 0.0, 0.0], glue: 0.0, top: 0.0, body: perimeter, bottom: 0.0 };
        }
        let side = d - 2.0 * r + arc;
        let wide = l - 2.0 * r + arc;
        let columns = [side, wide, side, wide];
        let glue = 14.0 * MM;
        let body = self.body_height();
        let top = match self.style.closure() {
            Closure::Gable => self.roof.hypot(0.5 * d) + 2.0 * self.fin,
            _ => d + self.tuck + 4.0 * MM,
        };
        let bottom = d + self.tuck + 4.0 * MM;
        Net { columns, glue, top, body, bottom }
    }

    fn board_finish(&self) -> Material {
        let mut m = Material::plastic(Vec3::ONE, self.roughness);
        if self.clearcoat > 0.02 {
            m = m.clearcoat(self.clearcoat, 0.08);
        }
        m
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let name = format!(
            "{} {:.0} × {:.0} × {:.0} mm, board {:.2} mm",
            self.style.name(),
            self.size.x / MM,
            self.size.z / MM,
            self.size.y / MM,
            self.board / MM
        );
        let mut part = Part::new("folding_carton", name);
        let net = self.net();
        let mut label_rng = Rng::new(self.label_seed);
        let art = carton_labels::paint(self, &net, &mut label_rng);
        let wear = rng.range(&(0.0..0.18));
        let printed = art.material(&mut part, self.board_finish().worn(0.25 * wear, 0.5 * wear, 0.0), carton_labels::uses_foil(self.style));
        let raw_color = if self.kraft { Vec3::new(0.45, 0.32, 0.2) } else { Vec3::new(0.82, 0.8, 0.74) };
        let raw = Material::plastic(raw_color, 0.85);
        let builder = Builder { spec: self, net: &net, art: &art, printed, raw };
        match self.style.closure() {
            Closure::ReverseTuck => builder.reverse_tuck(&mut part),
            Closure::Glued => builder.glued(&mut part),
            Closure::Gable => builder.gable(&mut part),
            Closure::Brick => builder.brick(&mut part),
            Closure::Sleeve => builder.sleeve(&mut part),
        }
        part.symmetry(Symmetry::none());
        part
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Net {
    pub columns: [f32; 4],
    pub glue: f32,
    pub top: f32,
    pub body: f32,
    pub bottom: f32,
}

impl Net {
    pub fn perimeter(&self) -> f32 {
        self.columns.iter().sum()
    }

    pub fn size(&self) -> Vec2 {
        Vec2::new(self.perimeter() + self.glue, self.top + self.body + self.bottom)
    }

    fn column_x(&self, i: usize) -> f32 {
        self.columns[..i].iter().sum()
    }

    fn body_panel(&self, i: usize) -> Panel {
        Panel::new(Vec2::new(self.column_x(i), self.top), Vec2::new(self.columns[i], self.body))
    }

    pub fn left(&self) -> Panel {
        self.body_panel(0)
    }

    pub fn front(&self) -> Panel {
        self.body_panel(1)
    }

    pub fn right(&self) -> Panel {
        self.body_panel(2)
    }

    pub fn back(&self) -> Panel {
        self.body_panel(3)
    }

    pub fn top_panel(&self, depth: f32) -> Panel {
        Panel::new(Vec2::new(self.column_x(3), self.top - depth), Vec2::new(self.columns[3], depth)).turned(2)
    }

    pub fn bottom_panel(&self, depth: f32) -> Panel {
        Panel::new(Vec2::new(self.column_x(1), self.top + self.body), Vec2::new(self.columns[1], depth))
    }
}

struct Builder<'a> {
    spec: &'a FoldingCarton,
    net: &'a Net,
    art: &'a Art,
    printed: Material,
    raw: Material,
}

impl Builder<'_> {
    fn walls_section(&self, r: f32) -> Section {
        let (x, z) = (0.5 * self.spec.size.x, 0.5 * self.spec.size.z);
        let corners = [Vec2::new(-x, -z), Vec2::new(-x, z), Vec2::new(x, z), Vec2::new(x, -z)];
        rounded_section(&corners, r, 4, true, true)
    }

    fn walls(&self, y0: f32, y1: f32) -> Layer {
        let mut layer = Layer::new();
        let section = self.walls_section(self.spec.crease);
        let frame = SweepFrame { origin: Vec3::ZERO, x: Vec3::X, y: Vec3::Z, axis: Vec3::Y };
        let (net, art) = (self.net, self.art);
        let top = self.net.top;
        let height = y1;
        board::sweep(&mut layer, &section, &frame, y0..y1, self.spec.board, |s, a| {
            art.uv(Vec2::new(s, top + height - a).clamp(Vec2::ZERO, net.size()))
        });
        layer
    }

    fn bowed(&self, layer: Layer) -> Layer {
        let (x, z, h) = (0.5 * self.spec.size.x, 0.5 * self.spec.size.z, self.spec.size.y);
        let bow = self.spec.bow;
        let shift = move |p: Vec3| {
            let (u, v, w) = ((p.x / x).clamp(-1.0, 1.0), (p.z / z).clamp(-1.0, 1.0), ((p.y / h) * 2.0 - 1.0).clamp(-1.0, 1.0));
            let vertical = 1.0 - w * w;
            let mut q = p;
            if p.z.abs() > z - 3.0 * MM {
                q.z += p.z.signum() * bow * (1.0 - u * u) * vertical;
            }
            if p.x.abs() > x - 3.0 * MM {
                q.x += p.x.signum() * 0.6 * bow * (1.0 - v * v) * vertical;
            }
            q
        };
        Layer { printed: layer.printed.deform(shift), raw: layer.raw.deform(shift) }
    }

    fn add(&self, part: &mut Part, link: usize, layer: &Layer) {
        let printed = part.material_on(link, self.printed.clone());
        let raw = part.material_on(link, self.raw.clone());
        part.add(printed, &layer.printed);
        part.add(raw, &layer.raw);
    }

    fn sheet_uv(&self, panel: Panel, width: f32, depth: f32, p: Vec2, rotate: bool) -> Vec2 {
        let local = if rotate {
            Vec2::new(panel.size.x * (1.0 - p.x / width), panel.size.y * (1.0 - p.y / depth))
        } else {
            Vec2::new(panel.size.x * p.x / width, panel.size.y * p.y / depth)
        };
        self.art.uv(panel.min + local)
    }

    fn top_uv(&self, panel: Panel, p: Vec3) -> Vec2 {
        let (l, d) = (self.spec.size.x, self.spec.size.z);
        self.art.uv(panel.min + Vec2::new(panel.size.x * (0.5 - p.x / l), panel.size.y * (0.5 - p.z / d)))
    }

    fn bottom(&self, layer: &mut Layer, inset: f32) {
        let (l, d, t) = (self.spec.size.x, self.spec.size.z, self.spec.board);
        let panel = self.net.bottom_panel(d);
        let frame = Frame::new(Vec3::new(-0.5 * l + inset, 0.0, -0.5 * d + inset), Vec3::X, Vec3::Z);
        let (w, h) = (l - 2.0 * inset, d - 2.0 * inset);
        let outline = mesh::rect(Vec2::ZERO, Vec2::new(w, h));
        board::plate(layer, &frame, &outline, &[], t, |p| self.sheet_uv(panel, w, h, p, false));
    }

    fn reverse_tuck(&self, part: &mut Part) {
        let s = self.spec;
        let (l, h, d, t, r) = (s.size.x, s.size.y, s.size.z, s.board, s.crease);
        let (x, z) = (0.5 * l, 0.5 * d);
        let wall_top = h - t;
        let mut base = self.bowed(self.walls(0.0, wall_top));
        self.bottom(&mut base, 0.1 * MM);
        if s.style == CartonStyle::Medicine {
            self.braille(&mut base);
        }
        self.add(part, 0, &base);
        part.hull(hull::cuboid(Vec3::new(-x, 0.0, -z), Vec3::new(x, wall_top, z)));

        let hinge = Vec3::new(0.0, h - r, -z - GAP);
        let lid = part.joint("lid", Joint::revolute("lid", 0, 0, Vec3::NEG_X, hinge, 0.0..2.5).held().at_rest(0.0));
        let mut lid_layer = Layer::new();
        let corners = [
            Vec2::new(-z - GAP, h - r - 1.0 * MM),
            Vec2::new(-z - GAP, h),
            Vec2::new(z - t - GAP, h),
            Vec2::new(z - t - GAP, h - s.tuck * 0.35),
        ];
        let section = rounded_section(&corners, r, 4, false, true);
        let frame = SweepFrame { origin: Vec3::ZERO, x: Vec3::Z, y: Vec3::Y, axis: Vec3::X };
        let panel = self.net.top_panel(d);
        let uv = |sp: f32, a: f32| self.top_uv(panel, Vec3::new(a, h, (-z + sp - r - 1.0 * MM).min(z)));
        board::sweep(&mut lid_layer, &section, &frame, -x + GAP..x - GAP, t, uv);
        let tab_top = h - s.tuck * 0.35;
        let lean = 0.26f32;
        let tab_frame = Frame::new(Vec3::new(x - GAP, tab_top, z - t - GAP), Vec3::NEG_X, Vec3::new(0.0, -lean.cos(), -lean.sin()));
        let tab = mesh::rounded(
            &mesh::rect(Vec2::ZERO, Vec2::new(l - 2.0 * GAP, 0.65 * s.tuck)),
            &[mesh::Corner::Sharp, mesh::Corner::Sharp, mesh::Corner::Fillet(0.3 * s.tuck), mesh::Corner::Fillet(0.3 * s.tuck)],
            true,
        );
        let tab_tone = self.art.uv(panel.min + Vec2::splat(0.6 * MM));
        board::plate(&mut lid_layer, &tab_frame, &tab, &[], t, |_| tab_tone);
        self.add(part, lid, &lid_layer);
        part.hull_on(lid, hull::cuboid(Vec3::new(-x, h - t, -z), Vec3::new(x, h, z)));
        part.hull_on(lid, hull::cuboid(Vec3::new(-x, h - s.tuck, z - 2.0 * t), Vec3::new(x, h - t, z - t)));

        for (name, side) in [("flap_left", -1.0f32), ("flap_right", 1.0)] {
            let edge = Vec3::new(side * (x - t), wall_top - t, 0.0);
            let axis = if side > 0.0 { Vec3::NEG_Z } else { Vec3::Z };
            let flap = part.joint(name, Joint::revolute(name, 0, 0, axis, edge, 0.0..1.9).mimic(0, 0.45, 0.0));
            let mut layer = Layer::new();
            let reach = s.dust.min(x - 3.0 * MM);
            let (near, far) = (z - t - 0.2 * MM, (z - t) * 0.55);
            let outline = [Vec2::new(0.0, -near), Vec2::new(0.0, near), Vec2::new(reach, far), Vec2::new(reach, -far)];
            let (frame_x, frame_y) = if side > 0.0 { (Vec3::NEG_X, Vec3::Z) } else { (Vec3::X, Vec3::NEG_Z) };
            let frame = Frame::new(edge, frame_x, frame_y);
            let dust_panel = self.net.top_panel(d);
            let uv = |p: Vec2| self.art.uv(dust_panel.min + (p.abs() * 0.3).min(dust_panel.size));
            board::plate(&mut layer, &frame, &outline, &[], t, uv);
            self.add(part, flap, &layer);
            let world: Vec<Vec3> = outline.iter().flat_map(|&p| [frame.at(p), frame.at(p) - Vec3::Y * t]).collect();
            part.hull_on(flap, world);
        }
    }

    fn braille(&self, layer: &mut Layer) {
        let s = self.spec;
        let (l, h, z) = (s.size.x, s.size.y, 0.5 * s.size.z + s.bow);
        let tone = self.art.uv(self.net.front().min + Vec2::splat(0.6 * MM));
        let mut rng = Rng::new(s.label_seed ^ 0xB0A1);
        let cells = ((0.7 * l) / (6.2 * MM)).floor() as u32;
        let x0 = -0.35 * l;
        let y0 = 0.93 * h;
        let dot = mesh::sphere(0.38 * MM, 8).deform(|p| Vec3::new(p.x, p.y, 0.45 * p.z));
        let mut bump = |x: f32, y: f32| {
            let at = glam::Affine3A::from_translation(Vec3::new(x, y, z));
            let base = layer.printed.positions.len();
            layer.printed.append_at(&dot, at);
            for uv in &mut layer.printed.uvs[base..] {
                *uv = tone;
            }
        };
        for c in 0..cells {
            let cx = x0 + c as f32 * 6.2 * MM;
            for col in 0..2 {
                for row in 0..3 {
                    if rng.chance(0.5) {
                        bump(cx + col as f32 * 2.5 * MM, y0 - row as f32 * 2.5 * MM);
                    }
                }
            }
        }
    }

    fn glued(&self, part: &mut Part) {
        let s = self.spec;
        let (l, h, d, t) = (s.size.x, s.size.y, s.size.z, s.board);
        let (x, z) = (0.5 * l, 0.5 * d);
        let tissue = matches!(s.style, CartonStyle::TissueFlat | CartonStyle::TissueCube);
        let mut base = self.bowed(self.walls(0.0, h - t));
        self.bottom(&mut base, 0.1 * MM);
        if tissue {
            self.tissue_top(&mut base, part);
        } else {
            self.overlapping_flaps(&mut base);
        }
        self.add(part, 0, &base);
        part.hull(hull::cuboid(Vec3::new(-x, 0.0, -z), Vec3::new(x, h, z)));
    }

    fn overlapping_flaps(&self, layer: &mut Layer) {
        let s = self.spec;
        let (l, h, d, t, r) = (s.size.x, s.size.y, s.size.z, s.board, s.crease);
        let (x, z) = (0.5 * l, 0.5 * d);
        let frame = SweepFrame { origin: Vec3::ZERO, x: Vec3::Z, y: Vec3::Y, axis: Vec3::X };
        let panel = self.net.top_panel(d);
        for (start, end, y, front) in [(-z - GAP, z - s.overlap, h - t, false), (z + GAP, -z + 0.45 * d, h, true)] {
            let corners = [Vec2::new(start, y - r - 0.8 * MM), Vec2::new(start, y), Vec2::new(end, y)];
            let section = rounded_section(&corners, r, 4, false, !front);
            let travel = if front { -1.0 } else { 1.0 };
            let uv = |sp: f32, a: f32| self.top_uv(panel, Vec3::new(a, y, start + travel * (sp - r - 0.8 * MM).max(0.0)));
            board::sweep(layer, &section, &frame, -x + GAP..x - GAP, t, uv);
        }
    }

    fn edge_strips(&self, layer: &mut Layer, panel: Panel) {
        let s = self.spec;
        let (h, t, r) = (s.size.y, s.board, s.crease);
        let (x, z) = (0.5 * s.size.x, 0.5 * s.size.z);
        let shade = self.art.uv(panel.min + 0.5 * panel.size);
        for (sign, along_x) in [(-1.0f32, true), (1.0, true), (-1.0, false), (1.0, false)] {
            let (reach, width, sweep_frame) = if along_x {
                (z, x - r, SweepFrame { origin: Vec3::ZERO, x: Vec3::Z, y: Vec3::Y, axis: Vec3::X })
            } else {
                (x, z - r, SweepFrame { origin: Vec3::ZERO, x: Vec3::X, y: Vec3::Y, axis: Vec3::Z })
            };
            let edge = sign * (reach - r);
            let corners =
                [Vec2::new(edge + sign * r, h - r - 0.6 * MM), Vec2::new(edge + sign * r, h), Vec2::new(edge - sign * 0.5 * MM, h)];
            let section = rounded_section(&corners, r, 4, false, sign < 0.0);
            board::sweep(layer, &section, &sweep_frame, -width..width, t, |_, _| shade);
        }
    }

    fn tissue_top(&self, layer: &mut Layer, part: &mut Part) {
        let s = self.spec;
        let (l, h, d, t, r) = (s.size.x, s.size.y, s.size.z, s.board, s.crease);
        let (x, z) = (0.5 * l, 0.5 * d);
        let panel = self.net.top_panel(d);
        let frame = Frame::new(Vec3::new(-x + r, h, z - r), Vec3::X, Vec3::NEG_Z);
        let (w, depth) = (l - 2.0 * r, d - 2.0 * r);
        let outline = mesh::rect(Vec2::ZERO, Vec2::new(w, depth));
        let center = Vec2::new(0.5 * w, 0.5 * depth);
        let oval = oval_outline(center, 0.5 * s.opening, 48);
        let holes: Vec<Vec<Vec2>> = if s.torn { vec![oval.clone()] } else { vec![] };
        board::plate(layer, &frame, &outline, &holes, t, |p| self.top_uv(panel, frame.at(p)));
        self.edge_strips(layer, panel);
        if !s.torn {
            return;
        }
        if s.style == CartonStyle::TissueFlat {
            let film = part.material(Material::thin_glass(Vec3::splat(0.96)).roughness(0.12));
            let film_frame = Frame::new(Vec3::new(-0.6 * s.opening.x, h - 2.0 * t, 0.6 * s.opening.y), Vec3::X, Vec3::NEG_Z);
            let film_size = 1.2 * s.opening;
            let slit = mesh::slot(
                Vec2::new(0.2 * film_size.x, 0.5 * film_size.y),
                Vec2::new(0.8 * film_size.x, 0.5 * film_size.y),
                0.08 * film_size.y,
                6,
            );
            let mut film_layer = Layer::new();
            board::plate(&mut film_layer, &film_frame, &mesh::rect(Vec2::ZERO, film_size), &[slit], 0.05 * MM, |p| p);
            part.add(film, &film_layer.printed);
            part.add(film, &film_layer.raw);
        }
        let tissue_slot = part.material(Material::plastic(Vec3::splat(0.92), 0.85).sheen(Vec3::splat(0.4), 0.6));
        let stack = Vec3::new(0.5 * l - 2.0 * t, h - 4.0 * MM, 0.5 * d - 2.0 * t);
        part.add(tissue_slot, &mesh::cuboid(Vec3::new(-stack.x, 0.3 * h, -stack.z), stack));
        let puff = tissue_puff(s.opening.x * 0.72, s.opening.y.clamp(45.0 * MM, 70.0 * MM), s.label_seed);
        let puff = puff.transformed(glam::Affine3A::from_translation(Vec3::new(0.0, h - t, 0.0)));
        part.add_creased(tissue_slot, &puff, 80.0);
        let reach = puff.bounds();
        part.hull(hull::cuboid(reach.min, reach.max));
    }

    fn gable(&self, part: &mut Part) {
        let s = self.spec;
        let (l, d, t) = (s.size.x, s.size.z, s.board);
        let (x, z, body) = (0.5 * l, 0.5 * d, s.body_height());
        let mut layer = self.bowed(self.walls(0.0, body));
        self.bottom(&mut layer, 0.1 * MM);
        let ridge = body + s.roof;
        let panel_uv = |column: usize, across: f32, up: f32| {
            let c = self.net.body_panel(column);
            self.art.uv(Vec2::new(c.min.x + c.size.x * across, self.net.top - up))
        };
        let slope = s.roof.hypot(z);
        for (column, sign) in [(1usize, 1.0f32), (3, -1.0)] {
            let origin = Vec3::new(-sign * x, body, sign * z);
            let frame = Frame::new(origin, Vec3::X * sign, Vec3::new(0.0, s.roof, -sign * z).normalize());
            let outline = mesh::rect(Vec2::ZERO, Vec2::new(l, slope));
            board::plate(&mut layer, &frame, &outline, &[], t, |p| panel_uv(column, p.x / l, p.y));
        }
        for sign in [-1.0f32, 1.0] {
            let column = if sign > 0.0 { 2 } else { 0 };
            let (a, b) = (Vec3::new(sign * x, body, z), Vec3::new(sign * x, body, -z));
            let tip = Vec3::new(sign * x, ridge, 0.0);
            let valley = Vec3::new(sign * (x - 0.55 * z), body + 0.08 * s.roof, 0.0);
            let uv = |p: Vec3| panel_uv(column, (p.z + z) / d, p.y - body);
            triangle(&mut layer, tip, a, valley, uv, sign);
            triangle(&mut layer, tip, valley, b, uv, sign);
        }
        let fin_panel = self.net.top_panel(d);
        let fin_frame = Frame::new(Vec3::new(-x, ridge, 1.5 * t), Vec3::X, Vec3::Y);
        let fin = mesh::rect(Vec2::ZERO, Vec2::new(l, s.fin));
        let fin_uv = |p: Vec2| self.art.uv(fin_panel.min + Vec2::new(fin_panel.size.x * p.x / l, 0.04 * MM + p.y));
        board::plate(&mut layer, &fin_frame, &fin, &[], 1.5 * t, fin_uv);
        let fin_back = Frame::new(Vec3::new(x, ridge, -1.5 * t), Vec3::NEG_X, Vec3::Y);
        board::plate(&mut layer, &fin_back, &fin, &[], 1.5 * t, fin_uv);
        self.add(part, 0, &layer);
        part.hull(hull::cuboid(Vec3::new(-x, 0.0, -z), Vec3::new(x, body, z)));
        part.hull(vec![
            Vec3::new(-x, body, z),
            Vec3::new(x, body, z),
            Vec3::new(-x, body, -z),
            Vec3::new(x, body, -z),
            Vec3::new(-x, ridge + s.fin, 0.0),
            Vec3::new(x, ridge + s.fin, 0.0),
        ]);
        if s.cap > 0.0 {
            self.screw_cap(part, body, z);
        }
    }

    fn screw_cap(&self, part: &mut Part, body: f32, z: f32) {
        let s = self.spec;
        let radius = 0.5 * s.cap;
        let rib = |theta: f32| 1.0 + 0.012 * (theta * 60.0).cos();
        let cap_height = 0.5 * s.cap;
        let profile = [
            (0.0, cap_height + 1.5 * MM),
            (radius - 0.8 * MM, cap_height + 1.5 * MM),
            (radius, cap_height + 0.6 * MM),
            (radius, 1.2 * MM),
            (radius + 1.6 * MM, 0.9 * MM),
            (radius + 1.6 * MM, 0.0),
            (0.0, 0.0),
        ];
        let rows: Vec<Vec<Vec3>> = profile
            .iter()
            .map(|&(r, y)| {
                (0..72)
                    .map(|k| {
                        let a = std::f32::consts::TAU * k as f32 / 72.0;
                        let rr = if y > 1.2 * MM && y < cap_height { r * rib(a) } else { r };
                        Vec3::new(rr * a.cos(), y, -rr * a.sin())
                    })
                    .collect()
            })
            .collect();
        let cap = mesh::grid(&rows, true);
        let n = Vec3::new(0.0, z, s.roof).normalize();
        let t_mid = 0.52f32;
        let at = Vec3::new(0.0, body + t_mid * s.roof, z - t_mid * z);
        let hue = *Rng::new(s.label_seed ^ 77).choose(&[
            Vec3::new(0.85, 0.82, 0.74),
            Vec3::new(0.05, 0.25, 0.6),
            Vec3::new(0.7, 0.08, 0.06),
            Vec3::new(0.1, 0.45, 0.15),
        ]);
        let slot = part.material(Material::plastic(hue, 0.42));
        part.add(slot, &cap.transformed(mesh::along(at + n * 0.2 * MM, n)));
        part.hull(hull::cylinder(radius, 0.0, cap_height).into_iter().map(|p| mesh::along(at, n).transform_point3(p)).collect());
    }

    fn brick(&self, part: &mut Part) {
        let s = self.spec;
        let (l, h, d, t, r) = (s.size.x, s.size.y, s.size.z, s.board, s.crease);
        let (x, z) = (0.5 * l, 0.5 * d);
        let mut layer = self.bowed(self.walls(0.0, h - t));
        self.bottom(&mut layer, 0.1 * MM);
        let panel = self.net.top_panel(d);
        let frame = Frame::new(Vec3::new(-x + r, h, z - r), Vec3::X, Vec3::NEG_Z);
        let outline = mesh::rect(Vec2::ZERO, Vec2::new(l - 2.0 * r, d - 2.0 * r));
        board::plate(&mut layer, &frame, &outline, &[], t, |p| self.top_uv(panel, frame.at(p)));
        self.edge_strips(&mut layer, panel);
        let fin_frame = Frame::new(Vec3::new(-x + 0.3 * MM, h + 0.3 * MM, 0.25 * d), Vec3::X, Vec3::NEG_Z);
        let fin_size = Vec2::new(l - 0.6 * MM, s.fin * 0.7);
        board::plate(&mut layer, &fin_frame, &mesh::rect(Vec2::ZERO, fin_size), &[], 0.5 * MM, |p| {
            self.art.uv(panel.min + (p * 0.5).min(panel.size))
        });
        let ear = (0.4 * d).min(0.28 * l);
        for sign in [-1.0f32, 1.0] {
            let column = self.net.body_panel(if sign > 0.0 { 2 } else { 0 });
            let proud = 0.35 * MM;
            let uv = |p: Vec3| self.art.uv(Vec2::new(column.min.x + column.size.x * (p.z + z) / d, self.net.top + (h - p.y)));
            let (a, b, c) = (
                Vec3::new(sign * (x + proud), h, z - 0.4 * MM),
                Vec3::new(sign * (x + proud), h, -z + 0.4 * MM),
                Vec3::new(sign * (x + proud), h - ear, 0.0),
            );
            triangle(&mut layer, a, b, c, uv, sign);
        }
        let seam = 8.0 * MM;
        let seam_frame = Frame::new(Vec3::new(seam * 0.5, 0.5 * MM, -z - 0.2 * MM), Vec3::NEG_X, Vec3::Y);
        let back = self.net.back();
        board::plate(&mut layer, &seam_frame, &mesh::rect(Vec2::ZERO, Vec2::new(seam, h - 1.0 * MM)), &[], 0.2 * MM, |p| {
            self.art.uv(back.min + Vec2::new(0.5 * back.size.x + p.x - 0.5 * seam, back.size.y - p.y))
        });
        self.add(part, 0, &layer);
        part.hull(hull::cuboid(Vec3::new(-x, 0.0, -z), Vec3::new(x, h, z)));
        part.hull(hull::cuboid(Vec3::new(-x, h, -0.2 * d), Vec3::new(x, h + 0.3 * MM, 0.25 * d)));
        if s.straw {
            let radius = 2.0 * MM;
            let slot = part.material(Material::plastic(Vec3::new(0.9, 0.9, 0.86), 0.35));
            let straw_at = Vec3::new(0.3 * l, 0.12 * h, -z - radius - 0.3 * MM);
            let shape = mesh::cylinder(radius, 0.0, 0.72 * h, 0.4 * MM, 14).transformed(glam::Affine3A::from_translation(straw_at));
            part.add(slot, &shape);
            part.hull(hull::cuboid(straw_at - Vec3::new(radius, 0.0, radius), straw_at + Vec3::new(radius, 0.72 * h, radius)));
        }
    }

    fn sleeve(&self, part: &mut Part) {
        let s = self.spec;
        let (l, h, d, t, r) = (s.size.x, s.size.y, s.size.z, s.board, s.crease);
        let z = 0.5 * d;
        let corners = [Vec2::new(-z, 0.0), Vec2::new(z, 0.0), Vec2::new(z, h), Vec2::new(-z, h)];
        let section = rounded_section(&corners, r, 4, true, false);
        let frame = SweepFrame { origin: Vec3::ZERO, x: Vec3::Z, y: Vec3::Y, axis: Vec3::X };
        let mut layer = Layer::new();
        let art = self.art;
        let sleeve_l = l * s.band;
        let banded = s.band < 1.0;
        board::sweep(&mut layer, &section, &frame, -0.5 * sleeve_l..0.5 * sleeve_l, t, |sp, a| art.uv(Vec2::new(0.5 * sleeve_l - a, sp)));
        self.add(part, 0, &layer);
        part.hull(hull::cuboid(Vec3::new(-0.5 * sleeve_l, 0.0, -z), Vec3::new(0.5 * sleeve_l, h, z)));
        let travel = if banded { 0.5 * (l - sleeve_l) } else { 0.7 * l };
        let tray = part.joint("tray", Joint::prismatic("tray", 0, 0, Vec3::X, 0.0..travel).held().at_rest(0.0));
        let clearance = 0.5 * MM;
        let tray_l = if banded { l } else { l - 1.5 * MM };
        let (tray_d, tray_h) = (d - 2.0 * t - 2.0 * clearance, h - 2.0 * t - 1.5 * clearance);
        let mut tray_layer = Layer::new();
        let base_frame = Frame::new(Vec3::new(-0.5 * tray_l, t + 0.3 * MM, 0.5 * tray_d), Vec3::X, Vec3::NEG_Z);
        let lining = self.art.uv(Vec2::splat(0.4 * MM));
        let lining_uv = |_: Vec2| lining;
        board::plate(&mut tray_layer, &base_frame, &mesh::rect(Vec2::ZERO, Vec2::new(tray_l, tray_d)), &[], t, lining_uv);
        for (wz, face) in [(0.5 * tray_d, 1.0f32), (-0.5 * tray_d + t, -1.0)] {
            let wall = Frame::new(Vec3::new(-face * 0.5 * tray_l, t + 0.3 * MM, wz), Vec3::X * face, Vec3::Y);
            board::plate(&mut tray_layer, &wall, &mesh::rect(Vec2::ZERO, Vec2::new(tray_l, tray_h)), &[], t, lining_uv);
        }
        let notch_r = (0.55 * tray_h).min(0.28 * tray_d);
        for (ex, face) in [(0.5 * tray_l, 1.0f32), (-0.5 * tray_l + t, -1.0)] {
            let wall = Frame::new(Vec3::new(ex, t + 0.3 * MM, -0.5 * tray_d * face), Vec3::Z * face, Vec3::Y);
            let outline = if face > 0.0 && !banded {
                notched_outline(tray_d, tray_h, notch_r)
            } else {
                mesh::rect(Vec2::ZERO, Vec2::new(tray_d, tray_h))
            };
            board::plate(&mut tray_layer, &wall, &outline, &[], t, lining_uv);
        }
        if banded {
            let lid_frame = Frame::new(Vec3::new(-0.5 * tray_l, t + 0.3 * MM + tray_h, 0.5 * tray_d), Vec3::X, Vec3::NEG_Z);
            board::plate(&mut tray_layer, &lid_frame, &mesh::rect(Vec2::ZERO, Vec2::new(tray_l, tray_d)), &[], t, lining_uv);
            let kraft = part.material_on(tray, self.raw.clone());
            part.add(kraft, &tray_layer.printed);
            part.add(kraft, &tray_layer.raw);
        } else {
            self.add(part, tray, &tray_layer);
        }
        part.hull_on(
            tray,
            hull::cuboid(Vec3::new(-0.5 * tray_l, t + 0.3 * MM, -0.5 * tray_d), Vec3::new(0.5 * tray_l, h - t - clearance, 0.5 * tray_d)),
        );
    }
}

fn triangle(layer: &mut Layer, a: Vec3, b: Vec3, c: Vec3, uv: impl Fn(Vec3) -> Vec2, sign: f32) {
    let (e1, e2) = (b - a, c - a);
    let normal = e1.cross(e2);
    let (p, q, r) = if normal.x * sign >= 0.0 { (a, b, c) } else { (a, c, b) };
    let i = layer.printed.vertex(p, uv(p));
    let j = layer.printed.vertex(q, uv(q));
    let k = layer.printed.vertex(r, uv(r));
    layer.printed.triangle(i, j, k);
    let (i, j, k) = (layer.raw.vertex(p, Vec2::ZERO), layer.raw.vertex(r, Vec2::ZERO), layer.raw.vertex(q, Vec2::ZERO));
    layer.raw.triangle(i, j, k);
}

fn notched_outline(width: f32, height: f32, radius: f32) -> Vec<Vec2> {
    let mut outline = vec![Vec2::ZERO, Vec2::new(width, 0.0), Vec2::new(width, height)];
    let center = Vec2::new(0.5 * width, height);
    outline.extend((0..=16).map(|k| {
        let a = std::f32::consts::PI * k as f32 / 16.0;
        center + Vec2::new(a.cos(), -a.sin()) * radius
    }));
    outline.push(Vec2::new(0.0, height));
    outline
}

fn oval_outline(center: Vec2, radius: Vec2, n: u32) -> Vec<Vec2> {
    (0..n)
        .map(|k| {
            let a = std::f32::consts::TAU * k as f32 / n as f32;
            center + Vec2::new(a.cos(), a.sin()) * radius
        })
        .collect()
}

fn tissue_puff(width: f32, height: f32, seed: u64) -> Shape {
    let mut rng = Rng::new(seed ^ 0x51ED);
    let (cols, rows) = (40usize, 28usize);
    let waves: Vec<(f32, f32, f32)> =
        (0..5).map(|_| (rng.range(&(0.8..2.6)), rng.range(&(0.0..std::f32::consts::TAU)), rng.range(&(0.012..0.04)))).collect();
    let surface = |u: f32, v: f32, side: f32| {
        let crumple: f32 = waves.iter().map(|&(f, p, a)| a * (f * (u + 1.7 * v) * 3.1 + p).sin()).sum();
        let spread = 0.5 * width * (1.0 - 0.75 * v * v) * (u * 2.0 - 1.0);
        let y = height * (0.05 + 0.95 * v) * (1.0 - 0.28 * (u * 2.0 - 1.0).powi(2)) + height * 0.5 * crumple * v;
        let bulge = 12.0 * MM * (v * std::f32::consts::PI).sin() * (1.0 - (2.0 * u - 1.0).powi(2)) * (0.5 + side * 0.5);
        let lean = 10.0 * MM * crumple * 4.0 * v + height * 0.15 * v * v * (3.0 * u).sin();
        Vec3::new(spread, y, bulge * side + lean)
    };
    let grid_side = |side: f32| -> Vec<Vec<Vec3>> {
        (0..=rows).map(|j| (0..=cols).map(|i| surface(i as f32 / cols as f32, j as f32 / rows as f32, side)).collect()).collect()
    };
    let (front, back) = (grid_side(1.0), grid_side(-1.0));
    let mut s = mesh::grid(&front, false);
    let back = mesh::grid(&back, false).flipped();
    s.append(&back);
    s
}

pub fn folding_carton(rng: &mut Rng) -> Part {
    FoldingCarton::sample(rng).build(rng)
}
