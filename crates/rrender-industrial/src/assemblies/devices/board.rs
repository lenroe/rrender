use std::f32::consts::FRAC_PI_2;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;

use crate::assembly::{Assembly, AssemblyKind};
use crate::families::electronics::{
    self as el, Axial, AxialStyle, BgaIc, BoardHeatsink, ChipPassive, Crystal, CrystalStyle, DipIc, DipSocket, Electrolytic, FilmCapacitor,
    HeaderStyle, Inductor, InductorStyle, LeadlessIc, Led, LedPackage, OnBoard, PcbRelay, PcbTerminal, PinHeader, PowerPackage, PowerStyle,
    RelayStyle, Rj45Jack, SmallDiscrete, SmallStyle, SmdIc, Tantalum, TerminalStyle, Transformer, Trimmer, TrimmerStyle, UsbConnector,
    UsbStyle,
};
use crate::families::nuts;
use crate::families::screws::{Coating, MachineForm, MachineScrew};
use crate::mesh::{Shape, circle_at, cuboid, cylinder, plate_xz, rounded_rect, tube};
use crate::metric::{MM, Metric};
use crate::{Part, hull};

#[derive(Clone, Debug)]
pub enum Comp {
    Smd(SmdIc),
    Qfn(LeadlessIc),
    Bga(BgaIc),
    Dip(DipIc),
    Power(PowerPackage),
    Small(SmallDiscrete),
    Chip(ChipPassive),
    Tantalum(Tantalum),
    Electrolytic(Electrolytic),
    Film(FilmCapacitor),
    Inductor(Inductor),
    Crystal(Crystal),
    Axial(Axial),
    Header(PinHeader),
    Usb(UsbConnector),
    Rj45(Rj45Jack),
    Terminal(PcbTerminal),
    Socket(DipSocket),
    Led(Led),
    Trimmer(Trimmer),
    Relay(PcbRelay),
    HeatSink(BoardHeatsink),
    Transformer(Transformer),
}

macro_rules! each {
    ($self:expr, $c:ident => $e:expr) => {
        match $self {
            Comp::Smd($c) => $e,
            Comp::Qfn($c) => $e,
            Comp::Bga($c) => $e,
            Comp::Dip($c) => $e,
            Comp::Power($c) => $e,
            Comp::Small($c) => $e,
            Comp::Chip($c) => $e,
            Comp::Tantalum($c) => $e,
            Comp::Electrolytic($c) => $e,
            Comp::Film($c) => $e,
            Comp::Inductor($c) => $e,
            Comp::Crystal($c) => $e,
            Comp::Axial($c) => $e,
            Comp::Header($c) => $e,
            Comp::Usb($c) => $e,
            Comp::Rj45($c) => $e,
            Comp::Terminal($c) => $e,
            Comp::Socket($c) => $e,
            Comp::Led($c) => $e,
            Comp::Trimmer($c) => $e,
            Comp::Relay($c) => $e,
            Comp::HeatSink($c) => $e,
            Comp::Transformer($c) => $e,
        }
    };
}

impl Comp {
    pub fn on(&self) -> &dyn OnBoard {
        each!(self, c => c)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        each!(self, c => c.build(rng))
    }

    fn prefix(&self) -> &'static str {
        match self {
            Comp::Smd(_) | Comp::Qfn(_) | Comp::Bga(_) | Comp::Dip(_) => "U",
            Comp::Power(_) => "Q",
            Comp::Small(s) => match s.style {
                SmallStyle::Sod123 | SmallStyle::Sma(_) => "D",
                SmallStyle::Sot223 | SmallStyle::Sot89 => "U",
                _ => "Q",
            },
            Comp::Chip(c) if c.resistor => "R",
            Comp::Chip(_) | Comp::Tantalum(_) | Comp::Electrolytic(_) | Comp::Film(_) => "C",
            Comp::Inductor(_) => "L",
            Comp::Crystal(_) => "Y",
            Comp::Axial(a) => match a.style {
                AxialStyle::Resistor { .. } => "R",
                AxialStyle::Fuse => "F",
                _ => "D",
            },
            Comp::Header(_) | Comp::Usb(_) | Comp::Rj45(_) | Comp::Terminal(_) => "J",
            Comp::Socket(_) => "X",
            Comp::Led(_) => "D",
            Comp::Trimmer(_) => "RV",
            Comp::Relay(_) => "K",
            Comp::HeatSink(_) => "HS",
            Comp::Transformer(_) => "T",
        }
    }

    fn low(&self) -> bool {
        self.on().height() < 3.0 * MM
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BoardEdge {
    Front,
    Right,
    Back,
    Left,
}

impl BoardEdge {
    pub fn normal(self) -> Vec2 {
        match self {
            BoardEdge::Front => -Vec2::Y,
            BoardEdge::Right => Vec2::X,
            BoardEdge::Back => Vec2::Y,
            BoardEdge::Left => -Vec2::X,
        }
    }

    fn turns(self) -> u32 {
        match self {
            BoardEdge::Front => 0,
            BoardEdge::Right => 3,
            BoardEdge::Back => 2,
            BoardEdge::Left => 1,
        }
    }
}

#[derive(Clone, Debug)]
pub struct Placed {
    pub item: usize,
    pub at: Affine3A,
    pub after: Option<usize>,
    pub tht: bool,
    pub label: Option<(String, Vec2)>,
}

const MASKS: [(Vec3, Vec3); 7] = [
    (Vec3::new(0.02, 0.2, 0.06), Vec3::new(0.85, 0.85, 0.82)),
    (Vec3::new(0.03, 0.25, 0.08), Vec3::new(0.85, 0.85, 0.82)),
    (Vec3::new(0.02, 0.2, 0.06), Vec3::new(0.85, 0.85, 0.82)),
    (Vec3::new(0.01, 0.06, 0.28), Vec3::new(0.85, 0.85, 0.82)),
    (Vec3::splat(0.012), Vec3::new(0.85, 0.85, 0.82)),
    (Vec3::new(0.35, 0.02, 0.02), Vec3::new(0.85, 0.85, 0.82)),
    (Vec3::splat(0.75), Vec3::splat(0.02)),
];

#[derive(Clone, Debug)]
pub struct BoardDesign {
    pub size: Vec2,
    pub thickness: f32,
    pub mask: Vec3,
    pub silk: Vec3,
    pub gold: bool,
    pub corner: f32,
    pub mounts: Vec<Vec2>,
    pub mount_d: f32,
    pub items: Vec<Comp>,
    pub placed: Vec<Placed>,
    pub hardware: Vec<(Part, Affine3A, usize)>,
    taken: Vec<(Vec2, Vec2)>,
    pub what: String,
    pub front_reach: f32,
}

impl BoardDesign {
    pub fn new(size: Vec2, inset: f32, rng: &mut Rng) -> Self {
        let (mask, silk) = *rng.choose(&MASKS);
        let mounts: Vec<Vec2> = if size.min_element() >= 30.0 * MM {
            let h = 0.5 * size - Vec2::splat(inset);
            [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)].map(|(x, z)| Vec2::new(x * h.x, z * h.y)).to_vec()
        } else {
            Vec::new()
        };
        let corner = if rng.chance(0.5) { rng.range(&(0.5..3.0)) * MM } else { 0.0 };
        let mut d = Self {
            size,
            thickness: 1.6 * MM,
            mask,
            silk,
            gold: rng.chance(0.4),
            corner,
            mounts,
            mount_d: 3.2 * MM,
            items: Vec::new(),
            placed: Vec::new(),
            hardware: Vec::new(),
            taken: Vec::new(),
            what: String::new(),
            front_reach: 0.0,
        };
        for &m in &d.mounts.clone() {
            d.taken.push((m - Vec2::splat(3.5 * MM), m + Vec2::splat(3.5 * MM)));
        }
        d
    }

    pub fn line(&mut self, comp: Comp) -> usize {
        self.items.push(comp);
        self.items.len() - 1
    }

    fn frame(&self, pos: Vec2, turns: u32) -> Affine3A {
        Affine3A::from_translation(Vec3::new(pos.x, self.thickness, pos.y)) * Affine3A::from_rotation_y(turns as f32 * FRAC_PI_2)
    }

    fn rect(&self, item: usize, pos: Vec2, turns: u32) -> (Vec2, Vec2) {
        let (lo, hi) = self.items[item].on().extent();
        let t = self.frame(pos, turns);
        let corners = [lo, Vec2::new(hi.x, lo.y), hi, Vec2::new(lo.x, hi.y)].map(|c| {
            let p = t.transform_point3(Vec3::new(c.x, 0.0, c.y));
            Vec2::new(p.x, p.z)
        });
        corners.iter().fold((Vec2::splat(f32::MAX), Vec2::splat(f32::MIN)), |(a, b), c| (a.min(*c), b.max(*c)))
    }

    fn free(&self, (lo, hi): (Vec2, Vec2), margin: f32, overhang: Option<BoardEdge>) -> bool {
        let h = 0.5 * self.size - Vec2::splat(0.6 * MM);
        let inside = |v: f32, lim: f32, out: bool| out || (-lim..=lim).contains(&v);
        let n = overhang.map(BoardEdge::normal).unwrap_or(Vec2::ZERO);
        if !(inside(lo.x, h.x, n.x < 0.0) && inside(hi.x, h.x, n.x > 0.0) && inside(lo.y, h.y, n.y < 0.0) && inside(hi.y, h.y, n.y > 0.0)) {
            return false;
        }
        let (lo, hi) = (lo - Vec2::splat(margin), hi + Vec2::splat(margin));
        self.taken.iter().all(|(a, b)| hi.x <= a.x || lo.x >= b.x || hi.y <= a.y || lo.y >= b.y)
    }

    fn record(&mut self, item: usize, at: Affine3A, rect: (Vec2, Vec2), after: Option<usize>) -> usize {
        self.taken.push(rect);
        let tht = !self.items[item].on().holes().is_empty();
        self.placed.push(Placed { item, at, after, tht, label: None });
        self.placed.len() - 1
    }

    pub fn put(&mut self, item: usize, pos: Vec2, turns: u32, margin: f32) -> Option<usize> {
        let rect = self.rect(item, pos, turns);
        self.free(rect, margin, None).then(|| self.record(item, self.frame(pos, turns), rect, None))
    }

    pub fn put_on(&mut self, item: usize, at: Affine3A, after: Option<usize>) -> usize {
        let tht = !self.items[item].on().holes().is_empty();
        self.placed.push(Placed { item, at, after, tht, label: None });
        self.placed.len() - 1
    }

    pub fn put_edge(&mut self, item: usize, edge: BoardEdge, along: f32, overhang: f32, margin: f32) -> Option<usize> {
        let turns = edge.turns();
        let overhang = overhang + if edge == BoardEdge::Front { self.front_reach } else { 0.0 };
        let (lo, hi) = self.rect(item, Vec2::ZERO, turns);
        let n = edge.normal();
        let t = n.perp();
        let half = 0.5 * self.size;
        let reach = [lo, hi, Vec2::new(lo.x, hi.y), Vec2::new(hi.x, lo.y)].iter().map(|c| c.dot(n)).fold(f32::MIN, f32::max);
        let edge_at = (half * n.abs()).length() + overhang - reach;
        let span = (half * t.abs()).length();
        let (tlo, thi) =
            ([lo, hi].iter().map(|c| c.dot(t)).fold(f32::MAX, f32::min), [lo, hi].iter().map(|c| c.dot(t)).fold(f32::MIN, f32::max));
        let room = (span - 1.0 * MM - thi.max(-tlo)).max(0.0);
        for k in 0..12 {
            let wobble = if k == 0 { 0.0 } else { (k as f32 * 0.37).sin() * 0.5 };
            let a = ((along + wobble).clamp(-0.5, 0.5)) * 2.0 * room;
            let pos = n * edge_at + t * a;
            let rect = self.rect(item, pos, turns);
            if self.free(rect, margin, Some(edge)) {
                return Some(self.record(item, self.frame(pos, turns), rect, None));
            }
        }
        None
    }

    pub fn put_near(&mut self, rng: &mut Rng, item: usize, target: Vec2, radius: f32, margin: f32, after: Option<usize>) -> Option<usize> {
        for k in 0..60 {
            let r = radius * (k as f32 / 60.0).sqrt();
            let a = rng.range(&(0.0..std::f32::consts::TAU));
            let pos = target + Vec2::from_angle(a) * r;
            let turns = if rng.chance(0.5) { 0 } else { 1 } + if rng.chance(0.2) { 2 } else { 0 };
            let rect = self.rect(item, pos, turns);
            if self.free(rect, margin, None) {
                let at = self.frame(pos, turns);
                let p = self.record(item, at, rect, after);
                return Some(p);
            }
        }
        None
    }

    pub fn put_any(&mut self, rng: &mut Rng, item: usize, margin: f32) -> Option<usize> {
        let r = 0.5 * self.size.length();
        self.put_near(rng, item, Vec2::ZERO, r, margin, None)
    }

    pub fn hug(&mut self, ic: usize, item: usize, count: usize) {
        let at = self.placed[ic].at;
        let (lo, hi) = self.items[self.placed[ic].item].on().extent();
        let (clo, chi) = self.items[item].on().extent();
        let c = 0.5 * (chi - clo).max_element() + 0.5 * MM;
        let spots = [
            (Vec2::new(0.25 * hi.x, lo.y - c), 0),
            (Vec2::new(hi.x + c, 0.25 * lo.y), 1),
            (Vec2::new(0.25 * lo.x, hi.y + c), 0),
            (Vec2::new(lo.x - c, 0.25 * hi.y), 1),
            (Vec2::new(-0.3 * hi.x, lo.y - c), 0),
            (Vec2::new(hi.x + c, -0.3 * lo.y), 1),
            (Vec2::new(-0.3 * lo.x, hi.y + c), 0),
            (Vec2::new(lo.x - c, -0.3 * hi.y), 1),
        ];
        let mut n = 0;
        for (local, turn) in spots {
            if n >= count {
                break;
            }
            let p = at.transform_point3(Vec3::new(local.x, 0.0, local.y));
            let ic_turns = (at.matrix3.x_axis.z.atan2(at.matrix3.x_axis.x) / -FRAC_PI_2).round().rem_euclid(4.0) as u32;
            if self.put(item, Vec2::new(p.x, p.z), (turn + ic_turns) % 4, 0.15 * MM).is_some() {
                n += 1;
            }
        }
    }

    pub fn label(&mut self) {
        let mut counts: Vec<(&'static str, u32)> = Vec::new();
        for i in 0..self.placed.len() {
            let comp = &self.items[self.placed[i].item];
            let prefix = comp.prefix();
            let n = match counts.iter_mut().find(|(p, _)| *p == prefix) {
                Some((_, n)) => {
                    *n += 1;
                    *n
                }
                None => {
                    counts.push((prefix, 1));
                    1
                }
            };
            if matches!(comp, Comp::Chip(_))
                || self.placed[i].at.translation.y > self.thickness + 1e-4
                || self.placed[i].at.matrix3.y_axis.y < 0.0
            {
                continue;
            }
            let text = format!("{prefix}{n}");
            let h = 1.0 * MM;
            let w = text.len() as f32 * h * 6.0 / 7.0;
            let at = self.placed[i].at;
            let (lo, hi) = {
                let (a, b) = self.items[self.placed[i].item].on().extent();
                let corners = [a, Vec2::new(b.x, a.y), b, Vec2::new(a.x, b.y)].map(|c| {
                    let p = at.transform_point3(Vec3::new(c.x, 0.0, c.y));
                    Vec2::new(p.x, p.z)
                });
                corners.iter().fold((Vec2::splat(f32::MAX), Vec2::splat(f32::MIN)), |(a, b), c| (a.min(*c), b.max(*c)))
            };
            let mid = 0.5 * (lo + hi);
            for center in [
                Vec2::new(mid.x, lo.y - 0.6 * h - 0.4 * MM),
                Vec2::new(mid.x, hi.y + 0.6 * h + 0.4 * MM),
                Vec2::new(hi.x + 0.5 * w + 0.4 * MM, mid.y),
                Vec2::new(lo.x - 0.5 * w - 0.4 * MM, mid.y),
            ] {
                let rect = (center - Vec2::new(0.5 * w, 0.6 * h), center + Vec2::new(0.5 * w, 0.6 * h));
                if self.free(rect, 0.1 * MM, None) {
                    self.taken.push(rect);
                    self.placed[i].label = Some((text, center));
                    break;
                }
            }
        }
    }

    pub fn build_board(&self, rng: &mut Rng) -> Part {
        let t = self.thickness;
        let mask_name = match () {
            _ if self.mask.y > 0.15 && self.mask.x < 0.1 => "green",
            _ if self.mask.z > 0.2 => "blue",
            _ if self.mask.x > 0.3 && self.mask.y < 0.1 => "red",
            _ if self.mask.x > 0.5 => "white",
            _ => "black",
        };
        let mut part = Part::new(
            "circuit_board",
            format!(
                "PCB {:.0}×{:.0} mm, FR4 1.6 mm, {mask_name} solder mask, {}{}",
                self.size.x / MM,
                self.size.y / MM,
                if self.gold { "ENIG" } else { "HASL" },
                if self.what.is_empty() { String::new() } else { format!(", {}", self.what) }
            ),
        );
        let fr4 = part.material(Material::plastic(Vec3::new(0.45, 0.42, 0.25), 0.6));
        let mask = part.material(Material::plastic(self.mask, 0.3).clearcoat(0.7, 0.08));
        let metal = part.material(if self.gold { Material::metal(crate::finish::f0::GOLD, 0.2) } else { crate::finish::tin(rng) });
        let hole_m = part.material(Material::plastic(Vec3::splat(0.01), 0.9));
        let silk = part.material(Material::plastic(self.silk, 0.6));
        let outline = rounded_rect(self.size, self.corner);
        let mount_holes: Vec<Vec<Vec2>> = self.mounts.iter().map(|c| circle_at(*c, 0.5 * self.mount_d, 24)).collect();
        let skin = 0.04 * MM;
        part.add(fr4, &plate_xz(&outline, &mount_holes, skin, t - skin, 0.0));
        let mask_holes: Vec<Vec<Vec2>> = self.mounts.iter().map(|c| circle_at(*c, 0.5 * self.mount_d + 1.2 * MM, 24)).collect();
        for (y0, y1) in [(t - skin, t), (0.0, skin)] {
            part.add(mask, &plate_xz(&outline, &mask_holes, y0, y1, 0.0));
        }
        let mut metal_s = Shape::new();
        let mut holes_s = Shape::new();
        for c in &self.mounts {
            let at = Affine3A::from_translation(Vec3::new(c.x, 0.0, c.y));
            metal_s.append_at(&tube(0.5 * self.mount_d, 0.5 * self.mount_d + 1.2 * MM, 0.0, t + 0.02 * MM, 0.0, 24), at);
        }
        for p in &self.placed {
            let comp = self.on_top(p);
            let flip = p.at.matrix3.y_axis.y < 0.0;
            for (c, d) in comp.holes() {
                let w = p.at.transform_point3(Vec3::new(c.x, 0.0, c.y));
                let at = Affine3A::from_translation(Vec3::new(w.x, 0.0, w.z));
                let r = 0.5 * d;
                let ring = (r + 0.5 * MM).max(r * 1.6);
                metal_s.append_at(&tube(r, ring, t - 0.005 * MM, t + 0.03 * MM, 0.0, 16), at);
                metal_s.append_at(&tube(r, ring, -0.03 * MM, 0.005 * MM, 0.0, 16), at);
                holes_s.append_at(&cylinder(r, -0.02 * MM, t + 0.02 * MM, 0.0, 16), at);
            }
            if !flip {
                for (c, size) in comp.pads() {
                    let a = p.at;
                    let corners = [Vec2::new(-0.5, -0.5), Vec2::new(0.5, 0.5)].map(|k| {
                        let q = a.transform_point3(Vec3::new(c.x + k.x * size.x, 0.0, c.y + k.y * size.y));
                        Vec2::new(q.x, q.z)
                    });
                    let (lo, hi) = (corners[0].min(corners[1]), corners[0].max(corners[1]));
                    metal_s.append(&cuboid(Vec3::new(lo.x, t - 0.01 * MM, lo.y), Vec3::new(hi.x, t + 0.03 * MM, hi.y)));
                }
            }
        }
        for (sx, sz) in [(-1.0f32, 1.0f32), (1.0, -1.0)] {
            let c = Vec2::new(sx * (0.5 * self.size.x - 3.0 * MM), sz * (0.5 * self.size.y - 8.0 * MM));
            let rect = (c - Vec2::splat(1.5 * MM), c + Vec2::splat(1.5 * MM));
            if self.free(rect, 0.0, None) {
                metal_s.append(
                    &cylinder(0.5 * MM, t - 0.01 * MM, t + 0.03 * MM, 0.0, 16)
                        .transformed(Affine3A::from_translation(Vec3::new(c.x, 0.0, c.y))),
                );
            }
        }
        part.add(metal, &metal_s);
        part.add(hole_m, &holes_s);
        let mut silk_s = Shape::new();
        let line = 0.15 * MM;
        let h = 0.5 * self.size;
        for p in &self.placed {
            if p.at.matrix3.y_axis.y < 0.0 || p.at.translation.y > t + 1e-4 {
                continue;
            }
            let comp = &self.items[p.item];
            if matches!(comp, Comp::Chip(_)) {
                continue;
            }
            let (a, b) = comp.on().extent();
            let corners = [a, Vec2::new(b.x, a.y), b, Vec2::new(a.x, b.y)].map(|c| {
                let q = p.at.transform_point3(Vec3::new(c.x, 0.0, c.y));
                Vec2::new(q.x, q.z)
            });
            let (lo, hi) = corners.iter().fold((Vec2::splat(f32::MAX), Vec2::splat(f32::MIN)), |(a, b), c| (a.min(*c), b.max(*c)));
            let (lo, hi) =
                ((lo - Vec2::splat(0.3 * MM)).max(-h + Vec2::splat(0.3 * MM)), (hi + Vec2::splat(0.3 * MM)).min(h - Vec2::splat(0.3 * MM)));
            if hi.x - lo.x < 1.0 * MM || hi.y - lo.y < 1.0 * MM {
                continue;
            }
            let y = (t, t + 0.012 * MM);
            for (a, b) in [
                (Vec2::new(lo.x, lo.y), Vec2::new(hi.x, lo.y + line)),
                (Vec2::new(lo.x, hi.y - line), Vec2::new(hi.x, hi.y)),
                (Vec2::new(lo.x, lo.y), Vec2::new(lo.x + line, hi.y)),
                (Vec2::new(hi.x - line, lo.y), Vec2::new(hi.x, hi.y)),
            ] {
                silk_s.append(&cuboid(Vec3::new(a.x, y.0, a.y), Vec3::new(b.x, y.1, b.y)));
            }
            if let Some((text, c)) = &p.label {
                silk_s.append(&crate::text::marking(
                    std::slice::from_ref(text),
                    1.0 * MM,
                    Affine3A::from_translation(Vec3::new(c.x, t, c.y)),
                ));
            }
        }
        part.add(silk, &silk_s);
        part.hull(hull::cuboid(Vec3::new(-h.x, 0.0, -h.y), Vec3::new(h.x, t, h.y)));
        part
    }

    fn on_top(&self, p: &Placed) -> &dyn OnBoard {
        self.items[p.item].on()
    }

    pub fn add_to(&self, a: &mut Assembly, at: Affine3A, link: usize, after: &[usize], rng: &mut Rng) -> (usize, Vec<usize>) {
        let board_part = a.part(self.build_board(rng));
        let board = a.place_on(link, board_part, at, after);
        let mut parts: Vec<Option<usize>> = vec![None; self.items.len()];
        let mut members = vec![usize::MAX; self.placed.len()];
        let mut tall: Vec<usize> = (0..self.placed.len()).filter(|&i| !self.items[self.placed[i].item].low()).collect();
        tall.sort_by(|&x, &y| self.items[self.placed[y].item].on().height().total_cmp(&self.items[self.placed[x].item].on().height()));
        tall.truncate(24);
        let smd: Vec<usize> = (0..self.placed.len()).filter(|&i| !self.placed[i].tht && self.placed[i].after.is_none()).collect();
        let tht: Vec<usize> = (0..self.placed.len()).filter(|&i| self.placed[i].tht && self.placed[i].after.is_none()).collect();
        let rest: Vec<usize> = (0..self.placed.len()).filter(|&i| self.placed[i].after.is_some()).collect();
        let mut smd_members = Vec::new();
        for order in [smd, tht, rest] {
            for i in order {
                let p = &self.placed[i];
                let part = *parts[p.item].get_or_insert_with(|| a.part(self.items[p.item].build(rng)));
                let deps: Vec<usize> = match p.after {
                    Some(h) => vec![members[h]],
                    None if p.tht && !smd_members.is_empty() => smd_members.clone(),
                    None => vec![board],
                };
                let m = a.place_on(link, part, at * p.at, &deps);
                if !p.tht && p.after.is_none() {
                    smd_members.push(m);
                }
                members[i] = m;
                if !a.parts[part].articulation.is_rigid() {
                } else if tall.contains(&i) {
                    let on = self.items[p.item].on();
                    let (lo, hi) = on.extent();
                    let b = hull::cuboid(Vec3::new(lo.x, 0.0, lo.y), Vec3::new(hi.x, on.height(), hi.y));
                    a.collide(m, vec![hull::transformed(&b, at * p.at)]);
                } else {
                    a.uncollided(m);
                }
            }
        }
        for (part, place, host) in &self.hardware {
            let p = a.part(part.clone());
            let m = a.place_on(link, p, at * *place, &[members[*host]]);
            a.uncollided(m);
        }
        (board, members)
    }

    pub fn keep_out(&mut self, lo: Vec2, hi: Vec2) {
        self.taken.push((lo, hi));
    }

    pub fn max_height(&self) -> f32 {
        self.placed.iter().map(|p| p.at.translation.y - self.thickness + self.items[p.item].on().height()).fold(0.0, f32::max)
    }

    pub fn spot(&self, p: usize) -> Vec2 {
        let t = self.placed[p].at.translation;
        Vec2::new(t.x, t.z)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Flavor {
    Controller,
    Io,
    ThroughHole,
}

pub(super) fn chip(design: &mut BoardDesign, code: &str, resistor: bool, rng: &mut Rng) -> usize {
    let c = if resistor { ChipPassive::resistor(code, rng) } else { ChipPassive::capacitor(code, rng) };
    design.line(Comp::Chip(c))
}

pub(super) fn power_section(d: &mut BoardDesign, input: usize, rng: &mut Rng) {
    let near = d.spot(input) * 0.75;
    let r = 0.3 * d.size.min_element();
    let buck = rng.chance(0.6);
    let reg = if buck {
        if rng.chance(0.5) { Comp::Smd(SmdIc::of("SOIC-8", rng)) } else { Comp::Small(SmallDiscrete::new(SmallStyle::Sot23(6), rng)) }
    } else if rng.chance(0.5) {
        Comp::Small(SmallDiscrete::new(SmallStyle::Sot223, rng))
    } else {
        Comp::Power(PowerPackage::new(PowerStyle::To252, rng))
    };
    let reg = d.line(reg);
    let Some(reg_p) = d.put_near(rng, reg, near, r, 0.8 * MM, None) else { return };
    let at = d.spot(reg_p);
    if buck {
        let l = d.line(Comp::Inductor(Inductor::new(if rng.chance(0.6) { InductorStyle::Shielded } else { InductorStyle::Molded }, rng)));
        d.put_near(rng, l, at, r, 0.8 * MM, None);
        let diode = d.line(Comp::Small(SmallDiscrete::new(SmallStyle::Sma(1 + rng.below(2) as u32), rng)));
        d.put_near(rng, diode, at, r, 0.5 * MM, None);
    }
    let bulk = if rng.chance(0.6) {
        Comp::Electrolytic(Electrolytic::smd(*rng.choose(&[5.0, 6.3, 8.0]), rng))
    } else {
        Comp::Tantalum(Tantalum::case(rng.choose(&["B", "C", "D"]), rng))
    };
    let bulk = d.line(bulk);
    for _ in 0..rng.count(&(1..4)) {
        d.put_near(rng, bulk, at, r, 0.6 * MM, None);
    }
    let cap = chip(d, rng.choose(&["0805", "1206"]), false, rng);
    d.hug(reg_p, cap, rng.count(&(2..4)) as usize);
}

pub(super) fn indicators(d: &mut BoardDesign, edge: BoardEdge, rng: &mut Rng) {
    let led = d.line(Comp::Led(Led::new(
        *rng.choose(&[LedPackage::Chip(1.6 * MM, 0.8 * MM), LedPackage::Chip(2.0 * MM, 1.25 * MM), LedPackage::Plcc2]),
        rng,
    )));
    let res = chip(d, "0603", true, rng);
    let n = rng.count(&(1..5));
    let along = rng.range(&(-0.4..0.4));
    for k in 0..n {
        let a = along + (k as f32 - 0.5 * (n - 1) as f32) * 4.0 * MM / d.size.max_element();
        if let Some(p) = d.put_edge(led, edge, a, -1.2 * MM, 0.3 * MM) {
            let s = d.spot(p);
            d.put_near(rng, res, s - edge.normal() * 2.5 * MM, 2.5 * MM, 0.2 * MM, None);
        }
    }
}

pub(super) fn fill_passives(d: &mut BoardDesign, count: u32, rng: &mut Rng) {
    let codes = *rng.choose(&[&["0402", "0603"][..], &["0603", "0805"][..], &["0805", "1206"][..], &["0603", "0603"][..]]);
    let mut lines: Vec<usize> = (0..5).map(|k| chip(d, codes[k % codes.len()], k % 2 == 0, rng)).collect();
    lines.push(d.line(Comp::Small(SmallDiscrete::new(*rng.choose(&[SmallStyle::Sot23(3), SmallStyle::Sod123]), rng))));
    let ics: Vec<Vec2> = (0..d.placed.len())
        .filter(|&p| matches!(d.items[d.placed[p].item], Comp::Smd(_) | Comp::Qfn(_) | Comp::Bga(_) | Comp::Dip(_)))
        .map(|p| d.spot(p))
        .collect();
    let mut placed = 0;
    let mut tries = 0;
    while placed < count && tries < 4 * count + 20 {
        tries += 1;
        let center = if !ics.is_empty() && rng.chance(0.7) {
            *rng.choose(&ics) + Vec2::new(rng.range(&(-12.0..12.0)), rng.range(&(-12.0..12.0))) * MM
        } else {
            Vec2::new(rng.range(&(-0.45..0.45)) * d.size.x, rng.range(&(-0.45..0.45)) * d.size.y)
        };
        let group = rng.count(&(2..7));
        let item = if rng.chance(0.85) { lines[rng.below(5)] } else { lines[5] };
        for _ in 0..group {
            if d.put_near(rng, item, center, 6.0 * MM, 0.25 * MM, None).is_some() {
                placed += 1;
            }
        }
    }
}

fn controller(d: &mut BoardDesign, rng: &mut Rng) {
    let size = d.size;
    let mut input = None;
    if rng.chance(0.7) {
        let style = *rng.choose(&[UsbStyle::C, UsbStyle::MicroB, UsbStyle::B, UsbStyle::A]);
        let usb = d.line(Comp::Usb(UsbConnector::new(style, rng)));
        input = d.put_edge(usb, BoardEdge::Front, rng.range(&(-0.4..0.0)), 0.8 * MM, 0.5 * MM);
    }
    if size.x > 60.0 * MM && rng.chance(0.4) {
        let rj = d.line(Comp::Rj45(Rj45Jack::sample(rng)));
        d.put_edge(rj, BoardEdge::Front, rng.range(&(0.15..0.45)), 1.5 * MM, 0.5 * MM);
    }
    if input.is_none() || rng.chance(0.4) {
        let mut t = PcbTerminal::new(if rng.chance(0.7) { TerminalStyle::Screw } else { TerminalStyle::Spring }, rng);
        t.poles = 2;
        let term = d.line(Comp::Terminal(t));
        let edge = if input.is_some() { BoardEdge::Left } else { BoardEdge::Front };
        input = d.put_edge(term, edge, rng.range(&(-0.3..0.3)), 0.0, 0.5 * MM).or(input);
    }
    for _ in 0..rng.count(&(1..3)) {
        let mut h = if rng.chance(0.3) {
            PinHeader::new(HeaderStyle::Box, rng)
        } else {
            PinHeader::male(*rng.choose(&[1, 2]), rng.count(&(4..21)), rng)
        };
        if h.style == HeaderStyle::Male && rng.chance(0.3) {
            h.style = HeaderStyle::Female;
        }
        let item = d.line(Comp::Header(h));
        d.put_edge(item, BoardEdge::Back, rng.range(&(-0.4..0.4)), -MM, 0.8 * MM);
    }
    let main = match rng.below(5) {
        0 | 1 => Comp::Smd(SmdIc::of(rng.choose(&["LQFP-48", "LQFP-64", "LQFP-100", "TQFP-44", "LQFP-144"]), rng)),
        2 => Comp::Qfn(LeadlessIc::of(rng.choose(&["QFN-32 5×5", "QFN-48 7×7", "QFN-64 9×9"]), rng)),
        _ => Comp::Bga(BgaIc::of(rng.choose(&["BGA-144 13×13", "BGA-256 17×17", "CSPBGA-100 9×9"]), rng)),
    };
    let bga = matches!(main, Comp::Bga(_));
    let main = d.line(main);
    let center = Vec2::new(rng.range(&(-0.1..0.1)) * size.x, rng.range(&(-0.1..0.15)) * size.y);
    let Some(mcu) = d.put_near(rng, main, center, 0.4 * size.min_element(), 1.2 * MM, None) else { return };
    let decoupling = chip(d, rng.choose(&["0402", "0603"]), false, rng);
    d.hug(mcu, decoupling, 8);
    if let Some(i) = input {
        power_section(d, i, rng);
    }
    if rng.chance(0.85) {
        let style = *rng.choose(&[
            CrystalStyle::Ceramic(3.2, 2.5),
            CrystalStyle::Ceramic(5.0, 3.2),
            CrystalStyle::Hc49Smd,
            CrystalStyle::Ceramic(3.2, 2.5),
        ]);
        let x = d.line(Comp::Crystal(Crystal::new(style, rng)));
        if let Some(xp) = d.put_near(rng, x, d.spot(mcu), 0.25 * size.min_element(), 0.8 * MM, None) {
            let load = chip(d, "0402", false, rng);
            d.hug(xp, load, 2);
        }
    }
    let n = rng.count(&(2..(3 + (size.x * size.y / (1200.0 * MM * MM)) as u32).min(8)));
    let small =
        d.line(Comp::Smd(SmdIc::of(rng.choose(&["SOIC-8", "SOIC-8", "TSSOP-14", "TSSOP-20", "SOIC-16", "MSOP-10", "TSOP-II-54"]), rng)));
    let other = d.line(if rng.chance(0.5) {
        Comp::Qfn(LeadlessIc::of(rng.choose(&["QFN-16 3×3", "QFN-24 4×4", "DFN-8 3×3"]), rng))
    } else {
        Comp::Small(SmallDiscrete::new(SmallStyle::Sot23(5), rng))
    });
    let cap = chip(d, "0402", false, rng);
    for k in 0..n {
        let item = if k % 2 == 0 { small } else { other };
        if let Some(p) = d.put_any(rng, item, 1.2 * MM) {
            d.hug(p, cap, 1 + rng.below(2));
        }
    }
    if bga {
        let bead = d.line(Comp::Chip(ChipPassive { ceramic: Vec3::splat(0.05), ..ChipPassive::capacitor("0805", rng) }));
        for _ in 0..2 {
            d.put_near(rng, bead, d.spot(mcu), 0.35 * size.min_element(), 0.3 * MM, None);
        }
    }
    let edge = *rng.choose(&[BoardEdge::Right, BoardEdge::Left]);
    indicators(d, edge, rng);
    if rng.chance(0.4) {
        let t = d.line(Comp::Trimmer(Trimmer::new(TrimmerStyle::Smd, rng)));
        d.put_any(rng, t, 0.8 * MM);
    }
    let count = (size.x * size.y / (45.0 * MM * MM)) as u32;
    fill_passives(d, rng.count(&(count / 2..count.max(1) + 1)).min(140), rng);
    d.what = "controller".into();
}

fn io(d: &mut BoardDesign, rng: &mut Rng) {
    let size = d.size;
    let relay = rng.chance(0.65);
    let style = *rng.choose(&[RelayStyle::Cube, RelayStyle::Slim, RelayStyle::Signal]);
    let mut term = PcbTerminal::new(TerminalStyle::Screw, rng);
    term.poles = if relay && style == RelayStyle::Cube { 3 } else { 2 };
    let k = d.line(if relay { Comp::Relay(PcbRelay::new(style, rng)) } else { Comp::Power(PowerPackage::new(PowerStyle::To252, rng)) });
    let term = d.line(Comp::Terminal(term));
    let q = d.line(Comp::Small(SmallDiscrete::new(SmallStyle::Sot23(3), rng)));
    let diode = d.line(Comp::Small(SmallDiscrete::new(SmallStyle::Sod123, rng)));
    let res = chip(d, "0603", true, rng);
    let led = d.line(Comp::Led(Led::new(LedPackage::Chip(1.6 * MM, 0.8 * MM), rng)));
    let pitch = if relay { (if style == RelayStyle::Slim { 8.0 } else { 17.0 }) * MM } else { 12.0 * MM };
    let channels = ((size.x - 10.0 * MM) / pitch).floor().clamp(1.0, 8.0) as u32;
    for c in 0..channels {
        let along = (c as f32 + 0.5) / channels as f32 - 0.5;
        let Some(t) = d.put_edge(term, BoardEdge::Front, along, 0.0, 0.3 * MM) else { continue };
        let s = d.spot(t);
        let behind = Vec2::new(s.x, s.y + if relay { 16.0 } else { 9.0 } * MM);
        let Some(kp) = d.put_near(rng, k, behind, 5.0 * MM, 0.5 * MM, None) else { continue };
        let ks = d.spot(kp);
        let back = ks + Vec2::Y * 12.0 * MM;
        d.put_near(rng, q, back, 5.0 * MM, 0.3 * MM, None);
        if relay {
            d.put_near(rng, diode, back, 5.0 * MM, 0.3 * MM, None);
        }
        d.put_near(rng, res, back, 6.0 * MM, 0.3 * MM, None);
        d.put_near(rng, led, back, 6.0 * MM, 0.3 * MM, None);
    }
    let mut h = PinHeader::male(*rng.choose(&[1, 2]), rng.count(&(4..13)), rng);
    if rng.chance(0.4) {
        h = PinHeader::new(HeaderStyle::Box, rng);
    }
    let header = d.line(Comp::Header(h));
    let hp = d.put_edge(header, BoardEdge::Back, rng.range(&(-0.3..0.3)), -MM, 0.8 * MM);
    let opto = d.line(Comp::Smd(SmdIc::of(rng.choose(&["SOIC-8", "SOIC-16"]), rng)));
    for _ in 0..rng.count(&(1..3)) {
        let target = hp.map(|p| d.spot(p) * 0.7).unwrap_or(Vec2::ZERO);
        if let Some(o) = d.put_near(rng, opto, target, 0.3 * size.min_element(), 1.0 * MM, None) {
            let r = chip(d, "0805", true, rng);
            d.hug(o, r, 2);
        }
    }
    let mut supply = PcbTerminal::new(TerminalStyle::Screw, rng);
    supply.poles = 2;
    let supply = d.line(Comp::Terminal(supply));
    if let Some(p) = d.put_edge(supply, *rng.choose(&[BoardEdge::Left, BoardEdge::Right]), 0.3, 0.0, 0.5 * MM) {
        power_section(d, p, rng);
    }
    let count = (size.x * size.y / (120.0 * MM * MM)) as u32;
    fill_passives(d, count.min(60), rng);
    d.what = if relay { "relay outputs".into() } else { "MOSFET outputs".into() };
}

fn through_hole(d: &mut BoardDesign, rng: &mut Rng) {
    let size = d.size;
    let mut t = PcbTerminal::new(TerminalStyle::Screw, rng);
    t.poles = 2;
    let term = d.line(Comp::Terminal(t));
    let edge = *rng.choose(&[BoardEdge::Front, BoardEdge::Left]);
    if let Some(tp) = d.put_edge(term, edge, rng.range(&(-0.4..0.4)), 0.0, 0.5 * MM) {
        let near = d.spot(tp) * 0.6;
        let diode = d.line(Comp::Axial(Axial::new(AxialStyle::Diode { large: false }, rng)));
        d.put_near(rng, diode, near, 15.0 * MM, 0.8 * MM, None);
        let mut reg = PowerPackage::new(PowerStyle::To220, rng);
        reg.standoff = 3.0 * MM;
        let reg = d.line(Comp::Power(reg.clone()));
        let sink_spec = if rng.chance(0.6) { BoardHeatsink::stamped(rng) } else { BoardHeatsink::extruded(rng) };
        if let Some(rp) = d.put_near(rng, reg, near, 20.0 * MM, 1.0 * MM + sink_spec.size.z, None) {
            add_sink(d, rp, &reg_spec(&d.items[reg]), sink_spec, rng);
        }
        let elco = d.line(Comp::Electrolytic(Electrolytic::radial(*rng.choose(&[8.0, 10.0]), *rng.choose(&[11.5, 12.5, 16.0]), rng)));
        for _ in 0..2 {
            d.put_near(rng, elco, near, 22.0 * MM, 0.8 * MM, None);
        }
    }
    let film = d.line(Comp::Film(FilmCapacitor::boxed(5.0, rng)));
    for _ in 0..rng.count(&(1..(2 + (size.x * size.y / (2500.0 * MM * MM)) as u32).min(5))) {
        let ic = DipIc::with(*rng.choose(&el::DIP[..7]), rng);
        let socketed = ic.package.pins >= 14 && rng.chance(0.5);
        if socketed {
            let socket = d.line(Comp::Socket(DipSocket::for_dip(ic.package.pins, ic.package.row * MM, rng.chance(0.4))));
            let seat = match &d.items[socket] {
                Comp::Socket(s) => s.seat(),
                _ => Vec3::ZERO,
            };
            let ic = d.line(Comp::Dip(ic));
            if let Some(sp) = d.put_any(rng, socket, 1.5 * MM) {
                let at = d.placed[sp].at * Affine3A::from_translation(seat);
                d.put_on(ic, at, Some(sp));
                d.put_near(rng, film, d.spot(sp), 15.0 * MM, 0.8 * MM, None);
            }
        } else {
            let ic = d.line(Comp::Dip(ic));
            if let Some(p) = d.put_any(rng, ic, 1.5 * MM) {
                d.put_near(rng, film, d.spot(p), 15.0 * MM, 0.8 * MM, None);
            }
        }
    }
    if rng.chance(0.5) {
        let x = d.line(Comp::Crystal(Crystal::new(CrystalStyle::Hc49S, rng)));
        d.put_any(rng, x, 1.0 * MM);
        let disc = d.line(Comp::Film(FilmCapacitor::disc(rng)));
        for _ in 0..2 {
            d.put_any(rng, disc, 0.8 * MM);
        }
    }
    let header = d.line(Comp::Header(PinHeader::male(*rng.choose(&[1, 2]), rng.count(&(3..13)), rng)));
    d.put_edge(header, BoardEdge::Back, rng.range(&(-0.4..0.4)), -MM, 0.8 * MM);
    if rng.chance(0.6) {
        let t = d.line(Comp::Trimmer(Trimmer::new(*rng.choose(&[TrimmerStyle::Square, TrimmerStyle::MultiTurn, TrimmerStyle::Open]), rng)));
        d.put_any(rng, t, 1.0 * MM);
    }
    if rng.chance(0.4) {
        let k = d.line(Comp::Relay(PcbRelay::new(RelayStyle::Cube, rng)));
        d.put_any(rng, k, 1.0 * MM);
    }
    let led = d.line(Comp::Led(Led::new(LedPackage::Round(*rng.choose(&[3.0, 5.0]) * MM), rng)));
    for _ in 0..rng.count(&(1..4)) {
        d.put_edge(led, BoardEdge::Right, rng.range(&(-0.4..0.4)), -1.5 * MM, 1.0 * MM);
    }
    let r = d.line(Comp::Axial(Axial::new(AxialStyle::Resistor { watts: 0.25, metal_film: rng.chance(0.5) }, rng)));
    let r2 = d.line(Comp::Axial(Axial::new(AxialStyle::Resistor { watts: 0.25, metal_film: rng.chance(0.5) }, rng)));
    let n = (size.x * size.y / (180.0 * MM * MM)) as u32;
    for k in 0..n.clamp(4, 30) {
        d.put_any(rng, if k % 3 == 0 { r2 } else { r }, 0.6 * MM);
    }
    d.what = "through hole".into();
}

fn reg_spec(c: &Comp) -> PowerPackage {
    match c {
        Comp::Power(p) => p.clone(),
        _ => unreachable!("a TO-220 line"),
    }
}

pub fn add_sink(d: &mut BoardDesign, p: usize, to220: &PowerPackage, mut sink: BoardHeatsink, rng: &mut Rng) {
    let (hole, _) = to220.tab_hole().expect("a through-hole package");
    sink.hole_height = hole.y;
    let face = to220.tab_face();
    let at = d.placed[p].at * Affine3A::from_translation(Vec3::Z * face);
    let s = d.line(Comp::HeatSink(sink.clone()));
    d.put_on(s, at, Some(p));
    let (lo, hi) = sink.extent();
    let corners = [lo, hi].map(|c| {
        let q = at.transform_point3(Vec3::new(c.x, 0.0, c.y));
        Vec2::new(q.x, q.z)
    });
    d.taken.push((corners[0].min(corners[1]), corners[0].max(corners[1])));
    let front = match to220.style {
        PowerStyle::To220 => face - 1.27 * MM,
        PowerStyle::To247 => face - 5.0 * MM,
        _ => face - 4.6 * MM,
    };
    let base = match sink.style {
        el::BoardHeatsinkStyle::Stamped => 1.5 * MM,
        _ => 2.0 * MM,
    };
    let coating = if rng.chance(0.7) { Coating::Zinc } else { Coating::Stainless };
    let mut nut = nuts::HexNut::sample(rng);
    (nut.size, nut.pitch, nut.coating) = (Metric::of(3.0), 0.5, coating);
    let grip = face + base - front;
    let mut screw = MachineScrew::sample(MachineForm::CrossPan, rng);
    (screw.size, screw.coating) = (Metric::of(3.0), coating);
    screw.length = [6.0f32, 8.0, 10.0, 12.0, 16.0].into_iter().find(|&l| l * MM >= grip + nut.height() + 0.5 * MM).unwrap_or(16.0);
    let host = d.placed.len() - 1;
    let screw_at = d.placed[p].at * Affine3A::from_translation(Vec3::new(0.0, hole.y, front)) * Affine3A::from_rotation_x(-FRAC_PI_2);
    d.hardware.push((screw.build(rng), screw_at, host));
    let nut_at = d.placed[p].at * Affine3A::from_translation(Vec3::new(0.0, hole.y, face + base)) * Affine3A::from_rotation_x(FRAC_PI_2);
    d.hardware.push((nut.build(rng), nut_at, host));
}

pub fn design(flavor: Flavor, rng: &mut Rng) -> BoardDesign {
    let size = match flavor {
        Flavor::Controller => Vec2::new(rng.range(&(50.0..140.0)), rng.range(&(40.0..100.0))),
        Flavor::Io => Vec2::new(rng.range(&(70.0..160.0)), rng.range(&(50.0..90.0))),
        Flavor::ThroughHole => Vec2::new(rng.range(&(60.0..140.0)), rng.range(&(45.0..100.0))),
    } * MM;
    design_sized(flavor, Vec2::new(size.x.max(size.y), size.x.min(size.y)), 0.0, rng)
}

pub fn design_sized(flavor: Flavor, size: Vec2, front_reach: f32, rng: &mut Rng) -> BoardDesign {
    let mut d = BoardDesign::new(size, 4.0 * MM, rng);
    d.front_reach = front_reach;
    match flavor {
        Flavor::Controller => controller(&mut d, rng),
        Flavor::Io => io(&mut d, rng),
        Flavor::ThroughHole => through_hole(&mut d, rng),
    }
    d.label();
    d
}

pub const KIND: AssemblyKind = AssemblyKind {
    name: "circuit_board",
    description: "Populated circuit board: controller, I/O or through-hole board, each component a member",
    generate: circuit_board,
};

pub fn circuit_board(rng: &mut Rng) -> Assembly {
    let flavor = *rng.choose(&[Flavor::Controller, Flavor::Controller, Flavor::Io, Flavor::ThroughHole]);
    let d = design(flavor, rng);
    let mut a = Assembly::new(
        "circuit_board",
        format!("Populated PCB {:.0}×{:.0} mm, {}, {} parts", d.size.x / MM, d.size.y / MM, d.what, d.placed.len()),
    );
    d.add_to(&mut a, Affine3A::IDENTITY, 0, &[], rng);
    a
}
