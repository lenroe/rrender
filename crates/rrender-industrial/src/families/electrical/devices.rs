use std::f32::consts::{FRAC_PI_2, PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::{INK, Print, earth_stripes, housing, ink_on, jacket, ral, shifted, slotted_head, type_code};
use crate::cabling::path as route;
use crate::cabling::{Cable, CableExit, Outlet};
use crate::families::electronics::{
    Crystal, CrystalStyle, Electrolytic, GULL_WING, GullWingRow, Inductor, InductorStyle, PcbTerminal, PinHeader, Rj45Jack, SmdIc,
    TerminalStyle, UsbConnector, UsbStyle,
};
use crate::finish::{self, Grain};
use crate::mesh::{
    Corner, bent, circle, circle_at, cuboid, cylinder, extrude_x, loft, plate_xz, prism, rect, revolve, rounded, rounded_box, rounded_rect,
    segments_for, strip, tube,
};
use crate::metric::{self, MM};
use crate::{Joint, Part, hull};

struct Layout {
    size: Vec2,
    taken: Vec<(Vec2, Vec2)>,
}

impl Layout {
    fn place(&mut self, rng: &mut Rng, size: Vec2, margin: f32) -> Option<(Vec2, bool)> {
        for _ in 0..24 {
            let turned = rng.chance(0.3);
            let s = if turned { Vec2::new(size.y, size.x) } else { size };
            let room = self.size - s - Vec2::splat(2.0 * margin);
            if room.min_element() <= 0.0 {
                return None;
            }
            let c = Vec2::new(rng.range(&(0.0..room.x)), rng.range(&(0.0..room.y))) + 0.5 * s + Vec2::splat(margin) - 0.5 * self.size;
            let (lo, hi) = (c - 0.5 * s - Vec2::splat(margin), c + 0.5 * s + Vec2::splat(margin));
            if self.taken.iter().all(|(a, b)| hi.x <= a.x || lo.x >= b.x || hi.y <= a.y || lo.y >= b.y) {
                self.taken.push((lo, hi));
                return Some((c, turned));
            }
        }
        None
    }
}

pub const MASKS: [(&str, Vec3); 6] = [
    ("green", Vec3::new(0.02, 0.2, 0.06)),
    ("green", Vec3::new(0.03, 0.25, 0.08)),
    ("blue", Vec3::new(0.01, 0.06, 0.28)),
    ("black", Vec3::splat(0.012)),
    ("red", Vec3::new(0.35, 0.02, 0.02)),
    ("white", Vec3::splat(0.75)),
];

#[derive(Clone, Copy, Debug)]
pub struct Board {
    pub size: Vec2,
    pub thickness: f32,
    pub mask: (&'static str, Vec3),
    pub corner_radius: f32,
    pub hole_diameter: f32,
    pub hole_inset: f32,
}

impl Board {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = Vec2::new(rng.range(&(30.0..160.0)), rng.range(&(20.0..100.0))) * MM;
        Self::new(Vec2::new(size.x.max(size.y), size.x.min(size.y)), rng)
    }

    pub fn new(size: Vec2, rng: &mut Rng) -> Self {
        let mask = *rng.choose(&MASKS);
        let corner_radius = if rng.chance(0.5) { rng.range(&(1.0..4.0)) * MM } else { 0.0 };
        Self { size, thickness: 1.6 * MM, mask, corner_radius, hole_diameter: 3.2 * MM, hole_inset: 4.0 * MM }
    }

    pub fn holes(&self) -> Vec<Vec3> {
        if self.size.min_element() <= 25.0 * MM {
            return Vec::new();
        }
        let h = 0.5 * self.size - Vec2::splat(self.hole_inset);
        [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)].map(|(sx, sz)| Vec3::new(sx * h.x, 0.0, sz * h.y)).to_vec()
    }

    pub fn keepouts(&self) -> Vec<(Vec2, Vec2)> {
        let r = Vec2::splat(0.5 * self.hole_diameter + 1.9 * MM);
        self.holes().iter().map(|c| (Vec2::new(c.x, c.z) - r, Vec2::new(c.x, c.z) + r)).collect()
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        self.board(rng, "PCB", ", bare").0
    }

    fn board(&self, rng: &mut Rng, what: &str, with: &str) -> (Part, usize) {
        let Board { size, thickness: t, mask: (mask_name, mask), .. } = *self;
        let mut part = Part::new(
            "pcb_assembly",
            format!("{what} {:.0}×{:.0} mm, FR4 {} mm, {mask_name} solder mask{with}", size.x / MM, size.y / MM, metric::mm(t, 2)),
        );
        let board_m = part.material(Material::plastic(mask * rng.range(&(0.9..1.1)), rng.range(&(0.2..0.35))).clearcoat(0.6, 0.1));
        let tin = part.material(finish::tin(rng));
        let outline = rounded_rect(size, self.corner_radius);
        let hole_r = 0.5 * self.hole_diameter;
        let holes = self.holes();
        let hole_shapes: Vec<Vec<Vec2>> = holes.iter().map(|c| circle_at(Vec2::new(c.x, c.z), hole_r, 20)).collect();
        part.add(board_m, &plate_xz(&outline, &hole_shapes, 0.0, t, 0.1 * MM));
        for c in &holes {
            part.add(
                tin,
                &tube(hole_r, hole_r + 1.4 * MM, t - 0.02 * MM, t + 0.04 * MM, 0.0, 24).transformed(Affine3A::from_translation(*c)),
            );
        }
        part.hull(hull::cuboid(Vec3::new(-0.5 * size.x, 0.0, -0.5 * size.y), Vec3::new(0.5 * size.x, t, 0.5 * size.y)));
        (part, tin)
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Finishes {
    pub tin: usize,
    pub black: usize,
    pub resistor: usize,
    pub ceramic: usize,
}

impl Finishes {
    pub fn new(part: &mut Part, rng: &mut Rng) -> Self {
        let tin = part.material(finish::tin(rng));
        Self::with_tin(part, tin, rng)
    }

    fn with_tin(part: &mut Part, tin: usize, rng: &mut Rng) -> Self {
        let black = part.material(Material::plastic(Vec3::splat(0.02), rng.range(&(0.5..0.68))));
        let resistor = part.material(Material::plastic(Vec3::splat(0.02), 0.5));
        let ceramic = part.material(Material::plastic(Vec3::new(0.45, 0.33, 0.2), 0.5));
        Self { tin, black, resistor, ceramic }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Package {
    pub name: &'static str,
    pub width: f32,
    pub length: f32,
    pub pitch: f32,
    pub leads: u32,
    pub quad: bool,
}

const fn package(name: &'static str, width: f32, length: f32, pitch: f32, leads: u32, quad: bool) -> Package {
    Package { name, width, length, pitch, leads, quad }
}

impl Package {
    pub fn row(&self) -> GullWingRow {
        *GULL_WING.iter().find(|r| r.name == self.name).expect("every package is in GULL_WING")
    }
}

pub const PACKAGES: [Package; 7] = [
    package("SOIC-8", 3.9, 4.9, 1.27, 8, false),
    package("SOIC-14", 3.9, 8.65, 1.27, 14, false),
    package("SOIC-16W", 7.5, 10.3, 1.27, 16, false),
    package("TSSOP-20", 4.4, 6.5, 0.65, 20, false),
    package("LQFP-32", 7.0, 7.0, 0.8, 32, true),
    package("LQFP-64", 10.0, 10.0, 0.5, 64, true),
    package("LQFP-100", 14.0, 14.0, 0.5, 100, true),
];

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Component {
    Ic(Package),
    Electrolytic { radius: f32, height: f32 },
    Header { rows: u32, pins: u32 },
    Terminal { poles: u32, blue: bool },
    Crystal,
    Inductor { size: f32 },
    TactSwitch,
    Led { color: Vec3 },
    Chip { length: f32, width: f32, resistor: bool },
    Edge { width: f32, depth: f32, height: f32 },
}

impl Component {
    pub fn ic(rng: &mut Rng) -> Self {
        let quad = rng.chance(0.35);
        Component::Ic(if quad { PACKAGES[4 + rng.below(3)] } else { PACKAGES[rng.below(4)] })
    }

    pub fn electrolytic(rng: &mut Rng) -> Self {
        let radius = *rng.choose(&[2.5, 3.15, 4.0, 5.0]) * MM;
        Component::Electrolytic { radius, height: (radius * rng.range(&(2.2..3.2))).max(5.0 * MM) }
    }

    pub fn header(rng: &mut Rng) -> Self {
        let rows = *rng.choose(&[1, 1, 2]);
        Component::Header { rows, pins: rng.count(&(2..13)) }
    }

    pub fn terminal(rng: &mut Rng) -> Self {
        let poles = rng.count(&(2..5));
        Component::Terminal { poles, blue: !rng.chance(0.6) }
    }

    pub fn inductor(rng: &mut Rng) -> Self {
        Component::Inductor { size: *rng.choose(&[4.0, 6.0, 8.0, 10.0]) * MM }
    }

    pub fn led(rng: &mut Rng) -> Self {
        let color = *rng.choose(&[Vec3::new(1.0, 0.2, 0.1), Vec3::new(0.2, 1.0, 0.3), Vec3::new(1.0, 0.8, 0.1), Vec3::new(0.3, 0.5, 1.0)]);
        Component::Led { color }
    }

    pub fn chip(rng: &mut Rng) -> Self {
        let (l, w) = *rng.choose(&[(1.6, 0.8), (2.0, 1.25), (3.2, 1.6), (1.0, 0.5)]);
        Component::Chip { length: l * MM, width: w * MM, resistor: rng.chance(0.5) }
    }

    pub fn edge(rng: &mut Rng) -> Self {
        let (w, d, h) = *rng.choose(&[(8.94, 7.35, 3.26), (12.0, 16.3, 10.9), (15.9, 21.3, 13.4)]);
        Component::Edge { width: w * MM, depth: d * MM, height: h * MM }
    }

    pub fn footprint(&self) -> Vec2 {
        match *self {
            Component::Ic(p) => Vec2::new(p.row().span_x, p.row().span) * MM,
            Component::Electrolytic { radius, .. } => Vec2::splat(2.0 * radius),
            Component::Header { rows, pins } => Vec2::new(pins as f32, rows as f32) * 2.54 * MM,
            Component::Terminal { poles, .. } => Vec2::new(poles as f32 * 5.08, 7.5) * MM,
            Component::Crystal => Vec2::new(11.5, 5.0) * MM,
            Component::Inductor { size } => Vec2::splat(size),
            Component::TactSwitch => Vec2::splat(6.0 * MM),
            Component::Led { .. } => Vec2::new(2.0, 1.25) * MM,
            Component::Chip { length, width, .. } => Vec2::new(length, width),
            Component::Edge { width, depth, .. } => Vec2::new(width, depth),
        }
    }

    pub fn height(&self) -> f32 {
        match *self {
            Component::Ic(p) => p.row().height * MM,
            Component::Electrolytic { height, .. } => height,
            Component::Header { .. } => 8.5 * MM,
            Component::Terminal { .. } => 10.0 * MM,
            Component::Crystal => 3.6 * MM,
            Component::Inductor { size } => 0.45 * size,
            Component::TactSwitch => 5.0 * MM,
            Component::Led { .. } => 0.85 * MM,
            Component::Chip { width, .. } => 0.6 * width + 0.02 * MM,
            Component::Edge { height, .. } => height,
        }
    }

    fn margin(&self) -> f32 {
        match self {
            Component::Ic(_) => 1.5 * MM,
            Component::Electrolytic { .. } => 0.8 * MM,
            Component::Led { .. } => 0.5 * MM,
            Component::Chip { .. } => 0.4 * MM,
            _ => 1.0 * MM,
        }
    }

    pub fn name(&self) -> String {
        match *self {
            Component::Ic(p) => format!("IC {}", p.name),
            Component::Electrolytic { radius, height } => {
                format!("Electrolytic capacitor Ø{}×{} mm", metric::mm(2.0 * radius, 2), metric::mm(height, 2))
            }
            Component::Header { rows, pins } => format!("Pin header {rows}×{pins}, 2.54 mm"),
            Component::Terminal { poles, .. } => format!("PCB screw terminal {poles}-pole, 5.08 mm"),
            Component::Crystal => "Crystal HC-49/S".into(),
            Component::Inductor { size } => format!("Power inductor {0}×{0} mm", metric::mm(size, 2)),
            Component::TactSwitch => "Tactile switch 6×6 mm".into(),
            Component::Led { .. } => "LED 0805".into(),
            Component::Chip { length, resistor, .. } => {
                let code = match (length / MM * 10.0).round() as u32 {
                    10 => "0402",
                    16 => "0603",
                    20 => "0805",
                    _ => "1206",
                };
                format!("{} {code}", if resistor { "Chip resistor" } else { "Ceramic capacitor" })
            }
            Component::Edge { width, .. } => format!("Board edge connector, {} mm wide", metric::mm(width, 2)),
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let mut part = Part::new("pcb_component", self.name());
        let f = Finishes::new(&mut part, rng);
        let hull = self.add(&mut part, &f, Affine3A::IDENTITY, rng);
        part.hull(hull);
        part
    }

    pub fn add(&self, part: &mut Part, f: &Finishes, at: Affine3A, rng: &mut Rng) -> hull::Hull {
        let mm = MM;
        let size = self.footprint();
        let bounds = hull::transformed(
            &hull::cuboid(Vec3::new(-0.5 * size.x, 0.0, -0.5 * size.y), Vec3::new(0.5 * size.x, self.height(), 0.5 * size.y)),
            at,
        );
        let mut put = |mut built: Part, offset: Vec3| {
            built.hulls.clear();
            built.hull_links.clear();
            part.append(&built, at * Affine3A::from_translation(offset), 0);
        };
        match *self {
            Component::Edge { width: w, depth: d, .. } => {
                let built = if w < 10.0 * mm {
                    UsbConnector::new(UsbStyle::C, rng).build(rng)
                } else if w < 14.0 * mm {
                    UsbConnector::new(UsbStyle::B, rng).build(rng)
                } else {
                    Rj45Jack { magnetics: true, ..Rj45Jack::sample(rng) }.build(rng)
                };
                put(built, Vec3::Z * -0.5 * d);
            }
            Component::Ic(p) => put(SmdIc::of(p.name, rng).build(rng), Vec3::ZERO),
            Component::Electrolytic { radius: r, height: h } => {
                put(Electrolytic::radial(2.0 * r / mm, h / mm, rng).build(rng), Vec3::ZERO);
                return hull::transformed(&hull::cylinder(r, 0.0, h), at);
            }
            Component::Header { rows, pins } => put(PinHeader::male(rows, pins, rng).build(rng), Vec3::ZERO),
            Component::Terminal { poles, blue } => {
                let color = if blue { ral::BLUE } else { Vec3::new(0.05, 0.3, 0.1) };
                let terminal = PcbTerminal { pitch: 5.08 * mm, poles, color, ..PcbTerminal::new(TerminalStyle::Screw, rng) };
                put(terminal.build(rng), Vec3::ZERO);
            }
            Component::Crystal => put(Crystal::new(CrystalStyle::Hc49S, rng).build(rng), Vec3::ZERO),
            Component::Inductor { size: s } => {
                let inductor = Inductor { size: Vec3::new(s, 0.45 * s, s), ..Inductor::new(InductorStyle::Shielded, rng) };
                put(inductor.build(rng), Vec3::ZERO);
            }
            Component::TactSwitch => {
                let frame = part.material(finish::nickel(rng));
                part.add(f.black, &cuboid(Vec3::new(-3.0 * mm, 0.0, -3.0 * mm), Vec3::new(3.0 * mm, 3.3 * mm, 3.0 * mm)).transformed(at));
                part.add(
                    frame,
                    &plate_xz(&rect(Vec2::splat(-3.0 * mm), Vec2::splat(3.0 * mm)), &[circle(1.9 * mm, 24)], 3.3 * mm, 3.5 * mm, 0.0)
                        .transformed(at),
                );
                for (sx, sz) in [(1.0f32, 1.0f32), (-1.0, 1.0), (1.0, -1.0), (-1.0, -1.0)] {
                    part.add(
                        frame,
                        &cuboid(Vec3::new(3.0 * mm, 0.0, -0.4 * mm), Vec3::new(3.2 * mm, 3.5 * mm, 0.4 * mm)).transformed(
                            at * Affine3A::from_scale(Vec3::new(sx, 1.0, 1.0)) * Affine3A::from_translation(Vec3::Z * sz * 2.25 * mm),
                        ),
                    );
                }
                part.add(f.black, &cylinder(1.75 * mm, 3.4 * mm, 5.0 * mm, 0.3 * mm, 20).transformed(at));
            }
            Component::Led { color } => {
                let led = part.material(finish::clear_pc(rng, color));
                part.add(f.tin, &cuboid(Vec3::new(-mm, 0.0, -0.62 * mm), Vec3::new(1.0 * mm, 0.4 * mm, 0.62 * mm)).transformed(at));
                part.add(
                    led,
                    &rounded_box(Vec3::new(-0.7 * mm, 0.3 * mm, -0.6 * mm), Vec3::new(0.7 * mm, 0.85 * mm, 0.6 * mm), 0.15 * mm)
                        .transformed(at),
                );
            }
            Component::Chip { length: l, width: w, resistor } => {
                let h = 0.6 * w;
                let body = if resistor { f.resistor } else { f.ceramic };
                part.add(body, &cuboid(Vec3::new(-0.35 * l, 0.02 * mm, -0.5 * w), Vec3::new(0.35 * l, h, 0.5 * w)).transformed(at));
                for s in [-1.0f32, 1.0] {
                    let (a, b) = (s * 0.32 * l, s * 0.5 * l);
                    part.add(
                        f.tin,
                        &cuboid(Vec3::new(a.min(b), 0.0, -0.5 * w), Vec3::new(a.max(b), h + 0.02 * mm, 0.5 * w)).transformed(at),
                    );
                }
            }
        }
        bounds
    }
}

#[derive(Clone, Debug)]
pub struct PcbAssembly {
    pub board: Board,
    pub edge: Option<Component>,
    pub components: Vec<Component>,
}

impl PcbAssembly {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::on(Board::sample(rng), rng)
    }

    pub fn on(board: Board, rng: &mut Rng) -> Self {
        let area = board.size.x * board.size.y / (MM * MM);
        let edge = rng.chance(0.6).then(|| Component::edge(rng));
        let mut components = Vec::new();
        for _ in 0..rng.count(&(1..(2 + (area / 1500.0) as u32).min(6))) {
            components.push(Component::ic(rng));
        }
        for _ in 0..rng.count(&(0..(1 + (area / 1500.0) as u32).min(6))) {
            components.push(Component::electrolytic(rng));
        }
        for _ in 0..rng.count(&(0..3)) {
            components.push(Component::header(rng));
        }
        if rng.chance(0.5) {
            components.push(Component::terminal(rng));
        }
        if rng.chance(0.5) {
            components.push(Component::Crystal);
        }
        for _ in 0..rng.count(&(0..3)) {
            components.push(Component::inductor(rng));
        }
        if rng.chance(0.4) {
            components.push(Component::TactSwitch);
        }
        for _ in 0..rng.count(&(1..4)) {
            components.push(Component::led(rng));
        }
        let chips = (area / 60.0) as u32;
        for _ in 0..rng.count(&(chips / 3..chips.max(1) + 1)).min(80) {
            components.push(Component::chip(rng));
        }
        Self { board, edge, components }
    }

    pub fn place(&self, rng: &mut Rng) -> Vec<(Component, Affine3A)> {
        let size = self.board.size;
        let top = self.board.thickness;
        let mut layout = Layout { size, taken: self.board.keepouts() };
        let at = |c: Vec2, turned: bool| {
            Affine3A::from_translation(Vec3::new(c.x, top, c.y))
                * if turned { Affine3A::from_rotation_y(FRAC_PI_2) } else { Affine3A::IDENTITY }
        };
        let mut placed = Vec::new();
        if let Some(edge) = self.edge {
            let fp = edge.footprint();
            let c = Vec2::new(rng.range(&(-0.3..0.3)) * size.x, -0.5 * size.y + 0.5 * fp.y - 1.0 * MM);
            let keep = 0.5 * fp + Vec2::splat(1.0 * MM);
            layout.taken.push((c - keep, c + keep));
            placed.push((edge, at(c, false)));
        }
        for &c in &self.components {
            if let Some((p, turned)) = layout.place(rng, c.footprint(), c.margin()) {
                placed.push((c, at(p, turned)));
            }
        }
        placed
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let placed = self.place(rng);
        let (mut part, tin) = self.board.board(rng, "PCB assembly", "");
        let f = Finishes::with_tin(&mut part, tin, rng);
        let height = |h: &hull::Hull| h.iter().map(|p| p.y).fold(0.0, f32::max);
        let mut tall: Vec<hull::Hull> = Vec::new();
        for (c, at) in &placed {
            let h = c.add(&mut part, &f, *at, rng);
            if height(&h) > self.board.thickness + 1.5 * MM {
                tall.push(h);
            }
        }
        for piece in &mut part.pieces {
            for p in &mut piece.mesh_mut().positions {
                p.y = p.y.max(0.0);
            }
        }
        tall.sort_by(|a, b| height(b).total_cmp(&height(a)));
        part.hulls(tall.into_iter().take(14));
        part
    }
}

pub fn pcb_assembly(rng: &mut Rng) -> Part {
    PcbAssembly::sample(rng).build(rng)
}

pub fn axial_fan(rng: &mut Rng) -> Part {
    let s = AxialFan::sample(rng);
    let mut part = s.build(rng);
    super::motors::leads(&mut part, &s.cable_exits(), &s.lead_colors(), 0.1..0.5);
    part
}

pub const FAN_SIZES: [(f32, f32, f32); 8] = [
    (40.0, 10.0, 32.0),
    (40.0, 20.0, 32.0),
    (60.0, 25.0, 50.0),
    (80.0, 25.0, 71.5),
    (80.0, 38.0, 71.5),
    (92.0, 25.0, 82.5),
    (120.0, 25.0, 105.0),
    (120.0, 38.0, 105.0),
];

#[derive(Clone, Copy, Debug)]
pub struct AxialFan {
    pub size: usize,
    pub blades: u32,
    pub guard: bool,
    pub volts: u32,
    pub leads: u32,
    pub color: Vec3,
}

impl AxialFan {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::with_size(rng.below(FAN_SIZES.len()), rng)
    }

    pub fn side(side: u32, rng: &mut Rng) -> Self {
        let sizes: Vec<usize> = (0..FAN_SIZES.len()).filter(|&i| FAN_SIZES[i].0 == side as f32).collect();
        assert!(!sizes.is_empty(), "fan {side} mm: 40, 60, 80, 92 or 120");
        Self::with_size(*rng.choose(&sizes), rng)
    }

    fn with_size(size: usize, rng: &mut Rng) -> Self {
        let blades = rng.count(&(5..10));
        let guard = rng.chance(0.35);
        let volts = *rng.choose(&[12, 24, 24, 230]);
        let leads = if volts == 230 { 2 } else { rng.count(&(2..5)) };
        let color =
            if rng.chance(0.8) { Vec3::splat(0.02) } else { *rng.choose(&[Vec3::splat(0.6), ral::WHITE, Vec3::new(0.25, 0.25, 0.27)]) };
        Self { size, blades, guard, volts, leads, color }
    }

    pub fn frame(&self) -> (f32, f32) {
        (FAN_SIZES[self.size].0 * MM, FAN_SIZES[self.size].1 * MM)
    }

    pub fn holes(&self) -> [Vec3; 4] {
        let c = 0.5 * FAN_SIZES[self.size].2 * MM;
        [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)].map(|(x, z)| Vec3::new(x * c, 0.0, z * c))
    }

    pub fn hole_diameter(&self) -> f32 {
        if FAN_SIZES[self.size].0 < 60.0 { 3.4 * MM } else { 4.4 * MM }
    }

    pub fn lead_colors(&self) -> Vec<Vec3> {
        if self.volts == 230 {
            vec![ral::BLUE, Vec3::new(0.25, 0.12, 0.05)]
        } else {
            [ral::RED, ral::BLACK, ral::YELLOW, ral::BLUE][..self.leads as usize].to_vec()
        }
    }

    pub fn cable_exits(&self) -> Vec<CableExit> {
        let (half, hole_c) = (0.5 * FAN_SIZES[self.size].0 * MM, 0.5 * FAN_SIZES[self.size].2 * MM);
        let z = -(hole_c - 0.5 * self.hole_diameter() - 3.0 * MM);
        let n = self.lead_colors().len();
        (0..n)
            .map(|k| {
                let off = (k as f32 - 0.5 * (n - 1) as f32) * FAN_LEAD;
                CableExit::new(Vec3::new(half, 1.0 * MM, z + off), Vec3::X, FAN_LEAD)
            })
            .collect()
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        fan(self, rng)
    }
}

const FAN_LEAD: f32 = 1.3 * MM;

fn fan(spec: &AxialFan, rng: &mut Rng) -> Part {
    let (size, depth, _) = FAN_SIZES[spec.size];
    let AxialFan { blades, guard, volts, color, .. } = *spec;
    let mut part = Part::new(
        "axial_fan",
        format!("Axial fan {size}×{size}×{depth} mm, {volts} V, {blades} blades{}", if guard { ", finger guard" } else { "" }),
    );
    let pbt_finish = finish::molded_batch(rng, color);
    let pbt = part.material(pbt_finish.clone());
    let mm = MM;
    let (s, d) = (size * mm, depth * mm);
    let half = 0.5 * s;
    let venturi = half * rng.range(&(0.92..0.96));
    let flange = (0.12 * d).max(2.5 * mm);
    let hole_c = 0.5 * FAN_SIZES[spec.size].2 * mm;
    let hole_r = 0.5 * spec.hole_diameter();
    let outline = rounded_rect(Vec2::splat(s), 0.08 * s);
    let corner_holes: Vec<Vec2> =
        [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)].iter().map(|&(x, z)| Vec2::new(x, z) * hole_c).collect();
    let mut cuts: Vec<Vec<Vec2>> = corner_holes.iter().map(|&c| circle_at(c, hole_r, 16)).collect();
    cuts.push(circle(venturi, 96));
    for y in [0.0, d - flange] {
        part.add(pbt, &plate_xz(&outline, &cuts, y, y + flange, 0.4 * mm));
    }
    part.add(pbt, &tube(venturi, venturi + 1.6 * mm, flange - 0.1 * mm, d - flange + 0.1 * mm, 0.0, 96));
    for &c in &corner_holes {
        let post = tube(hole_r, hole_r + 2.0 * mm, flange - 0.1 * mm, d - flange + 0.1 * mm, 0.0, 20);
        part.add(pbt, &post.transformed(Affine3A::from_translation(Vec3::new(c.x, 0.0, c.y))));
    }
    part.hull(hull::cuboid(Vec3::new(-half, 0.0, -half), Vec3::new(half, d, half)));
    let impeller = part.joint("impeller", Joint::revolute("impeller", 0, 0, Vec3::Y, Vec3::ZERO, -PI..PI).held());
    let rotor_m = part.material_on(impeller, pbt_finish);
    let hub_r = venturi * rng.range(&(0.38..0.5));
    let hub_y0 = flange + 0.5 * mm;
    let hub_y1 = d - 0.4 * mm;
    part.add(
        rotor_m,
        &revolve(
            &rounded(
                &[Vec2::new(0.0, hub_y0), Vec2::new(hub_r, hub_y0), Vec2::new(hub_r, hub_y1), Vec2::new(0.0, hub_y1)],
                &[Corner::Sharp, Corner::Sharp, Corner::Fillet(1.0 * mm)],
                false,
            ),
            64,
        ),
    );
    let label = part.material_on(
        impeller,
        Material::plastic(*rng.choose(&[Vec3::splat(0.6), Vec3::new(0.7, 0.6, 0.1), Vec3::new(0.05, 0.1, 0.4)]), 0.4),
    );
    part.add(label, &cylinder(0.8 * hub_r, hub_y1 - 0.1 * mm, hub_y1 + 0.05 * mm, 0.0, 48));
    let r0 = hub_r - 0.5 * mm;
    let r1 = venturi - 0.8 * mm;
    let span = r1 - r0;
    let chord0 = (TAU * r0 / blades as f32) * 0.9;
    let chord1 = (TAU * r1 / blades as f32) * rng.range(&(0.65..0.85));
    let mid_y = 0.5 * (hub_y0 + hub_y1);
    let thick = (0.04 * span).clamp(0.6 * mm, 1.4 * mm);
    let sweep_angle = rng.range(&(0.25..0.6));
    let rows = 12;
    let sides = 12;
    for b in 0..blades {
        let base = TAU * b as f32 / blades as f32;
        let section: Vec<Vec<Vec3>> = (0..=rows)
            .map(|i| {
                let f = i as f32 / rows as f32;
                let r = r0 + span * f;
                let phi = base + sweep_angle * f * f;
                let chord = chord0 + (chord1 - chord0) * f;
                let pitch = (55.0 - 30.0 * f).to_radians();
                let radial_dir = Vec3::new(phi.cos(), 0.0, -phi.sin());
                let tangent = Vec3::new(-phi.sin(), 0.0, -phi.cos());
                let chord_dir = tangent * pitch.cos() + Vec3::Y * pitch.sin();
                let normal = chord_dir.cross(radial_dir).normalize();
                let center = radial_dir * r + Vec3::Y * mid_y;
                (0..sides)
                    .map(|k| {
                        let a = TAU * k as f32 / sides as f32;
                        let u = 0.5 * chord * a.cos();
                        let v = 0.5 * thick * a.sin() * (1.0 - 0.4 * a.cos()) + 0.06 * chord * (1.0 - (2.0 * u / chord).powi(2));
                        center + chord_dir * u + normal * v
                    })
                    .collect()
            })
            .collect();
        part.add_creased(rotor_m, &loft(&section), 60.0);
    }
    part.hull_on(impeller, hull::cylinder(r1, hub_y0, hub_y1));
    let struts = if rng.chance(0.5) { 3 } else { 4 };
    let strut_w = (0.06 * s).max(2.5 * mm);
    for k in 0..struts {
        let a = PI / 4.0 + TAU * k as f32 / struts as f32;
        let bar =
            cuboid(Vec3::new(hub_r - 1.0 * mm, 0.3 * mm, -0.5 * strut_w), Vec3::new(venturi + 1.0 * mm, flange + 1.0 * mm, 0.5 * strut_w));
        part.add(pbt, &bar.transformed(Affine3A::from_rotation_y(a)));
    }
    part.add(pbt, &cylinder(hub_r, 0.3 * mm, hub_y0 + 0.2 * mm, 0.5 * mm, 48));
    let corner = Vec2::new(1.0, 1.0).normalize() * (half * 1.414 - 6.0 * mm);
    let exits = spec.cable_exits();
    let mid = exits.iter().map(|e| e.point().z).sum::<f32>() / exits.len() as f32;
    for (c, exit) in spec.lead_colors().iter().zip(exits) {
        let m = part.material(jacket(*c, rng));
        let at = exit.point();
        let start = Vec3::new(corner.x * 0.75, at.y, -corner.y * 0.75 + at.z - mid);
        part.add(m, &route::round(&[start, at - Vec3::X * 3.0 * mm, at], 0.5 * FAN_LEAD));
    }
    if guard {
        let wire = part.material(if rng.chance(0.5) { finish::chrome(rng) } else { finish::paint(rng, Vec3::splat(0.03)) });
        let y = d + 2.0 * mm;
        let wr = if size < 60.0 { 0.5 } else { 0.8 } * mm;
        let rings = ((venturi / (6.0 * mm)) as u32).clamp(2, 6);
        for k in 1..=rings {
            let r = venturi * k as f32 / rings as f32;
            part.add(wire, &crate::mesh::torus(r, wr, segments_for(r), 8).transformed(Affine3A::from_translation(Vec3::new(0.0, y, 0.0))));
        }
        for k in 0..4 {
            let a = PI / 4.0 + k as f32 * FRAC_PI_2;
            let tip = Vec3::new(a.cos(), 0.0, -a.sin()) * hole_c * 1.414;
            part.add(wire, &route::round(&[Vec3::new(0.0, y, 0.0), tip + Vec3::new(0.0, y, 0.0), tip + Vec3::new(0.0, d, 0.0)], wr));
        }
        part.hull(hull::cuboid(Vec3::new(-half, d, -half), Vec3::new(half, y + wr, half)));
    }
    part
}

pub fn enclosure_heater(rng: &mut Rng) -> Part {
    let s = EnclosureHeater::sample(rng);
    let mut part = s.build(rng);
    let exit = s.cable_exit();
    let cable = Cable { diameter: exit.diameter, ..Cable::multicore(3, 0.75, rng) };
    part.outlet(Outlet::new(exit, cable).length(0.3..1.0).carried(0.8).cores(crate::cabling::power_cores(3, 0.75)));
    part
}

#[derive(Clone, Copy, Debug)]
pub struct EnclosureHeater {
    pub watts: u32,
    pub width: f32,
    pub depth: f32,
    pub height: f32,
}

impl EnclosureHeater {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::rated(*rng.choose(&[10, 20, 30, 50, 75, 100, 150]), rng)
    }

    pub fn rated(watts: u32, rng: &mut Rng) -> Self {
        let width = rng.range(&(40.0..62.0)) * MM;
        let depth = rng.range(&(30.0..50.0)) * MM;
        let height = (55.0 + watts as f32 * 0.6 + rng.range(&(0.0..20.0))) * MM;
        Self { watts, width, depth, height }
    }

    pub fn cable_exit(&self) -> CableExit {
        CableExit::new(Vec3::new(0.0, 0.5 * self.height + 6.0 * MM, 0.5 * self.depth + 8.0 * MM), Vec3::Y, 5.0 * MM)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let mut part = heater(self, rng);
        part.translate(Vec3::new(0.0, -0.5 * self.height, 8.0 * MM));
        part
    }
}

fn heater(s: &EnclosureHeater, rng: &mut Rng) -> Part {
    let watts = s.watts;
    let mut part = Part::new("enclosure_heater", format!("Enclosure heater PTC {watts} W, DIN rail"));
    let alu = part.material(if rng.chance(0.6) { finish::blasted_aluminium(rng) } else { finish::anodized(rng, Some(Vec3::splat(0.03))) });
    let caps_color = if rng.chance(0.7) { ral::BLACK } else { ral::GRAY };
    let caps = part.material(finish::molded_batch(rng, caps_color));
    let mm = MM;
    let (w, depth, h) = (s.width, s.depth, s.height);
    let fins = ((w / (4.0 * mm)) as u32) | 1;
    let fin_t = rng.range(&(1.0..1.6)) * mm;
    let base_t = 4.0 * mm;
    let pitch = w / fins as f32;
    let mut section = vec![Vec2::new(-0.5 * w, 0.0), Vec2::new(0.5 * w, 0.0)];
    for k in (0..fins).rev() {
        let x = -0.5 * w + (k as f32 + 0.5) * pitch;
        let reach = depth * (0.85 + 0.15 * (1.0 - (2.0 * (k as f32 + 0.5) / fins as f32 - 1.0).powi(2)));
        section.extend([
            Vec2::new(x + 0.5 * fin_t, base_t),
            Vec2::new(x + 0.5 * fin_t, reach),
            Vec2::new(x - 0.5 * fin_t, reach),
            Vec2::new(x - 0.5 * fin_t, base_t),
        ]);
    }
    section.insert(2, Vec2::new(0.5 * w, base_t));
    section.push(Vec2::new(-0.5 * w, base_t));
    let cap_h = rng.range(&(10.0..16.0)) * mm;
    part.add(alu, &plate_xz(&section, &[], cap_h - 0.5 * mm, h - cap_h + 0.5 * mm, 0.0));
    for (y0, y1) in [(0.0, cap_h), (h - cap_h, h)] {
        part.add(
            caps,
            &rounded_box(Vec3::new(-0.5 * w - 1.0 * mm, y0, -mm), Vec3::new(0.5 * w + 1.0 * mm, y1, depth + 1.0 * mm), 2.5 * mm),
        );
    }
    let ink = ink_on(caps_color);
    let face = Vec2::new(w - 4.0 * mm, cap_h - 5.0 * mm);
    let mut upper = Print::new(face);
    upper.text(Vec2::new(0.0, 0.18 * face.y), 0.4 * face.y, 0.8 * face.x, &format!("{watts}W"), ink);
    upper.text(Vec2::new(0.0, -0.3 * face.y), 0.22 * face.y, 0.8 * face.x, "110-250V AC/DC", ink);
    upper.add(&mut part, Affine3A::from_translation(Vec3::new(0.0, h - 0.5 * cap_h, depth + 1.0 * mm)), rng);
    let mut lower = Print::new(face);
    let tri = 0.75 * face.y;
    let c = Vec2::new(-0.5 * face.x + 0.8 * tri, 0.0);
    let corners = [c + Vec2::new(-0.55 * tri, -0.45 * tri), c + Vec2::new(0.55 * tri, -0.45 * tri), c + Vec2::new(0.0, 0.5 * tri)];
    for k in 0..3 {
        lower.line(corners[k], corners[(k + 1) % 3], 0.1 * tri, ral::YELLOW);
    }
    lower.text(Vec2::new(0.15 * face.x, 0.0), 0.3 * face.y, 0.6 * face.x, &type_code(rng, 2, 3), ink);
    lower.add(&mut part, Affine3A::from_translation(Vec3::new(0.0, 0.5 * cap_h, depth + 1.0 * mm)), rng);
    part.add(
        caps,
        &rounded_box(Vec3::new(-12.0 * mm, 0.5 * h - 20.0 * mm, -8.0 * mm), Vec3::new(12.0 * mm, 0.5 * h + 20.0 * mm, 0.5 * mm), 1.5 * mm),
    );
    part.add(
        caps,
        &cylinder(4.5 * mm, h - 1.0 * mm, h + 6.0 * mm, 1.0 * mm, 24).transformed(Affine3A::from_translation(Vec3::new(
            0.0,
            0.0,
            0.5 * depth,
        ))),
    );
    part.hull(hull::cuboid(Vec3::new(-0.5 * w - 1.0 * mm, 0.0, -8.0 * mm), Vec3::new(0.5 * w + 1.0 * mm, h, depth + 1.0 * mm)));
    part.hull(hull::cuboid(Vec3::new(-4.5 * mm, h, 0.5 * depth - 4.5 * mm), Vec3::new(4.5 * mm, h + 6.0 * mm, 0.5 * depth + 4.5 * mm)));
    part
}

pub fn cartridge_heater(rng: &mut Rng) -> Part {
    let s = CartridgeHeater::sample(rng);
    let mut part = s.build(rng);
    let sleeving = Vec3::new(0.62, 0.58, 0.48);
    super::motors::leads(&mut part, &s.cable_exits(), &[sleeving; 2], 0.2..1.0);
    part
}

#[derive(Clone, Copy, Debug)]
pub struct CartridgeHeater {
    pub diameter: f32,
    pub length: f32,
    pub fitting: bool,
}

impl CartridgeHeater {
    pub fn sample(rng: &mut Rng) -> Self {
        let diameter = *rng.choose(&[6.5, 8.0, 10.0, 12.5, 16.0, 20.0]) * MM;
        let length = (rng.range(&(30.0..200.0)) / 5.0).round() * 5.0 * MM;
        Self { diameter, length, fitting: rng.chance(0.3) }
    }

    pub fn cable_exits(&self) -> [CableExit; 2] {
        let r = 0.5 * self.diameter;
        let d = if self.diameter < 10.0 * MM { 1.8 } else { 2.4 } * MM;
        [-1.0f32, 1.0].map(|s| CableExit::new(Vec3::new(s * 0.35 * r, self.length + 0.6 * MM, 0.0), Vec3::Y, d))
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        cartridge(self, rng)
    }
}

fn cartridge(s: &CartridgeHeater, rng: &mut Rng) -> Part {
    let (d, length, fitting) = (s.diameter / MM, s.length / MM, s.fitting);
    let watts = (d * length * 0.6 / 10.0).round() * 10.0;
    let mut part = Part::new(
        "cartridge_heater",
        format!(
            "Cartridge heater Ø{}×{} mm, {watts} W 230 V{}",
            metric::mm(s.diameter, 2),
            metric::mm(s.length, 2),
            if fitting { ", hex fitting" } else { "" }
        ),
    );
    let sheath = part.material(finish::stainless(rng, Grain::U));
    let mm = MM;
    let r = 0.5 * d * mm;
    let l = length * mm;
    part.add(
        sheath,
        &revolve(
            &rounded(
                &[Vec2::new(0.0, 0.0), Vec2::new(r, 0.0), Vec2::new(r, l), Vec2::new(0.0, l)],
                &[Corner::Sharp, Corner::Fillet(0.3 * r), Corner::Chamfer(0.15 * mm)],
                false,
            ),
            segments_for(r).max(32),
        ),
    );
    let potting = part.material(finish::molded_batch(rng, Vec3::new(0.85, 0.83, 0.78)));
    part.add(potting, &cylinder(r - 0.3 * mm, l - 1.0 * mm, l + 0.6 * mm, 0.2 * mm, 32));
    part.hull(hull::cylinder(r, 0.0, l));
    if fitting {
        let brass = part.material(finish::brass(rng, Grain::None));
        let sw = ((2.0 * r + 8.0 * mm) / mm).round() * mm;
        part.add(brass, &super::hex_ring(sw, l - 14.0 * mm, l - 4.0 * mm, r - 0.1 * mm, 0.0));
        part.add(brass, &tube(r - 0.1 * mm, 0.5 * sw * 0.92, l - 22.0 * mm, l - 14.0 * mm, 0.6 * mm, 48));
        part.hull(hull::hex_prism(sw, l - 22.0 * mm, l - 4.0 * mm, 0.0));
    }
    part
}

pub fn battery_pack(rng: &mut Rng) -> Part {
    if rng.chance(0.45) {
        return LeadAcid::sample(rng).build(rng);
    }
    let s = LiIonPack::sample(rng);
    let mut part = s.build(rng);
    super::motors::leads(&mut part, &s.cable_exits(), &[ral::RED, ral::BLACK], 0.08..0.3);
    part
}

#[derive(Clone, Copy, Debug)]
pub struct LiIonPack {
    pub series: u32,
    pub parallel: u32,
    pub film: Vec3,
}

impl LiIonPack {
    pub fn sample(rng: &mut Rng) -> Self {
        let parallel = *rng.choose(&[1u32, 1, 2, 2, 3]);
        let series = rng.count(&(2..6));
        let film = *rng.choose(&[Vec3::new(0.02, 0.12, 0.45), Vec3::splat(0.02), ral::YELLOW, ral::RED, Vec3::new(0.05, 0.3, 0.1)]);
        Self { series, parallel, film }
    }

    pub fn size(&self) -> Vec3 {
        let (cr, t) = (9.2 * MM, 0.3 * MM);
        Vec3::new(65.0 * MM, self.parallel as f32 * 2.0 * cr, self.series as f32 * 2.0 * cr) + Vec3::splat(2.0 * t)
    }

    pub fn cable_exits(&self) -> [CableExit; 2] {
        let size = self.size();
        [-1.0f32, 1.0]
            .map(|s| CableExit::new(Vec3::new(0.5 * size.x + 0.6 * MM, 0.3 * (size.y - 0.6 * MM), s * 1.75 * MM), Vec3::X, 2.0 * MM))
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        li_ion(self, rng)
    }
}

fn li_ion(s: &LiIonPack, rng: &mut Rng) -> Part {
    let (rows, cols, film) = (s.parallel, s.series, s.film);
    let mut part = Part::new("battery_pack", format!("Li-ion battery pack {}S{}P, 18650, {:.1} V", cols, rows, cols as f32 * 3.6));
    let wrap = part.material(Material::plastic(film, rng.range(&(0.15..0.3))).clearcoat(0.7, 0.05));
    let mm = MM;
    let cr = 9.2 * mm;
    let cl = 65.0 * mm;
    let t = 0.3 * mm;
    let (w, h) = (cols as f32 * 2.0 * cr, rows as f32 * 2.0 * cr);
    let flat = 0.5 * h + t;
    let outline: Vec<Vec2> = crate::mesh::densify(&rounded_rect(Vec2::new(w + 2.0 * t, h + 2.0 * t), cr + t - 0.01 * mm), 1.0 * mm, true)
        .into_iter()
        .map(|q| {
            if (q.y.abs() - flat).abs() < 1e-5 {
                let u = (q.x + 0.5 * w) / (2.0 * cr);
                Vec2::new(q.x, q.y - q.y.signum() * 0.9 * mm * (1.0 - (u * PI).sin().abs()).powi(2))
            } else {
                q
            }
        })
        .collect();
    let body = extrude_x(&outline, &[], -0.5 * cl - t, 0.5 * cl + t, 2.0 * mm);
    part.add(wrap, &body);
    let paper_color = *rng.choose(&[Vec3::new(0.55, 0.08, 0.05), Vec3::new(0.75, 0.72, 0.6), Vec3::new(0.05, 0.1, 0.35)]);
    let paper = part.material(Material::plastic(paper_color, 0.85));
    let nickel = part.material(finish::nickel(rng));
    let cell_z = |i: u32| -0.5 * w + (i as f32 + 0.5) * 2.0 * cr;
    for s in [-1.0f32, 1.0] {
        let x = s * (0.5 * cl + t);
        let (a, b) = (x - s * 0.5 * mm, x + s * 0.4 * mm);
        for i in 0..cols {
            for j in 0..rows {
                let c = Vec2::new(cell_z(i), -0.5 * h + (j as f32 + 0.5) * 2.0 * cr);
                part.add(paper, &extrude_x(&circle_at(c, 0.82 * cr, 32), &[], a.min(b), a.max(b), 0.3 * mm));
            }
        }
        let (xa, xb) = (x + s * 0.4 * mm, x + s * 0.55 * mm);
        let mut i = if s < 0.0 { 0 } else { 1 };
        if s > 0.0 {
            part.add(
                nickel,
                &cuboid(
                    Vec3::new(xa.min(xb), -0.5 * h + cr - 3.5 * mm, cell_z(0) - 3.5 * mm),
                    Vec3::new(xa.max(xb), 0.5 * h - cr + 3.5 * mm, cell_z(0) + 3.5 * mm),
                ),
            );
        }
        while i < cols {
            let last = (i + 1).min(cols - 1);
            let (za, zb) = (cell_z(i) - 3.5 * mm, cell_z(last) + 3.5 * mm);
            part.add(
                nickel,
                &cuboid(Vec3::new(xa.min(xb), -0.5 * h + cr - 3.5 * mm, za), Vec3::new(xa.max(xb), 0.5 * h - cr + 3.5 * mm, zb)),
            );
            i += 2;
        }
    }
    let capacity = *rng.choose(&[2200u32, 2600, 3000, 3400]) * rows;
    let volts = cols as f32 * 3.6;
    let size = Vec2::new(0.62 * cl, (0.8 * w).min(30.0 * mm));
    let mut print = Print::new(size);
    let brand = *rng.choose(&[ral::BLUE, ral::RED, Vec3::new(0.0, 0.25, 0.1), INK]);
    print.rect(-0.5 * size, 0.5 * size, Vec3::splat(0.82));
    print.rect(Vec2::new(-0.5 * size.x, 0.25 * size.y), 0.5 * size, brand);
    let line = (0.12 * size.y).min(2.4 * mm);
    print.text(Vec2::new(0.0, 0.375 * size.y), 0.8 * line, 0.9 * size.x, "LI-ION BATTERY PACK", ink_on(brand));
    let rows_text = [
        format!("{volts:.1}V {capacity}MAH"),
        format!("{:.1}WH {}S{}P", volts * capacity as f32 / 1000.0, cols, rows),
        type_code(rng, 2, 4),
    ];
    for (k, row) in rows_text.iter().enumerate() {
        print.text(
            Vec2::new(-0.1 * size.x, 0.1 * size.y - 1.5 * k as f32 * line),
            if k == 0 { line } else { 0.7 * line },
            0.7 * size.x,
            row,
            INK,
        );
    }
    let tri = 0.12 * size.x.min(2.0 * size.y);
    let c = Vec2::new(0.5 * size.x - 0.7 * tri, -0.5 * size.y + 0.7 * tri);
    let corners = [c + Vec2::new(-0.5 * tri, -0.4 * tri), c + Vec2::new(0.5 * tri, -0.4 * tri), c + Vec2::new(0.0, 0.5 * tri)];
    for k in 0..3 {
        print.line(corners[k], corners[(k + 1) % 3], 0.08 * tri, INK);
    }
    print.line(c + Vec2::new(0.0, 0.25 * tri), c - Vec2::new(0.0, 0.05 * tri), 0.09 * tri, INK);
    print.rect(c - Vec2::new(0.05 * tri, 0.27 * tri), c - Vec2::new(-0.05 * tri, 0.17 * tri), INK);
    print.add(
        &mut part,
        Affine3A::from_translation(Vec3::new(0.0, 0.5 * h + t + 0.02 * mm, 0.0)) * Affine3A::from_rotation_x(-FRAC_PI_2),
        rng,
    );
    part.hull(hull::cuboid(Vec3::new(-0.5 * cl - t, -0.5 * h - t, -0.5 * w - t), Vec3::new(0.5 * cl + t, 0.5 * h + t, 0.5 * w + t)));
    part
}

pub const LEAD_ACID_SIZES: [(u32, f32, f32, f32, f32); 5] = [
    (12, 1.2, 97.0, 43.0, 52.0),
    (12, 2.3, 178.0, 34.0, 61.0),
    (12, 7.0, 151.0, 65.0, 94.0),
    (6, 4.5, 70.0, 47.0, 101.0),
    (12, 12.0, 151.0, 98.0, 95.0),
];

#[derive(Clone, Copy, Debug)]
pub struct LeadAcid {
    pub size: usize,
    pub color: Vec3,
}

impl LeadAcid {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = [0, 1, 2, 2, 3, 4][rng.below(6)];
        Self { size, color: *rng.choose(&[ral::BLACK, Vec3::splat(0.25), Vec3::splat(0.6), ral::WHITE]) }
    }

    pub fn case(&self) -> Vec3 {
        let (_, _, l, w, h) = LEAD_ACID_SIZES[self.size];
        Vec3::new(l, h, w) * MM
    }

    pub fn terminals(&self) -> ([Vec3; 2], f32) {
        let c = self.case();
        let tab_w = if LEAD_ACID_SIZES[self.size].1 >= 7.0 { 6.35 } else { 4.75 } * MM;
        ([-1.0, 1.0].map(|s| Vec3::new(s * (0.5 * c.x - 12.0 * MM), c.y, 0.0)), tab_w)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        lead_acid(self, rng)
    }
}

fn lead_acid(s: &LeadAcid, rng: &mut Rng) -> Part {
    let (v, ah, l, w, h) = LEAD_ACID_SIZES[s.size];
    let mut part = Part::new("battery_pack", format!("Sealed lead-acid battery {v} V {ah} Ah, {l}×{w}×{h} mm"));
    let color = s.color;
    let case = part.material(housing(rng, color));
    let lid_color = (color * rng.range(&(0.8..1.2))).min(Vec3::ONE);
    let lid = part.material(housing(rng, lid_color));
    let mm = MM;
    let (l, w, h) = (l * mm, w * mm, h * mm);
    part.add(case, &rounded_box(Vec3::new(-0.5 * l, 0.0, -0.5 * w), Vec3::new(0.5 * l, h - 6.0 * mm, 0.5 * w), 1.5 * mm));
    part.add(
        lid,
        &rounded_box(
            Vec3::new(-0.5 * l - 0.5 * mm, h - 8.0 * mm, -0.5 * w - 0.5 * mm),
            Vec3::new(0.5 * l + 0.5 * mm, h, 0.5 * w + 0.5 * mm),
            1.5 * mm,
        ),
    );
    let strip = 0.5 * l - 20.0 * mm;
    part.add(lid, &rounded_box(Vec3::new(-strip, h - 0.5 * mm, -0.3 * w), Vec3::new(strip, h + 1.0 * mm, 0.3 * w), 0.8 * mm));
    let tab_m = part.material(finish::tin(rng));
    let tab_w = if ah >= 7.0 { 6.35 } else { 4.75 } * mm;
    for (s, c) in [(-1.0, ral::BLACK), (1.0, ral::RED)] {
        let x = s * (0.5 * l - 12.0 * mm);
        let base = part.material(housing(rng, c));
        part.add(
            base,
            &rounded_box(Vec3::new(x - 5.0 * mm, h - 1.0 * mm, -5.0 * mm), Vec3::new(x + 5.0 * mm, h + 2.0 * mm, 5.0 * mm), 1.0 * mm),
        );
        let tab = extrude_x(
            &rounded(
                &[
                    Vec2::new(-0.5 * tab_w, h),
                    Vec2::new(0.5 * tab_w, h),
                    Vec2::new(0.5 * tab_w, h + 9.0 * mm),
                    Vec2::new(-0.5 * tab_w, h + 9.0 * mm),
                ],
                &[Corner::Sharp, Corner::Sharp, Corner::Chamfer(0.8 * mm), Corner::Chamfer(0.8 * mm)],
                true,
            ),
            &[circle_at(Vec2::new(0.0, h + 6.0 * mm), 0.8 * mm, 12)],
            x - 0.4 * mm,
            x + 0.4 * mm,
            0.1 * mm,
        );
        part.add(tab_m, &tab);
        part.hull(hull::cuboid(Vec3::new(x - 5.0 * mm, h, -5.0 * mm), Vec3::new(x + 5.0 * mm, h + 9.0 * mm, 5.0 * mm)));
    }
    let mut marks = Print::new(Vec2::new(l - 2.0 * mm, w - 2.0 * mm));
    for (s, sign, ink) in [(-1.0, "-", ink_on(lid_color)), (1.0, "+", ral::RED)] {
        marks.text(Vec2::new(s * (0.5 * l - 12.0 * mm), -(0.5 * w - 3.5 * mm)), 3.5 * mm, 4.0 * mm, sign, ink);
    }
    marks.add(&mut part, Affine3A::from_translation(Vec3::new(0.0, h, 0.0)) * Affine3A::from_rotation_x(-FRAC_PI_2), rng);
    let size = Vec2::new(0.92 * l, h - 12.0 * mm);
    let (lw, lh) = (size.x, size.y);
    let mut print = Print::new(size);
    let ink = ink_on(color);
    let brand = *rng.choose(&[ral::RED, Vec3::new(0.02, 0.1, 0.4), ral::YELLOW, Vec3::new(0.0, 0.25, 0.1), ral::ORANGE * 0.8]);
    let code = type_code(rng, 2, 0);
    let band = 0.24 * lh;
    print.rect(Vec2::new(-0.5 * lw, 0.5 * lh - band), Vec2::new(0.5 * lw, 0.5 * lh), brand);
    let band_ink = ink_on(brand);
    print.text(Vec2::new(-0.25 * lw, 0.5 * lh - 0.5 * band), 0.55 * band, 0.4 * lw, &code, band_ink);
    print.text(Vec2::new(0.25 * lw, 0.5 * lh - 0.5 * band), 0.4 * band, 0.4 * lw, "VRLA", band_ink);
    let big = (0.16 * lh).min(0.1 * lw);
    print.text(Vec2::new(0.0, 0.5 * lh - band - 1.0 * big), big, 0.9 * lw, &format!("{v}V {ah}AH"), ink);
    let small = (0.045 * lh).clamp(0.9 * mm, 1.6 * mm);
    let rows = [
        "SEALED LEAD ACID BATTERY".to_string(),
        format!("CYCLE USE {:.1}-{:.1}V", v as f32 * 1.2, v as f32 * 1.25),
        format!("STANDBY USE {:.1}-{:.1}V", v as f32 * 1.125, v as f32 * 1.15),
        format!("INITIAL CURRENT LESS THAN {:.1}A", 0.3 * ah),
    ];
    let mut y = 0.5 * lh - band - 2.2 * big;
    for row in &rows {
        if y < -0.5 * lh + 4.0 * small {
            break;
        }
        print.text(Vec2::new(-0.1 * lw, y), small, 0.75 * lw, row, ink);
        y -= 1.8 * small;
    }
    let r = (0.09 * lh).min(0.06 * lw);
    let c = Vec2::new(0.5 * lw - 1.6 * r, -0.5 * lh + 2.4 * r);
    print.ring(c, r, 0.18 * r, ink);
    print.text(c - Vec2::new(0.0, 1.6 * r), 0.7 * r, 2.0 * r, "PB", ink);
    let bin = Vec2::new(c.x - 3.0 * r, c.y);
    print.frame(bin - Vec2::new(0.6 * r, 0.9 * r), bin + Vec2::new(0.6 * r, 0.7 * r), 0.15 * r, ink);
    print.line(bin - Vec2::splat(r), bin + Vec2::splat(r), 0.15 * r, ink);
    print.line(bin + Vec2::new(-r, r), bin + Vec2::new(r, -r), 0.15 * r, ink);
    print.add(&mut part, Affine3A::from_translation(Vec3::new(0.0, 0.5 * (h - 8.0 * mm), 0.5 * w)), rng);
    part.hull(hull::cuboid(
        Vec3::new(-0.5 * l - 0.5 * mm, 0.0, -0.5 * w - 0.5 * mm),
        Vec3::new(0.5 * l + 0.5 * mm, h + 1.0 * mm, 0.5 * w + 0.5 * mm),
    ));
    part
}

pub fn busbar(rng: &mut Rng) -> Part {
    if rng.chance(0.3) {
        return TerminalBar::sample(rng).build(rng);
    }
    Busbar::sample(rng).build(rng)
}

pub const BUSBAR_SECTIONS: [(f32, f32); 10] =
    [(12.0, 2.0), (12.0, 5.0), (15.0, 3.0), (20.0, 3.0), (20.0, 5.0), (25.0, 5.0), (30.0, 5.0), (30.0, 10.0), (40.0, 5.0), (40.0, 10.0)];

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BusbarShape {
    Flat,
    Bend { leg: f32 },
    Offset { jog: f32, at: f32 },
}

#[derive(Clone, Copy, Debug)]
pub struct Busbar {
    pub section: usize,
    pub length: f32,
    pub shape: BusbarShape,
    pub tinned: bool,
    pub slot: bool,
}

impl Busbar {
    pub fn sample(rng: &mut Rng) -> Self {
        let section = rng.below(BUSBAR_SECTIONS.len());
        let length = rng.range(&(60.0..300.0)).round() * MM;
        let t = BUSBAR_SECTIONS[section].1 * MM;
        let shape = match rng.below(4) {
            0 | 1 => BusbarShape::Flat,
            2 => BusbarShape::Bend { leg: rng.range(&(0.25..0.45)) * length },
            _ => BusbarShape::Offset { jog: rng.range(&(1.5..4.0)) * t.max(5.0 * MM), at: rng.range(&(0.35..0.5)) * length },
        };
        Self { section, length, shape, tinned: rng.chance(0.4), slot: rng.chance(0.3) }
    }

    pub fn bar(&self) -> (f32, f32) {
        let (w, t) = BUSBAR_SECTIONS[self.section];
        (w * MM, t * MM)
    }

    pub fn hole_diameter(&self) -> f32 {
        let w = self.bar().0;
        MM * if w < 16.0 * MM {
            6.6
        } else if w < 30.0 * MM {
            9.0
        } else {
            11.0
        }
    }

    fn corners(&self) -> Vec<Vec2> {
        let l = self.length;
        match self.shape {
            BusbarShape::Flat => vec![Vec2::ZERO, Vec2::new(l, 0.0)],
            BusbarShape::Bend { leg } => vec![Vec2::ZERO, Vec2::new(l - leg, 0.0), Vec2::new(l - leg, leg)],
            BusbarShape::Offset { jog, at } => vec![Vec2::ZERO, Vec2::new(at, 0.0), Vec2::new(at + jog, jog), Vec2::new(l, jog)],
        }
    }

    fn runs(&self) -> Vec<(Affine3A, f32, Vec<f32>)> {
        let corners = self.corners();
        let (w, t) = self.bar();
        let hole_r = 0.5 * self.hole_diameter();
        let r = 1.0 * t + 1.0 * MM;
        let n = corners.len();
        let mut runs = Vec::new();
        for i in 0..n - 1 {
            let (a, b) = (corners[i], corners[i + 1]);
            let dir = (b - a).normalize();
            let trim = |c: usize| if c == 0 || c == n - 1 { 0.0 } else { r * (0.5 * angle_at(&corners, c)).tan() };
            let (s0, s1) = (trim(i), (b - a).length() - trim(i + 1));
            let len = s1 - s0;
            if len <= 0.0 {
                continue;
            }
            let per_end = if len > 8.0 * w { 2 } else { 1 };
            let spacing = 0.5 * w.max(3.0 * hole_r);
            let reach = if self.slot { 2.0 * hole_r } else { hole_r };
            let mut along: Vec<f32> = Vec::new();
            for j in 0..per_end {
                let d = (1.2 + 2.5 * j as f32) * spacing;
                if i == 0 {
                    along.push(d);
                }
                if i == n - 2 {
                    along.push(len - d);
                }
            }
            along.retain(|&x| x - reach > 1.0 * MM && x + reach < len - 1.0 * MM);
            let start = a + dir * s0;
            runs.push((Affine3A::from_translation(start.extend(0.0)) * Affine3A::from_rotation_z(dir.y.atan2(dir.x)), len, along));
        }
        runs
    }

    pub fn holes(&self) -> Vec<Vec3> {
        self.runs().iter().flat_map(|(frame, _, along)| along.iter().map(|&x| frame.transform_point3(Vec3::new(x, 0.0, 0.0)))).collect()
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (w, t) = BUSBAR_SECTIONS[self.section];
        let shape = match self.shape {
            BusbarShape::Flat => "flat",
            BusbarShape::Bend { .. } => "90° bend",
            BusbarShape::Offset { .. } => "offset",
        };
        let tinned_bar = self.tinned;
        let mut part = Part::new(
            "busbar",
            format!("Busbar Cu {w}×{t} mm, {} mm, {shape}, {}", (self.length / MM).round(), if tinned_bar { "tinned" } else { "bare" }),
        );
        let cu = part.material(if tinned_bar { finish::tin(rng) } else { finish::copper(rng) });
        let (w, t) = self.bar();
        let hole_r = 0.5 * self.hole_diameter();
        for (frame, len, along) in self.runs() {
            let holes: Vec<Vec<Vec2>> = along
                .into_iter()
                .map(|x| {
                    shifted(
                        &if self.slot {
                            rounded_rect(Vec2::new(4.0 * hole_r, 2.0 * hole_r), hole_r - 0.01 * MM)
                        } else {
                            circle(hole_r, 24)
                        },
                        Vec2::new(x, 0.0),
                    )
                })
                .collect();
            let plate = plate_xz(&rect(Vec2::new(0.0, -0.5 * w), Vec2::new(len, 0.5 * w)), &holes, -0.5 * t, 0.5 * t, 0.2 * MM);
            part.add(cu, &plate.transformed(frame));
            part.hull(hull::transformed(&hull::cuboid(Vec3::new(0.0, -0.5 * t, -0.5 * w), Vec3::new(len, 0.5 * t, 0.5 * w)), frame));
        }
        let corners = self.corners();
        let r = 1.0 * t + 1.0 * MM;
        for i in 1..corners.len() - 1 {
            let arc = bent(&corners[i - 1..=i + 1], r);
            part.add(cu, &prism(&strip(&arc[1..arc.len() - 1], t), &[], -0.5 * w, 0.5 * w, 0.0));
        }
        if self.shape == BusbarShape::Flat {
            part.symmetry(Symmetry::dihedral(Vec3::Y, 2, Vec3::X).transformed(Affine3A::from_translation(Vec3::new(
                0.5 * self.length,
                0.0,
                0.0,
            ))));
        }
        part
    }
}

fn angle_at(corners: &[Vec2], i: usize) -> f32 {
    let (a, b, c) = (corners[i - 1], corners[i], corners[i + 1]);
    (b - a).normalize().dot((c - b).normalize()).clamp(-1.0, 1.0).acos()
}

#[derive(Clone, Copy, Debug)]
pub struct TerminalBar {
    pub ways: u32,
    pub earth: bool,
    pub bar: Vec2,
    pub pitch: f32,
    pub standoff: f32,
}

impl TerminalBar {
    pub fn sample(rng: &mut Rng) -> Self {
        let ways = *rng.choose(&[6, 8, 10, 12, 15]);
        let earth = rng.chance(0.5);
        let bar = Vec2::new(rng.range(&(6.0..10.0)), rng.range(&(7.0..10.0))) * MM;
        Self { ways, earth, bar, pitch: rng.range(&(7.0..9.0)) * MM, standoff: rng.range(&(15.0..25.0)) * MM }
    }

    pub fn length(&self) -> f32 {
        (self.ways + 2) as f32 * self.pitch
    }

    pub fn feet(&self) -> [Vec3; 2] {
        [-1.0, 1.0].map(|s| Vec3::new(s * (0.5 * self.length() - 0.6 * self.pitch), 0.0, 0.0))
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        terminal_bar(self, rng)
    }
}

fn terminal_bar(spec: &TerminalBar, rng: &mut Rng) -> Part {
    let TerminalBar { ways, earth, .. } = *spec;
    let mut part = Part::new("busbar", format!("{} terminal bar, {ways} ways, brass on standoffs", if earth { "PE" } else { "N" }));
    let brass = part.material(finish::brass(rng, Grain::U));
    let screw_m = part.material(finish::zinc_plated(rng));
    let foot_m = if earth {
        let m = earth_stripes(rng, &mut part);
        part.material(m)
    } else {
        part.material(finish::molded_batch(rng, ral::BLUE))
    };
    let mm = MM;
    let (bw, bh) = (spec.bar.x, spec.bar.y);
    let pitch = spec.pitch;
    let l = spec.length();
    let foot_h = spec.standoff;
    for s in [-1.0f32, 1.0] {
        let x = s * (0.5 * l - 0.6 * pitch);
        part.add(
            foot_m,
            &rounded_box(
                Vec3::new(x - 6.0 * mm, 0.0, -0.5 * bw - 3.0 * mm),
                Vec3::new(x + 6.0 * mm, foot_h, 0.5 * bw + 3.0 * mm),
                1.5 * mm,
            ),
        );
        part.hull(hull::cuboid(Vec3::new(x - 6.0 * mm, 0.0, -0.5 * bw - 3.0 * mm), Vec3::new(x + 6.0 * mm, foot_h, 0.5 * bw + 3.0 * mm)));
    }
    let y0 = foot_h - 3.0 * mm;
    part.add(brass, &rounded_box(Vec3::new(-0.5 * l, y0, -0.5 * bw), Vec3::new(0.5 * l, y0 + bh, 0.5 * bw), 0.4 * mm));
    part.hull(hull::cuboid(Vec3::new(-0.5 * l, y0, -0.5 * bw), Vec3::new(0.5 * l, y0 + bh + 2.0 * mm, 0.5 * bw)));
    let hole = part.material(Material::plastic(Vec3::splat(0.03), 0.6));
    for k in 0..ways {
        let x = -0.5 * l + (k as f32 + 1.5) * pitch;
        part.add(
            screw_m,
            &slotted_head(0.32 * pitch, 2.0 * mm, true).transformed(Affine3A::from_translation(Vec3::new(x, y0 + bh - 0.2 * mm, 0.0))),
        );
        part.add(
            hole,
            &cylinder(0.25 * bh, -0.5 * bw - 0.02 * mm, 0.5 * bw + 0.02 * mm, 0.0, 16)
                .transformed(Affine3A::from_translation(Vec3::new(x, y0 + 0.45 * bh, 0.0)) * Affine3A::from_rotation_x(FRAC_PI_2)),
        );
    }
    part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
    part
}
