use std::f32::consts::PI;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;

use super::{FramedPort, Holes, PIPES, Pipe, PipeThread, PortKind, at};
use crate::families::fluid::block::{block_hull, counterbore, rounded_block};
use crate::families::fluid::lathe::{Lathe, Ribs, Thread, bands_at, segments, up};
use crate::families::fluid::{PortThread, slot_on};
use crate::finish::{self, Grain};
use crate::mesh::{self, along, circle_at};
use crate::metric::{Fit, MM, Metric};
use crate::{Joint, Part, hull};

#[derive(Clone, Copy, Debug)]
pub struct FrlSeries {
    pub name: &'static str,
    pub width: f32,
    pub body: f32,
    pub ports: &'static [usize],
    pub gauge: usize,
    pub bowl: f32,
    pub knob: f32,
    pub ring: f32,
    pub screw: f32,
}

pub const FRL_SERIES: [FrlSeries; 3] = [
    FrlSeries { name: "40 mm", width: 40.0, body: 42.0, ports: &[0, 1], gauge: 0, bowl: 72.0, knob: 32.0, ring: 28.0, screw: 4.0 },
    FrlSeries { name: "55 mm", width: 55.0, body: 54.0, ports: &[1, 2, 3], gauge: 0, bowl: 100.0, knob: 42.0, ring: 38.0, screw: 5.0 },
    FrlSeries { name: "70 mm", width: 70.0, body: 66.0, ports: &[3, 4, 5], gauge: 1, bowl: 130.0, knob: 52.0, ring: 48.0, screw: 6.0 },
];

impl FrlSeries {
    pub fn boss(&self) -> (f32, f32, f32) {
        (2.5 * MM, 0.36 * self.body * MM, 0.34 * self.width * MM)
    }

    pub fn gap(&self) -> f32 {
        self.screw * MM + 1.6 * MM
    }

    fn screw_y(&self) -> f32 {
        0.25 * self.body * MM
    }

    pub fn wall_screw(&self) -> f32 {
        if self.screw < 6.0 { self.screw + 1.0 } else { 8.0 }
    }

    fn jaw(&self) -> f32 {
        0.5 * self.width * MM - self.boss().2
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ServiceFunction {
    Filter,
    Regulator,
    FilterRegulator,
    Lubricator,
    ShutOff,
    SoftStart,
    Branch,
}

impl ServiceFunction {
    pub fn name(&self) -> &'static str {
        match self {
            Self::Filter => "filter",
            Self::Regulator => "regulator",
            Self::FilterRegulator => "filter-regulator",
            Self::Lubricator => "lubricator",
            Self::ShutOff => "shut-off valve",
            Self::SoftStart => "soft-start valve",
            Self::Branch => "branch module",
        }
    }

    fn bowl(&self) -> bool {
        matches!(self, Self::Filter | Self::FilterRegulator | Self::Lubricator)
    }

    fn knob(&self) -> bool {
        matches!(self, Self::Regulator | Self::FilterRegulator)
    }
}

#[derive(Clone, Copy, Debug)]
pub struct ServiceModule {
    pub series: &'static FrlSeries,
    pub function: ServiceFunction,
    pub port: &'static Pipe,
    pub metal_bowl: bool,
    pub auto_drain: bool,
    pub color: Option<Vec3>,
    pub knob_color: Vec3,
    pub panel: f32,
}

impl ServiceModule {
    pub fn sample(rng: &mut Rng) -> Self {
        let function = match rng.below(14) {
            0 | 1 => ServiceFunction::Filter,
            2 | 3 => ServiceFunction::Regulator,
            4..=7 => ServiceFunction::FilterRegulator,
            8 | 9 => ServiceFunction::Lubricator,
            10 | 11 => ServiceFunction::ShutOff,
            12 => ServiceFunction::SoftStart,
            _ => ServiceFunction::Branch,
        };
        Self::new(&FRL_SERIES[rng.below(3)], function, rng)
    }

    pub fn new(series: &'static FrlSeries, function: ServiceFunction, rng: &mut Rng) -> Self {
        let port = &PIPES[*rng.choose(series.ports)];
        let color = match rng.below(6) {
            0 => None,
            1 | 2 => Some(Vec3::new(0.62, 0.64, 0.62)),
            3 => Some(Vec3::new(0.02, 0.1, 0.32)),
            4 => Some(Vec3::splat(0.03)),
            _ => Some(Vec3::new(0.3, 0.32, 0.33)),
        };
        let knob_color = match function {
            ServiceFunction::ShutOff => *rng.choose(&[Vec3::new(0.6, 0.03, 0.02), Vec3::new(0.02, 0.1, 0.45), Vec3::new(0.75, 0.55, 0.02)]),
            _ => *rng.choose(&[Vec3::splat(0.02), Vec3::new(0.02, 0.1, 0.45), Vec3::new(0.3, 0.32, 0.33), Vec3::new(0.7, 0.3, 0.02)]),
        };
        Self { series, function, port, metal_bowl: rng.chance(0.25), auto_drain: rng.chance(0.4), color, knob_color, panel: 0.0 }
    }

    pub fn half_width(&self) -> f32 {
        0.5 * self.series.width * MM + self.series.boss().0
    }

    pub fn pitch(&self) -> f32 {
        2.0 * self.half_width() + self.series.gap()
    }

    fn body(&self) -> Vec3 {
        let h = if self.function == ServiceFunction::Branch { 0.8 } else { 1.0 };
        Vec3::new(0.5 * self.series.width, 0.5 * self.series.body * h, 0.5 * self.series.width) * MM
    }

    pub fn side_ports(&self) -> [FramedPort; 2] {
        let x = self.half_width();
        let t = PortKind::Thread(PortThread::G(self.port));
        [
            FramedPort::new("1", along(Vec3::new(-x, 0.0, 0.0), Vec3::NEG_X), t),
            FramedPort::new("2", along(Vec3::new(x, 0.0, 0.0), Vec3::X), t),
        ]
    }

    pub fn gauge_ports(&self) -> Vec<FramedPort> {
        let b = self.body();
        match self.function {
            ServiceFunction::Regulator | ServiceFunction::FilterRegulator => {
                let t = PortKind::Thread(PortThread::G(&PIPES[self.series.gauge]));
                vec![
                    FramedPort::new("G", along(Vec3::new(0.0, 0.15 * b.y, b.z), Vec3::Z), t),
                    FramedPort::new("G", along(Vec3::new(0.0, 0.15 * b.y, -b.z), Vec3::NEG_Z), t),
                ]
            }
            ServiceFunction::Branch => {
                let t = PortKind::Thread(PortThread::G(self.port));
                vec![
                    FramedPort::new("2", along(Vec3::new(0.0, 0.0, b.z), Vec3::Z), t),
                    FramedPort::new("2", along(Vec3::new(0.0, 0.0, -b.z), Vec3::NEG_Z), t),
                    FramedPort::new("2", along(Vec3::new(0.0, -b.y, 0.0), Vec3::NEG_Y), t),
                ]
            }
            _ => vec![],
        }
    }

    pub fn exhaust_port(&self) -> Option<FramedPort> {
        (self.function == ServiceFunction::ShutOff).then(|| {
            FramedPort::new(
                "3",
                along(Vec3::new(0.0, -self.body().y, 0.0), Vec3::NEG_Y),
                PortKind::Thread(PortThread::G(&PIPES[self.series.gauge])),
            )
        })
    }

    pub fn ring_nut(&self) -> Option<(f32, f32, f32)> {
        self.function.knob().then(|| (self.body().y, self.series.ring * MM, 0.12 * self.series.width * MM))
    }

    pub fn extent(&self) -> (f32, f32) {
        let b = self.body();
        let w = self.series.width * MM;
        let top = if self.function.knob() {
            b.y + 0.14 * w + self.panel + 0.12 * w + 0.34 * self.series.knob * MM * 0.8
        } else if self.function == ServiceFunction::Lubricator {
            b.y + 0.24 * w
        } else if self.function == ServiceFunction::SoftStart {
            b.y + 0.62 * w
        } else if self.function == ServiceFunction::ShutOff {
            0.62 * w
        } else {
            b.y
        };
        let bottom = if self.function.bowl() { -b.y - 0.16 * w - self.series.bowl * MM - 8.0 * MM } else { -b.y };
        (top, bottom)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        module(self, rng)
    }
}

fn module(m: &ServiceModule, rng: &mut Rng) -> Part {
    let s = m.series;
    let mut part = Part::new(
        "service_module",
        format!(
            "Service unit {}, {} series, {}{}",
            m.function.name(),
            s.name,
            m.port.designation(PipeThread::G),
            if m.function.bowl() && m.metal_bowl { ", metal bowl" } else { "" }
        ),
    );
    let body_m = match m.color {
        Some(c) => finish::paint(rng, c),
        None => finish::cast_aluminium(rng),
    };
    let body = part.material(body_m);
    let black = part.material(finish::molded(rng, Vec3::splat(0.025)));
    let knob = part.material(finish::molded(rng, m.knob_color));
    let w = s.width * MM;
    let b = m.body();
    let (bt, by, bz) = s.boss();
    let mut holes = Holes::default();
    for p in m.gauge_ports().iter().chain(m.exhaust_port().iter()) {
        let (c, n) = p.point();
        holes.tapped(n, c, p.thread().expect("tapped"));
    }
    holes.add_block(&mut part, body, b, 0.1 * w, Affine3A::IDENTITY);
    for (side, port) in [-1.0f32, 1.0].into_iter().zip(m.side_ports()) {
        let mut bh = Holes::default();
        let half = Vec3::new(0.5 * bt + 0.5 * MM, by, bz);
        let c = Vec3::new(side * (b.x + 0.5 * bt - 0.5 * MM), 0.0, 0.0);
        let (pc, n) = port.point();
        bh.tapped(n, pc - c, PortThread::G(m.port));
        bh.add_block(&mut part, body, half, 0.6 * MM, at(c));
    }
    let metal = part.material(finish::aluminium(rng, Grain::U));
    let steel = part.material(finish::zinc_plated(rng));
    match m.function {
        ServiceFunction::Filter | ServiceFunction::FilterRegulator | ServiceFunction::Lubricator => {
            let oil = m.function == ServiceFunction::Lubricator;
            let length = s.bowl * MM * if oil { 0.85 } else { 1.0 };
            let bowl = Bowl { width: w, length, oil, metal: m.metal_bowl, auto_drain: m.auto_drain };
            bowl.add(&mut part, rng, black, metal, up(-b.y));
        }
        _ => {}
    }
    if m.function.knob() {
        let y = b.y;
        let ring_r = 0.5 * s.ring * MM;
        let bonnet_h = 0.14 * w + m.panel + 0.12 * w;
        let ring = Thread::metric(s.ring, 1.5);
        let mut bn = Lathe::at(0.0, y - 1.0 * MM);
        bn.to(ring_r + 1.5 * MM, y - 1.0 * MM).to(ring_r + 1.5 * MM, y + 2.0 * MM).to(ring.minor(0.0) - 0.1 * MM, y + 2.0 * MM);
        bn.male(&ring, y + 2.0 * MM, y + bonnet_h).to(0.0, y + bonnet_h);
        part.add(body, &bn.shape(segments(ring_r)));
        let nut_y = y + 2.0 * MM + m.panel;
        let nut = crate::families::fluid::lathe::Lathe::at(ring.minor(0.0), nut_y);
        let mut nut = nut;
        nut.polygon(12, 2.0 * ring_r + 7.0 * MM, nut_y, nut_y + 0.12 * w, (true, true))
            .to(ring.minor(0.0), nut_y + 0.12 * w)
            .to(ring.minor(0.0), nut_y);
        part.add(black, &nut.shape(96));
        let (kr, kh) = (0.5 * s.knob * MM, 0.34 * s.knob * MM * 0.8);
        let k0 = y + bonnet_h;
        let mut kb = Lathe::at(0.0, k0);
        kb.to(kr, k0).round(kr, k0 + kh, 0.15 * kr).to(0.0, k0 + kh + 0.04 * kr).ribs(Ribs {
            ridges: 24,
            depth: 0.07 * kr,
            y0: k0,
            y1: k0 + 0.85 * kh,
            from: 0.9 * kr,
        });
        let link = part.joint("knob", Joint::revolute("knob", 0, 0, Vec3::Y, Vec3::ZERO, -PI..PI).held());
        let knob = slot_on(&mut part, link, knob);
        part.add(knob, &kb.shape(96));
        part.hull(hull::cylinder(ring_r + 7.0 * MM, y, k0));
        part.hull_on(link, hull::cylinder(kr, k0, k0 + kh));
    }
    match m.function {
        ServiceFunction::Lubricator => {
            add_sight_dome(&mut part, rng, w, black, up(b.y));
        }
        ServiceFunction::ShutOff => {
            let f = along(Vec3::new(0.0, 0.0, b.z), Vec3::Z);
            let kr = 0.4 * w;
            let mut kb = Lathe::at(0.0, -MM);
            kb.to(kr, -MM).round(kr, 0.22 * w, 0.2 * kr).to(0.0, 0.24 * w).ribs(Ribs {
                ridges: 8,
                depth: 0.12 * kr,
                y0: -MM,
                y1: 0.2 * w,
                from: 0.85 * kr,
            });
            let link = part.joint("knob", Joint::revolute("knob", 0, 0, Vec3::Z, Vec3::new(0.0, 0.0, b.z), 0.0..0.5 * PI).held());
            let knob = slot_on(&mut part, link, knob);
            part.add(knob, &kb.shape(96).transformed(f));
            let lug = Vec3::new(0.08 * w, 0.17 * w, 0.06 * w);
            let lug_at = f * at(Vec3::new(0.0, 0.12 * w, -kr - 0.8 * lug.y));
            let lug_half = Vec3::new(lug.x, lug.z, lug.y);
            let lug_at = lug_at * Affine3A::from_rotation_x(0.5 * PI);
            part.add(knob, &rounded_block(lug_half, 1.0 * MM, 2, &[]).transformed(lug_at));
            part.hull_on(link, block_hull(lug_half, 1.0 * MM, lug_at));
            part.hull_on(link, hull::transformed(&hull::cylinder(kr, 0.0, 0.24 * w), f));
        }
        ServiceFunction::SoftStart => {
            let coil = Vec3::new(0.2 * w, 0.17 * w, 0.2 * w);
            let c_at = at(Vec3::new(0.0, b.y + coil.y, 0.0));
            part.add(black, &rounded_block(coil, 2.0 * MM, 3, &[]).transformed(c_at));
            part.hull(block_hull(coil, 2.0 * MM, c_at));
            let plug = Vec3::new(0.18 * w, 0.14 * w, 0.19 * w);
            let p_at = at(Vec3::new(0.0, b.y + 2.0 * coil.y + plug.y - 1.0 * MM, 0.0));
            part.add(black, &rounded_block(plug, 2.0 * MM, 3, &[]).transformed(p_at));
            part.hull(block_hull(plug, 2.0 * MM, p_at));
            let f = along(Vec3::new(0.25 * w, 0.3 * b.y, b.z), Vec3::Z);
            let mut sc = Lathe::at(0.0, -MM);
            sc.to(3.0 * MM, -MM).hex(8.0 * MM, 0.0, 4.0 * MM).to(2.0 * MM, 4.0 * MM).to(2.0 * MM, 8.0 * MM).to(0.0, 8.0 * MM);
            part.add(steel, &sc.shape(24).transformed(f));
            part.hull(hull::transformed(&hull::cylinder(4.6 * MM, 0.0, 8.0 * MM), f));
        }
        _ => {}
    }
    part
}

pub(crate) struct Bowl {
    pub width: f32,
    pub length: f32,
    pub oil: bool,
    pub metal: bool,
    pub auto_drain: bool,
}

impl Bowl {
    pub(crate) fn add(&self, part: &mut Part, rng: &mut Rng, black: usize, metal: usize, under: Affine3A) {
        let (w, len) = (self.width, self.length);
        let collar_h = 0.16 * w;
        let br = 0.36 * w;
        let mut c = Lathe::at(0.0, 1.0 * MM);
        c.to(br + 2.5 * MM, 1.0 * MM).bevel(br + 2.5 * MM, -collar_h, 1.0 * MM).to(0.0, -collar_h).ribs(Ribs {
            ridges: 24,
            depth: 0.8 * MM,
            y0: -collar_h,
            y1: 0.0,
            from: br + 2.0 * MM,
        });
        part.add(black, &c.shape(96).transformed(under));
        part.hull(hull::transformed(&hull::cylinder(br + 2.5 * MM, -collar_h, 0.0), under));
        let bowl_at = under * up(-collar_h + 0.5 * MM);
        let mut l = Lathe::at(0.0, -len);
        let wall = 2.0 * MM;
        l.round(br * 0.85, -len, 0.3 * br)
            .to(br, -0.6 * len)
            .to(br, 0.0)
            .to(br - wall, 0.0)
            .to(br - wall, -0.6 * len)
            .round(br * 0.85 - wall, -len + wall, 0.3 * br)
            .to(0.0, -len + wall);
        let clear_m = if self.oil {
            finish::clear_pc(rng, Vec3::new(0.95, 0.75, 0.3)).absorption(Vec3::new(0.85, 0.55, 0.12), 0.02)
        } else {
            finish::clear_pc(rng, Vec3::new(0.95, 0.96, 0.97))
        };
        let bowl_m = if self.metal { metal } else { part.material(clear_m) };
        part.add(bowl_m, &l.shape(segments(br)).transformed(bowl_at));
        part.hulls(bands_at(&l.shape(48), &[-len, -0.6 * len, 0.0], bowl_at));
        if self.metal {
            let glass = part.material(finish::clear_pc(rng, Vec3::new(0.9, 0.9, 0.88)));
            let slot = [
                Vec2::new(-0.08 * br, -0.85 * len),
                Vec2::new(0.08 * br, -0.85 * len),
                Vec2::new(0.08 * br, -0.15 * len),
                Vec2::new(-0.08 * br, -0.15 * len),
            ];
            let pane =
                crate::mesh::prism(&slot, &[], 0.0, 0.6 * MM, 0.2 * MM).transformed(bowl_at * at(Vec3::new(0.0, 0.0, br - 0.3 * MM)));
            part.add(glass, &pane);
        } else if !self.oil {
            let element =
                part.material(if rng.chance(0.5) { finish::bronze(rng, true) } else { Material::plastic(Vec3::splat(0.85), 0.8) });
            let mut e = Lathe::at(0.0, -0.75 * len);
            e.bevel(0.45 * br, -0.75 * len, 1.0 * MM).to(0.45 * br, -2.0 * MM).to(0.0, -2.0 * MM);
            part.add(element, &e.shape(64).transformed(bowl_at));
            for k in 0..4 {
                let a = PI * 0.25 + 0.5 * PI * k as f32;
                let r = br + 1.2 * MM;
                let path: Vec<Vec3> = (0..=8)
                    .map(|i| {
                        let y = -0.85 * len * i as f32 / 8.0;
                        let rr = if y < -0.6 * len { r - (y + 0.6 * len).abs() * 0.4 } else { r };
                        Vec3::new(rr * a.cos(), y, -rr * a.sin())
                    })
                    .collect();
                let guard = crate::mesh::sweep(&path, &crate::mesh::circle(1.2 * MM, 8), false, true, Vec3::new(a.cos(), 0.0, -a.sin()));
                part.add(black, &guard.transformed(bowl_at));
            }
        }
        let mut d = Lathe::at(0.0, -len - 7.0 * MM);
        if self.auto_drain {
            d.to(0.06 * w, -len - 7.0 * MM)
                .to(0.06 * w, -len - 4.0 * MM)
                .to(0.1 * w, -len - 3.0 * MM)
                .to(0.1 * w, -len + 2.0 * MM)
                .to(0.0, -len + 2.0 * MM);
        } else {
            d.bevel(0.11 * w, -len - 7.0 * MM, 1.0 * MM).to(0.11 * w, -len + 2.0 * MM).to(0.0, -len + 2.0 * MM).ribs(Ribs {
                ridges: 12,
                depth: 0.6 * MM,
                y0: -len - 7.0 * MM,
                y1: -len,
                from: 0.1 * w,
            });
        }
        part.add(black, &d.shape(48).transformed(bowl_at));
        part.hull(hull::transformed(&hull::cylinder(0.11 * w, -len - 7.0 * MM, -len), bowl_at));
    }
}

pub(crate) fn add_sight_dome(part: &mut Part, rng: &mut Rng, width: f32, black: usize, top: Affine3A) {
    let w = width;
    let dome = part.material(finish::clear_pc(rng, Vec3::new(0.95, 0.95, 0.9)));
    let r = 0.2 * w;
    let mut d = Lathe::at(0.0, -MM);
    d.to(r, -MM).round(r, 0.8 * r, 0.6 * r).round(0.0, 1.2 * r, 0.6 * r);
    part.add(dome, &d.shape(64).transformed(top));
    let mut k = Lathe::at(0.0, -MM);
    k.to(0.08 * w, -MM).bevel(0.08 * w, 0.12 * w, 0.5 * MM).to(0.0, 0.12 * w);
    part.add(black, &k.shape(48).transformed(top * at(Vec3::new(0.28 * w, 0.0, 0.0))));
    part.hull(hull::transformed(&hull::cylinder(r, 0.0, 1.2 * r), top));
}

pub fn service_module(rng: &mut Rng) -> Part {
    ServiceModule::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug)]
pub enum LinkForm {
    FrontJaw,
    BackJaw,
    BracketJaw,
    PortAdapter(&'static Pipe),
    PanelBracket,
}

#[derive(Clone, Copy, Debug)]
pub struct ServiceLink {
    pub series: &'static FrlSeries,
    pub form: LinkForm,
    pub color: Option<Vec3>,
}

impl ServiceLink {
    pub fn sample(rng: &mut Rng) -> Self {
        let series = &FRL_SERIES[rng.below(3)];
        let form = match rng.below(9) {
            0 | 1 => LinkForm::FrontJaw,
            2 => LinkForm::BackJaw,
            3 | 4 => LinkForm::BracketJaw,
            5..=7 => LinkForm::PortAdapter(&PIPES[*rng.choose(series.ports)]),
            _ => LinkForm::PanelBracket,
        };
        Self::new(series, form, rng)
    }

    pub fn new(series: &'static FrlSeries, form: LinkForm, rng: &mut Rng) -> Self {
        Self { series, form, color: if rng.chance(0.5) { None } else { Some(Vec3::new(0.3, 0.32, 0.33)) } }
    }

    pub fn plate(&self) -> f32 {
        (1.5 + 0.03 * self.series.width) * MM
    }

    pub fn screws(&self) -> Vec<(Vec3, Vec3, f32, f32)> {
        if !matches!(self.form, LinkForm::FrontJaw) {
            return vec![];
        }
        let s = self.series;
        let m = Metric::of(s.screw);
        let w = s.width * MM;
        let seat = 0.5 * w - (m.socket_height * MM + 0.5 * MM).min(0.6 * s.jaw());
        [-1.0, 1.0].iter().map(|&k| (Vec3::new(0.0, k * s.screw_y(), seat), Vec3::NEG_Z, s.screw * MM, seat + 0.5 * w - 1.0 * MM)).collect()
    }

    pub fn port(&self) -> Option<FramedPort> {
        match self.form {
            LinkForm::PortAdapter(p) => {
                Some(FramedPort::new("", along(Vec3::new(self.adapter_x(), 0.0, 0.0), Vec3::X), PortKind::Thread(PortThread::G(p))))
            }
            _ => None,
        }
    }

    fn adapter_x(&self) -> f32 {
        0.5 * self.series.gap() + 0.5 * self.series.width * MM * 0.55
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        link(self, rng)
    }
}

fn link(l: &ServiceLink, rng: &mut Rng) -> Part {
    let s = l.series;
    let w = s.width * MM;
    let (bt, by, bz) = s.boss();
    let gap = s.gap();
    let name = match l.form {
        LinkForm::FrontJaw => "connector front jaw".to_string(),
        LinkForm::BackJaw => "connector back jaw".to_string(),
        LinkForm::BracketJaw => "connector jaw with wall bracket".to_string(),
        LinkForm::PortAdapter(p) => format!("port adapter {}", p.designation(PipeThread::G)),
        LinkForm::PanelBracket => "panel bracket".to_string(),
    };
    let mut part = Part::new("service_link", format!("Service unit {name}, {} series", s.name));
    let mat = match l.color {
        Some(c) => finish::paint(rng, c),
        None => finish::zinc_plated(rng),
    };
    let body = part.material(mat);
    let m = Metric::of(s.screw);
    match l.form {
        LinkForm::FrontJaw | LinkForm::BackJaw | LinkForm::BracketJaw => {
            let front = matches!(l.form, LinkForm::FrontJaw);
            let z = if front { 1.0 } else { -1.0 };
            let jaw = s.jaw() - 0.3 * MM;
            let half = Vec3::new(0.5 * gap + bt - 0.2 * MM, by, 0.5 * jaw);
            let c = Vec3::new(0.0, 0.0, z * (bz + 0.5 * jaw + 0.15 * MM));
            let mut holes = Holes::default();
            for k in [-1.0, 1.0] {
                let y = k * s.screw_y();
                if front {
                    let r = 0.5 * m.socket_head * MM + 0.3 * MM;
                    let cb = (m.socket_height * MM + 0.5 * MM).min(0.6 * s.jaw());
                    holes.push(counterbore(Vec3::Z, Vec3::new(0.0, y, half.z), r.min(half.x - 0.5 * MM), cb));
                    holes.through(Vec3::Z, Vec3::new(0.0, y, half.z - cb), 0.5 * m.clearance_hole(Fit::Medium), 2.0 * half.z - cb);
                } else {
                    let t = Thread::metric(s.screw, m.pitch);
                    holes.thread(Vec3::Z, Vec3::new(0.0, y, half.z), &t, 1.6 * half.z);
                }
            }
            holes.add_block(&mut part, body, half, 0.6 * MM, at(c));
            if matches!(l.form, LinkForm::BracketJaw) {
                let t = (2.5 + 0.04 * s.width) * MM;
                let plate = Vec2::new(1.7 * w, 1.6 * s.body * MM);
                let z0 = -0.5 * w - 0.3 * MM;
                let slot_r = 0.5 * Metric::of(s.wall_screw()).clearance_hole(Fit::Coarse);
                let holes: Vec<Vec<Vec2>> = [-0.36, 0.36]
                    .iter()
                    .map(|&x| {
                        let c = Vec2::new(x * plate.x, 0.25 * plate.y);
                        let mut o = crate::mesh::arc(c + Vec2::new(0.0, 2.0 * slot_r), slot_r, 0.0, PI, 8);
                        o.extend(crate::mesh::arc(c - Vec2::new(0.0, 2.0 * slot_r), slot_r, PI, 2.0 * PI, 8));
                        o
                    })
                    .collect();
                let outline = crate::mesh::rounded_rect(plate, 3.0 * MM);
                let outline: Vec<Vec2> = outline.into_iter().map(|p| p + Vec2::new(0.0, -0.15 * plate.y)).collect();
                let holes: Vec<Vec<Vec2>> =
                    holes.into_iter().map(|h| h.into_iter().map(|p| p + Vec2::new(0.0, -0.15 * plate.y)).collect()).collect();
                part.add(body, &crate::mesh::prism(&outline, &holes, z0 - t, z0, 0.4 * MM));
                let lo = Vec3::new(-0.5 * plate.x, -0.65 * plate.y, z0 - t);
                part.hull(hull::cuboid(lo, Vec3::new(0.5 * plate.x, 0.35 * plate.y, z0)));
            }
        }
        LinkForm::PortAdapter(p) => {
            let len = 0.55 * w;
            let half = Vec3::new(0.5 * len, 0.36 * s.body * MM, bz);
            let c = Vec3::new(0.5 * gap + bt + 0.5 * len, 0.0, 0.0);
            let mut holes = Holes::default();
            holes.tapped(Vec3::X, Vec3::new(half.x, 0.0, 0.0), PortThread::G(p));
            holes.add_block(&mut part, body, half, 1.0 * MM, at(c));
            let boss = Vec3::new(0.5 * bt, by, bz);
            part.add(body, &rounded_block(boss, 0.6 * MM, 1, &[]).transformed(at(Vec3::new(0.5 * gap + 0.5 * bt, 0.0, 0.0))));
        }
        LinkForm::PanelBracket => {
            let t = l.plate();
            let ring_r = 0.5 * s.ring * MM + 0.4 * MM;
            let size = Vec2::new(1.2 * w, 1.15 * w);
            let outline = crate::mesh::rounded_rect(size, 4.0 * MM);
            let hole = crate::mesh::circle(ring_r, 64);
            part.add(body, &mesh::plate(&outline, &[hole], 0.0, t, 0.3 * MM).transformed(at(Vec3::new(0.0, 0.0, -0.075 * w))));
            let leg_h = 0.9 * w;
            let leg_hole = 0.5 * Metric::of(s.wall_screw()).clearance_hole(Fit::Medium);
            let leg_holes: Vec<Vec<Vec2>> =
                [-0.32, 0.32].iter().map(|&x| circle_at(Vec2::new(x * size.x, -0.6 * leg_h), leg_hole, 24)).collect();
            let leg = crate::mesh::rounded_rect(Vec2::new(size.x, leg_h), 3.0 * MM);
            let leg: Vec<Vec2> = leg.into_iter().map(|p| p + Vec2::new(0.0, -0.5 * leg_h + t)).collect();
            let z = -0.075 * w - 0.5 * size.y;
            part.add(body, &crate::mesh::prism(&leg, &leg_holes, z, z + t, 0.3 * MM));
            part.hull(hull::cuboid(Vec3::new(-0.5 * size.x, 0.0, z), Vec3::new(0.5 * size.x, t, z + size.y)));
            part.hull(hull::cuboid(Vec3::new(-0.5 * size.x, t - leg_h, z), Vec3::new(0.5 * size.x, t, z + t)));
        }
    }
    part
}

pub fn service_link(rng: &mut Rng) -> Part {
    ServiceLink::sample(rng).build(rng)
}
