use std::f32::consts::{PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::block::Holes;
use super::block::{block_hull, counterbore, port, rounded_block};
use super::couplings::{PushIn, PushSlots, push_in_stud, tube_exits};
use super::fittings::FittingStud;
use super::lathe::{Lathe, Ribs, Thread, bands, bands_at, nut_lathe, segments, up};
use super::valves::{black_molding, din_plug, din_plug_exit, molding};
use super::{Finish, PIPES, Pipe, PipeThread, Port, brass_finish, slot_on};
use crate::cabling::{Cable, CableExit, Outlet};
use crate::detail::Detail;
use crate::families::screws::CapScrew;
use crate::finish::{self, Grain};
use crate::mesh::{self, along, circle, circle_at};
use crate::metric::{MM, Metric};
use crate::{Joint, Part, hull};

pub fn hydraulic_pump(rng: &mut Rng) -> Part {
    HydraulicPump::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct HydraulicPump {
    pub kind: &'static str,
    pub bare: bool,
    pub body: Material,
    pub keyed: bool,
    pub size: f32,
    pub length: f32,
    pub square: bool,
    pub flanged: bool,
}

impl HydraulicPump {
    pub fn sample(rng: &mut Rng) -> Self {
        let kind = *rng.choose(&["gear pump", "gear pump", "gear motor", "orbital motor"]);
        let orbital = kind == "orbital motor";
        let bare = !orbital && rng.chance(0.5);
        let color = *rng.choose(&[
            Vec3::splat(0.03),
            Vec3::splat(0.03),
            Vec3::new(0.02, 0.1, 0.32),
            Vec3::new(0.3, 0.32, 0.33),
            Vec3::new(0.45, 0.04, 0.03),
        ]);
        let body = if bare { finish::cast_aluminium(rng) } else { finish::paint(rng, color) };
        let keyed = rng.chance(0.6);
        let size = if orbital { rng.range(&(80.0..125.0)) } else { rng.range(&(50.0..95.0)) };
        let (length, square) = (rng.range(&(1.0..1.5)), rng.chance(0.5));
        let flanged = size > 70.0 && rng.chance(0.5);
        Self { kind, bare, body, keyed, size, length, square, flanged }
    }

    fn orbital(&self) -> bool {
        self.kind == "orbital motor"
    }

    pub fn shaft(&self) -> (f32, f32, f32) {
        let r = if self.orbital() { 0.125 * self.size * MM } else { 0.09 * self.size * MM + 3.0 * MM };
        (2.0 * r, self.front(), 4.2 * r + 10.0 * MM)
    }

    fn front(&self) -> f32 {
        let s = self.size * MM;
        if self.orbital() { 0.83 * s } else { self.length * s + 0.1 * s + 8.0 * MM }
    }

    pub fn mounting(&self) -> (f32, Vec<Vec3>, f32) {
        let s = self.size * MM;
        if self.orbital() {
            let y = 0.83 * s;
            let holes = if self.square {
                let a = 0.36 * 1.05 * s;
                vec![Vec3::new(-a, y, -a), Vec3::new(a, y, -a), Vec3::new(a, y, a), Vec3::new(-a, y, a)]
            } else {
                vec![Vec3::new(-0.7 * s, y, 0.0), Vec3::new(0.7 * s, y, 0.0)]
            };
            (y, holes, 0.12 * s)
        } else {
            let y = self.length * s + 0.1 * s + 3.0 * MM;
            (y, vec![Vec3::new(-0.85 * s, y, 0.0), Vec3::new(0.85 * s, y, 0.0)], 0.14 * s)
        }
    }

    pub fn pilot(&self) -> Option<f32> {
        (!self.orbital()).then_some(0.6 * self.size * MM)
    }

    pub fn ports(&self) -> Vec<Port> {
        let s = self.size * MM;
        if self.orbital() {
            let (pipe, r) = (&PIPES[3], 0.42 * s);
            let t = pipe.thread(PipeThread::G, false, 0.0, -1.0);
            return [-0.42 * r, 0.42 * r]
                .iter()
                .map(|&x| Port::female(Vec3::new(x, 0.47 * s, r), Vec3::Z, pipe.designation(PipeThread::G), &t))
                .collect();
        }
        let (pipe_in, pipe_out) = self.gear_pipes();
        let y = 0.5 * self.length * s;
        [(Vec3::Z, pipe_in), (Vec3::NEG_Z, pipe_out)]
            .iter()
            .map(|&(n, p)| {
                let at = n * 0.39 * s + Vec3::new(0.0, y, 0.0);
                if self.flanged {
                    Port { at, dir: n, name: "pad".into(), d: p.g * MM * 0.75, male: false }
                } else {
                    Port::female(at, n, p.designation(PipeThread::G), &p.thread(PipeThread::G, false, 0.0, -1.0))
                }
            })
            .collect()
    }

    fn gear_pipes(&self) -> (&'static Pipe, &'static Pipe) {
        let w = self.size;
        let pipe_in = &PIPES[if w > 75.0 {
            5
        } else if w > 60.0 {
            4
        } else {
            3
        }];
        (pipe_in, &PIPES[pipe_in.index() - if self.kind == "gear motor" { 0 } else { 1 }])
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (kind, bare, keyed) = (self.kind, self.bare, self.keyed);
        let mut part = Part::new("hydraulic_pump", String::new());
        let body = part.material(self.body.clone());
        let shaft_m = part.material(finish::ground_steel(rng, Grain::U));
        let steel = part.material(finish::black_oxide(rng));
        let rubber = part.material(finish::black_rubber(rng));

        let (shaft_r, front) = if kind == "orbital motor" {
            let d = self.size * MM;
            let r = 0.42 * d;
            let flange_t = 0.14 * d;
            let square = self.square;
            let side = 1.05 * d;
            let (outline, holes): (Vec<Vec2>, Vec<Vec<Vec2>>) = if square {
                let o = crate::mesh::rounded_rect(Vec2::splat(side), 0.12 * side);
                let h = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]
                    .iter()
                    .map(|(sx, sy)| circle_at(Vec2::new(sx * 0.36 * side, sy * 0.36 * side), 0.06 * d, 24))
                    .collect();
                (o, h)
            } else {
                let o = oval(0.5 * d, 0.7 * d, 0.16 * d);
                let h = [-0.7 * d, 0.7 * d].iter().map(|&x| circle_at(Vec2::new(x, 0.0), 0.06 * d, 24)).collect();
                (o, h)
            };
            let cap = 0.13 * d;
            let gerotor = 0.12 * d;
            let housing = Vec3::new(r, 0.22 * d, r);
            let mut l = Lathe::at(0.0, 0.0);
            l.bevel(r * 0.95, 0.0, 2.0 * MM).to(r * 0.95, cap).to(r * 0.97, cap).to(r * 0.97, cap + gerotor).to(0.0, cap + gerotor);
            part.add(body, &l.shape(segments(r)));
            part.hull(hull::cylinder(r, 0.0, cap + gerotor));
            for k in 0..7 {
                let a = TAU * k as f32 / 7.0;
                let at =
                    Affine3A::from_translation(Vec3::new(0.62 * r * a.cos(), 0.0, -0.62 * r * a.sin())) * along(Vec3::ZERO, Vec3::NEG_Y);
                let s = 0.11 * d;
                part.add(steel, &nut_lathe(6, s, -0.5 * MM, 0.5 * s, 0.0).shape(48).transformed(at));
            }
            let hy = cap + gerotor + housing.y;
            let t = PIPES[3].thread(PipeThread::G, false, 0.0, -1.0);
            let mut holes_h = Holes::default();
            for x in [-0.42 * r, 0.42 * r] {
                holes_h.push(port(Vec3::Z, Vec3::new(x, 0.0, housing.z), &t, 14.0 * MM));
            }
            holes_h.add_block(&mut part, body, housing, 0.3 * r, up(hy));
            let f0 = hy + housing.y;
            part.add(body, &mesh::plate(&outline, &holes, f0, f0 + flange_t, 1.0 * MM));
            let b = outline.iter().fold(Vec2::ZERO, |m, p| m.max(p.abs()));
            part.hull(hull::cuboid(Vec3::new(-b.x, f0, -b.y), Vec3::new(b.x, f0 + flange_t, b.y)));
            part.name = format!(
                "Orbital motor, {} flange, Ø{} mm body, ports G1/2",
                if square { "square 4-hole" } else { "oval 2-hole" },
                (2.0 * r / MM).round()
            );
            (0.125 * d, f0 + flange_t)
        } else {
            let w = self.size * MM;
            let d = 0.78 * w;
            let len = self.length * w;
            let sections = [(0.0, 0.22 * len), (0.22 * len, 0.78 * len), (0.78 * len, len)];
            let (pipe_in, pipe_out) = self.gear_pipes();
            let flanged = self.flanged && w > 70.0 * MM;
            for (k, &(y0, y1)) in sections.iter().enumerate() {
                let half = Vec3::new(0.5 * w, 0.5 * (y1 - y0), 0.5 * d);
                let radius = 0.3 * half.y.min(half.z);
                let mut holes = Holes::default();
                if k == 1 {
                    for (n, p) in [(Vec3::Z, pipe_in), (Vec3::NEG_Z, pipe_out)] {
                        let t = p.thread(PipeThread::G, false, 0.0, -1.0);
                        if flanged {
                            let r = 0.5 * p.g * MM * 0.75;
                            holes.push(super::block::plain(n, n * half.z, r, 20.0 * MM));
                            let m = Thread::metric(8.0, 1.25);
                            for (sx, sy) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
                                let c = n * half.z + Vec3::new(sx * (r + 6.0 * MM), sy * (0.6 * r + 5.0 * MM), 0.0);
                                holes.push(port(n, c, &m, 12.0 * MM));
                            }
                        } else {
                            holes.push(port(n, n * half.z, &t, p.length * MM));
                        }
                    }
                }
                if k == 0 {
                    let m = Metric::of(if w > 70.0 * MM { 10.0 } else { 8.0 });
                    for (sx, sz) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
                        let c = Vec3::new(
                            sx * (half.x - radius - 0.5 * m.socket_head * MM - 1.5 * MM),
                            -half.y,
                            sz * (half.z - radius - 0.5 * m.socket_head * MM - 1.5 * MM),
                        );
                        let o = holes.push(counterbore(Vec3::NEG_Y, c, 0.5 * m.socket_head * MM + 0.3 * MM, 1.5 * MM));
                        let head = CapScrew::black(m, 2.0 * m.d).head(Detail::Hidden, rng);
                        let at = up(0.5 * (y0 + y1)) * o.frame() * up(m.socket_height * MM - 1.5 * MM);
                        part.add(steel, &head.transformed(at * up(-m.socket_height * MM)));
                        part.hull(hull::transformed(&hull::cylinder(0.5 * m.socket_head * MM, -m.socket_height * MM, 0.0), at));
                    }
                }
                holes.add_block(&mut part, body, half, radius, up(0.5 * (y0 + y1)));
            }
            let ft = 0.1 * w + 3.0 * MM;
            let outline = oval(0.48 * w, 0.85 * w, 0.17 * w);
            let holes: Vec<Vec<Vec2>> = [-0.85 * w, 0.85 * w].iter().map(|&x| circle_at(Vec2::new(x, 0.0), 0.07 * w, 24)).collect();
            part.add(body, &mesh::plate(&outline, &holes, len, len + ft, 1.0 * MM));
            part.hull(hull::cuboid(Vec3::new(-1.02 * w, len, -0.48 * w), Vec3::new(1.02 * w, len + ft, 0.48 * w)));
            let pilot = 0.3 * w;
            let mut p = Lathe::at(0.0, len + ft - 1.0 * MM);
            p.to(pilot, len + ft - 1.0 * MM).bevel(pilot, len + ft + 5.0 * MM, 1.0 * MM).to(0.0, len + ft + 5.0 * MM);
            part.add(body, &p.shape(segments(pilot)));
            part.hull(hull::cylinder(pilot, len + ft, len + ft + 5.0 * MM));
            let name = if flanged {
                "flange ports".to_string()
            } else {
                format!("ports {} / {}", pipe_in.designation(PipeThread::G), pipe_out.designation(PipeThread::G))
            };
            part.name = format!(
                "{}, {} mm body, {name}, {}",
                if kind == "gear motor" { "Gear motor" } else { "Gear pump" },
                (w / MM).round(),
                if bare { "bare aluminium" } else { "painted" }
            );
            (0.09 * w + 3.0 * MM, len + ft + 5.0 * MM)
        };
        let seal = shaft_r + 2.5 * MM;
        part.add(rubber, &crate::mesh::tube(shaft_r + 0.02 * MM, seal, front - 3.0 * MM, front + 0.5 * MM, 0.3 * MM, segments(seal)));
        let reach = 4.2 * shaft_r + 10.0 * MM;
        let shaft = part.joint("shaft", Joint::revolute("shaft", 0, 0, Vec3::Y, Vec3::ZERO, -PI..PI).held());
        let (shaft_m, steel) = (slot_on(&mut part, shaft, shaft_m), slot_on(&mut part, shaft, steel));
        let mut s = Lathe::at(0.0, front - 5.0 * MM);
        if keyed || part.name.starts_with("Orbital") {
            s.to(shaft_r, front - 5.0 * MM).bevel(shaft_r, front + reach, 0.08 * shaft_r).to(0.0, front + reach);
            let key = Vec3::new(0.25 * shaft_r, 0.32 * reach, 0.25 * shaft_r);
            let at = Affine3A::from_translation(Vec3::new(0.0, front + reach - key.y - 3.0 * MM, 0.97 * shaft_r));
            part.add(shaft_m, &rounded_block(key, 0.3 * key.z, 2, &[]).transformed(at));
        } else {
            let taper = 0.6 * reach;
            let tip = shaft_r - taper / 16.0;
            let thread = Thread::metric((tip * 1.2 / MM).round().max(8.0), 1.5);
            let end = front + taper + 1.2 * thread.d;
            s.to(shaft_r, front - 5.0 * MM)
                .to(shaft_r, front)
                .to(tip, front + taper)
                .to(thread.minor(front + taper) - 0.3 * MM, front + taper)
                .male(&thread, front + taper, end)
                .to(0.0, end);
            let size = crate::metric::SIZES.iter().find(|m| m.d >= thread.d / MM).map_or(1.6 * thread.d, |m| m.hex * MM);
            part.add(
                steel,
                &nut_lathe(6, size, front + taper + 1.0 * MM, front + taper + 1.0 * MM + 0.8 * thread.d, 0.5 * thread.d).shape(48),
            );
        }
        let shape = s.shape(segments(shaft_r));
        for h in bands(&shape, &[front, shape.bounds().max.y]) {
            part.hull_on(shaft, h);
        }
        part.add(shaft_m, &shape);
        part
    }
}

fn oval(r: f32, ear: f32, ear_r: f32) -> Vec<Vec2> {
    let points: Vec<Vec2> =
        circle(r, 64).into_iter().chain([-ear, ear].iter().flat_map(|&x| circle_at(Vec2::new(x, 0.0), ear_r, 24))).collect();
    mesh::convex_hull(&points)
}

pub fn silencer(rng: &mut Rng) -> Part {
    Silencer::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct Silencer {
    pub size: usize,
    pub style: &'static str,
    pub brass: Finish,
    pub body: Material,
    pub cone: bool,
    pub length: f32,
}

impl Silencer {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = rng.weighted_index(&[1.5, 3.0, 3.0, 2.0, 1.5]);
        let style = *rng.choose(&["bronze", "bronze", "bronze", "plastic", "PE"]);
        let brass = brass_finish(rng);
        let body = match style {
            "bronze" => finish::bronze(rng, true),
            "PE" => Material::plastic(Vec3::new(0.86, 0.86, 0.84), rng.range(&(0.75..0.9))),
            _ => molding(rng, &[Vec3::splat(0.02), Vec3::new(0.02, 0.1, 0.45), Vec3::new(0.8, 0.8, 0.78)]),
        };
        let length = rng.range(&(0.0..1.5));
        Self { size, style, brass, body, cone: style == "bronze" && rng.chance(0.5), length }
    }

    pub fn thread(&self) -> (String, Thread, f32) {
        if self.size == 0 {
            ("M5".to_string(), Thread::metric(5.0, 0.8), 7.0 * MM)
        } else {
            let p = &PIPES[self.size.min(4) - 1];
            (p.designation(PipeThread::G), p.thread(PipeThread::G, true, 0.0, -1.0), (p.hex - 2.0) * MM)
        }
    }

    pub fn port(&self) -> Port {
        let (name, t, _) = self.thread();
        Port::male(Vec3::ZERO, Vec3::NEG_Y, name, &t)
    }

    pub fn build(&self, _rng: &mut Rng) -> Part {
        let (name, thread, hex) = self.thread();
        let style = self.style;
        let mut part = Part::new(
            "silencer",
            format!(
                "Silencer {name}, {}",
                if style == "bronze" {
                    "sintered bronze"
                } else if style == "PE" {
                    "sintered PE"
                } else {
                    "plastic"
                }
            ),
        );
        let metal = part.material(self.brass.material.clone());
        let body = part.material(self.body.clone());
        let d = thread.d;
        let length = (0.8 * d).max(4.0 * MM);
        let mut l = Lathe::at(0.0, -length);
        l.male(&Thread { gauge_y: -0.5 * length, ..thread }, 0.0, -length);
        let hh = 0.4 * hex + 1.0 * MM;
        l.hex(hex, 0.0, hh).to(0.0, hh);
        part.add(if style == "plastic" { body } else { metal }, &l.shape(segments(0.6 * hex)));
        part.hulls(bands(&l.shape(24), &[-length, 0.0, hh]));
        let r = 0.55 * hex.max(d);
        let h = (2.0 + self.length) * d + 4.0 * MM;
        let mut b = Lathe::at(0.0, hh - 0.5 * MM);
        b.to(r, hh - 0.5 * MM);
        if style == "bronze" && self.cone {
            b.round(r, hh + 0.3 * h, 0.2 * r).round(0.25 * r, hh + h, 0.3 * r).to(0.0, hh + h);
        } else {
            b.to(r, hh).to(r, hh + 0.85 * h).round(r, hh + h, 0.35 * r).to(0.0, hh + h);
        }
        if style == "plastic" {
            b.ribs(Ribs { ridges: 12, depth: 0.12 * r, y0: hh, y1: hh + 0.85 * h, from: 0.9 * r });
        }
        let shape = b.shape(96);
        part.hulls(bands(&shape, &[hh, hh + h]));
        part.add(body, &shape);
        part.symmetry(Symmetry::cyclic(Vec3::Y, 6));
        part
    }
}

pub fn flow_control_valve(rng: &mut Rng) -> Part {
    let s = FlowControlValve::sample(rng);
    let mut part = s.build(rng);
    super::couplings::tubes(&mut part, &s.tube_exits(), rng);
    part
}

#[derive(Clone, Debug)]
pub struct FlowControlValve {
    pub tube: f32,
    pub inline: bool,
    pub metal: Finish,
    pub plastic: bool,
    pub body: Material,
    pub collet: Material,
    pub knob: Material,
    pub radius: f32,
    pub needle: bool,
    pub stud: Option<FittingStud>,
}

impl FlowControlValve {
    pub fn sample(rng: &mut Rng) -> Self {
        let tube = [4.0, 6.0, 8.0, 10.0, 12.0][rng.weighted_index(&[1.5, 3.0, 3.0, 1.5, 1.0])];
        let inline = rng.chance(0.3);
        let metal = brass_finish(rng);
        let plastic = rng.chance(0.6);
        let body = if plastic {
            molding(rng, &[Vec3::splat(0.02), Vec3::new(0.6, 0.62, 0.62), Vec3::new(0.18, 0.22, 0.28)])
        } else {
            metal.material.clone()
        };
        let collet_color = super::collet_color(rng);
        let collet = finish::molded(rng, collet_color);
        let knob = molding(rng, &[Vec3::splat(0.02), Vec3::new(0.02, 0.1, 0.45), Vec3::new(0.7, 0.3, 0.02)]);
        let (radius, needle) = (rng.range(&(1.0..1.12)), rng.chance(0.5));
        let stud = (!inline).then(|| push_in_stud(rng, tube));
        Self { tube, inline, metal, plastic, body, collet, knob, radius, needle, stud }
    }

    pub fn new(tube: f32, inline: bool, rng: &mut Rng) -> Self {
        let tube = *[4.0, 6.0, 8.0, 10.0, 12.0].iter().min_by(|a, b| (*a - tube).abs().total_cmp(&(*b - tube).abs())).expect("a size");
        let stud = (!inline).then(|| push_in_stud(rng, tube));
        Self { tube, inline, stud, ..Self::sample(rng) }
    }

    pub fn ports(&self) -> Vec<Port> {
        let p = PushIn::new(self.tube);
        let r = p.head * self.radius;
        let reach = p.length() + p.protrude;
        if self.inline {
            let x = 1.15 * r + reach;
            return [Vec3::X, Vec3::NEG_X].iter().map(|&d| Port::tube(d * x, d, p.d)).collect();
        }
        let hex = self.stud.as_ref().map_or(0.0, |s| s.hex).max(2.0 * p.head * 0.9);
        let hh = (0.3 * hex).max(3.0 * MM);
        let mut ports = vec![Port::tube(Vec3::new(r + reach, hh + 0.96 * r, 0.0), Vec3::X, p.d)];
        if let Some(s) = &self.stud {
            ports.push(Port::male(Vec3::ZERO, Vec3::NEG_Y, s.name.clone(), &s.thread));
        }
        ports
    }

    pub fn tube_exits(&self) -> Vec<CableExit> {
        tube_exits(&self.ports())
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (d_mm, inline, plastic) = (self.tube, self.inline, self.plastic);
        let p = PushIn::new(d_mm);
        let metal_name = self.metal.name;
        let mut part = Part::new("flow_control_valve", String::new());
        let slots = PushSlots { body: part.material(self.body.clone()), collet: part.material(self.collet.clone()) };
        let metal_slot = part.material(self.metal.material.clone());
        let knob = part.material(self.knob.clone());
        let r = p.head * self.radius;
        let adjust = |part: &mut Part, y: f32, link: usize| {
            let (metal_slot, knob) =
                if link > 0 { (slot_on(part, link, metal_slot), slot_on(part, link, knob)) } else { (metal_slot, knob) };
            if self.needle {
                let s = (2.0 * r * 0.8 / MM).round() * MM;
                part.add(metal_slot, &nut_lathe(6, s, y, y + 0.3 * s, 0.25 * s).shape(48));
                let mut n = Lathe::at(0.0, y);
                n.to(0.25 * s, y).to(0.25 * s, y + 0.3 * s + 0.6 * r).bevel(0.0, y + 0.3 * s + 0.6 * r, 0.3 * MM);
                part.add(metal_slot, &n.shape(32));
                part.hull_on(link, hull::hex_prism(s, y, y + 0.3 * s + 0.6 * r, 0.0));
            } else {
                let (kr, kh) = (0.9 * r, 1.0 * r);
                let mut k = Lathe::at(0.0, y);
                k.to(kr, y).round(kr, y + kh, 0.2 * kr).to(0.0, y + kh).ribs(Ribs {
                    ridges: 18,
                    depth: 0.08 * kr,
                    y0: y,
                    y1: y + 0.8 * kh,
                    from: 0.9 * kr,
                });
                part.add(knob, &k.shape(72));
                part.hull_on(link, hull::cylinder(kr, y, y + kh));
            }
        };
        if inline {
            let half = Vec3::new(1.15 * r, r, r);
            part.add(slots.body, &rounded_block(half, 0.5 * r, 3, &[]));
            part.hull(block_hull(half, 0.5 * r, Affine3A::IDENTITY));
            for dir in [Vec3::X, Vec3::NEG_X] {
                p.add(&mut part, &slots, 0.0, half.x + p.length(), along(Vec3::ZERO, dir));
            }
            adjust(&mut part, half.y - 0.5 * MM, 0);
            part.name = format!("Inline flow control valve {d_mm} mm, {}", if plastic { "PBT" } else { metal_name });
        } else {
            let st = self.stud.clone().unwrap_or_else(|| push_in_stud(rng, d_mm));
            let hex = st.hex.max(2.0 * p.head * 0.9);
            let hh = (0.3 * hex).max(3.0 * MM);
            let mut l = Lathe::at(0.0, 0.0);
            l.hex(hex, 0.0, hh).to(0.0, hh);
            part.add(metal_slot, &l.shape(segments(0.6 * hex)));
            part.hulls(bands(&l.shape(24), &[0.0, hh]));
            st.add(&mut part, metal_slot, hex, along(Vec3::ZERO, Vec3::NEG_Y), rng);
            let h = 2.4 * r;
            let link = part.joint("swivel", Joint::revolute("swivel", 0, 0, Vec3::Y, Vec3::ZERO, -PI..PI).held());
            let slots = PushSlots { body: slot_on(&mut part, link, slots.body), collet: slot_on(&mut part, link, slots.collet) };
            let mut b = Lathe::at(0.0, hh - 0.5 * MM);
            b.to(r, hh - 0.5 * MM).bevel(r, hh + h, 0.15 * r).to(0.0, hh + h);
            part.add(slots.body, &b.shape(segments(r)));
            part.hull_on(link, hull::cylinder(r, hh, hh + h));
            p.add(&mut part, &slots, 0.0, r + p.length(), along(Vec3::new(0.0, hh + 0.4 * h, 0.0), Vec3::X));
            adjust(&mut part, hh + h - 0.5 * MM, link);
            part.name = format!("Flow control valve, banjo {d_mm} mm × {}, {}", st.name, if plastic { "PBT" } else { metal_name });
        }
        part
    }
}

pub fn pressure_switch(rng: &mut Rng) -> Part {
    let s = PressureSwitch::sample(rng);
    let mut part = s.build(rng);
    if let Some(exit) = s.cable_exit() {
        let cable = Cable { diameter: exit.diameter, ..Cable::multicore(3, 0.5, rng) };
        part.outlet(Outlet::new(exit, cable).length(0.3..1.2).carried(0.4).cores(crate::cabling::sensor_cores(3)));
    }
    part
}

#[derive(Clone, Debug)]
pub struct PressureSwitch {
    pub style: &'static str,
    pub npt: bool,
    pub pipe: &'static Pipe,
    pub body: Material,
    pub height: f32,
}

impl PressureSwitch {
    pub fn sample(rng: &mut Rng) -> Self {
        let style = *rng.choose(&["M12", "M12", "DIN", "display"]);
        let npt = rng.chance(0.25);
        let pipe = &PIPES[if rng.chance(0.8) { 1 } else { 0 }];
        let body = if rng.chance(0.5) { finish::stainless(rng, Grain::U) } else { finish::zinc_plated(rng) };
        Self { style, npt, pipe, body, height: rng.range(&(25.0..45.0)) * MM }
    }

    pub fn port(&self) -> Port {
        let kind = if self.npt { PipeThread::Npt } else { PipeThread::G };
        Port::male(Vec3::ZERO, Vec3::NEG_Y, self.pipe.designation(kind), &self.pipe.thread(kind, true, 0.0, -1.0))
    }

    pub fn top(&self) -> f32 {
        9.0 * MM + self.height
    }

    pub fn cable_exit(&self) -> Option<CableExit> {
        (self.style == "DIN").then(|| din_plug_exit(up(self.top())))
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (style, npt, pipe) = (self.style, self.npt, self.pipe);
        let kind = if npt { PipeThread::Npt } else { PipeThread::G };
        let mut part = Part::new(
            "pressure_switch",
            format!(
                "Pressure switch {}, {}",
                pipe.designation(kind),
                if style == "display" {
                    "electronic, display"
                } else if style == "DIN" {
                    "DIN plug"
                } else {
                    "M12 connector"
                }
            ),
        );
        let body = part.material(self.body.clone());
        let plastic = part.material(molding(rng, &[Vec3::splat(0.03), Vec3::new(0.3, 0.32, 0.33), Vec3::new(0.62, 0.64, 0.62)]));
        let black = part.material(black_molding(rng));
        let t = pipe.thread(kind, true, -0.5 * pipe.length * MM, -1.0);
        let len = pipe.length * MM;
        let hex = 27.0 * MM;
        let hh = 9.0 * MM;
        let r = 0.5 * hex;
        let h = self.height;
        let mut l = Lathe::at(0.0, -len);
        l.male(&t, 0.0, -len).hex(hex, 0.0, hh).to(0.85 * r, hh).round(0.85 * r, hh + h, 1.0 * MM).to(0.0, hh + h);
        let shape = l.shape(segments(r));
        part.hulls(bands(&shape, &[-len, 0.0, hh, hh + h]));
        part.add(body, &shape);
        let top = hh + h;
        match style {
            "DIN" => din_plug(&mut part, plastic, body, up(top)),
            "display" => {
                let half = Vec3::new(0.95 * r + 3.0 * MM, 0.75 * r + 2.0 * MM, 0.8 * r + 2.0 * MM);
                let at = up(top + half.y - 1.0 * MM);
                let head = part.joint("head", Joint::revolute("head", 0, 0, Vec3::Y, Vec3::ZERO, -2.88..2.88).held());
                let (plastic, black, body) =
                    (slot_on(&mut part, head, plastic), slot_on(&mut part, head, black), slot_on(&mut part, head, body));
                part.add(plastic, &rounded_block(half, 0.25 * half.y, 3, &[]).transformed(at));
                part.hull_on(head, block_hull(half, 0.25 * half.y, at));
                let window = part.material_on(head, Material::plastic(Vec3::new(0.02, 0.03, 0.02), 0.05).clearcoat(1.0, 0.02));
                let w = crate::mesh::rounded_rect(Vec2::new(1.3 * half.x, 0.8 * half.y), 1.0 * MM);
                part.add(
                    window,
                    &crate::mesh::prism(&w, &[], half.z - 0.2 * MM, half.z + 0.3 * MM, 0.15 * MM).transformed(at * up(0.15 * half.y)),
                );
                for x in [-0.35 * half.x, 0.35 * half.x] {
                    let b = along(Vec3::new(x, -0.55 * half.y, half.z - 0.5 * MM), Vec3::Z);
                    let mut k = Lathe::at(0.0, 0.0);
                    k.to(2.2 * MM, 0.0).round(2.2 * MM, 1.4 * MM, 0.6 * MM).to(0.0, 1.4 * MM);
                    part.add(black, &k.shape(32).transformed(at * b));
                }
                m12(&mut part, body, black, at * along(Vec3::new(0.0, 0.0, -half.z), Vec3::NEG_Z));
            }
            _ => m12(&mut part, body, black, up(top)),
        }
        part
    }
}

fn m12(part: &mut Part, metal: usize, insert: usize, t: Affine3A) {
    let thread = Thread::metric(12.0, 1.0);
    let mut l = Lathe::at(0.0, -MM);
    l.to(7.5 * MM, -MM)
        .bevel(7.5 * MM, 4.0 * MM, 0.4 * MM)
        .to(thread.minor(4.0 * MM) - 0.2 * MM, 4.0 * MM)
        .male(&thread, 4.0 * MM, 13.0 * MM)
        .to(4.6 * MM, 13.0 * MM)
        .to(4.6 * MM, 8.0 * MM)
        .to(0.0, 8.0 * MM)
        .ribs(Ribs { ridges: 24, depth: 0.25 * MM, y0: -MM, y1: 4.0 * MM, from: 7.0 * MM });
    let shape = l.shape(96);
    for h in bands_at(&shape, &[0.0, 4.0 * MM, 13.0 * MM], t) {
        part.hull_on(part.pieces[metal].link, h);
    }
    part.add(metal, &shape.transformed(t));
    let mut ins = Lathe::at(0.0, 7.0 * MM);
    ins.to(4.62 * MM, 7.0 * MM).to(4.62 * MM, 11.0 * MM).to(0.0, 11.0 * MM);
    part.add(insert, &ins.shape(48).transformed(t));
    for k in 0..4 {
        let a = TAU * (k as f32 + 0.5) / 4.0;
        let at = t * Affine3A::from_translation(Vec3::new(2.5 * MM * a.cos(), 11.0 * MM, -2.5 * MM * a.sin()));
        let mut p = Lathe::at(0.0, -0.5 * MM);
        p.to(0.5 * MM, -0.5 * MM).bevel(0.5 * MM, 1.2 * MM, 0.15 * MM).to(0.0, 1.2 * MM);
        part.add(metal, &p.shape(16).transformed(at));
    }
}
