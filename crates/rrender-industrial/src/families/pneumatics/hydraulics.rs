use std::f32::consts::{FRAC_PI_2, PI};

use glam::{Affine3A, Vec3};
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::{FramedPort, Holes, PIPES, Pipe, PipeThread, PortKind, at};
use crate::families::fluid::block::{BlockOpening, bar_block, block_hull, opening, plain, rounded_block};
use crate::families::fluid::lathe::{Lathe, Ribs, Thread, bands, segments, up};
use crate::families::fluid::{CETOP, Cetop, PortThread};
use crate::families::housings::ManifoldBlock;
use crate::finish::{self, Grain};
use crate::mesh::{along, torus};
use crate::metric::{Fit, MM, Metric};
use crate::{Joint, Part, hull};

#[derive(Clone, Copy, Debug)]
pub struct Cavity {
    pub name: &'static str,
    pub thread: (f32, f32),
    pub depth: f32,
    pub hex: f32,
}

pub const CAVITIES: [Cavity; 5] = [
    Cavity { name: "08-2 (3/4-16 UNF)", thread: (19.05, 1.5875), depth: 39.0, hex: 22.2 },
    Cavity { name: "10-2 (7/8-14 UNF)", thread: (22.23, 1.814), depth: 42.0, hex: 25.4 },
    Cavity { name: "12-2 (1-1/16-12 UN)", thread: (26.99, 2.117), depth: 52.0, hex: 31.75 },
    Cavity { name: "16-2 (1-5/16-12 UN)", thread: (33.34, 2.117), depth: 64.0, hex: 38.1 },
    Cavity { name: "ISO 7789-20 (M20×1.5)", thread: (20.0, 1.5), depth: 40.0, hex: 24.0 },
];

impl Cavity {
    pub fn thread(&self) -> Thread {
        Thread::metric(self.thread.0, self.thread.1)
    }

    fn thread_length(&self) -> f32 {
        (0.75 * self.thread.0 + 2.0) * MM
    }

    fn steps(&self) -> [(f32, f32, f32); 2] {
        let r = 0.5 * self.thread.0 * MM;
        let t = self.thread_length();
        let d = self.depth * MM;
        [(0.82 * r, t, 0.6 * d), (0.62 * r, 0.6 * d, d)]
    }
}

#[derive(Clone, Debug)]
pub struct HydraulicManifold {
    pub pattern: Option<&'static Cetop>,
    pub stations: u32,
    pub cavities: Vec<&'static Cavity>,
    pub port: &'static Pipe,
    pub steel: bool,
}

impl HydraulicManifold {
    pub fn sample(rng: &mut Rng) -> Self {
        if rng.chance(0.3) {
            let n = 2 + rng.below(4);
            let cav = &CAVITIES[rng.below(CAVITIES.len())];
            return Self::cartridge_block(vec![cav; n], rng);
        }
        let pattern = &CETOP[if rng.chance(0.7) { 0 } else { 1 }];
        Self::with_stations(pattern, 1 + rng.below(4) as u32, rng)
    }

    pub fn with_stations(pattern: &'static Cetop, stations: u32, rng: &mut Rng) -> Self {
        let cav = if pattern.bolt < 6.0 { &CAVITIES[1] } else { &CAVITIES[2] };
        let cavities = vec![cav; rng.below(stations as usize + 1)];
        let port = &PIPES[if pattern.bolt < 6.0 { 2 } else { 3 }];
        Self { pattern: Some(pattern), stations: stations.clamp(1, 6), cavities, port, steel: rng.chance(0.6) }
    }

    pub fn cartridge_block(cavities: Vec<&'static Cavity>, rng: &mut Rng) -> Self {
        let port = &PIPES[if cavities[0].hex < 30.0 { 2 } else { 3 }];
        Self { pattern: None, stations: 0, cavities, port, steel: rng.chance(0.4) }
    }

    pub fn size(&self) -> Vec3 {
        match self.pattern {
            Some(p) => {
                let x = p.footprint.0 * 0.5 + 2.0 * p.bolt + 34.0;
                let h = if self.cavities.is_empty() { 1.3 * p.footprint.1 } else { 1.0 * p.footprint.1 + 14.0 };
                Vec3::new(x.max(p.footprint.1 + 20.0), h.max(40.0), self.stations as f32 * p.pitch + 30.0) * MM
            }
            None => {
                let hex = self.cavities.iter().map(|c| c.hex).fold(0.0, f32::max);
                let depth = self.cavities.iter().map(|c| c.depth).fold(0.0, f32::max);
                let pitch = hex * 1.6 + 6.0;
                Vec3::new(hex * 2.2 + 14.0, depth + 18.0, self.cavities.len() as f32 * pitch + 16.0) * MM
            }
        }
    }

    fn pitch(&self) -> f32 {
        match self.pattern {
            Some(p) => p.pitch * MM,
            None => {
                let hex = self.cavities.iter().map(|c| c.hex).fold(0.0, f32::max);
                (hex * 1.6 + 6.0) * MM
            }
        }
    }

    fn row_z(&self, k: usize, n: usize) -> f32 {
        (k as f32 - 0.5 * (n as f32 - 1.0)) * self.pitch()
    }

    pub fn station_faces(&self) -> Vec<Affine3A> {
        let s = self.size();
        (0..self.stations as usize).map(|k| up(s.y) * at(Vec3::new(0.0, 0.0, self.row_z(k, self.stations as usize)))).collect()
    }

    pub fn cavities(&self) -> Vec<(Affine3A, &'static Cavity)> {
        let s = self.size();
        match self.pattern {
            Some(_) => {
                let n = self.stations as usize;
                self.cavities
                    .iter()
                    .take(n)
                    .enumerate()
                    .map(|(i, &c)| (along(Vec3::new(-0.5 * s.x, 0.55 * s.y, self.row_z(i, n)), Vec3::NEG_X), c))
                    .collect()
            }
            None => {
                let n = self.cavities.len();
                self.cavities.iter().enumerate().map(|(i, &c)| (along(Vec3::new(0.0, s.y, self.row_z(i, n)), Vec3::Y), c)).collect()
            }
        }
    }

    pub fn ports(&self) -> Vec<FramedPort> {
        let s = self.size();
        let t = PortKind::Thread(PortThread::G(self.port));
        let seat = PortThread::G(self.port).seat();
        let mut out = Vec::new();
        let n = self.stations.max(self.cavities.len() as u32) as usize;
        for i in 0..n {
            let z = self.row_z(i, n);
            if self.pattern.is_some() {
                out.push(FramedPort::new("A", along(Vec3::new(0.5 * s.x, 0.3 * s.y, z - 1.1 * seat), Vec3::X), t));
                out.push(FramedPort::new("B", along(Vec3::new(0.5 * s.x, 0.3 * s.y, z + 1.1 * seat), Vec3::X), t));
            } else {
                out.push(FramedPort::new("A", along(Vec3::new(0.5 * s.x, 0.35 * s.y, z), Vec3::X), t));
            }
        }
        let big = PortKind::Thread(PortThread::G(&PIPES[(self.port.index() + 1).min(5)]));
        out.push(FramedPort::new("P", along(Vec3::new(-0.2 * s.x, 0.35 * s.y, -0.5 * s.z), Vec3::NEG_Z), big));
        out.push(FramedPort::new("T", along(Vec3::new(0.2 * s.x, 0.35 * s.y, -0.5 * s.z), Vec3::NEG_Z), big));
        out.push(FramedPort::new("M", along(Vec3::new(0.0, 0.7 * s.y, 0.5 * s.z), Vec3::Z), PortKind::Thread(PortThread::g("1/4"))));
        out
    }

    pub fn plug_ports(&self) -> Vec<FramedPort> {
        let s = self.size();
        let t = PortKind::Thread(PortThread::g("1/4"));
        let mut out = vec![
            FramedPort::new("", along(Vec3::new(-0.25 * s.x, 0.3 * s.y, 0.5 * s.z), Vec3::Z), t),
            FramedPort::new("", along(Vec3::new(0.25 * s.x, 0.3 * s.y, 0.5 * s.z), Vec3::Z), t),
        ];
        if self.pattern.is_none() {
            out.push(FramedPort::new("", along(Vec3::new(-0.5 * s.x, 0.35 * s.y, 0.0), Vec3::NEG_X), t));
        }
        out
    }

    pub fn mount_holes(&self) -> Vec<(Vec3, f32, f32)> {
        let s = self.size();
        let d = if s.z > 0.2 { 10.0 } else { 8.0 };
        let m = Metric::of(d);
        let seat = s.y - m.counterbore().1;
        let (x, z) = (0.5 * s.x - 0.9 * m.counterbore().0, 0.5 * s.z - 0.9 * m.counterbore().0);
        [(-x, -z), (x, -z), (x, z), (-x, z)].iter().map(|&(x, z)| (Vec3::new(x, seat, z), d * MM, seat)).collect()
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        manifold(self, rng)
    }
}

fn manifold(m: &HydraulicManifold, rng: &mut Rng) -> Part {
    let what = match m.pattern {
        Some(p) if m.stations == 1 => format!("subplate {}", p.name),
        Some(p) => format!("manifold, {} stations {}", m.stations, p.name),
        None => format!("cartridge block, {} cavities {}", m.cavities.len(), m.cavities[0].name),
    };
    let (mat_name, mat) = if m.steel {
        if rng.chance(0.5) { ("phosphated steel", finish::phosphated(rng)) } else { ("zinc-nickel steel", finish::zinc_nickel(rng, false)) }
    } else {
        ("aluminium", finish::aluminium(rng, Grain::U))
    };
    let mut part = Part::new("hydraulic_manifold", format!("Hydraulic {what}, {}, {mat_name}", m.port.designation(PipeThread::G)));
    let body = part.material(mat);
    let s = m.size();
    let half = 0.5 * s;
    let c = Vec3::new(0.0, half.y, 0.0);
    let mut holes = Holes::default();
    for f in m.station_faces() {
        m.pattern.expect("stations have a pattern").drill(&mut holes, at(-c) * f, 0.4 * s.y);
    }
    for (f, cav) in m.cavities() {
        let (o, lining) = cavity_lining(cav);
        let center = Vec3::from(f.translation) - c;
        let n = f.transform_vector3(Vec3::Y);
        let o = opening(n, center, o);
        holes.push((o, lining.shape(o.segments).transformed(o.frame())));
    }
    for p in m.ports().iter().chain(m.plug_ports().iter()) {
        let (pc, n) = p.point();
        holes.tapped(n, pc - c, p.thread().expect("tapped"));
    }
    for (seat, d, _) in m.mount_holes() {
        let metric = Metric::of(d / MM);
        let (cb_d, cb_t) = metric.counterbore();
        let clear = 0.5 * metric.clearance_hole(Fit::Medium);
        let mut l = Lathe::at(0.5 * cb_d, 0.0);
        l.to(0.5 * cb_d, -cb_t).to(clear, -cb_t).to(clear, -s.y);
        let top = opening(Vec3::Y, Vec3::new(seat.x, half.y, seat.z), 0.5 * cb_d);
        holes.push((top, l.shape(top.segments).transformed(top.frame())));
        holes.openings.push(BlockOpening { radius: clear, ..opening(Vec3::NEG_Y, Vec3::new(seat.x, -half.y, seat.z), 0.5 * cb_d) });
    }
    let n = m.stations.max(m.cavities.len() as u32);
    let margin = 0.5 * (s.z - n as f32 * m.pitch());
    let splits: Vec<f32> = (1..n).map(|k| -half.z + margin + k as f32 * m.pitch()).collect();
    let turn = Affine3A::from_rotation_y(FRAC_PI_2);
    let turned: Vec<_> = holes
        .openings
        .iter()
        .map(|o| BlockOpening {
            normal: turn.inverse().transform_vector3(o.normal),
            center: turn.inverse().transform_point3(o.center),
            ..*o
        })
        .collect();
    part.add(
        body,
        &bar_block(Vec3::new(half.z, half.y, half.x), 1.0 * MM, 2, &splits.iter().map(|z| -z).collect::<Vec<_>>(), &turned)
            .transformed(at(c) * turn),
    );
    for l in &holes.linings {
        part.add(body, &l.clone().transformed(at(c)));
    }
    part.hull(block_hull(half, 1.0 * MM, at(c)));
    let plug = part.material(finish::ground_steel(rng, Grain::None));
    for (p, n) in [
        (Vec3::new(0.0, 0.18 * s.y, half.z), Vec3::Z),
        (Vec3::new(half.x, 0.75 * s.y, 0.3 * half.z), Vec3::X),
        (Vec3::new(-half.x, 0.2 * s.y, -0.4 * half.z), Vec3::NEG_X),
    ] {
        let mut l = Lathe::at(0.0, -MM);
        l.to(3.0 * MM, -MM).to(3.0 * MM, 0.05 * MM).to(0.0, 0.05 * MM);
        part.add(plug, &l.shape(24).transformed(along(p, n)));
    }
    part
}

fn cavity_lining(c: &Cavity) -> (f32, Lathe) {
    let t = c.thread();
    let mouth = Lathe::mouth(&t, 0.0) + 0.6 * MM;
    let tl = c.thread_length();
    let mut l = Lathe::at(mouth, 0.0);
    l.to(mouth, -MM).to(Lathe::mouth(&t, -MM), -MM);
    let shown = (5.0 * t.pitch).min(tl - 1.0 * MM);
    l.female(&t, -MM, -MM - shown, Lathe::mouth(&t, -MM));
    let drill = l.last().x;
    l.to(drill, -tl);
    for (r, from, to) in c.steps() {
        l.to(r, -from).to(r, -to);
    }
    l.to(0.0, -c.depth * MM - 0.4 * c.steps()[1].0);
    (mouth, l)
}

pub fn hydraulic_manifold(rng: &mut Rng) -> Part {
    if rng.chance(0.65) { HydraulicManifold::sample(rng).build(rng) } else { ManifoldBlock::sample(rng).build(rng) }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CartridgeFunction {
    Solenoid,
    Relief,
    Reducing,
    Check,
    Needle,
}

#[derive(Clone, Copy, Debug)]
pub struct CartridgeValve {
    pub cavity: &'static Cavity,
    pub kind: CartridgeFunction,
    pub din: bool,
    pub knob: bool,
}

impl CartridgeValve {
    pub fn sample(rng: &mut Rng) -> Self {
        let kind = *rng.choose(&[
            CartridgeFunction::Solenoid,
            CartridgeFunction::Solenoid,
            CartridgeFunction::Relief,
            CartridgeFunction::Relief,
            CartridgeFunction::Reducing,
            CartridgeFunction::Check,
            CartridgeFunction::Needle,
        ]);
        Self::new(&CAVITIES[rng.below(CAVITIES.len())], kind, rng)
    }

    pub fn new(cavity: &'static Cavity, kind: CartridgeFunction, rng: &mut Rng) -> Self {
        Self { cavity, kind, din: rng.chance(0.6), knob: rng.chance(0.35) }
    }

    fn hex(&self) -> (f32, f32) {
        let h = self.cavity.hex * MM;
        (h, 0.45 * h)
    }

    pub fn height(&self) -> f32 {
        let (hex, hh) = self.hex();
        hh + match self.kind {
            CartridgeFunction::Solenoid => 2.6 * hex,
            CartridgeFunction::Relief | CartridgeFunction::Reducing => {
                if self.knob {
                    1.9 * hex
                } else {
                    1.7 * hex
                }
            }
            CartridgeFunction::Check => 0.15 * hex,
            CartridgeFunction::Needle => 1.6 * hex,
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        cartridge(self, rng)
    }
}

fn cartridge(v: &CartridgeValve, rng: &mut Rng) -> Part {
    let kind = match v.kind {
        CartridgeFunction::Solenoid => "solenoid valve",
        CartridgeFunction::Relief => "relief valve",
        CartridgeFunction::Reducing => "pressure reducing valve",
        CartridgeFunction::Check => "check valve",
        CartridgeFunction::Needle => "needle valve",
    };
    let mut part = Part::new("cartridge_valve", format!("Cartridge {kind}, cavity {}", v.cavity.name));
    let steel = part.material(if rng.chance(0.6) { finish::zinc_nickel(rng, false) } else { finish::zinc_plated(rng) });
    let bare = part.material(finish::machined_steel(rng, Grain::U));
    let rubber = part.material(finish::black_rubber(rng));
    let c = v.cavity;
    let t = c.thread();
    let (hex, hh) = v.hex();
    let tl = c.thread_length();
    let [(r1, a1, b1), (r2, _, b2)] = c.steps();
    let mut l = Lathe::at(0.0, -b2 + 0.5 * MM);
    l.to(r2 - 0.3 * MM, -b2 + 0.5 * MM)
        .to(r2 - 0.3 * MM, -b1)
        .to(r1 - 0.3 * MM, -b1)
        .to(r1 - 0.3 * MM, -a1)
        .to(t.minor(0.0) - 0.2 * MM, -tl);
    l.male(&t, -tl, -1.5 * MM)
        .to(0.42 * hex, -1.5 * MM)
        .to(0.42 * hex, 0.0)
        .polygon(6, hex, 0.0, hh, (true, true))
        .to(0.3 * hex, hh)
        .to(0.0, hh);
    let body = l.shape(segments(0.6 * hex));
    part.hulls(bands(&body, &[-b2, -tl, 0.0]));
    part.add(bare, &body);
    part.hull(hull::hex_prism(hex, 0.0, hh, 0.0));
    for (r, y) in [(r1 - 0.3 * MM, -0.5 * (a1 + b1)), (r2 - 0.3 * MM, -0.5 * (b1 + b2))] {
        part.add(rubber, &torus(r, 0.9 * MM, segments(r), 12).transformed(up(y)));
    }
    let top = hh;
    match v.kind {
        CartridgeFunction::Solenoid => {
            let tube_r = 0.3 * hex;
            let coil_l = 1.6 * hex;
            let tube_top = top + coil_l + 0.5 * hex;
            let mut tb = Lathe::at(0.0, top - 0.5 * MM);
            tb.to(tube_r, top - 0.5 * MM)
                .to(tube_r, tube_top - 0.3 * hex)
                .to(0.6 * tube_r, tube_top - 0.3 * hex)
                .to(0.6 * tube_r, tube_top)
                .bevel(0.0, tube_top, 0.5 * MM);
            part.add(steel, &tb.shape(segments(tube_r)));
            part.hull(hull::cylinder(tube_r, top, tube_top));
            let link = part.joint("coil", Joint::revolute("coil", 0, 0, Vec3::Y, Vec3::ZERO, -PI..PI).held());
            let coil = part.material_on(link, finish::molded(rng, Vec3::splat(0.03)));
            let cr = 0.95 * hex;
            let mut cl = Lathe::at(tube_r + 0.2 * MM, top + 1.0 * MM);
            cl.to(cr, top + 1.0 * MM)
                .round(cr, top + coil_l, 2.0 * MM)
                .to(tube_r + 0.2 * MM, top + coil_l)
                .to(tube_r + 0.2 * MM, top + 1.0 * MM);
            part.add(coil, &cl.shape(segments(cr)).transformed(Affine3A::IDENTITY));
            part.hull_on(link, hull::cylinder(cr, top + 1.0 * MM, top + coil_l));
            let nut = part.material_on(link, finish::zinc_plated(rng));
            let mut n = Lathe::at(0.6 * tube_r, top + coil_l);
            n.polygon(6, 1.5 * tube_r + 4.0 * MM, top + coil_l, top + coil_l + 0.3 * hex, (true, true))
                .to(0.6 * tube_r, top + coil_l + 0.3 * hex)
                .to(0.6 * tube_r, top + coil_l);
            part.add(nut, &n.shape(48));
            let side = along(Vec3::new(cr, top + 0.5 * coil_l, 0.0), Vec3::X);
            if v.din {
                let half = Vec3::new(0.45 * coil_l, 13.5 * MM, 0.42 * coil_l).min(Vec3::new(14.0, 14.0, 14.0) * MM);
                let plug = part.material_on(link, finish::molded(rng, Vec3::splat(0.03)));
                let p_at = side * Affine3A::from_translation(Vec3::new(0.0, half.y, 0.0));
                part.add(plug, &rounded_block(half, 2.0 * MM, 3, &[]).transformed(p_at));
                part.hull_on(link, block_hull(half, 2.0 * MM, p_at));
            } else {
                let socket = part.material_on(link, finish::molded(rng, Vec3::new(0.25, 0.27, 0.28)));
                let mut d = Lathe::at(0.0, -MM);
                d.to(8.0 * MM, -MM)
                    .to(8.0 * MM, 4.0 * MM)
                    .to(7.0 * MM, 5.0 * MM)
                    .to(7.0 * MM, 16.0 * MM)
                    .to(5.0 * MM, 16.0 * MM)
                    .to(5.0 * MM, 10.0 * MM)
                    .to(0.0, 10.0 * MM);
                part.add(socket, &d.shape(32).transformed(side));
                part.hull_on(link, hull::transformed(&hull::cylinder(8.0 * MM, 0.0, 16.0 * MM), side));
            }
        }
        CartridgeFunction::Relief | CartridgeFunction::Reducing => {
            let br = 0.32 * hex;
            let bl = 1.0 * hex;
            let mut b = Lathe::at(0.0, top - 0.5 * MM);
            b.to(br, top - 0.5 * MM).to(br, top + bl).to(0.0, top + bl);
            part.add(steel, &b.shape(segments(br)));
            part.hull(hull::cylinder(br, top, top + bl));
            if v.knob {
                let knob = part.material(finish::molded(rng, Vec3::splat(0.03)));
                let kr = 0.6 * hex;
                let mut k = Lathe::at(0.0, top + bl - 2.0 * MM);
                k.to(kr, top + bl - 2.0 * MM).round(kr, top + bl + 0.9 * hex, 0.2 * kr).to(0.0, top + bl + 0.9 * hex).ribs(Ribs {
                    ridges: 12,
                    depth: 0.1 * kr,
                    y0: top + bl - 2.0 * MM,
                    y1: top + bl + 0.75 * hex,
                    from: 0.85 * kr,
                });
                part.add(knob, &k.shape(48));
                part.hull(hull::cylinder(kr, top + bl - 2.0 * MM, top + bl + 0.9 * hex));
            } else {
                let nut_af = 0.75 * hex;
                let mut n = Lathe::at(0.25 * hex, top + bl);
                n.polygon(6, nut_af, top + bl, top + bl + 0.3 * hex, (true, true))
                    .to(0.25 * hex, top + bl + 0.3 * hex)
                    .to(0.25 * hex, top + bl);
                part.add(steel, &n.shape(48));
                let screw = Thread::metric((0.4 * c.hex).round().max(8.0), 1.0);
                let s0 = top + bl;
                let mut sc = Lathe::at(0.0, s0);
                sc.to(screw.minor(0.0) - 0.1 * MM, s0).male(&screw, s0, s0 + 0.7 * hex).to(0.0, s0 + 0.7 * hex);
                part.add(bare, &sc.shape(32));
                part.hull(hull::hex_prism(nut_af, top + bl, top + bl + 0.3 * hex, 0.0));
                part.hull(hull::cylinder(0.5 * screw.d, s0, s0 + 0.7 * hex));
            }
            part.symmetry(Symmetry::cyclic(Vec3::Y, 6));
        }
        CartridgeFunction::Check => {
            let mut d = Lathe::at(0.0, top - 0.5 * MM);
            d.to(0.3 * hex, top - 0.5 * MM).round(0.3 * hex, top + 0.15 * hex, 1.0 * MM).to(0.0, top + 0.15 * hex);
            part.add(bare, &d.shape(32));
            part.hull(hull::cylinder(0.3 * hex, top, top + 0.15 * hex));
            part.symmetry(Symmetry::cyclic(Vec3::Y, 6));
        }
        CartridgeFunction::Needle => {
            let stem_r = 0.18 * hex;
            let mut st = Lathe::at(0.0, top - 0.5 * MM);
            st.to(stem_r, top - 0.5 * MM).to(stem_r, top + 0.8 * hex).to(0.0, top + 0.8 * hex);
            part.add(bare, &st.shape(32));
            let color = *rng.choose(&[Vec3::splat(0.03), Vec3::new(0.02, 0.1, 0.4), Vec3::new(0.6, 0.03, 0.02)]);
            let knob = part.material(finish::molded(rng, color));
            let kr = 0.55 * hex;
            let mut k = Lathe::at(0.0, top + 0.6 * hex);
            k.to(kr, top + 0.6 * hex).round(kr, top + 1.6 * hex, 0.15 * kr).to(0.0, top + 1.6 * hex).ribs(Ribs {
                ridges: 16,
                depth: 0.08 * kr,
                y0: top + 0.6 * hex,
                y1: top + 1.45 * hex,
                from: 0.85 * kr,
            });
            part.add(knob, &k.shape(64));
            part.hull(hull::cylinder(kr, top + 0.6 * hex, top + 1.6 * hex));
            part.hull(hull::cylinder(stem_r, top, top + 0.6 * hex));
        }
    }
    part
}

pub fn cartridge_valve(rng: &mut Rng) -> Part {
    CartridgeValve::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SandwichFunction {
    ThrottleCheck,
    PilotCheck,
    PressureReducing,
    Relief,
}

#[derive(Clone, Copy, Debug)]
pub struct SandwichValve {
    pub pattern: &'static Cetop,
    pub function: SandwichFunction,
    pub knob: bool,
}

impl SandwichValve {
    pub fn sample(rng: &mut Rng) -> Self {
        let pattern = &CETOP[if rng.chance(0.7) { 0 } else { 1 }];
        Self::new(pattern, rng)
    }

    pub fn new(pattern: &'static Cetop, rng: &mut Rng) -> Self {
        let function = *rng.choose(&[
            SandwichFunction::ThrottleCheck,
            SandwichFunction::ThrottleCheck,
            SandwichFunction::PilotCheck,
            SandwichFunction::PressureReducing,
            SandwichFunction::Relief,
        ]);
        Self { pattern, function, knob: rng.chance(0.3) }
    }

    pub fn height(&self) -> f32 {
        self.pattern.plate * MM
    }

    pub fn bolt_length(&self, valve_grip: f32, plates: u32) -> f32 {
        valve_grip + plates as f32 * self.height() + 1.6 * self.pattern.bolt * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        sandwich(self, rng)
    }
}

fn sandwich(v: &SandwichValve, rng: &mut Rng) -> Part {
    let p = v.pattern;
    let what = match v.function {
        SandwichFunction::ThrottleCheck => "dual throttle check valve",
        SandwichFunction::PilotCheck => "dual pilot operated check valve",
        SandwichFunction::PressureReducing => "pressure reducing valve",
        SandwichFunction::Relief => "pressure relief valve",
    };
    let mut part = Part::new("sandwich_valve", format!("Sandwich {what}, {}", p.name));
    let color = *rng.choose(&[Vec3::new(0.25, 0.28, 0.3), Vec3::new(0.02, 0.1, 0.32), Vec3::splat(0.03)]);
    let mat = if rng.chance(0.5) { finish::phosphated(rng) } else { finish::paint(rng, color) };
    let body = part.material(mat);
    let steel = part.material(finish::zinc_plated(rng));
    let rubber = part.material(finish::black_rubber(rng));
    let h = v.height();
    let half = Vec3::new(0.5 * p.footprint.0 * MM, 0.5 * h, 0.5 * p.footprint.1 * MM);
    let c = Vec3::new(0.0, half.y, 0.0);
    let mut holes = Holes::default();
    for (_, q) in p.port_points() {
        let r = p.port_r * MM;
        for (y, n) in [(half.y, Vec3::Y), (-half.y, Vec3::NEG_Y)] {
            holes.push(plain(n, Vec3::new(q.x, y, q.y), r, 0.45 * h));
        }
        part.add(rubber, &torus(r + 1.0 * MM, 0.85 * MM, segments(r + 1.0 * MM), 12).transformed(at(Vec3::new(q.x, 0.85 * MM, q.y))));
    }
    let bolt_r = 0.5 * p.bolt_size().clearance_hole(Fit::Medium);
    for b in p.bolt_holes() {
        holes.through(Vec3::Y, Vec3::new(b.x, half.y, b.y), bolt_r, h);
    }
    if v.function == SandwichFunction::PressureReducing {
        holes.tapped(Vec3::Z, Vec3::new(0.0, 0.0, half.z), PortThread::g("1/4"));
    }
    holes.add_block(&mut part, body, half, 1.0 * MM, at(c));
    let ends: &[f32] = match v.function {
        SandwichFunction::ThrottleCheck | SandwichFunction::PilotCheck => &[-1.0, 1.0],
        _ => &[1.0],
    };
    for &side in ends {
        let f = along(Vec3::new(side * half.x, 0.5 * h, 0.0), Vec3::X * side);
        let hex = 0.42 * h;
        let mut l = Lathe::at(0.0, -MM);
        l.to(0.48 * hex, -MM).hex(hex, 0.0, 0.3 * hex);
        match v.function {
            SandwichFunction::PilotCheck => {
                l.to(0.0, 0.3 * hex);
                part.add(steel, &l.shape(48).transformed(f));
                part.hull(hull::transformed(&hull::hex_prism(hex, 0.0, 0.3 * hex, 0.0), f));
            }
            _ => {
                let len = if v.function == SandwichFunction::ThrottleCheck { 0.5 * hex } else { 1.1 * hex };
                l.to(0.3 * hex, 0.3 * hex).to(0.3 * hex, 0.3 * hex + len).to(0.0, 0.3 * hex + len);
                part.add(steel, &l.shape(48).transformed(f));
                part.hull(hull::transformed(&hull::cylinder(0.5 * hex, 0.0, 0.3 * hex + len), f));
                let y0 = 0.3 * hex + len;
                if v.knob {
                    let knob = part.material(finish::molded(rng, Vec3::splat(0.03)));
                    let kr = 0.5 * hex;
                    let mut k = Lathe::at(0.0, y0 - 1.0 * MM);
                    k.to(kr, y0 - 1.0 * MM).round(kr, y0 + 0.6 * hex, 0.2 * kr).to(0.0, y0 + 0.6 * hex);
                    part.add(knob, &k.shape(48).transformed(f));
                    part.hull(hull::transformed(&hull::cylinder(kr, y0, y0 + 0.6 * hex), f));
                } else {
                    let nut = 0.55 * hex;
                    let mut n = Lathe::at(0.15 * hex, y0);
                    n.polygon(6, nut, y0, y0 + 0.25 * hex, (true, true)).to(0.15 * hex, y0 + 0.25 * hex).to(0.15 * hex, y0);
                    part.add(steel, &n.shape(48).transformed(f));
                    let mut sc = Lathe::at(0.0, y0);
                    sc.to(0.2 * hex, y0).to(0.2 * hex, y0 + 0.5 * hex).to(0.0, y0 + 0.5 * hex);
                    part.add(steel, &sc.shape(24).transformed(f));
                    part.hull(hull::transformed(&hull::cylinder(0.3 * nut, y0, y0 + 0.5 * hex), f));
                }
            }
        }
    }
    part
}

pub fn sandwich_valve(rng: &mut Rng) -> Part {
    SandwichValve::sample(rng).build(rng)
}
