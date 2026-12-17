use std::f32::consts::FRAC_PI_2;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::{FramedPort, Holes, PortKind, aluminium_body, at, housing_color, lens, quad};
use crate::families::electronics::{DSUB_SIZES, DSubSize};
use crate::families::fluid::PortThread;
use crate::families::fluid::block::{block_hull, counterbore, plain, rounded_block};
use crate::families::fluid::lathe::{Lathe, Thread};
use crate::finish;
use crate::mesh::{self, along};
use crate::metric::{Fit, MM, Metric};
use crate::{Part, hull};

#[derive(Clone, Copy, Debug)]
pub struct ValveSize {
    pub pitch: f32,
    pub valve: (f32, f32, f32),
    pub manifold: (f32, f32),
    pub screw: f32,
    pub tie: f32,
}

pub const VALVE_SIZES: [ValveSize; 4] = [
    ValveSize { pitch: 10.0, valve: (9.6, 30.0, 46.0), manifold: (22.0, 46.0), screw: 2.5, tie: 3.0 },
    ValveSize { pitch: 14.0, valve: (13.6, 36.0, 54.0), manifold: (26.0, 54.0), screw: 3.0, tie: 4.0 },
    ValveSize { pitch: 18.0, valve: (17.6, 42.0, 62.0), manifold: (30.0, 62.0), screw: 3.0, tie: 4.0 },
    ValveSize { pitch: 26.0, valve: (25.6, 52.0, 80.0), manifold: (38.0, 80.0), screw: 4.0, tie: 5.0 },
];

impl ValveSize {
    pub fn sample(rng: &mut Rng) -> &'static ValveSize {
        &VALVE_SIZES[[0, 0, 1, 1, 2, 2, 3][rng.below(7)]]
    }

    pub fn work_thread(&self) -> PortThread {
        match self.pitch as u32 {
            10 => PortThread::M5,
            14 | 18 => PortThread::g("1/8"),
            _ => PortThread::g("1/4"),
        }
    }

    pub fn supply_thread(&self) -> PortThread {
        match self.pitch as u32 {
            10 => PortThread::g("1/8"),
            14 | 18 => PortThread::g("1/4"),
            _ => PortThread::g("3/8"),
        }
    }

    pub fn screw_z(&self) -> f32 {
        0.24 * self.valve.2 * MM
    }

    pub fn manifold_size(&self) -> (f32, f32) {
        (self.manifold.0 * MM, self.manifold.1 * MM)
    }

    fn ties(&self) -> [(f32, f32); 2] {
        let (h, d) = self.manifold_size();
        [(0.5 * h, -0.36 * d), (0.5 * h, 0.36 * d)]
    }
}

#[derive(Clone, Copy, Debug)]
pub struct ValveManifold {
    pub size: &'static ValveSize,
    pub stations: u32,
    pub modular: bool,
    pub anodize: Option<Vec3>,
}

impl ValveManifold {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = ValveSize::sample(rng);
        if rng.chance(0.3) {
            return Self::modular(size, *rng.choose(&[1, 2, 2, 4]), rng);
        }
        Self::bar(size, 2 + rng.below(11) as u32, rng)
    }

    pub fn bar(size: &'static ValveSize, stations: u32, rng: &mut Rng) -> Self {
        Self { size, stations: stations.clamp(1, 16), modular: false, anodize: anodize(rng) }
    }

    pub fn modular(size: &'static ValveSize, stations: u32, rng: &mut Rng) -> Self {
        Self { size, stations: stations.clamp(1, 4), modular: true, anodize: anodize(rng) }
    }

    pub fn length(&self) -> f32 {
        self.stations as f32 * self.size.pitch * MM
    }

    pub fn station_x(&self, k: u32) -> f32 {
        (k as f32 + 0.5) * self.size.pitch * MM
    }

    pub fn top(&self) -> f32 {
        self.size.manifold_size().0
    }

    pub fn work_ports(&self, k: u32) -> [FramedPort; 2] {
        let (h, d) = self.size.manifold_size();
        let x = self.station_x(k);
        let t = PortKind::Thread(self.size.work_thread());
        [
            FramedPort::new("4", along(Vec3::new(x, 0.69 * h, 0.5 * d), Vec3::Z), t),
            FramedPort::new("2", along(Vec3::new(x, 0.3 * h, 0.5 * d), Vec3::Z), t),
        ]
    }

    pub fn valve_screws(&self, k: u32) -> Vec<(Vec3, f32, f32)> {
        let z = self.size.screw_z();
        let d = self.size.screw * MM;
        [-z, z].iter().map(|&z| (Vec3::new(self.station_x(k), self.top(), z), d, 2.2 * d)).collect()
    }

    pub fn end_screws(&self) -> Vec<(Vec3, f32)> {
        self.size.ties().iter().map(|&(y, z)| (Vec3::new(0.0, y, z), self.size.tie * MM)).collect()
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        manifold(self, rng)
    }
}

fn anodize(rng: &mut Rng) -> Option<Vec3> {
    rng.weighted(&[(None, 7.0), (Some(Vec3::splat(0.03)), 2.0), (Some(Vec3::new(0.03, 0.12, 0.42)), 1.0)])
}

fn manifold(m: &ValveManifold, rng: &mut Rng) -> Part {
    let s = m.size;
    let mut part = Part::new(
        "valve_manifold",
        format!(
            "Valve manifold {} mm pitch, {} station{}, {}, ports {}",
            s.pitch,
            m.stations,
            if m.stations == 1 { "" } else { "s" },
            if m.modular { "modular sub-base" } else { "bar" },
            s.work_thread().name()
        ),
    );
    let body = part.material(finish::anodized(rng, m.anodize));
    let (h, d) = s.manifold_size();
    let len = m.length();
    let half = Vec3::new(0.5 * len, 0.5 * h, 0.5 * d);
    let center = Vec3::new(0.5 * len, 0.5 * h, 0.0);
    let mut holes = Holes::default();
    let pitch = s.pitch * MM;
    for k in 0..m.stations {
        let x = m.station_x(k) - center.x;
        for p in m.work_ports(k) {
            let (c, n) = p.point();
            holes.tapped(n, c - center, s.work_thread());
        }
        let pr = (0.13 * pitch).min(2.2 * MM);
        for z in [-0.16, -0.08, 0.0, 0.08, 0.16] {
            holes.push(plain(Vec3::Y, Vec3::new(x, half.y, z * d), pr, 0.4 * h));
        }
        for (c, dia, depth) in m.valve_screws(k) {
            holes.drilled(Vec3::Y, c - center, dia, depth);
        }
    }
    let channel = 0.17 * h;
    for (sx, n) in [(-half.x, Vec3::NEG_X), (half.x, Vec3::X)] {
        for (y, z) in [(-0.2 * h, 0.12 * d), (0.18 * h, -0.05 * d), (-0.2 * h, -0.15 * d)] {
            holes.push(plain(n, Vec3::new(sx, y, z), channel.min(0.12 * d), 0.4 * len.min(4.0 * h)));
        }
        if !m.modular {
            for (c, dia) in m.end_screws() {
                holes.drilled(n, Vec3::new(sx, c.y - center.y, c.z), dia, 2.5 * dia);
            }
        }
    }
    if m.modular {
        for (c, dia) in m.end_screws() {
            holes.through(
                Vec3::NEG_X,
                Vec3::new(-half.x, c.y - center.y, c.z),
                0.5 * Metric::of(dia / MM).clearance_hole(Fit::Medium),
                len,
            );
        }
    }
    let splits: Vec<f32> = (1..m.stations).map(|k| k as f32 * pitch - center.x).collect();
    holes.add_bar(&mut part, body, half, 0.6 * MM, &splits, at(center));
    let groove = part.material(finish::anodized(rng, m.anodize));
    for z in [half.z, -half.z] {
        let g = Vec3::new(half.x - 0.3 * MM, 0.6 * MM, 0.5 * MM);
        part.add(groove, &rounded_block(g, 0.2 * MM, 1, &[]).transformed(at(Vec3::new(center.x, 0.08 * h, z))));
    }
    part
}

pub fn valve_manifold(rng: &mut Rng) -> Part {
    ValveManifold::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ValveFunction {
    Single,
    Double,
    MidClosed,
    Dual,
    Blank,
}

impl ValveFunction {
    fn name(&self) -> &'static str {
        match self {
            Self::Single => "5/2 single solenoid",
            Self::Double => "5/2 double solenoid",
            Self::MidClosed => "5/3 mid closed",
            Self::Dual => "2×3/2",
            Self::Blank => "blanking plate",
        }
    }

    fn pilots(&self) -> u32 {
        match self {
            Self::Single => 1,
            Self::Blank => 0,
            _ => 2,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct TerminalValve {
    pub size: &'static ValveSize,
    pub function: ValveFunction,
    pub color: Vec3,
    pub molded: bool,
}

impl TerminalValve {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::new(ValveSize::sample(rng), rng)
    }

    pub fn new(size: &'static ValveSize, rng: &mut Rng) -> Self {
        let function = match rng.below(12) {
            0..=4 => ValveFunction::Single,
            5..=7 => ValveFunction::Double,
            8 => ValveFunction::MidClosed,
            9 | 10 => ValveFunction::Dual,
            _ => ValveFunction::Blank,
        };
        Self { size, function, color: housing_color(rng), molded: rng.chance(0.4) }
    }

    fn body_h(&self) -> f32 {
        if self.function == ValveFunction::Blank { 0.25 * self.size.valve.1 * MM } else { 0.55 * self.size.valve.1 * MM }
    }

    pub fn screws(&self) -> Vec<(Vec3, f32, f32)> {
        let d = self.size.screw * MM;
        let m = Metric::of(self.size.screw);
        let seat = (0.45 * self.body_h()).min(self.body_h() - m.socket_height * MM - 0.3 * MM);
        let z = self.size.screw_z();
        [-z, z].iter().map(|&z| (Vec3::new(0.0, seat, z), d, seat)).collect()
    }

    pub fn height(&self) -> f32 {
        if self.function == ValveFunction::Blank { self.body_h() } else { self.size.valve.1 * MM }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        valve(self, rng)
    }
}

fn valve(v: &TerminalValve, rng: &mut Rng) -> Part {
    let s = v.size;
    let mut part = Part::new("terminal_valve", format!("Valve terminal valve {} mm, {}", s.pitch, v.function.name()));
    let (w, h, l) = (s.valve.0 * MM, s.valve.1 * MM, s.valve.2 * MM);
    let body_m = if v.molded { finish::molded(rng, Vec3::splat(0.04)) } else { aluminium_body(rng).1 };
    let body = part.material(body_m);
    let head = part.material(finish::molded(rng, v.color));
    let bh = v.body_h();
    let pilots = v.function.pilots();
    let pilot_l = 0.24 * l;
    let m = Metric::of(s.screw);
    let mut holes = Holes::default();
    let half = Vec3::new(0.5 * w, 0.5 * bh, 0.5 * l);
    let c = Vec3::new(0.0, 0.5 * bh, 0.0);
    for (seat, _, _) in v.screws() {
        let r = 0.5 * m.socket_head * MM + 0.3 * MM;
        holes.push(counterbore(Vec3::Y, Vec3::new(0.0, half.y, seat.z), r.min(0.48 * w), bh - seat.y));
    }
    holes.add_block(&mut part, body, half, 0.8 * MM, at(c));
    if v.function == ValveFunction::Blank {
        part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
        return part;
    }
    let led_color = if rng.chance(0.8) { Vec3::new(0.95, 0.6, 0.02) } else { Vec3::new(0.85, 0.08, 0.04) };
    let led = part.material(lens(rng, led_color));
    let override_color =
        *rng.choose(&[Vec3::new(0.75, 0.55, 0.02), Vec3::new(0.02, 0.12, 0.45), Vec3::splat(0.03), Vec3::new(0.6, 0.6, 0.58)]);
    let over = part.material(finish::molded(rng, override_color));
    let ends: &[f32] = if pilots == 1 { &[-1.0] } else { &[-1.0, 1.0] };
    for &side in ends {
        let ph = Vec3::new(0.5 * w - 0.1 * MM, 0.5 * h, 0.5 * pilot_l);
        let pc = Vec3::new(0.0, ph.y, side * (0.5 * l - 0.5 * pilot_l));
        part.add(head, &rounded_block(ph, 1.2 * MM, 3, &[]).transformed(at(pc)));
        part.hull(block_hull(ph, 1.2 * MM, at(pc)));
        let top = 2.0 * ph.y;
        let ov = Vec3::new(0.0, top, pc.z + side * 0.15 * pilot_l);
        let r = (0.28 * w).min(3.0 * MM);
        let mut o = Lathe::at(0.0, -0.6 * MM);
        o.to(r, -0.6 * MM).bevel(r, 0.3 * MM, 0.2 * MM).to(0.0, 0.3 * MM);
        part.add(over, &o.shape(24).transformed(at(ov)));
        let lh = Vec3::new(0.18 * w, 0.4 * MM, 0.9 * MM);
        part.add(led, &rounded_block(lh, 0.3 * MM, 2, &[]).transformed(at(Vec3::new(0.0, top, pc.z - side * 0.25 * pilot_l))));
    }
    let label = part.material(Material::plastic(Vec3::new(0.85, 0.85, 0.82), 0.6));
    part.add(label, &quad(Vec2::new(0.7 * w, 0.28 * l), 0.04 * MM).transformed(at(Vec3::new(0.0, bh, 0.0))));
    if pilots == 2 {
        part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
    }
    part
}

pub fn terminal_valve(rng: &mut Rng) -> Part {
    TerminalValve::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Side {
    Left,
    Right,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EndConnector {
    SubD25,
    SubD44,
    M12,
}

#[derive(Clone, Copy, Debug)]
pub struct TerminalEndPlate {
    pub size: &'static ValveSize,
    pub side: Side,
    pub connector: Option<EndConnector>,
    pub tapped: bool,
    pub din_rail: bool,
    pub color: Option<Vec3>,
}

impl TerminalEndPlate {
    pub fn sample(rng: &mut Rng) -> Self {
        let side = if rng.chance(0.5) { Side::Left } else { Side::Right };
        Self::new(ValveSize::sample(rng), side, rng)
    }

    pub fn new(size: &'static ValveSize, side: Side, rng: &mut Rng) -> Self {
        let connector = match (side, rng.below(10)) {
            (Side::Right, _) => None,
            (_, 0..=5) => Some(EndConnector::SubD25),
            (_, 6) => Some(EndConnector::SubD44),
            _ => Some(EndConnector::M12),
        };
        let color = if rng.chance(0.5) { Some(housing_color(rng)) } else { None };
        Self { size, side, connector, tapped: side == Side::Right && rng.chance(0.3), din_rail: rng.chance(0.5), color }
    }

    pub fn thickness(&self) -> f32 {
        (12.0 + 0.6 * self.size.pitch) * MM
    }

    pub fn height(&self) -> (f32, f32) {
        let (h, d) = self.size.manifold_size();
        (h + 0.95 * self.size.valve.1 * MM, d + 2.0 * MM)
    }

    fn out(&self) -> f32 {
        if self.side == Side::Left { -1.0 } else { 1.0 }
    }

    pub fn ports(&self) -> Vec<FramedPort> {
        let (height, depth) = self.height();
        let x = self.out() * self.thickness();
        let n = Vec3::X * self.out();
        let t = PortKind::Thread(self.size.supply_thread());
        vec![
            FramedPort::new("1", along(Vec3::new(x, 0.3 * height, 0.0), n), t),
            FramedPort::new("3", along(Vec3::new(x, 0.7 * height, -0.25 * depth), n), t),
            FramedPort::new("5", along(Vec3::new(x, 0.7 * height, 0.25 * depth), n), t),
        ]
    }

    pub fn screws(&self) -> Vec<(Vec3, f32)> {
        let m = Metric::of(self.size.tie);
        let depth = if self.tapped { 0.0 } else { self.thickness() - m.socket_height * MM - 0.5 * MM };
        self.size.ties().iter().map(|&(y, z)| (Vec3::new(self.out() * depth, y, z), self.size.tie * MM)).collect()
    }

    pub fn dsub(&self) -> Option<DSubSize> {
        match self.connector {
            Some(EndConnector::SubD25) => Some(DSUB_SIZES[2]),
            Some(EndConnector::SubD44) => Some(DSUB_SIZES[4]),
            _ => None,
        }
    }

    fn dsub_shell(&self) -> Option<(f32, f32)> {
        self.dsub().map(|s| ((s.d_top - 1.2) * MM, (s.d_height - 1.2) * MM))
    }

    fn dsub_y(&self) -> f32 {
        let (height, _) = self.height();
        let w = self.dsub_shell().map_or(0.0, |d| d.0);
        (0.5 * height + 0.1 * self.size.manifold_size().0).min(height - 0.5 * w - 5.0 * MM)
    }

    pub fn connector_at(&self) -> Option<Affine3A> {
        let (height, depth) = self.height();
        let x = self.out() * 0.5 * self.thickness();
        match self.connector? {
            EndConnector::M12 => Some(along(Vec3::new(x, height + 3.0 * MM, 0.0), Vec3::Y)),
            _ => Some(along(Vec3::new(x, self.dsub_y(), 0.5 * depth + 6.0 * MM), Vec3::Z)),
        }
    }

    pub fn rail_clip(&self) -> Option<Vec3> {
        self.din_rail.then(|| Vec3::new(self.out() * 0.5 * self.thickness(), -2.0 * MM, 0.0))
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        end_plate(self, rng)
    }
}

fn end_plate(p: &TerminalEndPlate, rng: &mut Rng) -> Part {
    let s = p.size;
    let side = if p.side == Side::Left { "left" } else { "right" };
    let conn = match p.connector {
        Some(EndConnector::SubD25) => ", Sub-D 25",
        Some(EndConnector::SubD44) => ", Sub-D 44 HD",
        Some(EndConnector::M12) => ", M12 8-pin",
        None => "",
    };
    let mut part = Part::new(
        "terminal_end_plate",
        format!(
            "Valve terminal end plate {} mm, {side}{conn}, {}{}",
            s.pitch,
            s.supply_thread().name(),
            if p.din_rail { ", DIN rail clip" } else { "" }
        ),
    );
    let body_m = match p.color {
        Some(c) => finish::molded(rng, c),
        None => finish::cast_aluminium(rng),
    };
    let body = part.material(body_m);
    let t = p.thickness();
    let (height, depth) = p.height();
    let out = p.out();
    let half = Vec3::new(0.5 * t, 0.5 * height, 0.5 * depth);
    let center = Vec3::new(out * half.x, half.y, 0.0);
    let mut holes = Holes::default();
    for port in p.ports() {
        let (c, n) = port.point();
        holes.tapped(n, c - center, s.supply_thread());
    }
    let m = Metric::of(s.tie);
    for (seat, d) in p.screws() {
        let inner = Vec3::new(-out * half.x, seat.y - center.y, seat.z);
        if p.tapped {
            holes.drilled(-Vec3::X * out, inner, d, 2.5 * d);
        } else {
            let outer = Vec3::new(out * half.x, inner.y, inner.z);
            let r = 0.5 * m.socket_head * MM + 0.3 * MM;
            let cb = m.socket_height * MM + 0.5 * MM;
            holes.push(counterbore(Vec3::X * out, outer, r, cb));
            holes.through(-Vec3::X * out, inner, 0.5 * m.clearance_hole(Fit::Medium), t - cb);
        }
    }
    let (mh, md) = s.manifold_size();
    for (y, z) in [(0.3 * mh, 0.12 * md), (0.68 * mh, -0.05 * md), (0.3 * mh, -0.15 * md)] {
        holes.push(plain(-Vec3::X * out, Vec3::new(-out * half.x, y - center.y, z), (0.17 * mh).min(0.12 * md), 0.3 * t));
    }
    holes.add_block(&mut part, body, half, 1.0 * MM, at(center));

    match p.connector {
        Some(EndConnector::SubD25) | Some(EndConnector::SubD44) => {
            let (shell_w, shell_h) = p.dsub_shell().expect("a D-sub");
            let size = p.dsub().expect("a D-sub");
            let holes = size.holes * MM;
            let jack = Metric::unified("4-40");
            let jack_bore = crate::metric::internal_minor(jack.d * MM, jack.pitch * MM);
            let y = p.dsub_y();
            let f = Affine3A::from_translation(Vec3::new(center.x, y, half.z)) * Affine3A::from_rotation_z(FRAC_PI_2);
            let nickel = part.material(finish::nickel(rng));
            let insert = part.material(finish::molded(rng, Vec3::splat(0.03)));
            let d_outline = |w: f32, hh: f32| -> Vec<Vec2> {
                let taper = 0.1 * hh;
                vec![
                    Vec2::new(-0.5 * w, 0.5 * hh),
                    Vec2::new(-0.5 * w + taper, -0.5 * hh),
                    Vec2::new(0.5 * w - taper, -0.5 * hh),
                    Vec2::new(0.5 * w, 0.5 * hh),
                ]
            };
            let plate = d_outline(size.flange * MM, shell_h + 4.5 * MM);
            let rot = Affine3A::from_rotation_x(FRAC_PI_2);
            part.add(nickel, &mesh::plate(&plate, &[], -0.3 * MM, 0.5 * MM, 0.2 * MM).transformed(f * rot));
            part.add(nickel, &mesh::plate(&d_outline(shell_w, shell_h), &[], 0.0, 6.0 * MM, 0.4 * MM).transformed(f * rot));
            part.add(
                insert,
                &mesh::plate(&d_outline(shell_w - 1.0 * MM, shell_h - 1.0 * MM), &[], 5.0 * MM, 6.05 * MM, 0.0).transformed(f * rot),
            );
            for sx in [-1.0, 1.0] {
                let js = f * at(Vec3::new(sx * 0.5 * holes, 0.0, 0.0)) * rot;
                let mut l = Lathe::at(0.0, 0.0);
                l.to(2.4 * MM, 0.0).hex(4.8 * MM, 0.0, 5.0 * MM).to(jack_bore, 5.0 * MM).to(jack_bore, 4.0 * MM).to(0.0, 4.0 * MM);
                part.add(nickel, &l.shape(24).transformed(js));
            }
            part.hull(hull::transformed(
                &hull::cuboid(
                    Vec3::new(-0.5 * size.flange * MM, -0.3 * MM, -0.5 * shell_h),
                    Vec3::new(0.5 * size.flange * MM, 6.0 * MM, 0.5 * shell_h),
                ),
                f * rot,
            ));
        }
        Some(EndConnector::M12) => {
            let nickel = part.material(finish::nickel(rng));
            let f = along(Vec3::new(center.x, height, 0.0), Vec3::Y);
            let mut c = Lathe::at(0.0, -MM);
            c.to(7.0 * MM, -MM).hex(13.0 * MM, 0.0, 3.0 * MM).to(5.4 * MM, 3.0 * MM);
            c.male(&Thread::metric(12.0, 1.0), 3.0 * MM, 11.0 * MM).to(3.5 * MM, 11.0 * MM).to(3.5 * MM, 7.0 * MM).to(0.0, 7.0 * MM);
            part.add(nickel, &c.shape(48).transformed(f));
            part.hull(hull::transformed(&hull::cylinder(7.5 * MM, 0.0, 11.0 * MM), f));
        }
        None => {}
    }
    if p.din_rail {
        let clip = part.material(finish::molded(rng, Vec3::splat(0.03)));
        let strip = Vec3::new(half.x - 1.0 * MM, 1.0 * MM, 0.5 * depth.min(45.0 * MM));
        let cx = center.x;
        part.add(clip, &rounded_block(strip, 0.4 * MM, 2, &[]).transformed(at(Vec3::new(cx, -MM, 0.0))));
        part.hull(hull::cuboid(Vec3::new(cx - strip.x, -4.5 * MM, -strip.z), Vec3::new(cx + strip.x, 0.0, strip.z)));
        for sz in [-1.0, 1.0] {
            let hook = Vec3::new(half.x - 1.0 * MM, 1.25 * MM, 1.2 * MM);
            part.add(clip, &rounded_block(hook, 0.3 * MM, 2, &[]).transformed(at(Vec3::new(cx, -3.25 * MM, sz * (17.5 * MM + 1.2 * MM)))));
            let lip = Vec3::new(half.x - 1.0 * MM, 0.5 * MM, 1.0 * MM);
            part.add(clip, &rounded_block(lip, 0.2 * MM, 1, &[]).transformed(at(Vec3::new(cx, -4.0 * MM, sz * 17.0 * MM))));
        }
    }
    part
}

pub fn terminal_end_plate(rng: &mut Rng) -> Part {
    TerminalEndPlate::sample(rng).build(rng)
}
