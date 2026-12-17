use std::f32::consts::{PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::fitting_color;
use crate::families::fluid::lathe::{Lathe, Ribs, Thread, ThreadForm, bands, segments};
use crate::families::fluid::{PIPES, Pipe};
use crate::families::transmission::tools::{BandHole, HoleEnd, pierced_band};
use crate::finish::{self, Grain};
use crate::mesh::{Corner, LAY_FLAT, circle, cylinder, gcd, plate, prism, revolve, rounded, rounded_rect, segments_for, tube};
use crate::metric::MM;
use crate::{Part, hull, metric};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GearPort {
    pub name: &'static str,
    pub d: f32,
    pub pitch: f32,
    pub pipe: bool,
    pub thread_length: f32,
}

const fn port(name: &'static str, d: f32, pitch: f32, pipe: bool, thread_length: f32) -> GearPort {
    GearPort { name, d, pitch, pipe, thread_length }
}

const fn pipe(name: &'static str, pipe: &Pipe, thread_length: f32) -> GearPort {
    port(name, pipe.g, 25.4 / pipe.g_tpi, true, thread_length)
}

pub const GEAR_PORTS: [GearPort; 18] = [
    port("M10×1", 10.0, 1.0, false, 8.0),
    port("M12×1.5", 12.0, 1.5, false, 10.0),
    port("M14×1.5", 14.0, 1.5, false, 12.0),
    port("M16×1.5", 16.0, 1.5, false, 12.0),
    port("M18×1.5", 18.0, 1.5, false, 12.0),
    port("M20×1.5", 20.0, 1.5, false, 14.0),
    port("M22×1.5", 22.0, 1.5, false, 14.0),
    port("M24×1.5", 24.0, 1.5, false, 14.0),
    port("M27×2", 27.0, 2.0, false, 16.0),
    port("M33×2", 33.0, 2.0, false, 18.0),
    port("M42×1.5", 42.0, 1.5, false, 18.0),
    pipe("G1/8", &PIPES[0], 8.0),
    pipe("G1/4", &PIPES[1], 12.0),
    pipe("G3/8", &PIPES[2], 12.0),
    pipe("G1/2", &PIPES[3], 14.0),
    pipe("G3/4", &PIPES[4], 16.0),
    pipe("G1", &PIPES[5], 18.0),
    pipe("G1 1/4", &PIPES[6], 20.0),
];

impl GearPort {
    pub fn named(name: &str) -> Option<&'static GearPort> {
        GEAR_PORTS.iter().find(|p| p.name == name)
    }

    pub fn sample(rng: &mut Rng, d0: f32, d1: f32) -> &'static GearPort {
        let fits: Vec<(&'static GearPort, f32)> =
            GEAR_PORTS.iter().filter(|p| p.d >= d0 && p.d <= d1).map(|p| (p, if p.pipe { 2.0 } else { 3.0 })).collect();
        rng.weighted(&fits)
    }

    pub fn thread(&self) -> Thread {
        let form = if self.pipe { ThreadForm::Whitworth } else { ThreadForm::Metric };
        Thread { form, d: self.d * MM, pitch: self.pitch * MM, taper: 0.0, gauge_y: 0.0 }
    }

    pub fn major_radius(&self) -> f32 {
        0.5 * self.d * MM
    }

    pub fn length(&self) -> f32 {
        self.thread_length * MM
    }

    pub fn tap_drill(&self) -> f32 {
        (self.d - self.pitch) * MM
    }

    pub fn hex(&self) -> f32 {
        const WRENCHES: [f32; 15] = [13.0, 14.0, 17.0, 19.0, 22.0, 24.0, 27.0, 30.0, 32.0, 36.0, 41.0, 46.0, 50.0, 55.0, 60.0];
        let want = 1.2 * self.d + 3.0;
        WRENCHES.iter().copied().find(|&s| s >= want).unwrap_or(60.0)
    }

    pub fn spot_face(&self) -> f32 {
        (self.hex() / (PI / 6.0).cos()).ceil() + 2.0
    }
}

fn fitting_metal(rng: &mut Rng) -> (&'static str, Material) {
    match rng.below(12) {
        0..=3 => ("zinc plated steel", finish::zinc_plated(rng)),
        4..=6 => ("brass", finish::brass(rng, Grain::U)),
        7 | 8 => ("aluminium", finish::aluminium(rng, Grain::U)),
        9 => ("stainless steel", finish::stainless(rng, Grain::U)),
        _ => ("black oxide steel", finish::black_oxide(rng)),
    }
}

fn seal_ring(rng: &mut Rng) -> (&'static str, Material, Option<Material>) {
    match rng.below(10) {
        0..=2 => ("copper ring", finish::copper(rng), None),
        3 => ("aluminium ring", finish::aluminium(rng, Grain::U), None),
        4..=6 => ("bonded seal", finish::zinc_plated(rng), Some(finish::rubber(rng, Vec3::splat(0.025)))),
        _ => {
            let (name, m) = finish::elastomer(rng);
            (if name == "NBR" { "NBR seal" } else { "FKM seal" }, m, None)
        }
    }
}

fn add_seal(part: &mut Part, seal: &(&'static str, Material, Option<Material>), port: &GearPort, outer: f32, h: f32) {
    let ri = port.major_radius() + 0.15 * MM;
    let segs = segments_for(outer).max(48);
    match &seal.2 {
        Some(lip) => {
            let steel = part.material(seal.1.clone());
            let rubber = part.material(lip.clone());
            let split = ri + 0.22 * (outer - ri);
            part.add(steel, &tube(split, outer, 0.0, h, 0.12 * h, segs));
            part.add(rubber, &tube(ri, split + 0.1 * MM, 0.04 * h, 0.96 * h, 0.3 * h, segs));
        }
        None => {
            let slot = part.material(seal.1.clone());
            part.add(slot, &tube(ri, outer, 0.0, h, 0.15 * h, segs));
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BreatherStyle {
    Vent,
    Mushroom,
    Filler,
}

#[derive(Clone, Debug)]
pub struct Breather {
    pub style: BreatherStyle,
    pub port: &'static GearPort,
    pub hex: f32,
    pub cap: f32,
    pub height: f32,
    pub dipstick: f32,
    pub ribs: u32,
    pub vent_holes: u32,
    pub seal: Option<f32>,
    pub finish: (&'static str, Material),
    pub cap_finish: (&'static str, Material),
}

impl Breather {
    pub fn sample(rng: &mut Rng) -> Self {
        let style = rng.weighted(&[(BreatherStyle::Vent, 4.0), (BreatherStyle::Mushroom, 2.0), (BreatherStyle::Filler, 4.0)]);
        let port = match style {
            BreatherStyle::Vent => GearPort::sample(rng, 9.0, 27.0),
            BreatherStyle::Mushroom => GearPort::sample(rng, 12.0, 34.0),
            BreatherStyle::Filler => GearPort::sample(rng, 12.0, 34.0),
        };
        Self::new(style, port, rng)
    }

    pub fn new(style: BreatherStyle, port: &'static GearPort, rng: &mut Rng) -> Self {
        let d = port.d;
        let hex = port.hex();
        let (cap, height, dipstick, ribs) = match style {
            BreatherStyle::Vent => {
                let cap = (hex * rng.range(&(0.85..1.05))).round();
                (cap, (0.95 * hex + 2.0).round(), 0.0, 0)
            }
            BreatherStyle::Mushroom => {
                let cap = (d * rng.range(&(1.9..2.5))).max(32.0).round();
                (cap, (0.7 * hex + 0.32 * cap).round(), 0.0, 0)
            }
            BreatherStyle::Filler => {
                let cap = (1.55 * d + rng.range(&(8.0..14.0))).round();
                let dip = if rng.chance(0.45) { (rng.range(&(2.5..7.0)) * d).round().clamp(40.0, 200.0) } else { 0.0 };
                let ribs = if rng.chance(0.8) { *rng.choose(&[12u32, 16, 18, 20, 24]) } else { 0 };
                (cap, (rng.range(&(0.5..0.7)) * cap + 3.0).round(), dip, ribs)
            }
        };
        let seal = match style {
            BreatherStyle::Filler => Some(2.0),
            _ if rng.chance(0.6) => Some(if d < 16.0 { 1.5 } else { 2.0 }),
            _ => None,
        };
        let finish = match style {
            BreatherStyle::Filler => {
                let color = fitting_color(rng);
                ("PA technopolymer", finish::molded(rng, color))
            }
            _ => fitting_metal(rng),
        };
        let cap_finish = match style {
            BreatherStyle::Vent => match rng.below(6) {
                0 | 1 => ("rubber cap", finish::rubber(rng, Vec3::new(0.45, 0.04, 0.03))),
                2 => ("rubber cap", finish::rubber(rng, Vec3::splat(0.025))),
                3 => ("brass cap", finish::brass(rng, Grain::U)),
                _ => ("zinc plated cap", finish::zinc_plated(rng)),
            },
            BreatherStyle::Mushroom => {
                if rng.chance(0.5) {
                    ("zinc plated cap", finish::zinc_plated(rng))
                } else {
                    let color = finish::machine_color(rng);
                    ("painted cap", finish::paint(rng, color))
                }
            }
            BreatherStyle::Filler => {
                let color = fitting_color(rng);
                ("", finish::molded(rng, color))
            }
        };
        let vent_holes = *rng.choose(&[2u32, 3, 3, 6]);
        Self { style, port, hex, cap, height, dipstick, ribs, vent_holes, seal, finish, cap_finish }
    }

    pub fn top(&self) -> f32 {
        self.height * MM
    }

    pub fn bottom(&self) -> f32 {
        -self.port.length() - self.dipstick * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let seal_name = self.seal.map(|_| seal_ring(rng));
        let mut part = Part::new(
            "breather",
            format!(
                "breather {} {}{}{}, {}",
                match self.style {
                    BreatherStyle::Vent => "vent screw",
                    BreatherStyle::Mushroom => "mushroom",
                    BreatherStyle::Filler => "filler cap",
                },
                self.port.name,
                if self.dipstick > 0.0 { format!(" with dipstick {:.0}", self.dipstick) } else { String::new() },
                seal_name.as_ref().map_or(String::new(), |s| format!(", {}", s.0)),
                self.finish.0
            ),
        );
        let hs = self.seal.unwrap_or(0.0) * MM;
        if let (Some(seal), Some(_)) = (&seal_name, self.seal) {
            let outer = match self.style {
                BreatherStyle::Filler => 0.5 * self.cap * MM * 0.82,
                _ => 0.5 * self.hex * MM * 0.98,
            };
            add_seal(&mut part, seal, self.port, outer, hs);
        }
        match self.style {
            BreatherStyle::Vent | BreatherStyle::Mushroom => self.metal(&mut part, hs, rng),
            BreatherStyle::Filler => self.filler(&mut part, hs),
        }
        part
    }

    fn metal(&self, part: &mut Part, hs: f32, rng: &mut Rng) {
        let t = self.port.thread();
        let lt = self.port.length();
        let s = self.hex * MM;
        let k = 0.42 * s;
        let collar = (0.1 * s).max(1.5 * MM);
        let face = 0.5 * s * 0.95;
        let top = self.top();
        let body = part.material(self.finish.1.clone());
        let cap_slot = part.material(self.cap_finish.1.clone());
        let segs = segments(0.55 * s);
        let mut l = Lathe::at(0.0, -lt);
        l.male(&t, hs, -lt).bevel(face, hs, 0.3 * MM).to(face, hs + collar);
        let hex_top = hs + collar + k;
        l.hex(s, hs + collar, hex_top);
        let mut cuts = vec![-lt, hs, hex_top];
        match self.style {
            BreatherStyle::Vent => {
                let rn = 0.27 * s;
                let gap = (0.06 * s).max(1.2 * MM);
                let neck_top = top - 1.2 * MM;
                let band = (hex_top + gap + 0.4 * MM, hex_top + gap + 0.4 * MM + (0.14 * s).max(2.6 * MM));
                let seam = segs / (2 * self.vent_holes);
                let angles: Vec<f32> = (0..=segs).map(|j| TAU * (j + seam) as f32 / segs as f32).collect();
                let hole_r = (0.05 * s).clamp(0.8 * MM, 1.6 * MM);
                let holes: Vec<BandHole> = (0..self.vent_holes)
                    .map(|i| {
                        BandHole::radial(TAU * i as f32 / self.vent_holes as f32, 0.5 * (band.0 + band.1), hole_r, rn, HoleEnd::Drilled)
                    })
                    .collect();
                l.to(rn, hex_top).to(rn, band.0);
                l.cut(pierced_band(rn, band.0, band.1, &angles, &holes), Vec2::new(rn, band.1));
                l.bevel(rn, neck_top, 0.3 * MM).to(0.0, neck_top);
                let rc = 0.5 * self.cap * MM;
                let wall = if self.cap_finish.0 == "rubber cap" { (0.08 * s).max(1.4 * MM) } else { 0.6 * MM };
                let skirt = hex_top + gap;
                let ceiling = neck_top;
                let profile = rounded(
                    &[
                        Vec2::new(0.0, ceiling),
                        Vec2::new(rc - wall, ceiling),
                        Vec2::new(rc - wall, skirt),
                        Vec2::new(rc, skirt),
                        Vec2::new(rc, top - 0.1 * s),
                        Vec2::new(0.0, top),
                    ],
                    &[
                        Corner::Sharp,
                        Corner::Fillet(0.5 * wall),
                        Corner::Chamfer(0.3 * wall),
                        Corner::Chamfer(0.3 * wall),
                        Corner::Fillet(0.25 * s),
                    ],
                    false,
                );
                part.add(cap_slot, &revolve(&profile, segments_for(rc).max(48)));
                part.hull(hull::cylinder(rc, skirt, top));
                part.symmetry(Symmetry::cyclic(Vec3::Y, gcd(6, self.vent_holes)));
            }
            BreatherStyle::Mushroom => {
                let rs = (0.3 * self.port.d * MM).max(3.5 * MM);
                let rc = 0.5 * self.cap * MM;
                let filter_r = 0.62 * rc;
                let filter_h = (0.22 * self.cap * MM).max(6.0 * MM);
                let cap_rise = 0.18 * self.cap * MM;
                let filter_top = top - cap_rise;
                let filter_bottom = filter_top - filter_h;
                let rivet = 0.45 * rs;
                l.to(rs, hex_top)
                    .to(rs, filter_bottom + 0.5 * MM)
                    .to(rivet, filter_bottom + 0.5 * MM)
                    .to(rivet, top - 0.6 * MM)
                    .to(0.0, top - 0.6 * MM);
                let gauze = part.material(finish::stainless(rng, Grain::V).roughness(0.55));
                let ridges = 96;
                let fs = 4 * ridges;
                let mut g = Lathe::at(0.0, filter_bottom);
                g.to(filter_r, filter_bottom).to(filter_r, filter_top).to(0.0, filter_top);
                g.ribs(Ribs { ridges, depth: 0.45 * MM, y0: filter_bottom + 0.8 * MM, y1: filter_top - 0.8 * MM, from: 0.5 * filter_r });
                part.add(gauze, &g.shape(fs));
                let wall = 0.9 * MM;
                let skirt = filter_top - 0.45 * filter_h;
                let profile = rounded(
                    &[
                        Vec2::new(0.0, top - wall),
                        Vec2::new(rc - wall, filter_top),
                        Vec2::new(rc - wall, skirt),
                        Vec2::new(rc, skirt),
                        Vec2::new(rc, filter_top + 0.5 * wall),
                        Vec2::new(0.0, top),
                    ],
                    &[Corner::Sharp, Corner::Fillet(0.15 * rc), Corner::Sharp, Corner::Sharp, Corner::Fillet(0.2 * rc)],
                    false,
                );
                part.add(cap_slot, &revolve(&profile, segments_for(rc).max(64)));
                cuts.push(filter_bottom);
                part.hull(hull::cylinder(filter_r, filter_bottom, filter_top));
                part.hull(hull::frustum(rc, skirt, 0.3 * rc, top));
                part.symmetry(Symmetry::cyclic(Vec3::Y, 6));
            }
            BreatherStyle::Filler => unreachable!(),
        }
        let shape = l.shape(segs);
        part.hulls(bands(&shape, &cuts));
        part.add(body, &shape);
    }

    fn filler(&self, part: &mut Part, hs: f32) {
        let t = self.port.thread();
        let lt = self.port.length();
        let rd = 0.5 * self.cap * MM;
        let top = self.top();
        let collar_r = 0.82 * rd;
        let collar_t = (0.07 * self.cap * MM).max(2.5 * MM);
        let body = part.material(self.finish.1.clone());
        let insert = part.material(self.cap_finish.1.clone());
        let ridges = self.ribs.max(1);
        let segs = if self.ribs > 0 { (4 * ridges).max(segments(rd) / (4 * ridges) * 4 * ridges) } else { segments(rd) };
        let dip = self.dipstick * MM;
        let start = -lt - dip;
        let mut l = Lathe::at(0.0, start);
        if dip > 0.0 {
            let rr = (0.12 * self.port.d * MM).clamp(2.0 * MM, 3.5 * MM);
            let (min, max) = (start + 0.15 * dip, start + 0.32 * dip);
            l.bevel(rr, start, 0.6 * MM);
            for m in [min, max] {
                l.to(rr, m - 0.8 * MM).to(0.7 * rr, m - 0.3 * MM).to(0.7 * rr, m + 0.3 * MM).to(rr, m + 0.8 * MM);
            }
            l.to(rr, -lt - 1.5 * MM).to(t.minor(-lt) - 0.3 * MM, -lt);
        }
        l.male(&t, hs, -lt).to(collar_r, hs).round(collar_r, hs + collar_t, 0.6 * MM);
        let neck = hs + collar_t + 1.6 * MM;
        let grip0 = neck + 0.6 * MM;
        l.to(0.8 * collar_r, hs + collar_t).to(0.8 * collar_r, neck).to(rd, grip0);
        let insert_r = 0.55 * rd;
        l.round(rd, top - 0.12 * self.cap * MM, 0.12 * rd).round(insert_r + 1.5 * MM, top, 0.1 * rd).to(insert_r + 0.2 * MM, top);
        l.to(insert_r + 0.2 * MM, top - 1.0 * MM).to(0.0, top - 1.0 * MM);
        if self.ribs > 0 {
            l.ribs(Ribs { ridges, depth: (0.05 * rd).clamp(0.8 * MM, 1.6 * MM), y0: grip0, y1: top, from: 0.92 * rd });
        } else {
            l.flats(crate::families::fluid::lathe::Flats {
                sides: 6,
                apothem: 0.94 * rd,
                y0: grip0,
                y1: top,
                phase: 0.0,
                reach: f32::INFINITY,
            });
        }
        let shape = l.shape(segs);
        part.hulls(bands(&shape, &[start, -lt, hs, grip0, top]));
        part.add(body, &shape);
        part.add(insert, &cylinder(insert_r, top - 1.4 * MM, top - 0.3 * MM, 0.25 * MM, segments_for(insert_r).max(48)));
        part.symmetry(Symmetry::cyclic(Vec3::Y, if self.ribs > 0 { ridges } else { 6 }));
    }
}

pub fn breather(rng: &mut Rng) -> Part {
    Breather::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SightGlassStyle {
    ScrewIn,
    Flanged,
    Column,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Reflector {
    White,
    Ring,
    Line,
}

#[derive(Clone, Debug)]
pub struct SightGlass {
    pub style: SightGlassStyle,
    pub port: &'static GearPort,
    pub window: f32,
    pub body: f32,
    pub centers: f32,
    pub screws: u32,
    pub screw: f32,
    pub reflector: Reflector,
    pub finish: (&'static str, Material),
}

impl SightGlass {
    pub fn sample(rng: &mut Rng) -> Self {
        let style = rng.weighted(&[(SightGlassStyle::ScrewIn, 5.0), (SightGlassStyle::Flanged, 2.0), (SightGlassStyle::Column, 3.0)]);
        Self::new(style, rng)
    }

    pub fn new(style: SightGlassStyle, rng: &mut Rng) -> Self {
        let reflector = rng.weighted(&[(Reflector::White, 3.0), (Reflector::Ring, 3.0), (Reflector::Line, 2.0)]);
        match style {
            SightGlassStyle::ScrewIn => Self::screw_in(GearPort::sample(rng, 12.0, 43.0), rng),
            SightGlassStyle::Flanged => {
                let window = *rng.choose(&[25.0f32, 30.0, 40.0, 50.0, 63.0]);
                let screw = if window < 35.0 {
                    5.0
                } else if window < 55.0 {
                    6.0
                } else {
                    8.0
                };
                let m = metric::Metric::of(screw);
                let body = (window + 2.0 * (m.washer_outer + 5.0)).round();
                let finish = body_finish(rng, true);
                Self {
                    style,
                    port: &GEAR_PORTS[3],
                    window,
                    body,
                    centers: 0.0,
                    screws: if rng.chance(0.5) { 3 } else { 4 },
                    screw,
                    reflector,
                    finish,
                }
            }
            SightGlassStyle::Column => {
                let centers = rng.weighted(&[(76.0f32, 4.0), (127.0, 3.0), (254.0, 1.0)]);
                let port = if centers < 100.0 { &GEAR_PORTS[0] } else { GearPort::named("M12×1.5").expect("in the table") };
                let window = if centers < 100.0 { 14.0 } else { 18.0 };
                let finish = body_finish(rng, true);
                Self { style, port, window, body: window + 12.0, centers, screws: 2, screw: port.d, reflector, finish }
            }
        }
    }

    pub fn screw_in(port: &'static GearPort, rng: &mut Rng) -> Self {
        let reflector = rng.weighted(&[(Reflector::White, 3.0), (Reflector::Ring, 3.0), (Reflector::Line, 2.0)]);
        let window = (0.62 * port.d).round();
        let finish = body_finish(rng, false);
        Self { style: SightGlassStyle::ScrewIn, port, window, body: port.hex(), centers: 0.0, screws: 0, screw: 0.0, reflector, finish }
    }

    pub fn spigot(&self) -> f32 {
        match self.style {
            SightGlassStyle::Flanged => (self.window + 6.0) * MM,
            _ => self.port.d * MM,
        }
    }

    pub fn holes(&self) -> Vec<Vec3> {
        match self.style {
            SightGlassStyle::ScrewIn => Vec::new(),
            SightGlassStyle::Flanged => {
                let pcd = 0.5 * (self.body + self.window + 6.0) * MM;
                (0..self.screws)
                    .map(|k| {
                        let a = TAU * k as f32 / self.screws as f32 + PI / 2.0;
                        Vec3::new(0.5 * pcd * a.cos(), 0.0, -0.5 * pcd * a.sin())
                    })
                    .collect()
            }
            SightGlassStyle::Column => vec![Vec3::new(-0.5 * self.centers * MM, 0.0, 0.0), Vec3::new(0.5 * self.centers * MM, 0.0, 0.0)],
        }
    }

    pub fn flange_thickness(&self) -> f32 {
        (0.12 * self.window).clamp(5.0, 8.0) * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        match self.style {
            SightGlassStyle::ScrewIn => self.build_screw_in(rng),
            SightGlassStyle::Flanged => self.build_flanged(rng),
            SightGlassStyle::Column => self.build_column(rng),
        }
    }

    fn reflector_name(&self) -> &'static str {
        match self.reflector {
            Reflector::White => "white reflector",
            Reflector::Ring => "reflector with level ring",
            Reflector::Line => "reflector with level line",
        }
    }

    fn add_reflector(&self, part: &mut Part, r: f32, y: f32, rng: &mut Rng) {
        let white = part.material(Material::plastic(Vec3::new(0.82, 0.82, 0.8), rng.range(&(0.35..0.5))));
        let red = part.material(Material::plastic(Vec3::new(0.6, 0.03, 0.02), 0.4));
        let segs = segments_for(r).max(48);
        part.add(white, &cylinder(r, y - 1.0 * MM, y, 0.0, segs));
        match self.reflector {
            Reflector::White => {}
            Reflector::Ring => part.add(red, &tube(0.45 * r, 0.62 * r, y - 0.3 * MM, y + 0.03 * MM, 0.0, segs)),
            Reflector::Line => {
                let w = (0.08 * r).max(0.6 * MM);
                part.add(
                    red,
                    &crate::mesh::cuboid(Vec3::new(-0.92 * r, y - 0.3 * MM, -0.5 * w), Vec3::new(0.92 * r, y + 0.03 * MM, 0.5 * w)),
                );
            }
        }
    }

    fn symmetry_with(&self, n: u32) -> Symmetry {
        Symmetry::cyclic(Vec3::Y, if self.reflector == Reflector::Line { gcd(n, 2) } else { n })
    }

    fn build_screw_in(&self, rng: &mut Rng) -> Part {
        let seal = seal_ring(rng);
        let mut part = Part::new(
            "oil_sight_glass",
            format!("oil sight glass {} screw-in, {}, {}, {}", self.port.name, self.finish.0, self.reflector_name(), seal.0),
        );
        let t = self.port.thread();
        let lt = self.port.length();
        let s = self.body * MM;
        let hs = if self.port.d < 20.0 { 1.5 * MM } else { 2.0 * MM };
        add_seal(&mut part, &seal, self.port, 0.5 * s * 0.97, hs);
        let body = part.material(self.finish.1.clone());
        let k = (0.36 * s).max(6.0 * MM);
        let face = 0.5 * s * 0.95;
        let top = hs + k + (0.08 * s).max(1.5 * MM);
        let rg = 0.5 * self.window * MM;
        let lip = rg - (0.06 * rg).max(0.8 * MM);
        let glass_t = (0.12 * self.window).clamp(2.5, 5.0) * MM;
        let lip_t = 0.9 * MM;
        let (g1, g0) = (top - lip_t, top - lip_t - glass_t);
        let reflector_y = -0.4 * lt;
        let mut l = Lathe::at(0.0, -lt);
        l.male(&t, hs, -lt).to(face, hs);
        l.hex(s, hs, hs + k);
        let bezel = rg + (0.1 * s).max(1.5 * MM);
        l.to(bezel.min(face), hs + k).round(bezel.min(face), top, 0.6 * MM).bevel(lip, top, 0.3 * MM);
        l.to(lip, g1).to(rg, g1).to(rg, g0).to(lip, g0).to(lip, reflector_y).to(0.0, reflector_y);
        let shape = l.shape(segments(0.55 * s));
        part.hulls(bands(&shape, &[-lt, hs, hs + k, top]));
        part.add(body, &shape);
        let glass = part.material(Material::glass(1.52).roughness(0.01));
        part.add(glass, &cylinder(rg - 0.02 * MM, g0 + 0.01 * MM, g1 - 0.01 * MM, 0.2 * MM, segments_for(rg).max(48)));
        self.add_reflector(&mut part, lip - 0.05 * MM, reflector_y + 0.6 * MM, rng);
        part.symmetry(self.symmetry_with(6));
        part
    }

    fn build_flanged(&self, rng: &mut Rng) -> Part {
        let (_, o_ring) = finish::elastomer(rng);
        let mut part = Part::new(
            "oil_sight_glass",
            format!(
                "oil sight glass Ø{:.0} flanged, {} × M{:.0}, {}, {}",
                self.window,
                self.screws,
                self.screw,
                self.finish.0,
                self.reflector_name()
            ),
        );
        let body = part.material(self.finish.1.clone());
        let rf = 0.5 * self.body * MM;
        let tf = self.flange_thickness();
        let rg = 0.5 * self.window * MM;
        let rs = 0.5 * self.spigot();
        let lip = rg - (0.06 * rg).max(1.0 * MM);
        let spigot_l = (0.2 * self.window).clamp(6.0, 10.0) * MM;
        let glass_t = (0.1 * self.window).clamp(3.0, 6.0) * MM;
        let top = tf + glass_t + 2.5 * MM;
        let bezel_r = rg + (0.12 * rg).max(2.5 * MM);
        let (g1, g0) = (top - 1.0 * MM, top - 1.0 * MM - glass_t);
        let segs = segments_for(rf).max(64);
        let hole = 0.5 * metric::Metric::of(self.screw).clearance_hole(metric::Fit::Medium);
        let mut holes: Vec<Vec<Vec2>> =
            self.holes().iter().map(|h| circle(hole, 24).iter().map(|p| *p + Vec2::new(h.x, -h.z)).collect()).collect();
        holes.push(circle(rs - 0.3 * MM, segs));
        part.add(body, &plate(&circle(rf, segs), &holes, 0.0, tf, 0.6 * MM));
        let groove = -0.5 * spigot_l;
        let mut l = Lathe::at(lip, -spigot_l);
        l.bevel(rs, -spigot_l, 0.6 * MM).to(rs, groove - 1.2 * MM).to(rs - 1.6 * MM, groove - 1.0 * MM);
        l.to(rs - 1.6 * MM, groove + 1.0 * MM).to(rs, groove + 1.2 * MM).to(rs, 0.2 * MM).to(bezel_r, tf - 0.2 * MM);
        l.round(bezel_r, top, 1.2 * MM).bevel(lip, top, 0.4 * MM).to(lip, g1).to(rg, g1).to(rg, g0).to(lip, g0).to(lip, -spigot_l);
        part.add(body, &l.shape(segs));
        let ring = part.material(o_ring);
        part.add(ring, &crate::mesh::torus(rs - 0.55 * MM, 1.05 * MM, segs, 12).transformed(Affine3A::from_translation(Vec3::Y * groove)));
        let glass = part.material(Material::glass(1.52).roughness(0.01));
        part.add(glass, &cylinder(rg - 0.02 * MM, g0 + 0.01 * MM, g1 - 0.01 * MM, 0.3 * MM, segments_for(rg).max(48)));
        self.add_reflector(&mut part, lip - 0.05 * MM, -spigot_l + 1.6 * MM, rng);
        part.hull(hull::cylinder(rf, 0.0, tf));
        part.hull(hull::cylinder(bezel_r, tf, top));
        part.hulls(hull::ring(lip, rs, -spigot_l, 0.0, 6));
        part.symmetry(self.symmetry_with(self.screws));
        part
    }

    fn build_column(&self, rng: &mut Rng) -> Part {
        let bolt = metric::Metric::of(self.port.d.round());
        let mut part = Part::new(
            "oil_sight_glass",
            format!(
                "column level gauge {:.0} mm centers, {} hollow bolts, {}{}",
                self.centers,
                self.port.name,
                self.finish.0,
                if self.reflector == Reflector::White { ", white reflector" } else { ", reflector with min and max marks" }
            ),
        );
        let body = part.material(self.finish.1.clone());
        let c = 0.5 * self.centers * MM;
        let w = self.body * MM;
        let rt = 0.5 * self.window * MM;
        let web = (0.35 * w).max(4.0 * MM);
        let axis_y = web + rt + 1.5 * MM;
        let block_l = 1.25 * w;
        let block_h = axis_y + 0.45 * w;
        for sx in [-1.0f32, 1.0] {
            let x = sx * c;
            let block = prism(&rounded_rect(Vec2::new(block_l, w), 0.3 * w), &[], 0.0, block_h, 1.0 * MM);
            part.add(body, &block.transformed(Affine3A::from_translation(Vec3::X * x) * LAY_FLAT));
            part.hull(hull::cuboid(Vec3::new(x - 0.5 * block_l, 0.0, -0.5 * w), Vec3::new(x + 0.5 * block_l, block_h, 0.5 * w)));
        }
        let half_web = 0.4 * w;
        part.add(body, &crate::mesh::cuboid(Vec3::new(-c, 0.0, -half_web), Vec3::new(c, web, half_web)));
        part.hull(hull::cuboid(Vec3::new(-c, 0.0, -half_web), Vec3::new(c, web + 0.6 * MM, half_web)));
        let span = 2.0 * c - block_l;
        let white = part.material(Material::plastic(Vec3::new(0.82, 0.82, 0.8), rng.range(&(0.35..0.5))));
        let red = part.material(Material::plastic(Vec3::new(0.6, 0.03, 0.02), 0.4));
        let strip = 0.9 * rt;
        part.add(
            white,
            &crate::mesh::cuboid(Vec3::new(-0.5 * span - MM, web - 0.2 * MM, -strip), Vec3::new(0.5 * span + MM, web + 0.6 * MM, strip)),
        );
        if self.reflector != Reflector::White {
            for m in [-0.3f32, 0.3] {
                let x = m * span;
                part.add(red, &crate::mesh::cuboid(Vec3::new(x - 0.6 * MM, web, -strip), Vec3::new(x + 0.6 * MM, web + 0.63 * MM, strip)));
            }
        }
        let glass = part.material(Material::glass(1.58).roughness(0.02));
        let to_axis = Affine3A::from_translation(Vec3::Y * axis_y) * Affine3A::from_rotation_z(-PI / 2.0);
        part.add(glass, &tube(rt - 1.6 * MM, rt, -c, c, 0.2 * MM, segments_for(rt).max(48)).transformed(to_axis));
        part.hull(hull::transformed(&hull::cylinder(rt, -c, c), to_axis));
        let steel = part.material(fitting_metal(rng).1);
        let t = self.port.thread();
        let lt = self.port.length();
        let k = 0.45 * bolt.d * MM;
        let head = 0.5 * bolt.hex * MM / (PI / 6.0).cos();
        for sx in [-1.0f32, 1.0] {
            let at = Affine3A::from_translation(Vec3::X * sx * c);
            let mut l = Lathe::at(0.0, -lt);
            l.male(&t, 0.0, -lt).to(t.minor(0.0), block_h - 0.5 * MM).to(head, block_h - 0.5 * MM).to(head, block_h);
            l.hex(bolt.hex * MM, block_h, block_h + k).to(0.0, block_h + k);
            let shape = l.shape(segments(head));
            part.hulls(bands(&shape, &[-lt, 0.0]).iter().map(|h| hull::transformed(h, at)));
            part.hull(hull::transformed(&hull::hex_prism(bolt.hex * MM, block_h, block_h + k, 0.0), at));
            part.add(steel, &shape.transformed(at));
        }
        part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
        part
    }
}

fn body_finish(rng: &mut Rng, flange: bool) -> (&'static str, Material) {
    match rng.below(10) {
        0..=2 => ("aluminium", if flange { finish::blasted_aluminium(rng) } else { finish::aluminium(rng, Grain::U) }),
        3 => ("anodized aluminium", finish::anodized(rng, None)),
        4 if !flange => ("brass", finish::brass(rng, Grain::U)),
        5 if !flange => ("zinc plated steel", finish::zinc_plated(rng)),
        _ => {
            let color = if rng.chance(0.75) { Vec3::splat(rng.range(&(0.015..0.03))) } else { Vec3::new(0.5, 0.52, 0.5) };
            ("PA technopolymer", finish::molded(rng, color))
        }
    }
}

pub fn sight_glass(rng: &mut Rng) -> Part {
    SightGlass::sample(rng).build(rng)
}
