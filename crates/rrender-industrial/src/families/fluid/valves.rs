use std::f32::consts::{FRAC_PI_2, PI};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::block::{Holes, block_hull, counterbore, opening, plain, port, rounded_block};
use super::lathe::{Lathe, Ribs, bands, bands_at, segments, up};
use super::{Finish, NUT_TURN, Pipe, PipeThread, Port, brass_finish, slot_on};
use crate::cabling::{Cable, CableExit, Outlet};
use crate::detail::Detail;
use crate::families::screws::CapScrew;
use crate::finish::{self, Grain};
use crate::mesh::{self, along, prism, rounded_rect, torus};
use crate::metric::{MM, Metric};
use crate::{Joint, Part, hull};

const DIN_PLUG: Vec3 = Vec3::new(13.5 * MM, 15.0 * MM, 13.5 * MM);

fn din_gland(t: Affine3A) -> Affine3A {
    t * along(Vec3::new(DIN_PLUG.x, 0.55 * DIN_PLUG.y, 0.0), Vec3::X)
}

pub(super) fn din_plug_exit(t: Affine3A) -> CableExit {
    CableExit::new(Vec3::Y * 10.0 * MM, Vec3::Y, 7.0 * MM).placed(din_gland(t))
}

pub(super) fn din_plug(part: &mut Part, plastic: usize, screw: usize, t: Affine3A) {
    let link = part.pieces[plastic].link;
    let half = DIN_PLUG;
    part.add(plastic, &rounded_block(half, 2.0 * MM, 3, &[]).transformed(t * up(half.y)));
    part.hull_on(link, block_hull(half, 2.0 * MM, t * up(half.y)));
    let mut s = Lathe::at(0.0, -MM);
    s.to(2.8 * MM, -MM).bevel(2.8 * MM, 1.8 * MM, 0.4 * MM).to(0.0, 1.8 * MM);
    part.add(screw, &s.shape(24).transformed(t * up(2.0 * half.y)));
    let gland = din_gland(t);
    let mut g = Lathe::at(0.0, -MM);
    g.to(6.5 * MM, -MM).hex(13.0 * MM, 0.0, 6.0 * MM).round(5.5 * MM, 10.0 * MM, 2.0 * MM).to(3.6 * MM, 10.0 * MM).to(0.0, 10.0 * MM);
    part.add(plastic, &g.shape(48).transformed(gland));
    for h in bands_at(&g.shape(24), &[0.0, 10.0 * MM], gland) {
        part.hull_on(link, h);
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Cetop {
    pub name: &'static str,
    pub ports: &'static [(&'static str, f32, f32)],
    pub port_r: f32,
    pub bolts: (f32, f32),
    pub bolt: f32,
    pub footprint: (f32, f32),
    pub pitch: f32,
    pub plate: f32,
}

pub const CETOP: [Cetop; 2] = [
    Cetop {
        name: "ISO 4401-03 (NG6)",
        ports: &[("A", -7.55, -0.4), ("B", 9.95, -0.4), ("P", 1.25, -10.8), ("T", 1.25, 10.0)],
        port_r: 3.75,
        bolts: (20.25, 15.9),
        bolt: 5.0,
        footprint: (72.0, 48.0),
        pitch: 52.0,
        plate: 40.0,
    },
    Cetop {
        name: "ISO 4401-05 (NG10)",
        ports: &[("P", 0.0, -16.7), ("A", -10.3, -1.6), ("B", 10.3, -1.6), ("T", -23.8, 9.5), ("T1", 23.8, 9.5)],
        port_r: 5.6,
        bolts: (27.0, 23.0),
        bolt: 6.0,
        footprint: (100.0, 70.0),
        pitch: 76.0,
        plate: 50.0,
    },
];

impl Cetop {
    pub fn port_points(&self) -> impl Iterator<Item = (&'static str, Vec2)> {
        self.ports.iter().map(|&(name, x, z)| (name, Vec2::new(x, z) * MM))
    }

    pub fn bolt_holes(&self) -> [Vec2; 4] {
        let (x, z) = (self.bolts.0 * MM, self.bolts.1 * MM);
        [Vec2::new(-x, -z), Vec2::new(x, -z), Vec2::new(x, z), Vec2::new(-x, z)]
    }

    pub fn bolt_size(&self) -> &'static Metric {
        Metric::of(self.bolt)
    }

    pub fn drill(&self, holes: &mut Holes, face: Affine3A, depth: f32) {
        let n = face.transform_vector3(Vec3::Y);
        for (_, p) in self.port_points() {
            holes.push(plain(n, face.transform_point3(Vec3::new(p.x, 0.0, p.y)), self.port_r * MM, depth));
        }
        for b in self.bolt_holes() {
            holes.drilled(n, face.transform_point3(Vec3::new(b.x, 0.0, b.y)), self.bolt * MM, 4.0 * self.bolt * MM);
        }
    }
}

struct Pattern {
    cetop: &'static Cetop,
    body: Vec3,
    coil: f32,
}

const NG6: Pattern = Pattern { cetop: &CETOP[0], body: Vec3::new(72.0, 46.0, 48.0), coil: 40.0 };
const NG10: Pattern = Pattern { cetop: &CETOP[1], body: Vec3::new(104.0, 66.0, 70.0), coil: 52.0 };

pub fn directional_valve(rng: &mut Rng) -> Part {
    let s = DirectionalValve::sample(rng);
    let mut part = s.build(rng);
    let exits = s.cable_exits();
    coil_cables(&mut part, &exits, rng);
    part
}

fn coil_cables(part: &mut Part, exits: &[CableExit], rng: &mut Rng) {
    let coils: Vec<usize> = (0..part.articulation.links.len()).filter(|&l| part.articulation.links[l].contains("coil")).collect();
    let cable = Cable::multicore(3, 0.75, rng);
    for (k, exit) in exits.iter().enumerate() {
        let cable = Cable { diameter: exit.diameter, ..cable.clone() };
        let outlet = Outlet::new(*exit, cable).length(0.3..1.2).carried(0.4).cores(crate::cabling::power_cores(3, 0.75));
        part.outlet(outlet.on_link(coils.get(k).copied().unwrap_or(0)));
    }
}

#[derive(Clone, Debug)]
pub struct DirectionalValve {
    pub ng10: bool,
    pub double: bool,
    pub voltage: &'static str,
    pub spool: &'static str,
    pub body: Material,
    pub body_scale: Vec3,
    pub coil_scale: f32,
    pub coil_length: f32,
    pub screw_heads: bool,
}

impl DirectionalValve {
    pub fn sample(rng: &mut Rng) -> Self {
        let ng10 = !rng.chance(0.7);
        let double = rng.chance(0.6);
        let voltage = *rng.choose(&["24 V DC", "24 V DC", "24 V DC", "230 V AC", "110 V AC"]);
        let spool = if double { *rng.choose(&["4/3", "4/3", "4/2"]) } else { "4/2" };
        let body = match rng.below(4) {
            0 => finish::phosphated(rng),
            1 => finish::cast_iron(rng),
            _ => {
                let c = if rng.chance(0.5) { Vec3::new(0.25, 0.28, 0.3) } else { finish::machine_color(rng) };
                finish::paint(rng, c)
            }
        };
        let body_scale = Vec3::new(rng.range(&(0.95..1.1)), rng.range(&(0.92..1.1)), rng.range(&(1.0..1.06)));
        let (coil_scale, coil_length) = (rng.range(&(0.93..1.07)), rng.range(&(1.0..1.25)));
        Self { ng10, double, voltage, spool, body, body_scale, coil_scale, coil_length, screw_heads: true }
    }

    fn pattern(&self) -> &'static Pattern {
        if self.ng10 { &NG10 } else { &NG6 }
    }

    pub fn half(&self) -> Vec3 {
        self.pattern().body * 0.5 * MM * self.body_scale
    }

    pub fn ports(&self) -> Vec<Port> {
        let p = self.pattern();
        let y = -self.half().y;
        p.cetop
            .port_points()
            .map(|(_, q)| Port {
                at: Vec3::new(q.x, y, q.y),
                dir: Vec3::NEG_Y,
                name: p.cetop.name.into(),
                d: 2.0 * p.cetop.port_r * MM,
                male: false,
            })
            .collect()
    }

    pub fn screw(&self) -> &'static Metric {
        self.pattern().cetop.bolt_size()
    }

    pub fn screw_holes(&self) -> Vec<Vec3> {
        let y = -self.half().y;
        self.pattern().cetop.bolt_holes().iter().map(|b| Vec3::new(b.x, y, b.y)).collect()
    }

    pub fn screw_seat(&self) -> f32 {
        self.half().y - self.screw().socket_height * MM - 1.0 * MM
    }

    fn plug_at(&self, side: f32) -> Affine3A {
        let p = self.pattern();
        let (c, coil_len) = (0.5 * p.coil * MM * self.coil_scale, p.coil * MM * self.coil_length);
        let center = Vec3::new(side * (self.half().x + 0.5 * coil_len), 0.1 * self.half().y, 0.0);
        let turn = if side > 0.0 { Affine3A::IDENTITY } else { Affine3A::from_rotation_y(PI) };
        Affine3A::from_translation(center + Vec3::new(0.0, c, 0.0)) * turn
    }

    pub fn cable_exits(&self) -> Vec<CableExit> {
        let sides: &[f32] = if self.double { &[1.0, -1.0] } else { &[1.0] };
        sides.iter().map(|&side| din_plug_exit(self.plug_at(side))).collect()
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let p = self.pattern();
        let (double, voltage, spool) = (self.double, self.voltage, self.spool);
        let mut part = Part::new(
            "directional_valve",
            format!("{} {spool} directional valve, {voltage}, {} solenoid", p.cetop.name, if double { "double" } else { "single" }),
        );
        let body = part.material(self.body.clone());
        let coil_m = black_molding(rng);
        let coil = part.material(coil_m);
        let plug_color = if rng.chance(0.6) { Vec3::splat(0.02) } else { Vec3::new(0.3, 0.32, 0.33) };
        let plug = part.material(finish::molded(rng, plug_color));
        let steel = part.material(finish::zinc_plated(rng));
        let rubber = part.material(finish::black_rubber(rng));
        let screws_m = finish::black_oxide(rng);
        let screws = self.screw_heads.then(|| part.material(screws_m));

        let half = self.half();
        let round = 2.0 * MM;
        let mut holes = Holes::default();
        for (_, q) in p.cetop.port_points() {
            let r = p.cetop.port_r * MM;
            let o = opening(Vec3::NEG_Y, Vec3::new(q.x, -half.y, q.y), r + 2.0 * MM);
            let mut l = Lathe::at(r + 2.0 * MM, 0.0);
            l.to(r + 2.0 * MM, -1.6 * MM).to(r, -1.6 * MM).to(r, -12.0 * MM).to(0.0, -12.0 * MM - 0.6 * r);
            holes.push((o, l.shape(o.segments).transformed(o.frame())));
            part.add(rubber, &torus(r + 1.0 * MM, 0.85 * MM, o.segments, 12).transformed(o.frame() * up(-0.75 * MM)));
        }
        let size = self.screw();
        for b in p.cetop.bolt_holes() {
            let (x, z) = (b.x, b.y);
            let head_r = 0.5 * size.socket_head * MM;
            let o = holes.push(counterbore(Vec3::Y, Vec3::new(x, half.y, z), head_r + 0.4 * MM, size.socket_height * MM + 1.0 * MM));
            if let Some(screws) = screws {
                let head = CapScrew::black(size, 2.0 * size.d).head(Detail::Hidden, rng);
                part.add(screws, &head.transformed(o.frame() * up(-MM - size.socket_height * MM)));
            }
            holes.push(plain(Vec3::NEG_Y, Vec3::new(x, -half.y, z), 0.5 * size.d * MM + 0.3 * MM, 6.0 * MM));
        }
        holes.add_block(&mut part, body, half, round, Affine3A::IDENTITY);

        let c = 0.5 * p.coil * MM * self.coil_scale;
        let coil_len = p.coil * MM * self.coil_length;
        let axis_y = 0.1 * half.y;
        for (side, name) in if double { [(1.0f32, "coil_a"), (-1.0, "coil_b")].as_slice() } else { [(1.0f32, "coil_a")].as_slice() } {
            let side = *side;
            let center = Vec3::new(side * (half.x + 0.5 * coil_len), axis_y, 0.0);
            let coil_half = Vec3::new(0.5 * coil_len, c, c);
            let link = part.joint(*name, Joint::revolute(*name, 0, 0, Vec3::X, center, -PI..PI).spread(0.5).held());
            let (coil, plug, screw) = (slot_on(&mut part, link, coil), slot_on(&mut part, link, plug), slot_on(&mut part, link, steel));
            part.add(coil, &rounded_block(coil_half, 2.5 * MM, 3, &[]).transformed(Affine3A::from_translation(center)));
            part.hull_on(link, block_hull(coil_half, 2.5 * MM, Affine3A::from_translation(center)));
            din_plug(&mut part, plug, screw, self.plug_at(side));
            let end = along(center + Vec3::new(side * 0.5 * coil_len, 0.0, 0.0), Vec3::X * side);
            let nut_s = 0.55 * p.coil * MM;
            let mut n = Lathe::at(0.0, -MM);
            n.to(0.4 * nut_s, -MM)
                .hex(nut_s, 0.0, 0.3 * nut_s)
                .to(0.25 * nut_s, 0.3 * nut_s)
                .to(0.25 * nut_s, 0.45 * nut_s)
                .to(0.0, 0.45 * nut_s);
            part.add(steel, &n.shape(segments(0.6 * nut_s)).transformed(end));
            let mut boot = Lathe::at(0.0, 0.44 * nut_s);
            boot.to(0.2 * nut_s, 0.44 * nut_s).round(0.2 * nut_s, 0.6 * nut_s, 0.08 * nut_s).round(0.0, 0.68 * nut_s, 0.1 * nut_s);
            part.add(rubber, &boot.shape(32).transformed(end));
            part.hull(hull::transformed(&hull::hex_prism(nut_s, 0.0, 0.68 * nut_s, 0.0), end));
        }
        if !double {
            let at = along(Vec3::new(-half.x, axis_y, 0.0), Vec3::NEG_X);
            let r = 0.75 * c;
            let mut l = Lathe::at(0.0, -MM);
            l.to(r + 3.0 * MM, -MM)
                .bevel(r + 3.0 * MM, 4.0 * MM, 0.6 * MM)
                .to(r, 4.0 * MM)
                .round(r, 0.5 * coil_len, 4.0 * MM)
                .to(0.0, 0.5 * coil_len);
            let shape = l.shape(segments(r));
            part.hulls(bands_at(&shape, &[0.0, 0.5 * coil_len], at));
            part.add(body, &shape.transformed(at));
        }
        if double && !self.ng10 {
            part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
        }
        part
    }
}

pub fn ball_valve(rng: &mut Rng) -> Part {
    BallValve::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct BallValve {
    pub pipe: &'static Pipe,
    pub finish: Finish,
    pub male_end: bool,
    pub butterfly: bool,
    pub handle: Material,
    pub length_scale: f32,
    pub radius_scale: f32,
}

impl BallValve {
    pub fn sample(rng: &mut Rng) -> Self {
        let pipe = Pipe::sample(rng, 1, 6);
        let finish = if rng.chance(0.8) { brass_finish(rng) } else { ("stainless 316", finish::stainless(rng, Grain::U)).into() };
        let male_end = rng.chance(0.2);
        let butterfly = pipe.index() <= 3 && rng.chance(0.4);
        let handle = molding(rng, &[Vec3::new(0.6, 0.03, 0.02), Vec3::new(0.02, 0.1, 0.5), Vec3::new(0.75, 0.55, 0.02), Vec3::splat(0.02)]);
        let (length_scale, radius_scale) = (rng.range(&(0.94..1.08)), rng.range(&(0.95..1.06)));
        Self { pipe, finish, male_end, butterfly, handle, length_scale, radius_scale }
    }

    pub fn length(&self) -> f32 {
        (1.9 * self.pipe.g * MM + 18.0 * MM) * self.length_scale
    }

    pub fn ports(&self) -> Vec<Port> {
        let (len, name) = (self.length(), self.pipe.designation(PipeThread::G));
        let female = self.pipe.thread(PipeThread::G, false, 0.0, 1.0);
        let mut ports = vec![Port::female(Vec3::new(-0.5 * len, 0.0, 0.0), Vec3::NEG_X, name.clone(), &female)];
        ports.push(if self.male_end {
            Port::male(Vec3::new(0.5 * len - 0.11 * len, 0.0, 0.0), Vec3::X, name, &self.pipe.thread(PipeThread::G, true, 0.0, 1.0))
        } else {
            Port::female(Vec3::new(0.5 * len, 0.0, 0.0), Vec3::X, name, &female)
        });
        ports
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let pipe = self.pipe;
        let (finish_name, material) = (self.finish.name, self.finish.material.clone());
        let (male_end, butterfly, handle) = (self.male_end, self.butterfly, self.handle.clone());
        let mut part = Part::new(
            "ball_valve",
            format!(
                "Ball valve {} {}, {}, {}",
                pipe.designation(PipeThread::G),
                if male_end { "F/M" } else { "F/F" },
                if butterfly { "butterfly handle" } else { "lever" },
                finish_name
            ),
        );
        let slot = part.material(material);
        let grip = part.material(handle);
        let steel = part.material(finish::zinc_plated(rng));

        let g = pipe.g * MM;
        let len = self.length();
        let rb = (0.62 * g + 6.0 * MM) * self.radius_scale;
        let s = pipe.hex * MM;
        let lh = 0.22 * len;
        let female = pipe.thread(PipeThread::G, false, 0.0, -1.0);
        let deep = pipe.length * MM;
        let segs = segments(rb);
        let y0 = -0.5 * len;
        let y1 = 0.5 * len;
        let tb = super::lathe::Thread { gauge_y: y0, ..female };
        let mouth = Lathe::mouth(&tb, y0);
        let mut l = Lathe::at(mouth, y0);
        l.hex(s, y0, y0 + lh)
            .to(0.42 * s, y0 + lh)
            .round(rb, y0 + lh + 0.18 * len, 0.1 * len)
            .round(rb, y1 - lh - 0.18 * len, 0.1 * len)
            .to(0.42 * s, y1 - lh);
        let bore = 0.5 * g * 0.7;
        if male_end {
            let tm = pipe.thread(PipeThread::G, true, y1, 1.0);
            l.polygon(8, s, y1 - lh, y1 - 0.5 * lh, (true, true))
                .to(tm.minor(y1 - 0.5 * lh) - 0.2 * tm.pitch, y1 - 0.5 * lh)
                .male(&tm, y1 - 0.5 * lh, y1 + 0.6 * deep)
                .to(bore, y1 + 0.6 * deep);
        } else {
            let tt = super::lathe::Thread { gauge_y: y1, ..pipe.thread(PipeThread::G, false, 0.0, 1.0) };
            let mt = Lathe::mouth(&tt, y1);
            l.polygon(8, s, y1 - lh, y1, (true, true)).to(mt, y1).female(&tt, y1, y1 - deep, mt);
        }
        l.to(bore, y1 - deep - 1.0 * MM).to(bore, y0 + deep + 1.0 * MM).female(&tb, y0, y0 + deep, mouth);
        let lay = Affine3A::from_rotation_z(-PI / 2.0);
        let shape = l.shape(segs);
        part.hulls(bands_at(&shape, &[y0, y0 + lh, y1 - lh, y1 + if male_end { 0.6 * deep } else { 0.0 }], lay));
        part.add(slot, &shape.transformed(lay));

        let boss_r = 0.36 * rb;
        let top = rb + 0.25 * rb + 2.0 * MM;
        let nut_s = (2.0 * boss_r * 0.9 / MM).round() * MM;
        let stem = 0.42 * boss_r;
        let mut b = Lathe::at(0.0, 0.0);
        b.to(boss_r, 0.0)
            .to(boss_r, top)
            .hex(nut_s, top, top + 0.3 * nut_s)
            .to(stem, top + 0.3 * nut_s)
            .to(stem, top + 0.3 * nut_s + 0.5 * stem)
            .to(0.0, top + 0.3 * nut_s + 0.5 * stem);
        let shape = b.shape(segments(boss_r));
        part.hulls(bands(&shape, &[rb * 0.8, top + 0.3 * nut_s]));
        part.add(slot, &shape);
        let deck = top + 0.3 * nut_s + 0.5 * stem;
        let thick = (2.0 * MM + 0.03 * rb).min(3.5 * MM);
        let handle = part.joint("handle", Joint::revolute("handle", 0, 0, Vec3::Y, Vec3::ZERO, 0.0..FRAC_PI_2).held());
        let (grip, steel) = (slot_on(&mut part, handle, grip), slot_on(&mut part, handle, steel));
        if butterfly {
            let w = 0.9 * rb;
            let outline = crate::mesh::rounded(
                &[
                    Vec2::new(-1.4 * w, -0.45 * w),
                    Vec2::new(-0.3 * w, -0.3 * w),
                    Vec2::new(0.3 * w, -0.3 * w),
                    Vec2::new(1.4 * w, -0.45 * w),
                    Vec2::new(1.4 * w, 0.45 * w),
                    Vec2::new(0.3 * w, 0.3 * w),
                    Vec2::new(-0.3 * w, 0.3 * w),
                    Vec2::new(-1.4 * w, 0.45 * w),
                ],
                &[crate::mesh::Corner::Fillet(0.25 * w); 8],
                true,
            );
            part.add(grip, &mesh::plate(&outline, &[], deck, deck + 2.5 * thick, 0.6 * MM));
            part.hull_on(handle, hull::cuboid(Vec3::new(-1.4 * w, deck, -0.45 * w), Vec3::new(1.4 * w, deck + 2.5 * thick, 0.45 * w)));
        } else {
            let w = 0.32 * rb + 6.0 * MM;
            let reach = 1.25 * len;
            let outline = rounded_rect(Vec2::new(reach + 0.5 * w, w), 0.45 * w)
                .into_iter()
                .map(|p| p + Vec2::new(0.5 * reach - 0.25 * w, 0.0))
                .collect::<Vec<_>>();
            part.add(steel, &mesh::plate(&outline, &[], deck, deck + thick, 0.3 * MM));
            let sleeve = Vec3::new(0.3 * reach, 0.5 * thick + 2.0 * MM, 0.5 * w + 2.0 * MM);
            let at = Affine3A::from_translation(Vec3::new(reach - sleeve.x, deck + 0.5 * thick, 0.0));
            part.add(grip, &rounded_block(sleeve, 0.9 * sleeve.y, 3, &[]).transformed(at));
            part.hull_on(handle, block_hull(sleeve, 0.9 * sleeve.y, at));
            part.hull_on(handle, hull::cuboid(Vec3::new(-0.5 * w, deck, -0.5 * w), Vec3::new(reach, deck + thick, 0.5 * w)));
            let nut = super::lathe::nut_lathe(6, 1.6 * stem, deck + thick, deck + thick + 0.9 * stem, 0.5 * stem);
            part.add(steel, &nut.shape(48));
        }
        part
    }
}

pub fn check_valve(rng: &mut Rng) -> Part {
    CheckValve::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct CheckValve {
    pub pipe: &'static Pipe,
    pub hydraulic: bool,
    pub finish: Finish,
    pub length_scale: f32,
    pub middle: f32,
}

impl CheckValve {
    pub fn sample(rng: &mut Rng) -> Self {
        let pipe = Pipe::sample(rng, 0, 5);
        let hydraulic = rng.chance(0.4);
        let finish = if hydraulic { super::hydraulic_finish(rng) } else { brass_finish(rng) };
        Self { pipe, hydraulic, finish, length_scale: rng.range(&(0.92..1.1)), middle: rng.range(&(1.08..1.18)) }
    }

    pub fn length(&self) -> f32 {
        (2.0 * self.pipe.g * MM + 22.0 * MM) * self.length_scale
    }

    pub fn ports(&self) -> Vec<Port> {
        let (t, name) = (self.pipe.thread(PipeThread::G, false, 0.0, 1.0), self.pipe.designation(PipeThread::G));
        vec![Port::female(Vec3::ZERO, Vec3::NEG_Y, name.clone(), &t), Port::female(Vec3::new(0.0, self.length(), 0.0), Vec3::Y, name, &t)]
    }

    pub fn build(&self, _rng: &mut Rng) -> Part {
        let (pipe, hydraulic) = (self.pipe, self.hydraulic);
        let (finish_name, material) = (self.finish.name, self.finish.material.clone());
        let mut part = Part::new("check_valve", format!("Check valve {} F/F, {finish_name}", pipe.designation(PipeThread::G)));
        let slot = part.material(material);
        let g = pipe.g * MM;
        let len = self.length();
        let s = pipe.hex * MM;
        let mid = s * self.middle;
        let deep = pipe.length * MM;
        let (y0, y1) = (0.0, len);
        let tb = pipe.thread(PipeThread::G, false, y0, -1.0);
        let tt = pipe.thread(PipeThread::G, false, y1, 1.0);
        let (mb, mt) = (Lathe::mouth(&tb, y0), Lathe::mouth(&tt, y1));
        let lh = 0.25 * len;
        let mut l = Lathe::at(mb, y0);
        l.hex(s, y0, y0 + lh);
        if hydraulic {
            l.to(0.5 * mid, y0 + lh).bevel(0.5 * mid, y1 - lh, 0.6 * MM).to(0.5 * s * 0.95, y1 - lh);
        } else {
            l.to(0.5 * s * 0.95, y0 + lh).polygon(8, mid, y0 + lh, y1 - lh, (true, true));
        }
        let bore = 0.35 * g;
        l.hex(s, y1 - lh, y1)
            .to(mt, y1)
            .female(&tt, y1, y1 - deep, mt)
            .to(bore, y1 - deep - 1.0 * MM)
            .to(bore, y0 + deep + 1.0 * MM)
            .female(&tb, y0, y0 + deep, mb);
        let shape = l.shape(segments(0.6 * mid));
        part.hulls(bands(&shape, &[y0, y0 + lh, y1 - lh, y1]));
        part.add(slot, &shape);
        if !hydraulic {
            let a = 0.5 * mid;
            let h = 0.6 * (len - 2.0 * lh);
            let w = 0.45 * a * (PI / 8.0).tan() * 2.0;
            let arrow = [
                Vec2::new(-0.18 * w, -0.5 * h),
                Vec2::new(0.18 * w, -0.5 * h),
                Vec2::new(0.18 * w, 0.15 * h),
                Vec2::new(0.5 * w, 0.15 * h),
                Vec2::new(0.0, 0.5 * h),
                Vec2::new(-0.5 * w, 0.15 * h),
                Vec2::new(-0.18 * w, 0.15 * h),
            ];
            let flat = Affine3A::from_translation(Vec3::new(0.0, 0.5 * len, 0.0)) * Affine3A::from_rotation_y(PI / 8.0);
            part.add(slot, &prism(&arrow, &[], a - 0.1 * MM, a + 0.5 * MM, 0.15 * MM).transformed(flat));
        }
        part.symmetry(if hydraulic { Symmetry::cyclic(Vec3::Y, 6) } else { Symmetry::none() });
        part
    }
}

pub fn needle_valve(rng: &mut Rng) -> Part {
    NeedleValve::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct NeedleValve {
    pub pipe: &'static Pipe,
    pub finish: Finish,
    pub tee: bool,
    pub knob: Material,
    pub length: f32,
    pub height: f32,
}

impl NeedleValve {
    pub fn sample(rng: &mut Rng) -> Self {
        let pipe = Pipe::sample(rng, 0, 4);
        let finish = if rng.chance(0.6) { brass_finish(rng) } else { ("stainless 316", finish::stainless(rng, Grain::U)).into() };
        let tee = rng.chance(0.3);
        let knob = if tee {
            finish.material.clone()
        } else {
            molding(rng, &[Vec3::splat(0.02), Vec3::new(0.02, 0.08, 0.4), Vec3::new(0.5, 0.03, 0.02)])
        };
        Self { pipe, finish, tee, knob, length: rng.range(&(0.9..1.15)), height: rng.range(&(0.55..0.7)) }
    }

    pub fn half(&self) -> Vec3 {
        let s = self.pipe.hex * MM;
        Vec3::new(self.length * s, self.height * s, 0.5 * s + 1.0 * MM)
    }

    pub fn ports(&self) -> Vec<Port> {
        let (t, name, x) = (self.pipe.thread(PipeThread::G, false, 0.0, 1.0), self.pipe.designation(PipeThread::G), self.half().x);
        [Vec3::NEG_X, Vec3::X].iter().map(|&d| Port::female(d * x, d, name.clone(), &t)).collect()
    }

    pub fn build(&self, _rng: &mut Rng) -> Part {
        let (pipe, tee) = (self.pipe, self.tee);
        let finish_name = self.finish.name;
        let mut part = Part::new(
            "needle_valve",
            format!("Needle valve {} F/F, {}, {finish_name}", pipe.designation(PipeThread::G), if tee { "T-bar" } else { "knob" }),
        );
        let slot = part.material(self.finish.material.clone());
        let knob_slot = part.material(self.knob.clone());
        let s = pipe.hex * MM;
        let half = self.half();
        let t = pipe.thread(PipeThread::G, false, 0.0, -1.0);
        let mut holes = Holes::default();
        for n in [Vec3::X, Vec3::NEG_X] {
            holes.push(port(n, n * half.x, &t, pipe.length * MM));
        }
        let round = 0.06 * s;
        holes.add_block(&mut part, slot, half, round, Affine3A::IDENTITY);
        let bs = (0.7 * s / MM).round() * MM;
        let stem = 0.14 * s + 1.0 * MM;
        let y = half.y;
        let mut b = Lathe::at(0.0, y - 1.0 * MM);
        b.to(0.42 * bs, y - 1.0 * MM)
            .hex(bs, y, y + 0.5 * bs)
            .to(0.32 * bs, y + 0.5 * bs)
            .hex(0.6 * bs, y + 0.5 * bs, y + 0.8 * bs)
            .to(0.0, y + 0.8 * bs);
        let shape = b.shape(segments(0.6 * bs));
        part.hulls(bands(&shape, &[y, y + 0.8 * bs]));
        part.add(slot, &shape);
        let top = y + 0.8 * bs + 0.8 * s;
        let (slot, knob_slot, link) = if tee {
            let pitch = if stem < 4.0 * MM { 0.75 * MM } else { 1.0 * MM };
            let link = part.joint("stem", Joint::screw("stem", 0, 0, Vec3::Y, Vec3::ZERO, pitch, -NUT_TURN..NUT_TURN));
            (slot_on(&mut part, link, slot), slot_on(&mut part, link, knob_slot), link)
        } else {
            (slot, knob_slot, 0)
        };
        let mut l = Lathe::at(0.0, y + 0.5 * bs);
        l.to(stem, y + 0.5 * bs).to(stem, top).to(0.0, top);
        part.add(slot, &l.shape(segments(stem)));
        part.hull_on(link, hull::cylinder(stem, y + 0.8 * bs, top));
        if tee {
            let bar = 0.12 * s + 1.0 * MM;
            let at = Affine3A::from_translation(Vec3::new(0.0, top - 1.5 * bar, 0.0)) * along(Vec3::ZERO, Vec3::X);
            let mut l = Lathe::at(0.0, -1.1 * s);
            l.bevel(bar, -1.1 * s, 0.3 * bar).bevel(bar, 1.1 * s, 0.3 * bar).to(0.0, 1.1 * s);
            let shape = l.shape(32);
            for h in bands_at(&shape, &[-1.1 * s, 1.1 * s], at) {
                part.hull_on(link, h);
            }
            part.add(knob_slot, &shape.transformed(at));
        } else {
            let r = 0.55 * s + 2.0 * MM;
            let h = 0.45 * s + 3.0 * MM;
            let mut k = Lathe::at(0.0, top - h);
            k.bevel(r, top - h, 0.15 * r).round(r, top, 0.12 * r).to(0.0, top).ribs(Ribs {
                ridges: 24,
                depth: 0.05 * r,
                y0: top - h,
                y1: top,
                from: 0.9 * r,
            });
            let shape = k.shape(96);
            part.hulls(bands(&shape, &[top - h, top]));
            part.add(knob_slot, &shape);
        }
        part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
        part
    }
}

pub fn solenoid_valve(rng: &mut Rng) -> Part {
    let s = SolenoidValve::sample(rng);
    let mut part = s.build(rng);
    coil_cables(&mut part, &[s.cable_exit()], rng);
    part
}

#[derive(Clone, Debug)]
pub struct SolenoidValve {
    pub pipe: &'static Pipe,
    pub finish: Finish,
    pub voltage: &'static str,
    pub coil_scale: f32,
}

impl SolenoidValve {
    pub fn sample(rng: &mut Rng) -> Self {
        let pipe = Pipe::sample(rng, 0, 5);
        let finish = if rng.chance(0.8) {
            ("brass", finish::brass(rng, Grain::None))
        } else {
            ("stainless 316", finish::stainless(rng, Grain::None))
        }
        .into();
        let voltage = *rng.choose(&["24 V DC", "230 V AC", "24 V AC", "12 V DC"]);
        Self { pipe, finish, voltage, coil_scale: rng.range(&(0.92..1.12)) }
    }

    pub fn half(&self) -> Vec3 {
        let s = self.pipe.hex * MM;
        Vec3::new(0.95 * s + 4.0 * MM, 0.55 * s + 2.0 * MM, 0.55 * s + 2.0 * MM)
    }

    pub fn ports(&self) -> Vec<Port> {
        let (t, name, x) = (self.pipe.thread(PipeThread::G, false, 0.0, 1.0), self.pipe.designation(PipeThread::G), self.half().x);
        [Vec3::NEG_X, Vec3::X].iter().map(|&d| Port::female(d * x, d, name.clone(), &t)).collect()
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let pipe = self.pipe;
        let (finish_name, voltage) = (self.finish.name, self.voltage);
        let mut part = Part::new(
            "solenoid_valve",
            format!("2/2-way solenoid valve {}, {voltage}, {finish_name} body", pipe.designation(PipeThread::G)),
        );
        let body = part.material(self.finish.material.clone());
        let coil = part.material(black_molding(rng));
        let plug_c = if rng.chance(0.6) { Vec3::splat(0.02) } else { Vec3::new(0.3, 0.32, 0.33) };
        let plug = part.material(finish::molded(rng, plug_c));
        let steel = part.material(finish::stainless(rng, Grain::U));
        let half = self.half();
        let t = pipe.thread(PipeThread::G, false, 0.0, -1.0);
        let mut holes = Holes::default();
        for n in [Vec3::X, Vec3::NEG_X] {
            holes.push(port(n, n * half.x, &t, pipe.length * MM));
        }
        holes.add_block(&mut part, body, half, 0.3 * half.y, Affine3A::IDENTITY);
        let (c, coil_y) = self.coil();
        let bonnet = 0.75 * c;
        let tube_r = 0.22 * c;
        let y = half.y;
        let mut b = Lathe::at(0.0, y - 1.0 * MM);
        b.to(0.42 * bonnet, y - 1.0 * MM)
            .hex(bonnet, y, y + 0.3 * bonnet)
            .to(tube_r, y + 0.3 * bonnet)
            .to(tube_r, y + 0.3 * bonnet + 1.3 * c)
            .to(0.0, y + 0.3 * bonnet + 1.3 * c);
        part.add(steel, &b.shape(segments(0.6 * bonnet)));
        part.hulls(bands(&b.shape(48), &[y, y + 0.3 * bonnet]));
        let coil_half = Vec3::new(0.5 * c, 0.55 * c, 0.5 * c);
        let link = part.joint("coil", Joint::revolute("coil", 0, 0, Vec3::Y, Vec3::ZERO, -PI..PI).held());
        let (coil, plug, screw) = (slot_on(&mut part, link, coil), slot_on(&mut part, link, plug), slot_on(&mut part, link, steel));
        part.add(coil, &rounded_block(coil_half, 0.12 * c, 3, &[]).transformed(up(coil_y)));
        part.hull_on(link, block_hull(coil_half, 0.12 * c, up(coil_y)));
        let nut_y = coil_y + coil_half.y;
        let mut n = Lathe::at(tube_r, nut_y);
        n.to(0.32 * c, nut_y).bevel(0.32 * c, nut_y + 0.2 * c, 0.04 * c).to(tube_r, nut_y + 0.2 * c).to(tube_r, nut_y).ribs(Ribs {
            ridges: 36,
            depth: 0.01 * c,
            y0: nut_y,
            y1: nut_y + 0.2 * c,
            from: 0.3 * c,
        });
        part.add(steel, &n.shape(144));
        part.hull(hull::cylinder(0.32 * c, nut_y, nut_y + 0.2 * c));
        din_plug(&mut part, plug, screw, self.plug_at());
        part
    }

    fn coil(&self) -> (f32, f32) {
        let s = self.pipe.hex * MM;
        let c = (30.0 * MM).max(1.2 * s) * self.coil_scale;
        (c, self.half().y + 0.3 * 0.75 * c + 0.55 * c + 1.0 * MM)
    }

    fn plug_at(&self) -> Affine3A {
        let (c, coil_y) = self.coil();
        along(Vec3::new(0.0, coil_y, 0.5 * c), Vec3::Z)
    }

    pub fn cable_exit(&self) -> CableExit {
        din_plug_exit(self.plug_at())
    }
}

pub(super) fn molding(rng: &mut Rng, colors: &[Vec3]) -> rrender_model::Material {
    let c = *rng.choose(colors);
    finish::molded(rng, c)
}

pub(super) fn black_molding(rng: &mut Rng) -> rrender_model::Material {
    let c = Vec3::splat(rng.range(&(0.015..0.04)));
    finish::molded(rng, c)
}
