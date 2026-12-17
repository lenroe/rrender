use std::f32::consts::{FRAC_PI_2, PI};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;

use super::block::{BlockOpening, block_hull, counterbore, plain, port, rounded_block};
use super::lathe::{Flats, Lathe, Thread, bands_at, nut_lathe, segments, up};
use super::{NUT_TURN, PIPES, PipeThread, Port, slot_on};
use crate::detail::Detail;
use crate::families::screws::{CapScrew, SetScrew};
use crate::finish::{self, Grain};
use crate::mesh::{self, along, circle_at, segments_for, tube};
use crate::metric::{MM, Metric};
use crate::{Joint, Part, hull};

#[derive(Clone, Debug)]
pub struct CylinderFinish {
    pub body: Material,
    pub caps: Material,
    pub rod: Material,
}

impl CylinderFinish {
    pub fn pneumatic(rng: &mut Rng) -> Self {
        let body = finish::anodized(rng, None);
        let caps = match rng.below(10) {
            0..=5 => finish::anodized(rng, None),
            6..=7 => finish::anodized(rng, Some(Vec3::splat(0.03))),
            _ => {
                let c = finish::machine_color(rng);
                finish::paint(rng, c)
            }
        };
        let rod = if rng.chance(0.6) { finish::chrome(rng) } else { finish::stainless(rng, Grain::U) };
        Self { body, caps, rod }
    }

    pub fn mini(rng: &mut Rng) -> Self {
        let body = finish::stainless(rng, Grain::U);
        let caps = finish::aluminium(rng, Grain::U);
        Self { body, caps, rod: finish::stainless(rng, Grain::U) }
    }

    pub fn hydraulic(rng: &mut Rng) -> Self {
        let color = if rng.chance(0.2) { Vec3::splat(0.03) } else { finish::machine_color(rng) };
        let paint = finish::paint(rng, color);
        Self { body: paint.clone(), caps: paint, rod: finish::chrome(rng) }
    }

    fn slots(&self, part: &mut Part, rng: &mut Rng) -> Slots {
        Slots {
            body: part.material(self.body.clone()),
            caps: part.material(self.caps.clone()),
            rod: part.material(self.rod.clone()),
            steel: part.material(finish::zinc_plated(rng)),
            rubber: part.material(finish::black_rubber(rng)),
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct RodThread {
    pub female: bool,
    pub nut: Option<f32>,
}

impl RodThread {
    pub fn sample(rng: &mut Rng) -> Self {
        let female = rng.chance(0.2);
        let nut = rng.chance(0.6).then(|| rng.range(&(0.1..0.9)));
        Self { female, nut }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Pivot {
    pub at: Vec3,
    pub axis: Vec3,
    pub d: f32,
}

fn nearest<T>(sizes: &'static [T], value: f32, key: impl Fn(&T) -> f32) -> &'static T {
    sizes.iter().min_by(|a, b| (key(a) - value).abs().total_cmp(&(key(b) - value).abs())).expect("a size")
}

fn stroke(rng: &mut Rng, max: f32) -> f32 {
    const STROKES: [f32; 12] = [10.0, 20.0, 25.0, 40.0, 50.0, 80.0, 100.0, 125.0, 160.0, 200.0, 250.0, 320.0];
    let weights = [1.0, 1.5, 2.5, 2.0, 3.0, 2.0, 2.5, 1.2, 1.2, 0.8, 0.5, 0.3];
    let n = STROKES.iter().filter(|&&s| s <= max).count().max(1);
    STROKES[rng.weighted_index(&weights[..n])]
}

fn rod_link(part: &mut Part, slot: usize, r: f32, y0: f32, y1: f32, stroke: f32) -> usize {
    let link = part.joint("rod", Joint::prismatic("stroke", 0, 0, Vec3::Y, 0.0..stroke).held());
    let slot = slot_on(part, link, slot);
    let mut l = Lathe::at(0.0, y0);
    l.to(r, y0).to(r, y1).to(0.0, y1);
    part.add(slot, &l.shape(segments(r)));
    part.hull_on(link, hull::cylinder(r, y0, y1));
    link
}

#[allow(clippy::too_many_arguments)]
fn rod(part: &mut Part, s: &Slots, r: f32, y0: f32, y1: f32, face: f32, kk: &Thread, length: f32, stroke: f32, kind: RodThread) {
    let sw = (2.0 * r * 0.84 / MM).round() * MM;
    let female = kind.female && kk.d < 1.6 * r;
    let flats = y1 - 0.9 * sw - 2.0 * MM;
    let link = rod_link(part, s.rod, r, y0, flats, stroke);
    let end = part.joint("rod_end", Joint::revolute("rod_turn", link, 0, Vec3::Y, Vec3::new(0.0, y1, 0.0), -PI..PI).held());
    let rod = slot_on(part, end, s.rod);
    let mut l = Lathe::at(0.0, flats);
    l.to(r, flats).flats(Flats { sides: 2, apothem: 0.5 * sw, y0: flats, y1: y1 - 2.0 * MM, phase: 0.0, reach: f32::INFINITY });
    let segs = segments(r);
    if female {
        let t = Thread { gauge_y: y1, ..*kk };
        let mouth = Lathe::mouth(&t, y1);
        let deep = y1 - 1.6 * kk.d;
        l.bevel(r, y1, 0.08 * r).to(mouth, y1).female(&t, y1, deep, mouth).to(0.0, deep - 0.3 * kk.d);
        part.add(rod, &l.shape(segs));
    } else {
        let tip = y1 + length;
        l.bevel(r, y1, 0.06 * r).to(kk.minor(y1) - 0.2 * kk.pitch, y1).male(kk, y1, tip).to(0.0, tip);
        part.add(rod, &l.shape(segs));
        part.hull_on(end, hull::cylinder(0.5 * kk.d, y1, tip));
        if let Some(u) = kind.nut {
            let h = 0.5 * kk.d;
            let hex = crate::metric::SIZES.iter().find(|s| s.d >= kk.d / MM).map_or(1.6 * kk.d, |s| s.hex * MM);
            let at = y1 + u * (length - h).max(0.0);
            let screw = Joint::screw("rod_nut", end, 0, Vec3::Y, Vec3::new(0.0, at, 0.0), kk.pitch, -NUT_TURN..NUT_TURN);
            let nut = part.joint("rod_nut", screw);
            let slot = slot_on(part, nut, s.steel);
            part.add(slot, &nut_lathe(6, hex, at, at + h, 0.5 * kk.d).shape(segments(0.6 * hex)));
            part.hull_on(nut, hull::hex_prism(hex, at, at + h, 0.0));
        }
    }
    part.hull_on(end, hull::cylinder(r, flats.max(face + 0.5 * MM), y1));
}

fn profile_outline(side: f32, slots: &[f32]) -> Vec<Vec2> {
    let h = 0.5 * side;
    let rc = 0.08 * side;
    let (open, inner, lip, deep) = (3.6 * MM, 5.4 * MM, 1.2 * MM, 4.0 * MM);
    let mut edge = Vec::new();
    edge.push(Vec2::new(-h + rc, -h));
    for &x in slots {
        edge.extend([
            Vec2::new(x - 0.5 * open, -h),
            Vec2::new(x - 0.5 * open, -h + lip),
            Vec2::new(x - 0.5 * inner, -h + lip + 0.6 * MM),
            Vec2::new(x - 0.5 * inner, -h + deep),
            Vec2::new(x + 0.5 * inner, -h + deep),
            Vec2::new(x + 0.5 * inner, -h + lip + 0.6 * MM),
            Vec2::new(x + 0.5 * open, -h + lip),
            Vec2::new(x + 0.5 * open, -h),
        ]);
    }
    for k in 0..=4 {
        let a = -FRAC_PI_2 + FRAC_PI_2 * k as f32 / 4.0;
        edge.push(Vec2::new(h - rc, -h + rc) + Vec2::from_angle(a) * rc);
    }
    (0..4).flat_map(|q| edge.iter().map(move |p| Vec2::from_angle(FRAC_PI_2 * q as f32).rotate(*p))).collect()
}

#[derive(Clone, Copy, Debug)]
pub struct Iso15552 {
    pub bore: f32,
    pub square: f32,
    pub rod: f32,
    pub kk: (f32, f32),
    pub port: usize,
    pub tg: f32,
    pub mount: f32,
    pub boss: f32,
    pub wh: f32,
    pub base: f32,
}

#[allow(clippy::too_many_arguments)]
const fn iso15552(
    bore: f32,
    square: f32,
    rod: f32,
    kk: (f32, f32),
    port: usize,
    tg: f32,
    mount: f32,
    boss: f32,
    wh: f32,
    base: f32,
) -> Iso15552 {
    Iso15552 { bore, square, rod, kk, port, tg, mount, boss, wh, base }
}

pub const ISO_15552: [Iso15552; 7] = [
    iso15552(32.0, 45.0, 12.0, (10.0, 1.25), 0, 32.5, 6.0, 30.0, 26.0, 94.0),
    iso15552(40.0, 52.0, 16.0, (12.0, 1.25), 1, 38.0, 6.0, 35.0, 30.0, 105.0),
    iso15552(50.0, 65.0, 20.0, (16.0, 1.5), 1, 46.5, 8.0, 40.0, 37.0, 106.0),
    iso15552(63.0, 75.0, 20.0, (16.0, 1.5), 2, 56.5, 8.0, 45.0, 37.0, 121.0),
    iso15552(80.0, 95.0, 25.0, (20.0, 1.5), 2, 72.0, 10.0, 45.0, 46.0, 128.0),
    iso15552(100.0, 115.0, 25.0, (20.0, 1.5), 3, 89.0, 10.0, 55.0, 51.0, 138.0),
    iso15552(125.0, 140.0, 32.0, (27.0, 2.0), 3, 110.0, 12.0, 60.0, 65.0, 160.0),
];

struct Slots {
    body: usize,
    caps: usize,
    rod: usize,
    steel: usize,
    rubber: usize,
}

fn boss(part: &mut Part, s: &Slots, y: f32, boss_r: f32, rod_r: f32, h: f32) {
    let ring = rod_r + 0.08 * rod_r + 1.0 * MM;
    let mut b = Lathe::at(ring, y - 0.5 * MM);
    b.to(boss_r, y - 0.5 * MM).bevel(boss_r, y + h, 0.25 * h).bevel(ring, y + h, 0.2 * MM).to(ring, y - 0.5 * MM);
    part.add(s.caps, &b.shape(segments(boss_r)));
    let mut w = Lathe::at(rod_r + 0.02 * MM, y);
    w.to(ring + 0.02 * MM, y)
        .to(ring + 0.02 * MM, y + h - 0.4 * MM)
        .round(rod_r + 0.3 * MM, y + h - 0.1 * MM, 0.3 * MM)
        .to(rod_r + 0.02 * MM, y);
    part.add(s.rubber, &w.shape(segments(ring)));
    part.hull(hull::cylinder(boss_r, y, y + h));
}

fn cushion(part: &mut Part, slot: usize, o: &BlockOpening, rng: &mut Rng) {
    let size = crate::metric::SIZES.iter().rev().find(|m| 0.5 * m.d * MM <= o.radius).unwrap_or(&crate::metric::SIZES[0]);
    let screw = SetScrew::cup(size, size.d.max(3.0)).shape(Detail::Hidden, rng);
    part.add(slot, &screw.transformed(o.frame() * up(-0.8 * MM)));
}

pub fn pneumatic_cylinder(rng: &mut Rng) -> Part {
    PneumaticCylinder::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct PneumaticCylinder {
    pub size: &'static Iso15552,
    pub stroke: f32,
    pub tie_rods: bool,
    pub square_scale: f32,
    pub cap_ratio: f32,
    pub rod_thread: RodThread,
    pub finish: CylinderFinish,
}

impl PneumaticCylinder {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = &ISO_15552[rng.weighted_index(&[3.0, 3.0, 2.5, 2.0, 1.0, 0.6, 0.3])];
        let tie_rods = rng.chance(0.3);
        let stroke = stroke(rng, (300.0 - size.base - size.wh).max(25.0));
        let finish = CylinderFinish::pneumatic(rng);
        let square_scale = rng.range(&(0.98..1.04));
        let cap_ratio = rng.range(&(0.21..0.27));
        Self { size, stroke, tie_rods, square_scale, cap_ratio, rod_thread: RodThread::sample(rng), finish }
    }

    pub fn new(bore: f32, stroke: f32, rng: &mut Rng) -> Self {
        Self { size: nearest(&ISO_15552, bore, |s| s.bore), stroke, ..Self::sample(rng) }
    }

    pub fn square(&self) -> f32 {
        self.size.square * MM * self.square_scale
    }

    pub fn cap(&self) -> f32 {
        self.cap_ratio * self.size.base * MM
    }

    pub fn length(&self) -> f32 {
        (self.size.base + self.stroke) * MM
    }

    pub fn rod_end(&self) -> f32 {
        self.length() + self.size.wh * MM
    }

    pub fn kk(&self) -> Thread {
        Thread::metric(self.size.kk.0, self.size.kk.1)
    }

    pub fn rod_diameter(&self) -> f32 {
        self.size.rod * MM
    }

    pub fn boss(&self) -> (f32, f32) {
        (self.size.boss * MM, 3.0 * MM + 0.02 * self.square())
    }

    pub fn ports(&self) -> Vec<Port> {
        let (e, cap) = (self.square(), self.cap());
        let pipe = &PIPES[self.size.port];
        let t = pipe.thread(PipeThread::G, false, 0.0, -1.0);
        [0.5 * cap, self.length() - 0.5 * cap]
            .iter()
            .map(|&y| Port::female(Vec3::new(-0.08 * e, y, 0.5 * e), Vec3::Z, pipe.designation(PipeThread::G), &t))
            .collect()
    }

    pub fn mounting_threads(&self) -> Vec<Port> {
        let tg = 0.5 * self.size.tg * MM;
        let t = Thread::metric(self.size.mount, crate::metric::size(self.size.mount).map_or(1.0, |m| m.pitch));
        let name = format!("M{}", self.size.mount);
        let mut ports = Vec::new();
        for (y, dir) in [(0.0, Vec3::NEG_Y), (self.length(), Vec3::Y)] {
            for (x, z) in [(-tg, -tg), (tg, -tg), (tg, tg), (-tg, tg)] {
                let at = Vec3::new(x, y, z);
                ports.push(if self.tie_rods { Port::male(at, dir, name.clone(), &t) } else { Port::female(at, dir, name.clone(), &t) });
            }
        }
        ports
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let size = self.size;
        let (bore, stroke, tie_rods) = (size.bore, self.stroke, self.tie_rods);
        let mut part = Part::new(
            "pneumatic_cylinder",
            format!(
                "ISO 15552 Ø{bore}×{stroke} {}, {}",
                if tie_rods { "tie-rod" } else { "profile" },
                PIPES[size.port].designation(PipeThread::G)
            ),
        );
        let s = self.finish.slots(&mut part, rng);
        let (e, tg, wh, base) = (self.square(), 0.5 * size.tg * MM, size.wh * MM, size.base * MM);
        let cap = self.cap();
        let barrel = base - 2.0 * cap + stroke * MM;
        let front = 2.0 * cap + barrel;
        let (port_i, boss_d, rod_d, kk) = (size.port, size.boss, size.rod, size.kk);
        let thread = PIPES[port_i].thread(PipeThread::G, false, 0.0, -1.0);
        let mount = Thread::metric(size.mount, crate::metric::size(size.mount).map_or(1.0, |m| m.pitch));
        let round = 0.05 * e;

        for (center, outward) in [(0.5 * cap, -1.0f32), (front - 0.5 * cap, 1.0)] {
            let half = Vec3::new(0.5 * e, 0.5 * cap, 0.5 * e);
            let mut openings = Vec::new();
            let mut linings = Vec::new();
            let (o, l) = port(Vec3::Z, Vec3::new(-0.08 * e, 0.0, half.z), &thread, PIPES[port_i].length * MM);
            openings.push(o);
            linings.push(l);
            let (o, l) = plain(Vec3::Z, Vec3::new(0.3 * e, 0.0, half.z), 2.2 * MM + 0.02 * e, 4.0 * MM);
            cushion(&mut part, s.steel, &BlockOpening { center: o.center + Vec3::new(0.0, center, 0.0), ..o }, rng);
            openings.push(o);
            linings.push(l);
            if !tie_rods {
                for (x, z) in [(-tg, -tg), (tg, -tg), (tg, tg), (-tg, tg)] {
                    let (o, l) = port(Vec3::Y * outward, Vec3::new(x, half.y * outward, z), &mount, 1.6 * mount.d);
                    openings.push(o);
                    linings.push(l);
                }
            }
            let at = up(center);
            part.add(s.caps, &rounded_block(half, round, 3, &openings).transformed(at));
            for l in linings {
                part.add(s.caps, &l.transformed(at));
            }
            part.hull(block_hull(half, round, at));
        }

        if tie_rods {
            let rb = 0.5 * bore * MM + 2.0 * MM + 0.02 * bore * MM;
            let mut b = Lathe::at(0.0, cap - 1.0 * MM);
            b.to(rb, cap - 1.0 * MM).to(rb, front - cap + 1.0 * MM).to(0.0, front - cap + 1.0 * MM);
            part.add(s.body, &b.shape(segments(rb)));
            part.hull(hull::cylinder(rb, cap, front - cap));
            let size = Metric::of(mount.d / MM);
            let (hex, nut_h) = (size.hex * MM, size.nut * MM);
            let over = nut_h + 2.0 * mount.pitch;
            for (x, z) in [(-tg, -tg), (tg, -tg), (tg, tg), (-tg, tg)] {
                let at = Affine3A::from_translation(Vec3::new(x, 0.0, z));
                let mut r = Lathe::at(0.0, -over);
                r.male(&mount, 0.0, -over)
                    .to(0.5 * mount.d * 0.98, 0.0)
                    .to(0.5 * mount.d * 0.98, front)
                    .male(&mount, front, front + over)
                    .to(0.0, front + over);
                part.add(s.steel, &r.shape(segments(0.5 * mount.d)).transformed(at));
                for (y0, y1) in [(-nut_h, 0.0), (front, front + nut_h)] {
                    part.add(s.steel, &nut_lathe(6, hex, y0, y1, 0.5 * mount.d).shape(segments(0.6 * hex)).transformed(at));
                    part.hull(hull::transformed(&hull::hex_prism(hex, y0, y1, 0.0), at));
                }
            }
        } else {
            let slots = [-0.22 * e, 0.22 * e];
            part.add(s.body, &mesh::plate(&profile_outline(0.97 * e, &slots), &[], cap - 0.2 * MM, front - cap + 0.2 * MM, 0.3 * MM));
            part.hull(hull::cuboid(Vec3::new(-0.485 * e, cap, -0.485 * e), Vec3::new(0.485 * e, front - cap, 0.485 * e)));
        }

        let rod_r = 0.5 * rod_d * MM;
        let boss_h = 3.0 * MM + 0.02 * e;
        boss(&mut part, &s, front, 0.5 * boss_d * MM, rod_r, boss_h);
        let kk = Thread::metric(kk.0, kk.1);
        rod(&mut part, &s, rod_r, cap + 2.0 * MM, front + wh, front + boss_h, &kk, 2.0 * kk.d, stroke * MM, self.rod_thread);
        part
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Iso21287 {
    pub bore: f32,
    pub square: f32,
    pub rod: f32,
    pub kk: (f32, f32),
    pub port: Option<usize>,
    pub base: f32,
}

const fn iso21287(bore: f32, square: f32, rod: f32, kk: (f32, f32), port: Option<usize>, base: f32) -> Iso21287 {
    Iso21287 { bore, square, rod, kk, port, base }
}

pub const ISO_21287: [Iso21287; 8] = [
    iso21287(20.0, 37.0, 10.0, (8.0, 1.25), None, 37.0),
    iso21287(25.0, 42.0, 10.0, (8.0, 1.25), None, 39.0),
    iso21287(32.0, 50.0, 12.0, (10.0, 1.25), Some(0), 44.0),
    iso21287(40.0, 58.0, 12.0, (10.0, 1.25), Some(0), 45.0),
    iso21287(50.0, 69.0, 16.0, (12.0, 1.25), Some(0), 45.0),
    iso21287(63.0, 82.0, 16.0, (12.0, 1.25), Some(0), 49.0),
    iso21287(80.0, 99.0, 20.0, (16.0, 1.5), Some(1), 54.0),
    iso21287(100.0, 117.0, 25.0, (20.0, 1.5), Some(1), 67.0),
];

pub fn compact_cylinder(rng: &mut Rng) -> Part {
    CompactCylinder::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct CompactCylinder {
    pub size: &'static Iso21287,
    pub stroke: f32,
    pub square_scale: f32,
    pub length_scale: f32,
    pub screws: bool,
    pub rod_thread: RodThread,
    pub finish: CylinderFinish,
}

impl CompactCylinder {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = &ISO_21287[rng.weighted_index(&[2.0, 2.5, 3.0, 2.5, 2.0, 1.5, 0.8, 0.5])];
        let stroke = stroke(rng, 80.0);
        let finish = CylinderFinish::pneumatic(rng);
        let (square_scale, length_scale) = (rng.range(&(0.97..1.04)), rng.range(&(0.95..1.08)));
        let screws = rng.chance(0.5);
        Self { size, stroke, square_scale, length_scale, screws, rod_thread: RodThread::sample(rng), finish }
    }

    pub fn new(bore: f32, stroke: f32, rng: &mut Rng) -> Self {
        Self { size: nearest(&ISO_21287, bore, |s| s.bore), stroke, ..Self::sample(rng) }
    }

    pub fn half(&self) -> Vec3 {
        let a = self.size.square * MM * self.square_scale;
        Vec3::new(0.5 * a, 0.5 * (self.size.base * self.length_scale + self.stroke) * MM, 0.5 * a)
    }

    pub fn rod_end(&self) -> f32 {
        self.half().y + (6.0 + 0.1 * self.size.bore) * MM
    }

    pub fn kk(&self) -> Thread {
        Thread::metric(self.size.kk.0, self.size.kk.1)
    }

    pub fn rod_diameter(&self) -> f32 {
        self.size.rod * MM
    }

    fn port_thread(&self) -> (Thread, String) {
        match self.size.port {
            Some(p) => (PIPES[p].thread(PipeThread::G, false, 0.0, -1.0), PIPES[p].designation(PipeThread::G)),
            None => (Thread::metric(5.0, 0.8), "M5".to_string()),
        }
    }

    pub fn ports(&self) -> Vec<Port> {
        let (t, name) = self.port_thread();
        let half = self.half();
        let y = half.y - Lathe::mouth(&t, 0.0) - 3.0 * MM;
        [-y, y].iter().map(|&y| Port::female(Vec3::new(0.0, y, half.z), Vec3::Z, name.clone(), &t)).collect()
    }

    pub fn screw(&self) -> &'static crate::metric::Metric {
        let d = if self.size.bore <= 40.0 {
            5.0
        } else if self.size.bore <= 63.0 {
            6.0
        } else {
            8.0
        };
        Metric::of(d)
    }

    pub fn mounting_threads(&self) -> Vec<Port> {
        let (half, m) = (self.half(), self.screw());
        let tg = 0.62 * half.x;
        let t = Thread::metric(m.d, m.pitch);
        [(-tg, -tg), (tg, -tg), (tg, tg), (-tg, tg)]
            .iter()
            .map(|&(x, z)| Port::female(Vec3::new(x, half.y, z), Vec3::Y, m.name(), &t))
            .collect()
    }

    pub fn rear_counterbores(&self) -> Vec<Vec3> {
        let half = self.half();
        let tg = 0.62 * half.x;
        [(-tg, -tg), (tg, -tg), (tg, tg), (-tg, tg)].iter().map(|&(x, z)| Vec3::new(x, -half.y, z)).collect()
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (bore, rod_d, kk, stroke) = (self.size.bore, self.size.rod, self.size.kk, self.stroke);
        let (thread, port_name) = self.port_thread();
        let mut part = Part::new("compact_cylinder", format!("ISO 21287 Ø{bore}×{stroke}, {port_name}"));
        let s = self.finish.slots(&mut part, rng);
        let half = self.half();
        let a = 2.0 * half.x;
        let round = 0.06 * a;
        let tg = 0.31 * a;
        let screw_size = self.screw();
        let mount = Thread::metric(screw_size.d, screw_size.pitch);
        let cap_r = 0.45 * bore * MM;
        let rod_r = 0.5 * rod_d * MM;

        let mut openings = Vec::new();
        let mut linings = Vec::new();
        let port_y = half.y - Lathe::mouth(&thread, 0.0) - 3.0 * MM;
        for y in [-port_y, port_y] {
            let (o, l) = port(Vec3::Z, Vec3::new(0.0, y, half.z), &thread, 8.0 * MM);
            openings.push(o);
            linings.push(l);
        }
        for (x, z) in [(-tg, -tg), (tg, -tg), (tg, tg), (-tg, tg)] {
            let (o, l) = port(Vec3::Y, Vec3::new(x, half.y, z), &mount, 1.5 * mount.d);
            openings.push(o);
            linings.push(l);
            let (o, l) = counterbore(Vec3::NEG_Y, Vec3::new(x, -half.y, z), 0.5 * screw_size.socket_head * MM + 0.4 * MM, 4.0 * MM);
            openings.push(o);
            linings.push(l);
        }
        for (y, n) in [(half.y, Vec3::Y), (-half.y, Vec3::NEG_Y)] {
            let o = super::block::opening(n, Vec3::new(0.0, y, 0.0), cap_r);
            let sunk = 1.2 * MM;
            let mut l = Lathe::at(cap_r, 0.0);
            if n.y > 0.0 {
                l.to(cap_r, -sunk).to(rod_r + 1.2 * MM, -sunk).to(rod_r + 1.2 * MM, -sunk - 3.0 * MM).to(0.0, -sunk - 3.0 * MM);
                let mut w = Lathe::at(rod_r + 0.02 * MM, -sunk - 1.0 * MM);
                w.to(rod_r + 1.22 * MM, -sunk - 1.0 * MM).to(rod_r + 1.22 * MM, -sunk + 0.2 * MM).to(rod_r + 0.02 * MM, -sunk + 0.4 * MM);
                part.add(s.rubber, &w.shape(o.segments).transformed(o.frame()));
            } else {
                l.to(cap_r, -sunk).to(0.0, -sunk);
            }
            linings.push(l.shape(o.segments).transformed(o.frame()));
            let clip = tube(cap_r - 1.2 * MM - 0.02 * cap_r, cap_r - 0.05 * MM, -sunk, -sunk + 0.6 * MM, 0.1 * MM, o.segments);
            part.add(s.steel, &clip.transformed(o.frame()));
            openings.push(o);
        }
        part.add(s.body, &rounded_block(half, round, 3, &openings));
        for l in linings {
            part.add(s.body, &l);
        }
        part.hull(block_hull(half, round, Affine3A::IDENTITY));
        if self.screws {
            for (x, z) in [(-tg, -tg), (tg, -tg), (tg, tg), (-tg, tg)] {
                let head = CapScrew::black(screw_size, 2.0 * screw_size.d).head(Detail::Hidden, rng);
                let at = along(Vec3::new(x, -half.y + 4.0 * MM - screw_size.socket_height * MM, z), Vec3::NEG_Y);
                part.add(s.steel, &head.transformed(at * up(-screw_size.socket_height * MM)));
            }
        }
        let kk = Thread::metric(kk.0, kk.1);
        let out = (6.0 + 0.1 * bore) * MM;
        let y0 = half.y - 6.0 * MM - stroke * MM;
        rod(&mut part, &s, rod_r, y0, half.y + out, half.y, &kk, 1.8 * kk.d, stroke * MM, self.rod_thread);
        part
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Iso6432 {
    pub bore: f32,
    pub rod: f32,
    pub kk: (f32, f32),
    pub nose: (f32, f32),
    pub g18: bool,
}

const fn iso6432(bore: f32, rod: f32, kk: (f32, f32), nose: (f32, f32), g18: bool) -> Iso6432 {
    Iso6432 { bore, rod, kk, nose, g18 }
}

pub const ISO_6432: [Iso6432; 6] = [
    iso6432(8.0, 4.0, (4.0, 0.7), (12.0, 1.25), false),
    iso6432(10.0, 4.0, (4.0, 0.7), (12.0, 1.25), false),
    iso6432(12.0, 6.0, (6.0, 1.0), (16.0, 1.5), false),
    iso6432(16.0, 6.0, (6.0, 1.0), (16.0, 1.5), false),
    iso6432(20.0, 8.0, (8.0, 1.25), (22.0, 1.5), true),
    iso6432(25.0, 10.0, (10.0, 1.25), (22.0, 1.5), true),
];

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum MiniRear {
    Eye,
    Nose,
    Plain,
}

fn port_boss(part: &mut Part, slot: usize, t: &Thread, proud: f32, sink: f32, at: Affine3A) {
    let mouth = Lathe::mouth(t, proud);
    let r = mouth + 1.2 * MM;
    let mut l = Lathe::at(mouth, -sink);
    l.to(r, -sink).bevel(r, proud, 0.3 * MM).to(mouth, proud).female(&Thread { gauge_y: proud, ..*t }, proud, proud - 3.0 * MM, mouth);
    let drill = l.last().x;
    l.to(drill, -sink).to(mouth, -sink);
    part.add(slot, &l.shape(segments(r)).transformed(at));
    part.hull(hull::transformed(&hull::cylinder(r, 0.0, proud), at));
}

pub fn mini_cylinder(rng: &mut Rng) -> Part {
    MiniCylinder::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct MiniCylinder {
    pub size: &'static Iso6432,
    pub stroke: f32,
    pub rear: MiniRear,
    pub cap_scale: f32,
    pub rod_thread: RodThread,
    pub finish: CylinderFinish,
}

impl MiniCylinder {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = &ISO_6432[rng.weighted_index(&[1.5, 2.0, 2.5, 3.0, 2.5, 2.0])];
        let stroke = stroke(rng, 200.0);
        let rear = *rng.choose(&[MiniRear::Eye, MiniRear::Eye, MiniRear::Nose, MiniRear::Plain]);
        let finish = CylinderFinish::mini(rng);
        Self { size, stroke, rear, cap_scale: rng.range(&(0.9..1.15)), rod_thread: RodThread::sample(rng), finish }
    }

    pub fn new(bore: f32, stroke: f32, rng: &mut Rng) -> Self {
        Self { size: nearest(&ISO_6432, bore, |s| s.bore), stroke, ..Self::sample(rng) }
    }

    pub fn nose_thread(&self) -> Thread {
        Thread::metric(self.size.nose.0, self.size.nose.1)
    }

    fn barrel_radius(&self) -> f32 {
        0.5 * self.size.bore * MM + 0.6 * MM
    }

    pub fn cap_radius(&self) -> f32 {
        (self.barrel_radius() + 2.5 * MM).max(0.5 * self.nose_thread().d + 1.5 * MM)
    }

    pub fn cap(&self) -> f32 {
        (0.6 * self.size.bore + 6.0) * MM * self.cap_scale
    }

    pub fn front(&self) -> f32 {
        2.0 * self.cap() + (self.stroke + 0.6 * self.size.bore + 10.0) * MM
    }

    pub fn nose_length(&self) -> f32 {
        0.8 * self.nose_thread().d + 4.0 * MM
    }

    pub fn noses(&self) -> Vec<Port> {
        let t = self.nose_thread();
        let name = format!("M{}×{}", self.size.nose.0, self.size.nose.1);
        let mut v = vec![Port::male(Vec3::new(0.0, self.front(), 0.0), Vec3::Y, name.clone(), &t)];
        if self.rear == MiniRear::Nose {
            v.push(Port::male(Vec3::ZERO, Vec3::NEG_Y, name, &t));
        }
        v
    }

    pub fn rod_end(&self) -> f32 {
        self.front() + self.nose_length() + (8.0 + 0.4 * self.size.bore) * MM
    }

    pub fn kk(&self) -> Thread {
        Thread::metric(self.size.kk.0, self.size.kk.1)
    }

    pub fn rod_diameter(&self) -> f32 {
        self.size.rod * MM
    }

    fn port_thread(&self) -> (Thread, String) {
        if self.size.g18 {
            (PIPES[0].thread(PipeThread::G, false, 0.0, -1.0), PIPES[0].designation(PipeThread::G))
        } else {
            (Thread::metric(5.0, 0.8), "M5".into())
        }
    }

    pub fn ports(&self) -> Vec<Port> {
        let (t, name) = self.port_thread();
        let z = self.cap_radius() + 1.0 * MM;
        [0.5 * self.cap(), self.front() - 0.5 * self.cap()]
            .iter()
            .map(|&y| Port::female(Vec3::new(0.0, y, z), Vec3::Z, name.clone(), &t))
            .collect()
    }

    pub fn pivot(&self) -> Option<Pivot> {
        let r_c = self.cap_radius();
        let hole = (0.25 * r_c).max(2.0 * MM);
        let reach = 2.4 * hole + 0.6 * r_c;
        (self.rear == MiniRear::Eye).then(|| Pivot { at: Vec3::new(0.0, 0.5 * MM - reach + 0.75 * r_c, 0.0), axis: Vec3::Z, d: 2.0 * hole })
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (bore, rod_d, rod_t, stroke) = (self.size.bore, self.size.rod, self.size.kk, self.stroke);
        let rear = match self.rear {
            MiniRear::Eye => "eye",
            MiniRear::Nose => "nose",
            MiniRear::Plain => "plain",
        };
        let (thread, _) = self.port_thread();
        let mut part = Part::new("mini_cylinder", format!("ISO 6432 Ø{bore}×{stroke}, rear {rear}"));
        let s = self.finish.slots(&mut part, rng);
        let r_b = self.barrel_radius();
        let nose = self.nose_thread();
        let r_c = self.cap_radius();
        let lc = self.cap();
        let barrel = (stroke + 0.6 * bore + 10.0) * MM;
        let (y_front, nose_len) = (2.0 * lc + barrel, self.nose_length());
        let segs = segments(r_c);

        let cap = |part: &mut Part, y0: f32, y1: f32, inner_up: bool| {
            let (yi, yo) = if inner_up { (y1, y0) } else { (y0, y1) };
            let roll = if inner_up { -1.5 * MM } else { 1.5 * MM };
            let mut l = Lathe::at(0.0, y0);
            let pts = [
                Vec2::new(r_c, yo),
                Vec2::new(r_c, yi + roll),
                Vec2::new(r_c - 0.5 * MM, yi + roll * 0.7),
                Vec2::new(r_c - 0.5 * MM, yi + roll * 0.3),
                Vec2::new(r_c, yi),
            ];
            let pts: Vec<Vec2> = if inner_up { pts.to_vec() } else { pts.iter().rev().copied().collect() };
            l.to(pts[0].x - 0.6 * MM, pts[0].y);
            for p in pts {
                l.to(p.x, p.y);
            }
            l.to(r_c - 0.6 * MM, y1).to(0.0, y1);
            part.add(s.caps, &l.shape(segs));
            part.hull(hull::cylinder(r_c, y0, y1));
        };
        cap(&mut part, 0.0, lc, true);
        cap(&mut part, lc + barrel, y_front, false);
        let mut b = Lathe::at(0.0, lc - 1.0 * MM);
        b.to(r_b, lc - 1.0 * MM).to(r_b, lc + barrel + 1.0 * MM).to(0.0, lc + barrel + 1.0 * MM);
        part.add(s.body, &b.shape(segments(r_b)));
        part.hull(hull::cylinder(r_b, lc, lc + barrel));
        for y in [0.5 * lc, y_front - 0.5 * lc] {
            let sink = r_c - (r_c * r_c - (Lathe::mouth(&thread, 0.0) + 1.2 * MM).powi(2)).max(0.0).sqrt() + 0.2 * MM;
            port_boss(&mut part, s.caps, &thread, 1.0 * MM, sink, along(Vec3::new(0.0, y, r_c), Vec3::Z));
        }

        let add_nose = |part: &mut Part, name: &str, t: Affine3A, rng: &mut Rng| {
            let mut l = Lathe::at(0.0, -MM);
            l.to(nose.minor(0.0) - 0.2 * nose.pitch, -MM)
                .male(&nose, 0.0, nose_len)
                .to(0.5 * rod_d * MM + 1.5 * MM, nose_len)
                .to(0.5 * rod_d * MM + 1.5 * MM, nose_len - 2.0 * MM)
                .to(0.0, nose_len - 2.0 * MM);
            part.add(s.caps, &l.shape(segments(0.5 * nose.d)).transformed(t));
            part.hulls(bands_at(&l.shape(24), &[0.0, nose_len], t));
            let size = crate::metric::SIZES.iter().find(|m| m.d >= nose.d / MM).map_or(1.5 * nose.d, |m| m.hex * MM);
            let h = 0.45 * nose.d;
            let at = rng.range(&(0.1..0.6)) * (nose_len - h);
            let (axis, origin) = (t.transform_vector3(Vec3::Y), t.transform_point3(Vec3::new(0.0, at, 0.0)));
            let nut = part.joint(name, Joint::screw(name, 0, 0, axis, origin, nose.pitch, -NUT_TURN..NUT_TURN));
            let slot = slot_on(part, nut, s.steel);
            part.add(slot, &nut_lathe(6, size, at, at + h, 0.5 * nose.d).shape(segments(0.6 * size)).transformed(t));
            for piece in hull::ring(0.5 * nose.d, 0.5 * size / (PI / 6.0).cos(), at, at + h, 6) {
                part.hull_on(nut, hull::transformed(&piece, t));
            }
        };
        add_nose(&mut part, "nose_nut", up(y_front), rng);
        let rod_t = Thread::metric(rod_t.0, rod_t.1);
        let out = (8.0 + 0.4 * bore) * MM;
        let rod_end = y_front + nose_len + out;
        let y0 = y_front - stroke * MM - 2.0 * MM;
        rod(&mut part, &s, 0.5 * rod_d * MM, y0, rod_end, y_front + nose_len, &rod_t, 2.2 * rod_t.d, stroke * MM, self.rod_thread);
        match self.rear {
            MiniRear::Nose => add_nose(&mut part, "rear_nut", along(Vec3::ZERO, Vec3::NEG_Y), rng),
            MiniRear::Eye => {
                let width = 0.9 * r_c;
                let hole = (0.25 * r_c).max(2.0 * MM);
                let reach = 2.4 * hole + 0.6 * r_c;
                eye(&mut part, s.caps, width, 0.75 * r_c, reach, hole, along(Vec3::new(0.0, 0.5 * MM, 0.0), Vec3::NEG_Y));
            }
            MiniRear::Plain => {}
        }
        part
    }
}

fn eye(part: &mut Part, slot: usize, width: f32, half: f32, reach: f32, hole: f32, t: Affine3A) {
    let center = reach - half;
    let mut outline = vec![Vec2::new(-half, 0.0), Vec2::new(half, 0.0)];
    outline.extend((0..=16).map(|k| Vec2::new(0.0, center) + Vec2::from_angle(PI * k as f32 / 16.0) * half));
    let holes = vec![circle_at(Vec2::new(0.0, center), hole, segments_for(hole))];
    let lug = crate::mesh::prism(&outline, &holes, -0.5 * width, 0.5 * width, 0.4 * MM);
    part.add(slot, &lug.transformed(t));
    part.hull_on(
        part.pieces[slot].link,
        hull::transformed(&hull::cuboid(Vec3::new(-half, 0.0, -0.5 * width), Vec3::new(half, reach, 0.5 * width)), t),
    );
}

#[allow(clippy::too_many_arguments)]
fn clevis(part: &mut Part, slot: usize, pin_slot: usize, width: f32, gap: f32, half: f32, reach: f32, hole: f32, t: Affine3A) {
    let base = 0.35 * reach;
    part.add(slot, &rounded_block(Vec3::new(half, 0.5 * base, width + 0.5 * gap), 0.15 * half, 2, &[]).transformed(t * up(0.5 * base)));
    for side in [-1.0, 1.0] {
        let z = side * 0.5 * (gap + width);
        eye(part, slot, width, half, reach, hole, t * Affine3A::from_translation(Vec3::new(0.0, 0.0, z)));
    }
    let span = gap + 2.0 * width;
    let at = t * Affine3A::from_translation(Vec3::new(0.0, reach - half, 0.0)) * along(Vec3::ZERO, Vec3::Z);
    let mut pin = Lathe::at(0.0, -0.5 * span - 0.25 * hole - 1.0 * MM);
    pin.to(1.45 * hole, -0.5 * span - 0.25 * hole - 1.0 * MM)
        .bevel(1.45 * hole, -0.5 * span - 0.2 * MM, 0.3 * MM)
        .to(hole * 0.98, -0.5 * span - 0.2 * MM)
        .to(hole * 0.98, 0.5 * span + 2.0 * MM)
        .bevel(0.0, 0.5 * span + 2.0 * MM, 0.15 * hole);
    part.add(pin_slot, &pin.shape(segments(1.45 * hole)).transformed(at));
    part.add(
        pin_slot,
        &tube(hole * 0.9, hole * 1.5, 0.5 * span + 0.3 * MM, 0.5 * span + 1.0 * MM, 0.1 * MM, segments(1.5 * hole)).transformed(at),
    );
    let pin = hull::transformed(&hull::cylinder(1.45 * hole, -0.5 * span - 0.25 * hole - 1.0 * MM, 0.5 * span + 2.0 * MM), at);
    part.hull_on(part.pieces[slot].link, pin);
}

#[derive(Clone, Copy, Debug)]
pub struct HydraulicSize {
    pub bore: f32,
    pub rod: f32,
    pub square: f32,
    pub port: usize,
    pub tie: f32,
}

const fn hydraulic(bore: f32, rod: f32, square: f32, port: usize, tie: f32) -> HydraulicSize {
    HydraulicSize { bore, rod, square, port, tie }
}

pub const HYDRAULIC: [HydraulicSize; 7] = [
    hydraulic(25.0, 12.0, 40.0, 1, 5.0),
    hydraulic(32.0, 14.0, 45.0, 1, 6.0),
    hydraulic(40.0, 18.0, 63.0, 2, 8.0),
    hydraulic(50.0, 22.0, 75.0, 2, 12.0),
    hydraulic(63.0, 28.0, 90.0, 3, 12.0),
    hydraulic(80.0, 36.0, 115.0, 3, 16.0),
    hydraulic(100.0, 45.0, 130.0, 4, 16.0),
];

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CylinderEnd {
    Thread,
    Clevis,
    Eye,
    Plain,
}

impl CylinderEnd {
    fn name(self) -> &'static str {
        match self {
            Self::Thread => "thread",
            Self::Clevis => "clevis",
            Self::Eye => "eye",
            Self::Plain => "plain",
        }
    }
}

pub fn hydraulic_cylinder(rng: &mut Rng) -> Part {
    HydraulicCylinder::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct HydraulicCylinder {
    pub size: &'static HydraulicSize,
    pub stroke: f32,
    pub welded: bool,
    pub rear: CylinderEnd,
    pub rod_end: CylinderEnd,
    pub head_scale: f32,
    pub rod_thread: RodThread,
    pub finish: CylinderFinish,
}

impl HydraulicCylinder {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = &HYDRAULIC[rng.weighted_index(&[2.0, 3.0, 3.0, 2.5, 1.5, 0.8, 0.4])];
        let welded = rng.chance(0.45);
        let stroke = stroke(rng, (240.0 - 4.0 * size.bore).max(25.0));
        let rear = *rng.choose(&[CylinderEnd::Clevis, CylinderEnd::Eye, CylinderEnd::Eye, CylinderEnd::Plain]);
        let rod_end = *rng.choose(&[CylinderEnd::Thread, CylinderEnd::Clevis, CylinderEnd::Eye]);
        let finish = CylinderFinish::hydraulic(rng);
        let head_scale = rng.range(&(0.9..1.12));
        Self { size, stroke, welded, rear, rod_end, head_scale, rod_thread: RodThread::sample(rng), finish }
    }

    pub fn new(bore: f32, stroke: f32, rng: &mut Rng) -> Self {
        Self { size: nearest(&HYDRAULIC, bore, |s| s.bore), stroke, ..Self::sample(rng) }
    }

    pub fn head(&self) -> f32 {
        (0.5 * self.size.square * MM + 12.0 * MM) * self.head_scale
    }

    pub fn front(&self) -> f32 {
        2.0 * self.head() + self.stroke * MM + 0.6 * self.size.bore * MM + 20.0 * MM
    }

    fn barrel_radius(&self) -> f32 {
        let bore = self.size.bore * MM;
        0.5 * bore + 0.08 * bore + 3.0 * MM
    }

    pub fn rod_end_y(&self) -> f32 {
        self.front() + 2.0 * MM + (20.0 * MM).max(0.6 * self.size.rod * MM)
    }

    pub fn kk(&self) -> Thread {
        let rod_r = 0.5 * self.size.rod * MM;
        let size = crate::metric::SIZES.iter().rev().find(|m| m.d * MM <= 1.5 * rod_r);
        Thread::metric(size.map_or(10.0, |m| m.d), size.map_or(1.5, |m| m.fine_pitch))
    }

    pub fn rod_diameter(&self) -> f32 {
        self.size.rod * MM
    }

    pub fn ports(&self) -> Vec<Port> {
        let pipe = &PIPES[self.size.port];
        let t = pipe.thread(PipeThread::G, false, 0.0, -1.0);
        let (head, front) = (self.head(), self.front());
        let points = if self.welded {
            let z = self.barrel_radius() + 6.0 * MM;
            let m = Lathe::mouth(&t, 0.0);
            [Vec3::new(0.0, head + 0.5 * m + 8.0 * MM, z), Vec3::new(0.0, front - head - m - 8.0 * MM, z)]
        } else {
            let z = 0.5 * self.size.square * MM - 0.8 * MM;
            [Vec3::new(0.0, 0.5 * head, z), Vec3::new(0.0, front - 0.5 * head, z)]
        };
        points.iter().map(|&at| Port::female(at, Vec3::Z, pipe.designation(PipeThread::G), &t)).collect()
    }

    pub fn rear_pivot(&self) -> Option<Pivot> {
        let rod_r = 0.5 * self.size.rod * MM;
        let hole = 0.5 * rod_r + 2.5 * MM;
        let at = Vec3::new(0.0, 0.5 * MM - hole - 6.0 * MM, 0.0);
        match self.rear {
            CylinderEnd::Clevis => Some(Pivot { at, axis: Vec3::Z, d: 1.96 * hole }),
            CylinderEnd::Eye => Some(Pivot { at, axis: Vec3::Z, d: hole }),
            _ => None,
        }
    }

    pub fn rod_pivot(&self) -> Option<Pivot> {
        let rod_r = 0.5 * self.size.rod * MM;
        let hole = 0.55 * rod_r + 2.0 * MM;
        let at = Vec3::new(0.0, self.rod_end_y() + 1.2 * rod_r + 4.0 * MM - 0.5 * MM + hole + 4.0 * MM, 0.0);
        match self.rod_end {
            CylinderEnd::Clevis => Some(Pivot { at, axis: Vec3::Z, d: 1.96 * hole }),
            CylinderEnd::Eye => Some(Pivot { at, axis: Vec3::Z, d: hole }),
            _ => None,
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (bore, rod_d, e, port_i, tie) = (self.size.bore, self.size.rod, self.size.square, self.size.port, self.size.tie);
        let (welded, stroke, rear, rod_end) = (self.welded, self.stroke, self.rear, self.rod_end);
        let mut part = Part::new(
            "hydraulic_cylinder",
            format!(
                "{} Ø{bore}/{rod_d}×{stroke}, rear {}, rod {}",
                if welded { "Welded hydraulic cylinder" } else { "ISO 6020-2 tie-rod cylinder" },
                rear.name(),
                rod_end.name()
            ),
        );
        let s = self.finish.slots(&mut part, rng);
        let pin_slot = part.material(finish::ground_steel(rng, Grain::U));
        let (bore, rod_r, e) = (bore * MM, 0.5 * rod_d * MM, e * MM);
        let thread = PIPES[port_i].thread(PipeThread::G, false, 0.0, -1.0);
        let head = self.head();
        let barrel = stroke * MM + 0.6 * bore + 20.0 * MM;
        let front = 2.0 * head + barrel;
        let r_b = self.barrel_radius();

        let mut b = Lathe::at(0.0, head - 1.0 * MM);
        b.to(r_b, head - 1.0 * MM).to(r_b, front - head + 1.0 * MM).to(0.0, front - head + 1.0 * MM);
        part.add(s.body, &b.shape(segments(r_b)));
        part.hull(hull::cylinder(r_b, head, front - head));
        if welded {
            let r_h = r_b + 4.0 * MM + 0.05 * bore;
            for (y0, y1) in [(0.0, head), (front - head, front)] {
                let mut l = Lathe::at(0.0, y0);
                l.bevel(r_h, y0, 1.5 * MM).bevel(r_h, y1, 1.5 * MM).to(0.0, y1);
                part.add(s.caps, &l.shape(segments(r_h)));
                part.hull(hull::cylinder(r_h, y0, y1));
            }
            for y in [head + 0.5 * Lathe::mouth(&thread, 0.0) + 8.0 * MM, front - head - Lathe::mouth(&thread, 0.0) - 8.0 * MM] {
                let proud = 6.0 * MM;
                let sink = r_b - (r_b * r_b - (Lathe::mouth(&thread, 0.0) + 1.2 * MM).powi(2)).max(0.0).sqrt() + 0.5 * MM;
                port_boss(&mut part, s.caps, &thread, proud, sink, along(Vec3::new(0.0, y, r_b), Vec3::Z));
            }
        } else {
            let tg = 0.5 * (e - 1.5 * tie * MM - 6.0 * MM);
            let tie = Thread::metric(tie, crate::metric::size(tie).map_or(1.0, |m| m.pitch));
            for center in [0.5 * head, front - 0.5 * head] {
                let half = Vec3::new(0.5 * e, 0.5 * head, 0.5 * e);
                let spot = Lathe::mouth(&thread, 0.0) + 2.5 * MM;
                let o = super::block::opening(Vec3::Z, Vec3::new(0.0, 0.0, half.z), spot);
                let (port_lining, mouth) = super::block::threaded_port(&thread, PIPES[port_i].length * MM, 4.0 * MM);
                let mut l = Lathe::at(spot, 0.0);
                l.to(spot, -0.8 * MM).to(mouth, -0.8 * MM);
                let at = up(center);
                part.add(s.caps, &l.shape(o.segments).transformed(at * o.frame()));
                part.add(s.caps, &port_lining.shape(o.segments).transformed(at * o.frame() * up(-0.8 * MM)));
                part.add(s.caps, &rounded_block(half, 0.04 * e, 2, &[o]).transformed(at));
                part.hull(block_hull(half, 0.04 * e, at));
            }
            let size = Metric::of(tie.d / MM);
            let (hex, nut_h) = (size.hex * MM, size.nut * MM);
            let over = nut_h + 2.0 * tie.pitch;
            for (x, z) in [(-tg, -tg), (tg, -tg), (tg, tg), (-tg, tg)] {
                let at = Affine3A::from_translation(Vec3::new(x, 0.0, z));
                let mut r = Lathe::at(0.0, -over);
                r.male(&tie, 0.0, -over)
                    .to(0.5 * tie.d * 0.98, 0.0)
                    .to(0.5 * tie.d * 0.98, front)
                    .male(&tie, front, front + over)
                    .to(0.0, front + over);
                part.add(s.steel, &r.shape(segments(0.5 * tie.d)).transformed(at));
                for (y0, y1) in [(-nut_h, 0.0), (front, front + nut_h)] {
                    part.add(s.steel, &nut_lathe(6, hex, y0, y1, 0.5 * tie.d).shape(segments(0.6 * hex)).transformed(at));
                    part.hull(hull::transformed(&hull::hex_prism(hex, y0, y1, 0.0), at));
                }
            }
        }
        boss(&mut part, &s, front, rod_r + 0.15 * rod_r + 3.0 * MM, rod_r, 2.0 * MM);
        let kk = self.kk();
        let shoulder = self.rod_end_y();
        let (y0, stroke) = (front - head - stroke * MM, stroke * MM);
        let lug_w = 1.4 * rod_r;
        let lug_half = 1.2 * rod_r + 2.0 * MM;
        let hole = 0.55 * rod_r + 2.0 * MM;
        match rod_end {
            CylinderEnd::Thread | CylinderEnd::Plain => {
                rod(&mut part, &s, rod_r, y0, shoulder, front + 2.0 * MM, &kk, 1.5 * kk.d, stroke, self.rod_thread)
            }
            _ => {
                let link = rod_link(&mut part, s.rod, rod_r, y0, shoulder + 1.0 * MM, stroke);
                let end =
                    part.joint("rod_end", Joint::revolute("rod_turn", link, 0, Vec3::Y, Vec3::new(0.0, shoulder, 0.0), -PI..PI).held());
                let (steel, pin_slot) = (slot_on(&mut part, end, s.steel), slot_on(&mut part, end, pin_slot));
                let base_r = rod_r + 0.1 * rod_r + 3.0 * MM;
                let base_h = 1.2 * rod_r + 4.0 * MM;
                let mut l = Lathe::at(0.0, shoulder);
                l.bevel(base_r, shoulder, 1.0 * MM).to(base_r, shoulder + base_h).to(0.0, shoulder + base_h).flats(Flats {
                    sides: 2,
                    apothem: 0.85 * base_r,
                    y0: shoulder,
                    y1: shoulder + base_h,
                    phase: FRAC_PI_2,
                    reach: f32::INFINITY,
                });
                part.add(steel, &l.shape(segments(base_r)));
                part.hull_on(end, hull::cylinder(base_r, shoulder, shoulder + base_h));
                let at = up(shoulder + base_h - 0.5 * MM);
                let reach = hole + lug_half + 4.0 * MM;
                if rod_end == CylinderEnd::Eye {
                    eye(&mut part, steel, lug_w, lug_half, reach, hole, at);
                    spherical_bearing(&mut part, pin_slot, hole, lug_w, at * up(reach - lug_half));
                } else {
                    clevis(&mut part, steel, pin_slot, 0.6 * lug_w, lug_w + 1.0 * MM, lug_half, reach, hole, at);
                }
            }
        }
        let rear_hole = 0.5 * rod_r + 2.5 * MM;
        let rear_half = 0.5 * e.min(2.0 * r_b) * 0.7;
        let rear_reach = rear_hole + rear_half + 6.0 * MM;
        let rear_at = along(Vec3::new(0.0, 0.5 * MM, 0.0), Vec3::NEG_Y);
        match rear {
            CylinderEnd::Clevis => {
                clevis(&mut part, s.caps, pin_slot, 0.5 * rear_half, 1.1 * rear_half, rear_half, rear_reach, rear_hole, rear_at)
            }
            CylinderEnd::Eye => {
                eye(&mut part, s.caps, 1.0 * rear_half, rear_half, rear_reach, rear_hole, rear_at);
                spherical_bearing(&mut part, pin_slot, rear_hole, rear_half, rear_at * up(rear_reach - rear_half));
            }
            _ => {}
        }
        part
    }
}

fn spherical_bearing(part: &mut Part, slot: usize, hole: f32, width: f32, t: Affine3A) {
    let at = t * along(Vec3::ZERO, Vec3::Z);
    let ball = 0.85 * hole;
    let bore = 0.5 * hole;
    let outer = tube(ball * 0.9, hole + 0.02 * MM, -0.5 * width + 0.2 * MM, 0.5 * width - 0.2 * MM, 0.2 * MM, segments(hole));
    part.add(slot, &outer.transformed(at));
    let h = 0.5 * width + 0.6 * MM;
    let cap = (ball * ball - h * h).max(0.0).sqrt().max(bore + 0.5 * MM);
    let mut l = Lathe::at(bore, -h);
    l.to(cap, -h);
    for k in 1..12 {
        let y = -h + 2.0 * h * k as f32 / 12.0;
        l.to((ball * ball - y * y).max(0.0).sqrt().max(cap), y);
    }
    l.to(cap, h).to(bore, h).to(bore, -h);
    part.add(slot, &l.shape(segments(ball)).transformed(at));
}
