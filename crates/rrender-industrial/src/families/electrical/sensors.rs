use std::f32::consts::{FRAC_PI_2, PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::connectors::{Circular, Receptacle, male_receptacle};
use super::{Print, hex_ring, housing, ink_on, ral, shifted, slotted_head, type_code};
use crate::cabling::{Cable, CableExit, Outlet, sensor_cores};
use crate::finish::{self, Grain};
use crate::mesh::{
    Corner, circle_at, cylinder, densify, extrude_x, plate_xz, prism, radial, revolve, rounded, rounded_box, rounded_rect, segments_for,
    tube,
};
use crate::metric::{self, MM};
use crate::{Joint, Part, hull};

#[derive(Clone, Copy, Debug)]
pub struct Rear {
    pub connector: Option<Circular>,
    pub cable_r: f32,
    pub relief: f32,
}

impl Rear {
    fn cable(cable_r: f32, rng: &mut Rng) -> Self {
        Self { connector: None, cable_r, relief: rng.range(&(6.0..12.0)) * MM }
    }

    fn of(connector: Option<Circular>, cable_r: f32, rng: &mut Rng) -> Self {
        Self { connector, ..Self::cable(cable_r, rng) }
    }

    fn exit(&self, at: Affine3A) -> Option<CableExit> {
        self.connector
            .is_none()
            .then(|| CableExit::new(at.transform_point3(Vec3::NEG_Y * self.relief), at.transform_vector3(Vec3::NEG_Y), 2.0 * self.cable_r))
    }

    fn receptacle(&self, at: Affine3A) -> Option<Receptacle> {
        self.connector.map(|size| Receptacle { size, plug: at })
    }

    pub fn name(&self) -> String {
        match self.connector {
            Some(c) => format!("{} connector", c.name()),
            None => "cable".into(),
        }
    }

    fn build(&self, part: &mut Part, at: Affine3A, body_r: f32, rng: &mut Rng) {
        let down = at * Affine3A::from_rotation_x(PI);
        match self.connector {
            Some(size) => {
                let sleeve_m = part.material(finish::nickel(rng));
                let insert = part.material(finish::molded_batch(rng, ral::BLACK));
                let gold = part.material(Material::metal(finish::f0::GOLD, rng.range(&(0.15..0.3))));
                let ([sleeve, carrier, pins], length) = male_receptacle(size, rng);
                part.add(sleeve_m, &sleeve.transformed(down));
                part.add(insert, &carrier.transformed(down));
                part.add(gold, &pins.transformed(down));
                part.hull(hull::transformed(&hull::cylinder(0.5 * size.thread().0, 0.0, length), down));
            }
            None => {
                let color = if rng.chance(0.5) { ral::BLACK } else { Vec3::splat(0.2) };
                let relief_m = part.material(finish::molded_batch(rng, color));
                let len = self.relief;
                let r0 = (body_r * 0.85).min(self.cable_r * 2.2);
                let relief = revolve(
                    &rounded(
                        &[Vec2::new(0.0, -len), Vec2::new(self.cable_r * 1.2, -len), Vec2::new(r0, 0.0), Vec2::new(0.0, 0.0)],
                        &[Corner::Sharp, Corner::Fillet(1.0 * MM), Corner::Sharp],
                        false,
                    ),
                    segments_for(r0),
                );
                part.add(relief_m, &relief.transformed(at));
                part.hull(hull::transformed(&hull::frustum(self.cable_r * 1.2, -len, r0, 0.0), at));
            }
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SensorThread {
    pub d: f32,
    pub pitch: f32,
    pub nut_af: f32,
    pub nut_h: f32,
    pub lengths: &'static [f32],
}

pub const SENSOR_THREADS: [SensorThread; 4] = [
    SensorThread { d: 8.0, pitch: 1.0, nut_af: 13.0, nut_h: 4.0, lengths: &[25.0, 30.0, 40.0, 45.0, 50.0, 60.0] },
    SensorThread { d: 12.0, pitch: 1.0, nut_af: 17.0, nut_h: 4.0, lengths: &[35.0, 40.0, 45.0, 50.0, 60.0, 70.0] },
    SensorThread { d: 18.0, pitch: 1.0, nut_af: 24.0, nut_h: 4.0, lengths: &[40.0, 50.0, 60.0, 70.0, 80.0] },
    SensorThread { d: 30.0, pitch: 1.5, nut_af: 36.0, nut_h: 5.0, lengths: &[40.0, 50.0, 60.0, 70.0, 80.0] },
];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Barrel {
    Brass,
    Stainless,
    Plastic,
}

#[derive(Clone, Copy, Debug)]
pub struct ProximitySensor {
    pub thread: &'static SensorThread,
    pub length: f32,
    pub shielded: bool,
    pub rear: Rear,
    pub barrel: Barrel,
}

impl ProximitySensor {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::metric([8, 8, 12, 12, 12, 12, 18, 18, 18, 30][rng.below(10)], rng)
    }

    pub fn metric(d: u32, rng: &mut Rng) -> Self {
        let thread = SENSOR_THREADS.iter().find(|t| t.d == d as f32).unwrap_or_else(|| panic!("sensor barrel M{d}: M8, M12, M18 or M30"));
        let d = thread.d;
        let length = *rng.choose(thread.lengths) * MM;
        let shielded = rng.chance(0.6);
        let connector = match rng.below(10) {
            0..=6 if d <= 8.0 => Some(Circular::M8),
            0..=6 => Some(Circular::M12),
            7 if d <= 12.0 => Some(Circular::M8),
            _ => None,
        };
        let rear = Rear::of(connector, if d <= 8.0 { rng.range(&(1.5..2.0)) } else { rng.range(&(2.0..2.6)) } * MM, rng);
        let barrel = match rng.below(10) {
            0..=5 => Barrel::Brass,
            6..=8 => Barrel::Stainless,
            _ => Barrel::Plastic,
        };
        Self { thread, length, shielded, rear, barrel }
    }

    pub fn thread(&self) -> (f32, f32) {
        (self.thread.d * MM, self.thread.pitch * MM)
    }

    pub fn nut(&self) -> (f32, f32) {
        (self.thread.nut_af * MM, self.thread.nut_h * MM)
    }

    fn tail(&self) -> (f32, f32) {
        let d = self.thread.d;
        ((0.25 * d).clamp(2.5, 4.5) * MM, if d > 15.0 { (0.2 * d).clamp(3.0, 6.0) * MM } else { 0.0 })
    }

    fn rear_frame(&self) -> Affine3A {
        let (ring, cone) = self.tail();
        Affine3A::from_translation(Vec3::new(0.0, -ring - cone, 0.0))
    }

    pub fn cable_exit(&self) -> Option<CableExit> {
        self.rear.exit(self.rear_frame())
    }

    pub fn receptacle(&self) -> Option<Receptacle> {
        self.rear.receptacle(self.rear_frame())
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        proximity(self, rng)
    }
}

pub fn proximity_sensor(rng: &mut Rng) -> Part {
    let s = ProximitySensor::sample(rng);
    let mut part = s.build(rng);
    if let Some(exit) = s.cable_exit() {
        part.outlet(pigtail(exit, 3, rng));
    }
    part
}

fn pigtail(exit: CableExit, cores: usize, rng: &mut Rng) -> Outlet {
    let cable = Cable { diameter: exit.diameter, min_bend: 5.0 * exit.diameter, ..Cable::cordset(rng) };
    Outlet::new(exit, cable).length(0.3..2.0).carried(0.7).cores(sensor_cores(cores)).mate("circular_connector")
}

fn proximity(s: &ProximitySensor, rng: &mut Rng) -> Part {
    let SensorThread { d, pitch, nut_af: sw, nut_h, .. } = *s.thread;
    let (length, shielded, rear) = (s.length / MM, s.shielded, s.rear);
    let (barrel_name, barrel_m) = match s.barrel {
        Barrel::Brass => ("nickel-plated brass", finish::nickel(rng)),
        Barrel::Stainless => ("stainless", finish::stainless(rng, Grain::None)),
        Barrel::Plastic => {
            let color = if rng.chance(0.5) { ral::BLACK } else { ral::GRAY };
            ("PBT", finish::molded_batch(rng, color))
        }
    };
    let face_color = *rng.choose(&[Vec3::new(0.35, 0.09, 0.02), ral::ORANGE * 0.6, ral::BLUE, ral::GRAY, ral::BLACK, ral::YELLOW * 0.8]);
    let mut part = Part::new(
        "proximity_sensor",
        format!(
            "Inductive sensor M{}×{} L{}, {}, {barrel_name}, {}",
            d as u32,
            pitch,
            length.round() as u32,
            if shielded { "flush" } else { "non-flush" },
            rear.name()
        ),
    );
    let barrel = part.material(barrel_m.clone());
    let face = part.material(finish::molded_batch(rng, face_color));
    let led = part.material(finish::clear_pc(rng, Vec3::new(1.0, 0.75, 0.35)));

    let (d, p, l) = (d * MM, pitch * MM, length * MM);
    let minor = metric::external_minor(d, p);
    let tip = minor - 0.1 * p;
    let segments = segments_for(0.5 * d);
    part.add(barrel, &metric::external_thread(d, p, 0.0, l, |r, y| r.min(tip + (l - y)).min(tip + y)));
    let face_r = minor - if d < 0.01 { 0.4 } else { 0.8 } * MM;
    part.add(barrel, &metric::annulus(face_r, tip, l, true, segments));
    part.add(barrel, &metric::annulus(0.0, tip, 0.0, false, segments));
    let cap_top = if shielded { l - 0.2 * MM } else { l + d * rng.range(&(0.25..0.45)) };
    let cap_r = if shielded { face_r } else { minor - 0.2 * MM };
    part.add(
        face,
        &revolve(
            &rounded(
                &[Vec2::new(0.0, l - 3.0 * MM), Vec2::new(cap_r, l - 3.0 * MM), Vec2::new(cap_r, cap_top), Vec2::new(0.0, cap_top)],
                &[Corner::Sharp, Corner::Sharp, Corner::Fillet(if shielded { 0.3 } else { 1.0 } * MM)],
                false,
            ),
            segments,
        ),
    );
    let phase = rng.range(&(0.0..TAU));
    let aligned = rng.chance(0.5);
    let nut_h = nut_h * MM;
    let sw = sw * MM;
    let mut y = l - rng.range(&(2.0..(0.4 * length).max(3.0))) * MM;
    let mut tops = [0.0; 2];
    for top in &mut tops {
        *top = y;
        y -= nut_h + rng.range(&(0.0..(0.5 * length - 8.0).max(1.0))) * MM;
        y = y.max(nut_h + 1.0 * MM);
    }
    let middle = 0.5 * (tops[0] - nut_h + tops[1]);
    let turns = |t: f32| t / p * TAU;
    let ranges = [(middle - (tops[0] - nut_h), l - tops[0]), (0.5 * MM + nut_h - tops[1], middle - tops[1])];
    for (k, (&y, (down, up))) in tops.iter().zip(ranges).enumerate() {
        let at = if aligned { phase } else { rng.range(&(0.0..TAU)) };
        let nut = part.joint(format!("nut_{k}"), Joint::screw(format!("nut_{k}"), 0, 0, Vec3::Y, Vec3::ZERO, p, turns(down)..turns(up)));
        let m = part.material_on(nut, barrel_m.clone());
        part.add(m, &hex_ring(sw, y - nut_h, y, minor, at));
        part.hull_on(nut, hull::hex_prism(sw, y - nut_h, y, at));
    }
    let (ring_h, h) = s.tail();
    let ring_r = (minor - 0.3 * MM).min(if rear.connector.is_some() { 7.0 * MM } else { 8.0 * MM });
    part.add(led, &cylinder(ring_r, -ring_h, 0.1 * MM, 0.3 * MM, segments_for(ring_r)));
    let bottom = -ring_h;
    if h > 0.0 {
        let cone = part.material(finish::molded_batch(rng, ral::GRAY));
        part.add(
            cone,
            &revolve(
                &[Vec2::new(0.0, bottom - h), Vec2::new(6.5 * MM, bottom - h), Vec2::new(ring_r, bottom), Vec2::new(0.0, bottom)],
                segments,
            ),
        );
        part.hull(hull::frustum(6.5 * MM, bottom - h, ring_r, bottom));
    }
    rear.build(&mut part, s.rear_frame(), ring_r.min(6.5 * MM), rng);
    part.hull(hull::cylinder(0.5 * d, -ring_h, cap_top));
    part.symmetry(Symmetry::cyclic(Vec3::Y, 6));
    part
}

#[derive(Clone, Copy, Debug)]
pub struct PhotoelectricSensor {
    pub size: Vec3,
    pub principle: &'static str,
    pub rear: Rear,
    pub color: Vec3,
    pub diagonal: bool,
}

impl PhotoelectricSensor {
    pub fn sample(rng: &mut Rng) -> Self {
        let class = [0, 0, 1, 1, 1, 2][rng.below(6)];
        let (w, h, d) = match class {
            0 => (rng.range(&(10.0..12.5)), rng.range(&(28.0..35.0)), rng.range(&(17.0..22.0))),
            1 => (rng.range(&(15.0..20.0)), rng.range(&(42.0..55.0)), rng.range(&(28.0..40.0))),
            _ => (rng.range(&(20.0..30.0)), rng.range(&(60.0..85.0)), rng.range(&(40.0..60.0))),
        };
        let principle = *rng.choose(&["diffuse", "retro-reflective", "through-beam receiver", "background suppression"]);
        let connector = match rng.below(10) {
            0..=5 if class == 0 => Some(Circular::M8),
            0..=7 => Some(Circular::M12),
            _ => None,
        };
        let rear = Rear::of(connector, if class == 0 { rng.range(&(1.6..2.0)) } else { rng.range(&(2.0..2.6)) } * MM, rng);
        let color = match rng.below(8) {
            0..=2 => ral::BLACK,
            3 => ral::GRAY,
            4 => ral::YELLOW * 0.9,
            5 => Vec3::new(0.12, 0.2, 0.32),
            6 => ral::LIGHT_GRAY,
            _ => Vec3::new(0.45, 0.05, 0.04),
        };
        Self { size: Vec3::new(w, h, d) * MM, principle, rear, color, diagonal: rng.chance(0.5) }
    }

    fn rear_frame(&self) -> Affine3A {
        Affine3A::from_translation(Vec3::new(0.0, -0.5 * self.size.y + 0.2 * MM, 0.0))
    }

    pub fn cable_exit(&self) -> Option<CableExit> {
        self.rear.exit(self.rear_frame())
    }

    pub fn receptacle(&self) -> Option<Receptacle> {
        self.rear.receptacle(self.rear_frame())
    }

    pub fn hole_diameter(&self) -> f32 {
        if self.size.x < 13.0 * MM { 3.2 * MM } else { 4.4 * MM }
    }

    pub fn holes(&self) -> [Vec3; 2] {
        let Vec3 { y: h, z: d, .. } = self.size;
        let margin = 0.5 * self.hole_diameter() + 1.8 * MM;
        let (back, front) = (-0.5 * d + margin, 0.5 * d - margin);
        let low = if self.diagonal { front } else { back };
        [Vec3::new(0.0, -0.5 * h + margin, low), Vec3::new(0.0, 0.5 * h - margin, back)]
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        photoelectric(self, rng)
    }
}

pub fn photoelectric_sensor(rng: &mut Rng) -> Part {
    let s = PhotoelectricSensor::sample(rng);
    let mut part = s.build(rng);
    if let Some(exit) = s.cable_exit() {
        part.outlet(pigtail(exit, 4, rng));
    }
    part
}

fn photoelectric(s: &PhotoelectricSensor, rng: &mut Rng) -> Part {
    let PhotoelectricSensor { principle, rear, color, .. } = *s;
    let Vec3 { x: w, y: h, z: d } = s.size;
    let mut part = Part::new(
        "photoelectric_sensor",
        format!("Photoelectric sensor, {principle}, {:.0}×{:.0}×{:.0} mm, {}", w / MM, h / MM, d / MM, rear.name()),
    );
    let housing_m = part.material(housing(rng, color));
    let lens = part.material(Material::plastic(Vec3::new(0.02, 0.01, 0.01), 0.04).clearcoat(1.0, 0.02));
    let mm = MM;

    let hole_r = 0.5 * s.hole_diameter();
    let sleeved = w > 13.0 * mm;
    let bore = if sleeved { hole_r + 0.6 * mm } else { hole_r };
    let outline = rounded_rect(Vec2::new(d, h), rng.range(&(0.8..2.5)) * mm);
    let holes: Vec<Vec<Vec2>> = s.holes().iter().map(|c| circle_at(Vec2::new(c.z, c.y), bore, 20)).collect();
    part.add(housing_m, &extrude_x(&outline, &holes, -0.5 * w, 0.5 * w, 0.06 * w));
    part.hull(hull::cuboid(Vec3::new(-0.5 * w, -0.5 * h, -0.5 * d), Vec3::new(0.5 * w, 0.5 * h, 0.5 * d)));
    if sleeved {
        let sleeve = part.material(finish::nickel(rng));
        for c in s.holes() {
            let at = Affine3A::from_translation(c) * Affine3A::from_rotation_z(-FRAC_PI_2);
            part.add(sleeve, &tube(hole_r, bore, -0.5 * w + 0.05 * mm, 0.5 * w - 0.05 * mm, 0.15 * mm, 20).transformed(at));
        }
    }

    let windows = if principle == "through-beam receiver" { 1 } else { 2 };
    let panel_h = rng.range(&(0.45..0.6)) * h;
    let panel_top = 0.5 * h - rng.range(&(0.04..0.08)) * h;
    let inset = (0.08 * w).max(0.8 * mm);
    let panel = part.material(housing(rng, Vec3::splat(0.025)));
    part.add(
        panel,
        &rounded_box(
            Vec3::new(-0.5 * w + inset, panel_top - panel_h, 0.5 * d - 0.4 * mm),
            Vec3::new(0.5 * w - inset, panel_top, 0.5 * d + 0.3 * mm),
            (0.15 * w).min(1.5 * mm),
        ),
    );
    let lens_w = 0.72 * w - 2.0 * inset;
    let lens_h = (panel_h - 1.5 * mm) / windows as f32 - 1.0 * mm;
    let emitter_tint = *rng.choose(&[Vec3::new(0.9, 0.2, 0.15), Vec3::new(0.85, 0.85, 0.9), Vec3::new(0.6, 0.3, 0.8)]);
    let emitter = part.material(finish::clear_pc(rng, emitter_tint));
    let receiver = part.material(finish::clear_pc(rng, Vec3::splat(0.6)));
    for k in 0..windows {
        let y = panel_top - 0.75 * mm - (k as f32 + 0.5) * (lens_h + 1.0 * mm);
        let min = Vec3::new(-0.5 * lens_w, y - 0.5 * lens_h, 0.5 * d);
        let max = Vec3::new(0.5 * lens_w, y + 0.5 * lens_h, 0.5 * d + 0.5 * mm);
        part.add(lens, &rounded_box(min, max, (0.1 * lens_w.min(lens_h)).max(0.12 * MM)));
        let send = windows == 2 && k == 1;
        let r = 0.42 * lens_w.min(lens_h) * if send { 0.75 } else { 1.0 };
        let profile: Vec<Vec2> = std::iter::once(Vec2::ZERO)
            .chain((0..=8).map(|k| {
                let a = FRAC_PI_2 * k as f32 / 8.0;
                Vec2::new(r * a.cos(), 0.25 * r * a.sin())
            }))
            .collect();
        let dome = revolve(&profile, 24);
        let at = Affine3A::from_translation(Vec3::new(0.0, y, 0.5 * d + 0.45 * mm)) * Affine3A::from_rotation_x(FRAC_PI_2);
        part.add(if send { emitter } else { receiver }, &dome.transformed(at));
    }
    let led_on = part.material(finish::clear_pc(rng, Vec3::new(0.95, 0.75, 0.2)));
    let led_ok = part.material(finish::clear_pc(rng, Vec3::new(0.3, 0.95, 0.3)));
    let top = 0.5 * h;
    for (k, m) in [led_on, led_ok].into_iter().enumerate() {
        let z = -0.5 * d + (0.15 + 0.12 * k as f32) * d;
        let s = (0.1 * w).clamp(0.6 * mm, 1.5 * mm);
        part.add(m, &rounded_box(Vec3::new(-s, top - 0.5 * mm, z - s), Vec3::new(s, top + 0.3 * mm, z + s), 0.3 * s));
    }
    let knob_r = (0.18 * w).min(3.0 * mm);
    let knob_z = 0.5 * d - knob_r - 0.18 * d;
    if rng.chance(0.6) {
        let color = if rng.chance(0.5) { ral::ORANGE * 0.8 } else { Vec3::splat(0.6) };
        let pot = part.material(finish::molded_batch(rng, color));
        part.add(
            pot,
            &slotted_head(knob_r, 1.2 * mm, false).transformed(Affine3A::from_translation(Vec3::new(0.0, top - 0.6 * mm, knob_z))),
        );
    } else {
        let button = part.material(finish::molded_batch(rng, Vec3::splat(0.15)));
        let (min, max) = (Vec3::new(-knob_r, top - 0.5 * mm, knob_z - knob_r), Vec3::new(knob_r, top + 0.5 * mm, knob_z + knob_r));
        part.add(button, &rounded_box(min, max, 0.4 * knob_r));
    }
    let ink = ink_on(color);
    let face = Vec2::new(0.8 * d, 0.6 * h);
    let mut print = Print::new(face);
    let line = (0.1 * face.y).min(0.12 * face.x).clamp(0.9 * mm, 2.4 * mm);
    let code = format!("{}{}-{}", type_code(rng, 2, 2), if windows == 1 { "E" } else { "" }, type_code(rng, 1, 3));
    print.text(Vec2::new(0.0, 0.5 * face.y - line), 1.2 * line, 0.9 * face.x, &code, ink);
    print.text(Vec2::new(0.0, 0.5 * face.y - 2.8 * line), 0.8 * line, 0.9 * face.x, "10-30V DC PNP", ink);
    let sy = 0.5 * face.y - 5.0 * line;
    let sw = (0.6 * face.x).min(8.0 * line);
    let t = (0.12 * line).max(0.12 * mm);
    print.frame(Vec2::new(-0.5 * sw, sy - 0.8 * line), Vec2::new(-0.5 * sw + 1.2 * line, sy + 0.8 * line), t, ink);
    for (dy, out) in [(0.4 * line, true), (-0.4 * line, false)] {
        let (a, b) = (Vec2::new(-0.5 * sw + 1.6 * line, sy + dy), Vec2::new(0.5 * sw, sy + dy));
        print.line(a, b, t, ink);
        let tip = if out { b } else { a };
        let back = if out { -1.0 } else { 1.0 };
        print.line(tip, tip + Vec2::new(back * 0.5 * line, 0.3 * line), t, ink);
        print.line(tip, tip + Vec2::new(back * 0.5 * line, -0.3 * line), t, ink);
    }
    if sy - 2.5 * line > -0.5 * face.y {
        print.text(Vec2::new(0.0, sy - 2.2 * line), 0.8 * line, 0.9 * face.x, principle, ink);
    }
    let at = Affine3A::from_translation(Vec3::new(0.5 * w, 0.0, 0.0)) * Affine3A::from_rotation_y(FRAC_PI_2);
    print.add(&mut part, at, rng);
    rear.build(&mut part, s.rear_frame(), 0.4 * w, rng);
    part
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Actuator {
    RollerLever,
    AdjustableRollerLever,
    RollerPlunger,
    Plunger,
}

impl Actuator {
    pub fn name(self) -> &'static str {
        match self {
            Actuator::RollerLever => "roller lever",
            Actuator::AdjustableRollerLever => "adjustable roller lever",
            Actuator::RollerPlunger => "roller plunger",
            Actuator::Plunger => "plunger",
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct LimitSwitch {
    pub large: bool,
    pub actuator: Actuator,
    pub metal: bool,
    pub color: Vec3,
    pub height: f32,
    pub depth: f32,
    pub m12: bool,
}

impl LimitSwitch {
    pub fn sample(rng: &mut Rng) -> Self {
        use Actuator::*;
        let large = rng.chance(0.35);
        let actuator = *rng.choose(&[RollerLever, RollerLever, AdjustableRollerLever, RollerPlunger, Plunger]);
        let metal = rng.chance(if large { 0.7 } else { 0.35 });
        let color = if metal {
            *rng.choose(&[Vec3::new(0.62, 0.64, 0.6), Vec3::new(0.65, 0.4, 0.02), ral::GRAY, ral::RED * 0.8])
        } else {
            *rng.choose(&[ral::LIGHT_GRAY, ral::BLACK, ral::YELLOW * 0.85, ral::GRAY])
        };
        let (height, depth) = if large { (rng.range(&(70.0..80.0)), rng.range(&(36.0..44.0))) } else { (rng.range(&(50.0..60.0)), 30.0) };
        Self { large, actuator, metal, color, height: height * MM, depth: depth * MM, m12: rng.chance(0.4) }
    }

    pub fn width(&self) -> f32 {
        if self.large { 40.0 * MM } else { 31.0 * MM }
    }

    pub fn holes(&self) -> [Vec3; 2] {
        let spacing = if self.large { 30.0 } else { 20.0 } * MM;
        [-0.5, 0.5].map(|s| Vec3::new(0.0, 0.35 * self.height + s * spacing, 0.0))
    }

    pub fn hole_diameter(&self) -> f32 {
        if self.large { 5.5 * MM } else { 4.3 * MM }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        limit(self, rng)
    }
}

pub fn limit_switch(rng: &mut Rng) -> Part {
    LimitSwitch::sample(rng).build(rng)
}

fn limit(s: &LimitSwitch, rng: &mut Rng) -> Part {
    let LimitSwitch { large, metal, color, .. } = *s;
    let actuator = s.actuator.name();
    let mut part = Part::new(
        "limit_switch",
        format!(
            "Position switch {}, {actuator}, {} housing",
            if large { "EN 50041" } else { "EN 50047" },
            if metal { "die-cast" } else { "plastic" }
        ),
    );
    let body_m = part.material(if metal { finish::paint(rng, color) } else { finish::molded_batch(rng, color) });
    let head_color = if rng.chance(0.6) { ral::BLACK } else { color };
    let head_m = part.material(finish::molded_batch(rng, head_color));
    let steel_finish = if rng.chance(0.6) { finish::zinc_plated(rng) } else { finish::stainless(rng, Grain::None) };
    let steel = part.material(steel_finish.clone());
    let mm = MM;
    let (w, h, d) = (s.width(), s.height, s.depth);

    let hole_r = 0.5 * s.hole_diameter();
    let holes: Vec<Vec<Vec2>> = s.holes().iter().map(|c| circle_at(Vec2::new(c.x, c.y), hole_r, 20)).collect();
    let outline = shifted(&rounded_rect(Vec2::new(w, h), rng.range(&(1.5..4.0)) * mm), Vec2::new(0.0, 0.5 * h));
    part.add(body_m, &prism(&outline, &holes, -0.5 * d, 0.5 * d, 0.8 * mm));
    part.hull(hull::cuboid(Vec3::new(-0.5 * w, 0.0, -0.5 * d), Vec3::new(0.5 * w, h, 0.5 * d)));
    let cover_h = 0.4 * h;
    let cover_y = 0.75 * h - 0.5 * cover_h;
    let cover = shifted(&rounded_rect(Vec2::new(w - 3.0 * mm, cover_h), 2.0 * mm), Vec2::new(0.0, cover_y));
    part.add(body_m, &prism(&cover, &[], 0.5 * d - 0.5 * mm, 0.5 * d + 1.5 * mm, 0.5 * mm));
    let screws = if large { 4 } else { 2 };
    for k in 0..screws {
        let (sx, sy) = if screws == 4 { ([-1.0, 1.0][k % 2], [-1.0, 1.0][k / 2]) } else { (0.0, [-1.0, 1.0][k]) };
        let at = Vec3::new(sx * (0.5 * w - 5.0 * mm), cover_y + sy * (0.5 * cover_h - 3.5 * mm), 0.5 * d + 1.4 * mm);
        part.add(
            steel,
            &slotted_head(2.0 * mm, 1.2 * mm, true).transformed(Affine3A::from_translation(at) * Affine3A::from_rotation_x(PI / 2.0)),
        );
    }

    let head_h = rng.range(&(16.0..22.0)) * mm;
    let head_w = w - 1.0 * mm;
    let head_d = d.min(head_w);
    let (min, max) = (Vec3::new(-0.5 * head_w, h - 1.0 * mm, -0.5 * head_d), Vec3::new(0.5 * head_w, h + head_h, 0.5 * head_d));
    part.add(head_m, &rounded_box(min, max, 2.5 * mm));
    part.hull(hull::cuboid(min, max));
    let roller_color = if rng.chance(0.7) { ral::BLACK } else { Vec3::splat(0.5) };
    let roller_finish = finish::molded_batch(rng, roller_color);
    let roller_r = rng.range(&(6.0..10.0)) * mm;
    let roller_w = rng.range(&(6.0..8.0)) * mm;
    let roller = |at: Vec3, axis: Affine3A| {
        let profile = rounded(
            &[
                Vec2::new(0.0, -0.5 * roller_w),
                Vec2::new(roller_r, -0.5 * roller_w),
                Vec2::new(roller_r, 0.5 * roller_w),
                Vec2::new(0.0, 0.5 * roller_w),
            ],
            &[Corner::Sharp, Corner::Fillet(1.0 * mm), Corner::Fillet(1.0 * mm)],
            false,
        );
        revolve(&profile, segments_for(roller_r)).transformed(Affine3A::from_translation(at) * axis)
    };
    let along_x = Affine3A::from_rotation_z(-PI / 2.0);
    let top = h + head_h;
    if actuator.contains("lever") {
        let hub_y = h + 0.55 * head_h;
        let hub_r = rng.range(&(5.0..7.0)) * mm;
        let hub = cylinder(hub_r, 0.0, 3.0 * mm, 0.5 * mm, 32);
        part.add(head_m, &hub.transformed(Affine3A::from_translation(Vec3::new(0.5 * head_w - 0.5 * mm, hub_y, 0.0)) * along_x));
        let lever_len = if actuator.starts_with("adjustable") { rng.range(&(40.0..70.0)) } else { rng.range(&(22.0..35.0)) } * mm;
        let lever = part.joint("lever", Joint::revolute("lever", 0, 0, Vec3::X, Vec3::new(0.0, hub_y, 0.0), -1.2..1.2).spread(0.4).held());
        let steel = part.material_on(lever, steel_finish.clone());
        let roller_m = part.material_on(lever, roller_finish);
        let angle = PI / 2.0;
        let dir = Vec2::from_angle(angle);
        let (a, end) = (Vec2::new(0.0, hub_y), Vec2::new(0.0, hub_y) + dir * lever_len);
        let half = 4.0 * mm;
        let side = dir.perp().to_angle();
        let mut bar = crate::mesh::arc(a, half, side, side + PI, 10);
        bar.extend(crate::mesh::arc(end, half, side + PI, side + TAU, 10));
        let (x0, t) = (0.5 * head_w + 2.5 * mm, 2.5 * mm);
        part.add(steel, &extrude_x(&bar, &[], x0, x0 + t, 0.3 * mm));
        let roller_x = x0 + t + 0.5 * roller_w + 0.3 * mm;
        part.add(roller_m, &roller(Vec3::new(roller_x, end.y, end.x), along_x));
        let axle = cylinder(1.5 * mm, 0.0, roller_w + 1.5 * mm, 0.2 * mm, 16);
        part.add(steel, &axle.transformed(Affine3A::from_translation(Vec3::new(x0, end.y, end.x)) * along_x));
        let reach = roller_r.max(half);
        part.hull_on(lever, bar.iter().flat_map(|q| [Vec3::new(x0, q.y, q.x), Vec3::new(x0 + t, q.y, q.x)]).collect());
        part.hull_on(
            lever,
            hull::cuboid(
                Vec3::new(x0 + t, end.y - reach, end.x - reach),
                Vec3::new(roller_x + 0.5 * roller_w, end.y + reach, end.x + reach),
            ),
        );
    } else {
        let plunger_r = rng.range(&(4.0..6.0)) * mm;
        let stroke = rng.range(&(6.0..12.0)) * mm;
        let travel = (stroke - 3.5 * mm).min(6.0 * mm);
        let plunger = part.joint("plunger", Joint::prismatic("push", 0, 0, Vec3::Y, -travel..0.0).spread(0.3).held());
        let steel = part.material_on(plunger, steel_finish.clone());
        let roller_m = part.material_on(plunger, roller_finish);
        part.add(steel, &cylinder(plunger_r, top - 1.0 * mm, top + stroke, 0.5 * mm, 32));
        part.add(head_m, &cylinder(plunger_r + 2.5 * mm, top - 1.0 * mm, top + 2.0 * mm, 0.6 * mm, 32));
        part.hull(hull::cylinder(plunger_r + 2.5 * mm, top, top + 2.0 * mm));
        part.hull_on(plunger, hull::cylinder(plunger_r, top + 2.0 * mm, top + stroke));
        if actuator == "roller plunger" {
            let (min, max) = (
                Vec3::new(-0.5 * roller_w - 1.5 * mm, top + stroke - 1.0 * mm, -plunger_r),
                Vec3::new(0.5 * roller_w + 1.5 * mm, top + stroke + roller_r, plunger_r),
            );
            part.add(steel, &rounded_box(min, max, 1.0 * mm));
            part.add(roller_m, &roller(Vec3::new(0.0, top + stroke + roller_r, 0.0), along_x));
            part.hull_on(
                plunger,
                hull::cuboid(
                    Vec3::new(-0.5 * roller_w - 1.5 * mm, top + stroke, -roller_r),
                    Vec3::new(0.5 * roller_w + 1.5 * mm, top + stroke + 2.0 * roller_r, roller_r),
                ),
            );
        } else {
            part.add(steel, &crate::mesh::sphere(plunger_r, 32).transformed(Affine3A::from_translation(Vec3::new(0.0, top + stroke, 0.0))));
            part.hull_on(plunger, hull::cylinder(plunger_r, top + stroke, top + stroke + plunger_r));
        }
    }
    if s.m12 {
        Rear { connector: Some(Circular::M12), cable_r: 0.0, relief: 0.0 }.build(
            &mut part,
            Affine3A::from_translation(Vec3::new(0.0, 0.2 * mm, 0.0)),
            7.0 * mm,
            rng,
        );
    } else {
        let color = if rng.chance(0.5) { ral::BLACK } else { ral::LIGHT_GRAY };
        let gland_m = part.material(finish::molded_batch(rng, color));
        let sw = if large { 22.0 } else { 19.0 } * mm;
        part.add(gland_m, &hex_ring(sw, -5.0 * mm, 0.5 * mm, 3.0 * mm, 0.0));
        let cap = [
            Vec2::new(3.0 * mm, -14.0 * mm),
            Vec2::new(0.45 * sw, -14.0 * mm),
            Vec2::new(0.47 * sw, -5.0 * mm),
            Vec2::new(3.0 * mm, -5.0 * mm),
        ];
        part.add(gland_m, &crate::mesh::revolve_closed(&rounded(&cap, &[Corner::Sharp, Corner::Fillet(3.0 * mm)], true), 48));
        part.hull(hull::hex_prism(sw, -14.0 * mm, 0.0, 0.0));
    }
    part
}

pub fn rotary_encoder(rng: &mut Rng) -> Part {
    let s = RotaryEncoder::sample(rng);
    let mut part = s.build(rng);
    if let Some(exit) = s.cable_exit() {
        part.outlet(pigtail(exit, 5, rng));
    }
    part
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EncoderFlange {
    Clamping,
    Synchro,
    HollowShaft,
    BlindHollowShaft,
}

impl EncoderFlange {
    pub fn name(self) -> &'static str {
        match self {
            EncoderFlange::Clamping => "clamping flange",
            EncoderFlange::Synchro => "synchro flange",
            EncoderFlange::HollowShaft => "hollow shaft",
            EncoderFlange::BlindHollowShaft => "blind hollow shaft",
        }
    }

    pub fn hollow(self) -> bool {
        matches!(self, EncoderFlange::HollowShaft | EncoderFlange::BlindHollowShaft)
    }
}

#[derive(Clone, Copy, Debug)]
pub struct RotaryEncoder {
    pub diameter: f32,
    pub flange: EncoderFlange,
    pub shaft_d: f32,
    pub shaft_length: f32,
    pub pilot: f32,
    pub rear: Rear,
    pub radial_exit: bool,
    pub absolute: bool,
    pub length: f32,
}

impl RotaryEncoder {
    pub fn sample(rng: &mut Rng) -> Self {
        use EncoderFlange::*;
        let diameter = *rng.choose(&[36.0, 40.0, 50.0, 58.0, 58.0, 58.0]) * MM;
        let flange = *rng.choose(&[Clamping, Synchro, HollowShaft, BlindHollowShaft]);
        let shaft_d = match flange {
            HollowShaft | BlindHollowShaft => *rng.choose(&[8.0, 10.0, 12.0, 14.0]),
            Synchro => 6.0,
            Clamping => *rng.choose(&[6.0, 10.0, 10.0]),
        } * MM;
        let connector = match rng.below(6) {
            0 | 1 => Some(Circular::M12),
            2 if diameter >= 50.0 * MM => Some(Circular::M23),
            _ => None,
        };
        let rear = Rear::of(connector, rng.range(&(2.5..3.5)) * MM, rng);
        let radial_exit = rng.chance(0.7);
        let absolute = !rng.chance(0.6);
        let length = rng.range(&(0.55..0.85)) * diameter;
        let shaft_length = rng.range(&(10.0..20.0)) * MM;
        let pilot = if flange == Synchro { rng.range(&(3.0..4.0)) } else { rng.range(&(8.0..10.0)) } * MM;
        Self { diameter, flange, shaft_d, shaft_length, pilot, rear, radial_exit, absolute, length }
    }

    fn cap_height(&self) -> f32 {
        0.22 * self.length
    }

    fn boss(&self) -> (f32, f32) {
        let r = match self.rear.connector {
            Some(c) => 0.5 * c.thread().0 + 2.5 * MM,
            None => 6.0 * MM,
        };
        (r, 4.5 * MM)
    }

    fn boss_base(&self) -> Affine3A {
        let (boss_r, _) = self.boss();
        if self.radial_exit {
            Affine3A::from_translation(Vec3::new(
                0.5 * self.diameter - 1.0 * MM,
                (-self.length + 0.5 * self.cap_height()).min(-boss_r - 1.0 * MM),
                0.0,
            )) * Affine3A::from_rotation_z(-PI / 2.0)
        } else {
            Affine3A::from_translation(Vec3::new(0.0, -self.length + 0.5 * MM, 0.0)) * Affine3A::from_rotation_x(PI)
        }
    }

    fn rear_frame(&self) -> Affine3A {
        self.boss_base() * Affine3A::from_translation(Vec3::new(0.0, self.boss().1, 0.0)) * Affine3A::from_rotation_x(PI)
    }

    pub fn cable_exit(&self) -> Option<CableExit> {
        self.rear.exit(self.rear_frame())
    }

    pub fn receptacle(&self) -> Option<Receptacle> {
        self.rear.receptacle(self.rear_frame())
    }

    pub fn pilot_diameter(&self) -> Option<f32> {
        let shaft_r = 0.5 * self.shaft_d;
        match self.flange {
            EncoderFlange::Clamping => Some(2.0 * (0.31 * self.diameter).max(shaft_r + 6.0 * MM)),
            EncoderFlange::Synchro => Some(2.0 * (0.43 * self.diameter).max(shaft_r + 6.0 * MM)),
            _ => None,
        }
    }

    pub fn front(&self) -> f32 {
        if self.flange.hollow() { 6.0 * MM } else { self.pilot }
    }

    pub fn holes(&self) -> Vec<Vec3> {
        let (radius, y) = match (self.flange, self.pilot_diameter()) {
            (EncoderFlange::Clamping, Some(p)) => (0.25 * p + 0.25 * self.diameter, 0.0),
            (EncoderFlange::Synchro, Some(p)) => (0.375 * p, self.pilot),
            _ => return Vec::new(),
        };
        (0..3)
            .map(|k| {
                let a = PI / 2.0 + TAU * k as f32 / 3.0;
                Vec3::new(radius * a.cos(), y, -radius * a.sin())
            })
            .collect()
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        encoder(self, rng)
    }
}

fn encoder(s: &RotaryEncoder, rng: &mut Rng) -> Part {
    let RotaryEncoder { rear, radial_exit, .. } = *s;
    let (diameter, shaft_d) = (metric::mm(s.diameter, 2), metric::mm(s.shaft_d, 2));
    let flange = s.flange.name();
    let hollow = s.flange.hollow();
    let kind = if s.absolute { "Absolute" } else { "Incremental" };
    let mut part = Part::new(
        "rotary_encoder",
        format!("{kind} encoder Ø{diameter}, {flange}, shaft Ø{shaft_d}, {} {}", rear.name(), if radial_exit { "radial" } else { "axial" }),
    );
    let housing =
        part.material(if rng.chance(0.35) { finish::anodized(rng, Some(Vec3::splat(0.03))) } else { finish::blasted_aluminium(rng) });
    let cap_m = part.material(if rng.chance(0.5) { finish::molded_batch(rng, ral::BLACK) } else { finish::blasted_aluminium(rng) });
    let shaft_finish = finish::stainless(rng, Grain::U);
    let shaft_m = part.material(shaft_finish.clone());
    let hole_m = part.material(Material::plastic(Vec3::splat(0.02), 0.7));
    let mm = MM;
    let r = 0.5 * s.diameter;
    let length = s.length;
    let segments = segments_for(r);
    let shaft_r = 0.5 * s.shaft_d;
    let bore = if hollow { shaft_r + 0.8 * mm } else { 0.0 };
    let cap_h = s.cap_height();
    let body = [Vec2::new(r, -length + cap_h), Vec2::new(r, 0.0), Vec2::new(bore, 0.0)];
    let body: Vec<Vec2> = match flange {
        "hollow shaft" => [Vec2::new(bore, -length + cap_h)].into_iter().chain(body).collect(),
        "blind hollow shaft" => [Vec2::new(0.0, -length + cap_h)]
            .into_iter()
            .chain(body)
            .chain([Vec2::new(bore, -0.6 * length), Vec2::new(0.0, -0.6 * length)])
            .collect(),
        _ => [Vec2::new(0.0, -length + cap_h)].into_iter().chain(body).collect(),
    };
    let mut corners = vec![Corner::Sharp; body.len()];
    corners[2] = Corner::Chamfer(0.6 * mm);
    let body = rounded(&body, &corners, flange == "hollow shaft");
    part.add(housing, &if flange == "hollow shaft" { crate::mesh::revolve_closed(&body, segments) } else { revolve(&body, segments) });
    let through = flange == "hollow shaft";
    let cap_in = if through { bore } else { 0.0 };
    let cap = [
        Vec2::new(cap_in, -length),
        Vec2::new(r - 0.3 * mm, -length),
        Vec2::new(r - 0.3 * mm, -length + cap_h + 0.2 * mm),
        Vec2::new(cap_in, -length + cap_h + 0.2 * mm),
    ];
    let cap = rounded(&cap, &[Corner::Sharp, Corner::Fillet(1.5 * mm), Corner::Sharp, Corner::Sharp], through);
    part.add(cap_m, &if through { crate::mesh::revolve_closed(&cap, segments) } else { revolve(&cap, segments) });
    if hollow {
        part.hulls(hull::ring(bore, r, -length, 0.0, 6));
    } else {
        part.hull(hull::cylinder(r, -length, 0.0));
    }
    let front;
    match flange {
        "clamping flange" => {
            let (pilot_r, pilot_h) = (0.5 * s.pilot_diameter().unwrap_or_default(), s.pilot);
            part.add(housing, &cylinder(pilot_r, -0.1 * mm, pilot_h, 0.5 * mm, segments_for(pilot_r)));
            part.hull(hull::cylinder(pilot_r, 0.0, pilot_h));
            front = pilot_h;
            tapped_holes(&mut part, hole_m, 3, 0.5 * (pilot_r + r), 0.0, 1.4 * mm);
        }
        "synchro flange" => {
            let (pilot_r, pilot_h) = (0.5 * s.pilot_diameter().unwrap_or_default(), s.pilot);
            part.add(housing, &cylinder(pilot_r, -0.1 * mm, pilot_h, 0.3 * mm, segments));
            part.add(hole_m, &tube(r - 1.5 * mm, r + 0.02 * mm, -4.0 * mm, -2.5 * mm, 0.0, segments));
            part.hull(hull::cylinder(pilot_r, 0.0, pilot_h));
            front = pilot_h;
            tapped_holes(&mut part, hole_m, 3, 0.75 * pilot_r, pilot_h, 1.4 * mm);
        }
        _ => {
            let ring_r = shaft_r + rng.range(&(4.0..6.0)) * mm;
            let ring_h = 6.0 * mm;
            let turn = Joint::revolute("shaft", 0, 0, Vec3::Y, Vec3::ZERO, -PI..PI).held();
            let shaft = part.joint("shaft", turn);
            let shaft_m = part.material_on(shaft, shaft_finish.clone());
            part.add(shaft_m, &tube(shaft_r, ring_r, 0.0, ring_h, 0.4 * mm, segments_for(ring_r)));
            let sleeve_end = if through { -length - 0.3 * mm } else { -0.6 * length };
            part.add(shaft_m, &tube(shaft_r, bore + 0.1 * mm, sleeve_end, 0.1 * mm, 0.2 * mm, segments_for(shaft_r)));
            let screw = slotted_head(1.4 * mm, 1.6 * mm, false);
            part.add(
                shaft_m,
                &screw.transformed(
                    Affine3A::from_translation(Vec3::new(ring_r - 0.3 * mm, 0.5 * ring_h, 0.0)) * Affine3A::from_rotation_z(-PI / 2.0),
                ),
            );
            for h in hull::ring(shaft_r, ring_r, 0.0, ring_h, 4) {
                part.hull_on(shaft, h);
            }
            let tether_m = part.material(finish::stainless(rng, Grain::None));
            let arm = r + rng.range(&(8.0..18.0)) * mm;
            let a = rng.range(&(0.0..TAU));
            let from = (0.4 * r).max(ring_r + 1.5 * mm);
            let slot = shifted(&rounded_rect(Vec2::new(8.0 * mm, 3.2 * mm), 1.6 * mm), Vec2::new(arm - 6.0 * mm, 0.0));
            let plate = shifted(&rounded_rect(Vec2::new(arm - from + 2.0 * mm, 10.0 * mm), 3.0 * mm), Vec2::new(0.5 * (arm + from), 0.0));
            let turn = Affine3A::from_rotation_y(a);
            part.add(tether_m, &plate_xz(&plate, &[slot], 0.05 * mm, 0.85 * mm, 0.1 * mm).transformed(turn));
            part.hull(hull::transformed(
                &hull::cuboid(Vec3::new(from - 1.0 * mm, 0.0, -5.0 * mm), Vec3::new(arm + 1.0 * mm, 0.9 * mm, 5.0 * mm)),
                turn,
            ));
            front = ring_h;
        }
    }
    if !hollow {
        let shaft_len = s.shaft_length;
        let flat = rng.chance(0.4);
        let profile = rounded(
            &[
                Vec2::new(0.0, front - 1.0 * mm),
                Vec2::new(shaft_r, front - 1.0 * mm),
                Vec2::new(shaft_r, front + shaft_len),
                Vec2::new(0.0, front + shaft_len),
            ],
            &[Corner::Sharp, Corner::Sharp, Corner::Chamfer(0.4 * mm)],
            false,
        );
        let profile = densify(&profile, 1.0 * mm, false);
        let flat_from = front + 0.3 * shaft_len;
        let link = if flat { part.joint("shaft", Joint::revolute("shaft", 0, 0, Vec3::Y, Vec3::ZERO, -PI..PI).held()) } else { 0 };
        let shaft_m = if flat { part.material_on(link, shaft_finish) } else { shaft_m };
        let shaft = radial(profile.len(), 48, false, |theta, i| {
            let q = profile[i];
            let x = if flat && q.y > flat_from && theta.cos() > 0.0 { q.x.min(0.8 * shaft_r / theta.cos()) } else { q.x };
            Vec2::new(x, q.y)
        });
        part.add(shaft_m, &shaft);
        part.hull_on(link, hull::cylinder(shaft_r, front, front + shaft_len));
    }
    let (boss_r, boss_h) = s.boss();
    let base = s.boss_base();
    let boss =
        if rear.connector.is_some() { cylinder(boss_r, 0.0, boss_h, 0.5 * mm, 32) } else { hex_ring(2.0 * boss_r, 0.0, boss_h, 0.0, 0.0) };
    part.add(cap_m, &boss.transformed(base));
    part.hull(hull::transformed(&hull::cylinder(boss_r / (PI / 6.0).cos(), 0.0, boss_h), base));
    rear.build(&mut part, s.rear_frame(), boss_r, rng);
    part
}

fn tapped_holes(part: &mut Part, slot: usize, count: u32, radius: f32, y: f32, hole_r: f32) {
    for k in 0..count {
        let a = PI / 2.0 + TAU * k as f32 / count as f32;
        let c = Vec3::new(radius * a.cos(), y, -radius * a.sin());
        part.add(slot, &cylinder(hole_r, -0.5 * MM, 0.02 * MM, 0.0, 16).transformed(Affine3A::from_translation(c)));
    }
}
