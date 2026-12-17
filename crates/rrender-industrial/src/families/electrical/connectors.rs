use std::f32::consts::{PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::{cable_color, hex_ring, hex_ring_hulls, knurled_ring, ral};
use crate::cabling::{Cable, CableExit, Outlet};
use crate::finish::{self, Grain};
use crate::mesh::{
    Corner, Shape, arc, circle, cylinder, densify, loft, plate_xz, radial, rect, revolve, revolve_closed, rounded, segments_for, tube,
};
use crate::metric::{self, MM};
use crate::{Part, hull};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Circular {
    M8,
    M12,
    M23,
}

impl Circular {
    pub fn name(self) -> &'static str {
        match self {
            Circular::M8 => "M8",
            Circular::M12 => "M12",
            Circular::M23 => "M23",
        }
    }
    pub fn thread(self) -> (f32, f32) {
        match self {
            Circular::M8 => (8.0 * MM, 0.5 * MM),
            Circular::M12 => (12.0 * MM, 1.0 * MM),
            Circular::M23 => (23.0 * MM, 1.0 * MM),
        }
    }
    fn pins(self, rng: &mut Rng) -> (u32, f32) {
        let count = match self {
            Circular::M8 => *rng.choose(&[3, 4, 4]),
            Circular::M12 => *rng.choose(&[4, 4, 5, 8]),
            Circular::M23 => *rng.choose(&[12, 17]),
        };
        (count, self.pin_circle())
    }

    pub fn pin_circle(self) -> f32 {
        match self {
            Circular::M8 => 1.75 * MM,
            Circular::M12 => 2.5 * MM,
            Circular::M23 => 5.5 * MM,
        }
    }
}

fn pins(count: u32, circle_r: f32, y: f32, height: f32, radius: f32) -> Shape {
    let mut s = Shape::new();
    let pin = revolve(
        &rounded(
            &[Vec2::new(0.0, y), Vec2::new(radius, y), Vec2::new(radius, y + height), Vec2::new(0.0, y + height)],
            &[Corner::Sharp, Corner::Sharp, Corner::Fillet(0.6 * radius), Corner::Sharp],
            false,
        ),
        12,
    );
    let around = if count >= 5 { count - 1 } else { count };
    for k in 0..around {
        let a = TAU * k as f32 / around as f32 + PI / 4.0;
        s.append_at(&pin, Affine3A::from_translation(Vec3::new(circle_r * a.cos(), 0.0, circle_r * a.sin())));
    }
    if count >= 5 {
        s.append(&pin);
    }
    s
}

pub fn male_receptacle(size: Circular, rng: &mut Rng) -> ([Shape; 3], f32) {
    let (d, p) = size.thread();
    let length = (d * rng.range(&(0.7..0.8))).min(11.0 * MM);
    let major = 0.5 * d;
    let minor = metric::external_minor(d, p);
    let inner = minor - 0.12 * d;
    let tip = minor - 0.1 * p;
    let mut sleeve = metric::external_thread(d, p, 0.0, length, |r, y| r.min(tip + (length - y)));
    sleeve.append(&revolve(&[Vec2::new(inner, length), Vec2::new(inner, 0.25 * length)], segments_for(major)));
    sleeve.append(&metric::annulus(inner, tip, length, true, segments_for(major)));
    sleeve.append(&metric::annulus(0.0, minor, 0.0, false, segments_for(major)));
    let floor = 0.25 * length;
    let carrier = cylinder(inner + 0.05 * MM, 0.0, floor, 0.0, segments_for(inner));
    let (count, circle_r) = size.pins(rng);
    let pin_r = if size == Circular::M8 { 0.4 * MM } else { 0.5 * MM };
    let pins = pins(count, circle_r.min(0.6 * inner), floor, 0.55 * length, pin_r);
    ([sleeve, carrier, pins], length)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Receptacle {
    pub size: Circular,
    pub plug: Affine3A,
}

impl Receptacle {
    pub fn placed(self, pose: Affine3A) -> Self {
        Self { plug: pose * self.plug, ..self }
    }

    pub fn out(&self) -> Vec3 {
        self.plug.transform_vector3(Vec3::NEG_Y).normalize_or(Vec3::NEG_Y)
    }
}

#[derive(Clone, Copy, Debug)]
pub struct CircularConnector {
    pub size: Circular,
    pub angled: bool,
    pub male: bool,
    pub pins: u32,
    pub body_color: Vec3,
    pub cable_color: Vec3,
    pub stainless: bool,
    pub nut_r: f32,
    pub nut_len: f32,
    pub grip_len: f32,
    pub relief_len: f32,
    pub cable: f32,
}

impl CircularConnector {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::new(if rng.chance(0.6) { Circular::M12 } else { Circular::M8 }, rng)
    }

    pub fn new(size: Circular, rng: &mut Rng) -> Self {
        if size == Circular::M23 {
            return Self::m23(rng);
        }
        let angled = rng.chance(0.4);
        let male = rng.chance(0.35);
        let (pins, _) = size.pins(rng);
        let body_color = match rng.below(6) {
            0..=2 => ral::BLACK,
            3 => Vec3::new(0.25, 0.26, 0.26),
            4 => ral::YELLOW * 0.9,
            _ => cable_color(rng),
        };
        let cable_color = if rng.chance(0.6) { body_color } else { super::cable_color(rng) };
        let m12 = size == Circular::M12;
        Self {
            size,
            angled,
            male,
            pins,
            body_color,
            cable_color,
            stainless: !rng.chance(0.75),
            nut_r: if m12 { rng.range(&(7.2..7.8)) } else { rng.range(&(4.7..5.1)) } * MM,
            nut_len: if m12 { rng.range(&(10.0..12.5)) } else { rng.range(&(7.5..9.0)) } * MM,
            grip_len: if m12 { rng.range(&(18.0..26.0)) } else { rng.range(&(12.0..18.0)) } * MM,
            relief_len: rng.range(&(6.0..14.0)) * MM,
            cable: if m12 { rng.range(&(4.4..6.0)) } else { rng.range(&(3.2..4.4)) } * MM,
        }
    }

    fn m23(rng: &mut Rng) -> Self {
        let (pins, _) = Circular::M23.pins(rng);
        let body_color = if rng.chance(0.8) { ral::BLACK } else { Vec3::new(0.25, 0.26, 0.26) };
        let cable_color = *rng.choose(&[ral::ORANGE * 0.8, ral::ORANGE * 0.8, Vec3::new(0.03, 0.22, 0.08), ral::BLACK]);
        Self {
            size: Circular::M23,
            angled: rng.chance(0.7),
            male: false,
            pins,
            body_color,
            cable_color,
            stainless: rng.chance(0.2),
            nut_r: rng.range(&(13.0..14.5)) * MM,
            nut_len: rng.range(&(16.0..21.0)) * MM,
            grip_len: rng.range(&(34.0..46.0)) * MM,
            relief_len: rng.range(&(12.0..20.0)) * MM,
            cable: rng.range(&(8.0..13.0)) * MM,
        }
    }

    pub fn mating(receptacle: &Receptacle, rng: &mut Rng) -> Self {
        Self { male: false, ..Self::new(receptacle.size, rng) }
    }

    pub fn cable(&self, rng: &mut Rng) -> Cable {
        let m23 = self.size == Circular::M23;
        let cable = if m23 { Cable::servo(rng) } else { Cable::cordset(rng) };
        let name = format!("{} {} cable PUR, Ø{:.1} mm", self.size.name(), if m23 { "servo" } else { "sensor" }, self.cable / MM);
        let min_bend = cable.min_bend / cable.diameter * self.cable;
        Cable { name, diameter: self.cable, color: self.cable_color, min_bend, ..cable }
    }

    fn grip_r(&self) -> f32 {
        0.93 * self.nut_r
    }

    fn grip_top(&self) -> (f32, f32) {
        let top = -self.nut_len + 0.6 * MM;
        (top, top - 3.0 * MM - self.grip_r())
    }

    pub fn cable_exit(&self) -> CableExit {
        let (top, cy) = self.grip_top();
        if self.angled {
            let x0 = self.grip_len - self.grip_r() - 0.5 * MM;
            CableExit::new(Vec3::new(x0 + self.relief_len, cy, 0.0), Vec3::X, self.cable)
        } else {
            CableExit::new(Vec3::Y * (top - self.grip_len - self.relief_len), Vec3::NEG_Y, self.cable)
        }
    }

    pub fn thread(&self) -> (f32, f32) {
        self.size.thread()
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        cordset(self, rng)
    }
}

pub fn circular_connector(rng: &mut Rng) -> Part {
    let s = CircularConnector::sample(rng);
    let mut part = s.build(rng);
    let cores = crate::cabling::sensor_cores((s.pins as usize).min(5));
    part.outlet(Outlet::new(s.cable_exit(), s.cable(rng)).length(0.5..3.0).carried(0.85).cores(cores));
    part
}

fn cordset(s: &CircularConnector, rng: &mut Rng) -> Part {
    let CircularConnector { size, angled, male, pins: count, body_color, .. } = *s;
    let circle_r = size.pin_circle();
    let (nut_finish, nut_m) =
        if s.stainless { ("stainless", finish::stainless(rng, Grain::U)) } else { ("nickel brass", finish::nickel(rng)) };
    let mut part = Part::new(
        "circular_connector",
        format!(
            "{} cordset, {}-pin {}, {}, {} nut",
            size.name(),
            count,
            if male { "male" } else { "female" },
            if angled { "angled" } else { "straight" },
            nut_finish
        ),
    );
    let nut = part.material(nut_m);
    let body = part.material(finish::molded_batch(rng, body_color));
    let insert = part.material(finish::molded_batch(rng, ral::BLACK));
    let gold = part.material(Material::metal(finish::f0::GOLD * rng.range(&(0.85..1.0)), rng.range(&(0.15..0.3))));

    let (d, p) = size.thread();
    let (nut_r, nut_len) = (s.nut_r, s.nut_len);
    let teeth = match size {
        Circular::M8 => 32,
        Circular::M12 => 48,
        Circular::M23 => 72,
    };
    let minor = metric::internal_minor(d, p);
    let knurl_from = nut_len * rng.range(&(0.3..0.45));
    part.add(nut, &knurled_ring(minor + 0.2 * MM, nut_r, -nut_len + knurl_from, 0.0, teeth, 0.3 * MM));
    part.add(nut, &tube(minor + 0.2 * MM, nut_r - 0.4 * MM, -nut_len, -nut_len + knurl_from + 0.1 * MM, 0.2 * MM, segments_for(nut_r)));
    let mouth = 0.45 * nut_len;
    part.add(nut, &metric::internal_thread(d, p, -mouth, 0.0, |r, y| r.max(0.5 * d + 0.2 * MM - (-y).min(0.4 * MM))));
    let face_y = -mouth;
    let insert_r = minor - 0.05 * MM;
    if male {
        part.add(insert, &cylinder(insert_r, face_y - 3.0 * MM, face_y - 2.0 * MM, 0.0, segments_for(insert_r)));
        let pin_r = if size == Circular::M8 { 0.4 * MM } else { 0.5 * MM };
        part.add(gold, &pins(count, circle_r, face_y - 2.0 * MM, 0.75 * mouth + 1.5 * MM, pin_r));
    } else {
        let socket_r = match size {
            Circular::M8 => 0.55 * MM,
            Circular::M12 => 0.75 * MM,
            Circular::M23 => 0.9 * MM,
        };
        let around = if count >= 5 { count - 1 } else { count };
        let mut holes: Vec<Vec<Vec2>> = (0..around)
            .map(|k| {
                let a = TAU * k as f32 / around as f32 + PI / 4.0;
                circle(socket_r, 12).into_iter().map(|q| q + Vec2::from_angle(a) * circle_r).collect()
            })
            .collect();
        if count >= 5 {
            holes.push(circle(socket_r, 12));
        }
        part.add(insert, &plate_xz(&circle(insert_r, segments_for(insert_r)), &holes, face_y - 2.5 * MM, face_y, 0.15 * MM));
        part.add(insert, &cylinder(insert_r, face_y - 6.0 * MM, face_y - 2.5 * MM, 0.0, segments_for(insert_r)));
    }

    let grip_r = s.grip_r();
    let cable_r = 0.5 * s.cable;
    let flutes = *rng.choose(&[6u32, 8, 10, 12]);
    let flute_depth = rng.range(&(0.4..0.8)) * MM;
    let (grip_len, relief_len) = (s.grip_len, s.relief_len);
    let (top, cy) = s.grip_top();
    let mut hulls = vec![hull::cylinder(nut_r, -nut_len, 0.0)];
    if !angled {
        let y1 = top - grip_len;
        let relief_r = grip_r * rng.range(&(0.5..0.65));
        let profile = densify(
            &rounded(
                &[
                    Vec2::new(0.0, y1 - relief_len),
                    Vec2::new(cable_r * 1.2, y1 - relief_len),
                    Vec2::new(relief_r, y1 - 0.5 * MM),
                    Vec2::new(grip_r * 0.9, y1),
                    Vec2::new(grip_r, y1 + 0.12 * grip_len),
                    Vec2::new(grip_r, top - 1.0 * MM),
                    Vec2::new(grip_r * 0.92, top),
                    Vec2::new(0.0, top),
                ],
                &[
                    Corner::Sharp,
                    Corner::Fillet(0.5 * MM),
                    Corner::Fillet(0.8 * MM),
                    Corner::Fillet(1.5 * MM),
                    Corner::Fillet(2.0 * MM),
                    Corner::Fillet(0.6 * MM),
                    Corner::Fillet(0.4 * MM),
                ],
                false,
            ),
            0.8 * MM,
            false,
        );
        let fluted = (y1 + 0.18 * grip_len)..(top - 2.0 * MM);
        part.add(
            body,
            &radial(profile.len(), flutes * 8, false, |theta, i| {
                let q = profile[i];
                let groove = if fluted.contains(&q.y) { flute_depth * (0.5 + 0.5 * (theta * flutes as f32).cos()).powi(4) } else { 0.0 };
                Vec2::new(q.x - groove, q.y)
            }),
        );
        hulls.push(hull::cylinder(grip_r, y1, top));
        hulls.push(hull::frustum(cable_r * 1.2, y1 - relief_len, relief_r, y1));
        part.symmetry(Symmetry::none());
    } else {
        let neck_y = cy + grip_r;
        part.add(body, &cylinder(grip_r, neck_y - grip_r, top, 0.6 * MM, segments_for(grip_r)));
        let head_len = grip_len;
        let head = crate::mesh::rounded_box(
            Vec3::new(-grip_r, cy - grip_r, -grip_r),
            Vec3::new(head_len - grip_r, cy + grip_r * 0.98, grip_r),
            grip_r * rng.range(&(0.6..0.95)),
        );
        part.add(body, &head);
        let x0 = head_len - grip_r - 0.5 * MM;
        let relief = revolve(
            &rounded(
                &[Vec2::new(0.0, 0.0), Vec2::new(grip_r * 0.8, 0.0), Vec2::new(cable_r * 1.25, relief_len), Vec2::new(0.0, relief_len)],
                &[Corner::Sharp, Corner::Sharp, Corner::Fillet(1.0 * MM)],
                false,
            ),
            segments_for(grip_r),
        )
        .transformed(Affine3A::from_translation(Vec3::new(x0, cy, 0.0)) * Affine3A::from_rotation_z(-PI / 2.0));
        part.add(body, &relief);
        hulls.push(hull::cylinder(grip_r, neck_y - grip_r, top));
        hulls.push(hull::cuboid(Vec3::new(-grip_r, cy - grip_r, -grip_r), Vec3::new(x0 + relief_len, cy + grip_r, grip_r)));
    }
    part.hulls(hulls);
    part
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GlandSize {
    pub d: f32,
    pub af: f32,
    pub height: f32,
    pub cable_min: f32,
    pub cable_max: f32,
}

pub const GLAND_SIZES: [GlandSize; 6] = [
    GlandSize { d: 12.0, af: 15.0, height: 19.0, cable_min: 3.0, cable_max: 6.5 },
    GlandSize { d: 16.0, af: 19.0, height: 21.0, cable_min: 4.5, cable_max: 10.0 },
    GlandSize { d: 20.0, af: 24.0, height: 23.0, cable_min: 6.0, cable_max: 12.0 },
    GlandSize { d: 25.0, af: 29.0, height: 27.0, cable_min: 9.0, cable_max: 17.0 },
    GlandSize { d: 32.0, af: 36.0, height: 31.0, cable_min: 13.0, cable_max: 21.0 },
    GlandSize { d: 40.0, af: 46.0, height: 36.0, cable_min: 19.0, cable_max: 28.0 },
];

#[derive(Clone, Copy, Debug)]
pub struct CableGland {
    pub size: &'static GlandSize,
    pub brass: bool,
    pub black: bool,
    pub entry: f32,
    pub lock_nut: bool,
    pub washer: bool,
}

impl CableGland {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::with_size(&GLAND_SIZES[[0, 1, 1, 2, 2, 2, 3, 3, 4, 5][rng.below(10)]], rng)
    }

    pub fn metric(d: u32, rng: &mut Rng) -> Self {
        let size = GLAND_SIZES.iter().find(|s| s.d == d as f32).unwrap_or_else(|| panic!("cable gland M{d}: M12 to M40"));
        Self::with_size(size, rng)
    }

    pub fn for_cable(diameter: f32, rng: &mut Rng) -> Option<Self> {
        let size = GLAND_SIZES.iter().find(|s| diameter <= s.cable_max * MM)?;
        Some(Self::with_size(size, rng))
    }

    fn with_size(size: &'static GlandSize, rng: &mut Rng) -> Self {
        let brass = rng.chance(0.35);
        let long = rng.chance(0.25);
        let entry = if long { 15.0 } else { (if size.d < 20.0 { 8.0 } else { 10.0 }) + rng.range(&(0.0..1.5)) } * MM;
        let lock_nut = rng.chance(0.45);
        let washer = rng.chance(0.6);
        Self { size, brass, black: !rng.chance(0.6), entry, lock_nut, washer }
    }

    pub fn thread(&self) -> (f32, f32) {
        (self.size.d * MM, 1.5 * MM)
    }

    pub fn cable_exits(&self, diameter: f32) -> [crate::cabling::CableExit; 2] {
        use crate::cabling::CableExit;
        [
            CableExit::new(Vec3::Y * self.size.height * MM, Vec3::Y, diameter),
            CableExit::new(Vec3::NEG_Y * self.entry, Vec3::NEG_Y, diameter),
        ]
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        gland(self, rng)
    }
}

pub fn cable_gland(rng: &mut Rng) -> Part {
    CableGland::sample(rng).build(rng)
}

fn gland(s: &CableGland, rng: &mut Rng) -> Part {
    let GlandSize { d, af: sw, height, cable_min, cable_max } = *s.size;
    let CableGland { brass, lock_nut, washer, .. } = *s;
    let entry_len = s.entry / MM;
    let long = entry_len > 12.0;
    let (material_name, material) = if brass {
        ("nickel-plated brass", finish::nickel(rng))
    } else {
        let c = if s.black { ral::BLACK } else { ral::LIGHT_GRAY };
        (if s.black { "PA6, black" } else { "PA6, RAL 7035" }, finish::molded_batch(rng, c))
    };
    let mut part = Part::new(
        "cable_gland",
        format!(
            "Cable gland M{}×1.5{}, {}–{} mm, {material_name}{}",
            d as u32,
            if long { " long thread" } else { "" },
            cable_min,
            cable_max,
            if lock_nut { ", with lock nut" } else { "" }
        ),
    );
    let body = part.material(material);
    let (_, seal_m) = finish::elastomer(rng);
    let seal = part.material(if brass || rng.chance(0.5) { finish::rubber(rng, Vec3::splat(0.025)) } else { seal_m });

    let mm = MM;
    let pitch = 1.5 * mm;
    let (d, sw, height) = (d * mm, sw * mm * rng.range(&(0.98..1.02)), height * mm * rng.range(&(0.95..1.05)));
    let wall = if brass { 1.4 * mm } else { 2.0 * mm };
    let bore = metric::external_minor(d, pitch) - wall;
    let entry = entry_len * mm;
    let segments = segments_for(0.5 * sw);
    let tip = metric::external_minor(d, pitch) - 0.1 * pitch;
    part.add(body, &metric::external_thread(d, pitch, -entry, 0.0, |r, y| r.min(tip + (y + entry))));
    part.add(body, &metric::annulus(bore, tip, -entry, false, segments));
    part.add(body, &metric::annulus(bore, 0.5 * d, 0.0, true, segments));
    let hex_h = (0.22 * height).max(4.0 * mm);
    let phase = rng.range(&(0.0..TAU / 6.0));
    part.add(body, &hex_ring(sw, 0.0, hex_h, bore, phase));
    let neck_top = hex_h + 1.2 * mm;
    let aligned = rng.chance(0.3);
    let nut_phase = if aligned { phase } else { rng.range(&(0.0..TAU / 6.0)) };
    let nut_sw = sw * if brass { 1.0 } else { rng.range(&(0.96..1.02)) };
    let mouth = 0.5 * cable_max * mm + if brass { 1.2 * mm } else { 2.0 * mm };
    let corner = nut_sw / 3f32.sqrt() * 1.05;
    let cap_h = height - neck_top;
    let nut_hex = cap_h * rng.range(&(0.3..0.5));
    let top_y = neck_top + cap_h;
    let rim = mouth + rng.range(&(1.2..2.0)) * mm;
    let cap_y = neck_top + nut_hex;
    let mut section = vec![Vec2::new(mouth, neck_top), Vec2::new(0.47 * nut_sw, neck_top), Vec2::new(corner, neck_top + 0.6 * mm)];
    section.extend((0..=10).map(|k| {
        let a = 0.5 * PI * k as f32 / 10.0;
        Vec2::new(rim + (corner - rim) * a.cos(), cap_y + (top_y - cap_y) * a.sin())
    }));
    section.extend([Vec2::new(mouth + 0.5 * mm, top_y), Vec2::new(mouth, top_y - 0.5 * mm)]);
    let section = densify(&section, 0.04 * sw, true);
    part.add(
        body,
        &radial(section.len(), 96, true, |theta, i| {
            let q = section[i];
            Vec2::new(q.x.min(crate::mesh::polygon_radius(6, 0.5 * nut_sw, nut_phase, theta)), q.y)
        }),
    );
    part.add(body, &tube(bore, 0.5 * d, hex_h - 0.1 * mm, neck_top + 0.1 * mm, 0.0, segments));
    let seal_r = 0.5 * cable_min * mm * rng.range(&(0.9..1.15));
    part.add(seal, &tube(seal_r, mouth + 0.3 * mm, hex_h, top_y - rng.range(&(1.0..2.5)) * mm, 0.4 * mm, segments));
    part.add(body, &revolve(&[Vec2::new(bore, hex_h), Vec2::new(bore, -entry)], segments));

    if washer {
        part.add(seal, &tube(0.5 * d + 0.2 * mm, 0.47 * sw, -1.5 * mm, 0.0, 0.2 * mm, segments));
    }
    let mut hulls = hex_ring_hulls(sw.max(nut_sw), 0.0, cap_y, bore, phase);
    hulls.extend(hull::ring(mouth, 0.5 * nut_sw, cap_y, top_y, 3));
    hulls.extend(hull::ring(bore, 0.5 * d, -entry, 0.0, 4));
    if lock_nut {
        let nut_h = if brass { rng.range(&(3.0..5.0)) } else { rng.range(&(5.0..6.5)) } * mm;
        let nut_sw = sw * rng.range(&(1.0..1.15));
        let y1 = -(if washer { 1.5 } else { 0.0 } * mm) - rng.range(&(0.5..(entry_len - 1.0 - nut_h / mm).max(0.6))) * mm;
        let nut_m = if brass || rng.chance(0.7) { body } else { part.material(finish::molded_batch(rng, ral::BLACK)) };
        let lock_phase = rng.range(&(0.0..TAU));
        part.add(nut_m, &hex_ring(nut_sw, y1 - nut_h, y1, 0.5 * d - 0.3 * mm, lock_phase));
        hulls.extend(hull::ring(0.5 * d, 0.5 * nut_sw, y1 - nut_h, y1, 3));
    }
    part.hulls(hulls);
    if aligned && !lock_nut {
        part.symmetry(Symmetry::cyclic(Vec3::Y, 6));
    }
    part
}

pub fn wire_ferrule(rng: &mut Rng) -> Part {
    WireFerrule::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FerruleSize {
    pub section: f32,
    pub inner_d: f32,
    pub collar_d: f32,
    pub collar_len: f32,
    pub color: Vec3,
}

const fn ferrule(section: f32, inner_d: f32, collar_d: f32, collar_len: f32, color: Vec3) -> FerruleSize {
    FerruleSize { section, inner_d, collar_d, collar_len, color }
}

const FERRULE_GRAY: Vec3 = Vec3::new(0.3, 0.32, 0.32);

pub const FERRULE_SIZES: [FerruleSize; 10] = [
    ferrule(0.25, 0.8, 2.0, 4.5, Vec3::new(0.5, 0.25, 0.4)),
    ferrule(0.5, 1.0, 2.6, 6.0, ral::WHITE),
    ferrule(0.75, 1.2, 2.8, 6.0, FERRULE_GRAY),
    ferrule(1.0, 1.4, 3.0, 6.0, ral::RED),
    ferrule(1.5, 1.7, 3.5, 6.0, ral::BLACK),
    ferrule(2.5, 2.2, 4.2, 6.5, ral::BLUE),
    ferrule(4.0, 2.8, 4.8, 8.0, FERRULE_GRAY),
    ferrule(6.0, 3.5, 6.3, 8.0, ral::YELLOW),
    ferrule(10.0, 4.5, 7.6, 9.0, ral::RED),
    ferrule(16.0, 5.8, 8.8, 10.0, ral::BLUE),
];

#[derive(Clone, Copy, Debug)]
pub struct WireFerrule {
    pub size: &'static FerruleSize,
    pub insulated: bool,
    pub twin: bool,
    pub pin: f32,
}

impl WireFerrule {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::with_size(&FERRULE_SIZES[[1, 2, 3, 4, 4, 4, 5, 5, 6, 7, 8, 9, 0][rng.below(13)]], rng)
    }

    pub fn for_section(section: f32, rng: &mut Rng) -> Self {
        let size = FERRULE_SIZES.iter().find(|s| s.section >= section - 1e-3).unwrap_or(&FERRULE_SIZES[9]);
        Self::with_size(size, rng)
    }

    fn with_size(size: &'static FerruleSize, rng: &mut Rng) -> Self {
        let section = size.section;
        let insulated = rng.chance(0.8);
        let twin = insulated && section <= 2.5 && rng.chance(0.15);
        let pin = *rng.choose(&if section >= 10.0 {
            [12.0, 12.0, 18.0]
        } else if section >= 4.0 {
            [10.0, 12.0, 18.0]
        } else {
            [6.0, 8.0, 10.0]
        }) * MM;
        Self { size, insulated, twin, pin }
    }

    pub fn length(&self) -> f32 {
        self.pin + if self.insulated { self.size.collar_len * MM * if self.twin { 1.3 } else { 1.0 } } else { 0.0 }
    }

    pub fn cable_exit(&self, diameter: f32) -> crate::cabling::CableExit {
        crate::cabling::CableExit::new(Vec3::Y * self.length(), Vec3::Y, diameter)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        ferrule_part(self, rng)
    }
}

fn ferrule_part(s: &WireFerrule, rng: &mut Rng) -> Part {
    let FerruleSize { section, inner_d, collar_d, collar_len, color } = *s.size;
    let WireFerrule { insulated, twin, .. } = *s;
    let pin_len = metric::mm(s.pin, 2);
    let name = if twin {
        format!("Twin ferrule DIN 46228-4 2×{section} mm² ×{pin_len}")
    } else if insulated {
        format!("Wire end ferrule DIN 46228-4 {section} mm² ×{pin_len}")
    } else {
        format!("Wire end ferrule DIN 46228-1 {section} mm² ×{pin_len}, tinned copper")
    };
    let mut part = Part::new("wire_ferrule", name);
    let metal = part.material(finish::tin(rng));
    let mm = MM;
    let wall = (0.15 + 0.03 * section.sqrt()) * mm;
    let ri = 0.5 * inner_d * mm * if twin { 1.45 } else { 1.0 };
    let ro = ri + wall;
    let pin = s.pin;
    let segments = segments_for(ro).max(32);
    let ridge = 0.25 * mm;
    if insulated {
        let collar = part.material(finish::molded_batch(rng, color));
        let (cr, cl) = (0.5 * collar_d * mm, collar_len * mm * if twin { 1.3 } else { 1.0 });
        let sleeve = tube(ri, ro, 0.0, pin + 0.5 * cl, 0.3 * wall, segments);
        let funnel = cr - 0.45 * mm;
        let pts = [
            Vec2::new(ro - 0.02 * mm, pin - 0.3 * mm),
            Vec2::new(ro + 0.25 * mm, pin - 0.3 * mm),
            Vec2::new(cr * 0.82, pin + 0.18 * cl),
            Vec2::new(cr, pin + 0.3 * cl),
            Vec2::new(cr, pin + cl - ridge),
            Vec2::new(cr - ridge, pin + cl),
            Vec2::new(funnel, pin + cl),
            Vec2::new(ro + 0.1 * mm, pin + 0.45 * cl),
        ];
        let section_pts = rounded(
            &pts,
            &[
                Corner::Sharp,
                Corner::Sharp,
                Corner::Fillet(0.8 * mm),
                Corner::Fillet(0.8 * mm),
                Corner::Sharp,
                Corner::Fillet(0.3 * mm),
                Corner::Fillet(0.2 * mm),
                Corner::Sharp,
            ],
            true,
        );
        let shape = revolve_closed(&section_pts, segments);
        if twin {
            part.add(metal, &sleeve.transformed(Affine3A::from_scale(Vec3::new(1.4, 1.0, 0.8))));
            part.add(collar, &shape.transformed(Affine3A::from_scale(Vec3::new(1.55, 1.0, 1.0))));
            part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
        } else {
            part.add(metal, &sleeve);
            part.add(collar, &shape);
            part.symmetry(Symmetry::revolution(Vec3::Y));
        }
        let stretch = if twin { 1.55 } else { 1.0 };
        part.hull(hull::transformed(&hull::frustum(ro, 0.0, ro, pin), Affine3A::from_scale(Vec3::new(stretch, 1.0, 1.0))));
        part.hull(hull::transformed(
            &hull::frustum(ro + 0.25 * mm, pin - 0.3 * mm, cr, pin + 0.3 * cl),
            Affine3A::from_scale(Vec3::new(stretch, 1.0, 1.0)),
        ));
        part.hull(hull::transformed(&hull::cylinder(cr, pin + 0.3 * cl, pin + cl), Affine3A::from_scale(Vec3::new(stretch, 1.0, 1.0))));
    } else {
        let flare = ri + rng.range(&(0.15..0.35)) * mm;
        let pts = [
            Vec2::new(ri, 0.0),
            Vec2::new(ro, 0.0),
            Vec2::new(ro, pin - 1.5 * mm),
            Vec2::new(flare + wall, pin),
            Vec2::new(flare, pin),
            Vec2::new(ri, pin - 1.5 * mm),
        ];
        part.add(
            metal,
            &revolve_closed(
                &rounded(
                    &pts,
                    &[
                        Corner::Chamfer(0.3 * wall),
                        Corner::Chamfer(0.3 * wall),
                        Corner::Fillet(1.0 * mm),
                        Corner::Fillet(0.5 * wall),
                        Corner::Fillet(0.5 * wall),
                        Corner::Fillet(1.0 * mm),
                    ],
                    true,
                ),
                segments,
            ),
        );
        part.hulls(hull::ring(ri, ro, 0.0, pin - 1.5 * mm, 6));
        part.hulls(hull::ring(ri, flare + wall, pin - 1.5 * mm, pin, 6));
        part.symmetry(Symmetry::revolution(Vec3::Y));
    }
    part
}

fn tongue(kind: Tongue, stud: f32, width: f32, offset: f32, pin: f32, rng: &mut Rng) -> (Vec<Vec2>, Vec<Vec<Vec2>>, f32) {
    let mm = MM;
    let neck = width * rng.range(&(0.45..0.6));
    let hole = 0.5 * (stud + 0.2 * mm);
    let r = 0.5 * width;
    match kind {
        Tongue::Ring | Tongue::Fork => {
            let reach = if kind == Tongue::Fork { 1.3 * r } else { r };
            let c = Vec2::new(offset + reach, 0.0);
            let beta = (0.5 * neck / r).asin();
            let mut outline = vec![Vec2::new(0.0, -0.5 * neck)];
            if kind == Tongue::Ring {
                outline.extend(arc(c, r, -PI + beta, PI - beta, 28));
                outline.push(Vec2::new(0.0, 0.5 * neck));
                (outline, vec![circle(hole, 24).into_iter().map(|q| q + c).collect()], c.x + r)
            } else {
                let end = c.x + 0.9 * r;
                let tip = 0.45 * (r - hole);
                let half = |s: f32| {
                    let mut pts = vec![
                        (Vec2::new(c.x - 1.2 * r, 0.5 * neck * s), Corner::Fillet(0.8 * mm)),
                        (Vec2::new(c.x - 0.5 * r, r * s), Corner::Fillet(1.0 * mm)),
                        (Vec2::new(end, r * s), Corner::Fillet(tip)),
                        (Vec2::new(end, hole * s), Corner::Fillet(0.3 * mm)),
                    ];
                    if s > 0.0 {
                        pts.reverse();
                    }
                    pts
                };
                let mut pts = vec![(Vec2::new(0.0, -0.5 * neck), Corner::Sharp)];
                pts.extend(half(-1.0));
                pts.extend(arc(c, hole, -PI / 2.0, -1.5 * PI, 12).into_iter().map(|q| (q, Corner::Sharp)));
                pts.extend(half(1.0));
                pts.push((Vec2::new(0.0, 0.5 * neck), Corner::Sharp));
                let (points, corners): (Vec<Vec2>, Vec<Corner>) = pts.into_iter().unzip();
                (rounded(&points, &corners, true), Vec::new(), end)
            }
        }
        Tongue::Blade => {
            let len = 7.8 * mm;
            let w = 6.35 * mm;
            let outline = rounded(
                &[
                    Vec2::new(0.0, -0.5 * neck),
                    Vec2::new(1.5 * mm, -0.5 * w),
                    Vec2::new(len, -0.5 * w),
                    Vec2::new(len, 0.5 * w),
                    Vec2::new(1.5 * mm, 0.5 * w),
                    Vec2::new(0.0, 0.5 * neck),
                ],
                &[Corner::Sharp, Corner::Sharp, Corner::Chamfer(0.8 * mm), Corner::Chamfer(0.8 * mm), Corner::Sharp, Corner::Sharp],
                false,
            );
            (outline, vec![circle(0.8 * mm, 16).into_iter().map(|q| q + Vec2::new(len - 2.8 * mm, 0.0)).collect()], len)
        }
        Tongue::Pin => (Vec::new(), Vec::new(), pin),
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Tongue {
    Ring,
    Fork,
    Blade,
    Pin,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WireRange {
    pub name: &'static str,
    pub barrel_d: f32,
    pub sleeve_d: f32,
    pub color: Vec3,
    pub studs: &'static [f32],
}

pub const WIRE_RANGES: [WireRange; 3] = [
    WireRange { name: "0.5–1.5 mm²", barrel_d: 1.7, sleeve_d: 4.3, color: ral::RED, studs: &[3.0, 3.5, 4.0, 5.0, 6.0] },
    WireRange { name: "1.5–2.5 mm²", barrel_d: 2.3, sleeve_d: 4.9, color: ral::BLUE, studs: &[3.0, 4.0, 5.0, 6.0, 8.0] },
    WireRange { name: "4–6 mm²", barrel_d: 3.4, sleeve_d: 7.0, color: ral::YELLOW, studs: &[5.0, 6.0, 8.0, 10.0] },
];

#[derive(Clone, Copy, Debug)]
pub struct CrimpTerminal {
    pub kind: Tongue,
    pub insulated: bool,
    pub range: usize,
    pub stud: f32,
    pub width: f32,
    pub neck: f32,
    pub pin: f32,
}

impl CrimpTerminal {
    pub fn sample(rng: &mut Rng) -> Self {
        use Tongue::*;
        let kind = [Ring, Ring, Ring, Fork, Fork, Blade, Pin][rng.below(7)];
        Self::new(kind, rng.below(3), rng)
    }

    pub fn new(kind: Tongue, range: usize, rng: &mut Rng) -> Self {
        let wires = &WIRE_RANGES[range];
        let insulated = rng.chance(0.7);
        let stud = *rng.choose(wires.studs) * MM;
        let width = (1.6 * stud / MM + 1.6).max(wires.barrel_d * 2.0 + 1.0) * MM * rng.range(&(0.95..1.1));
        let neck = rng.range(&(2.0..3.5)) * MM;
        let pin = rng.range(&(10.0..12.0)) * MM;
        Self { kind, insulated, range, stud, width, neck, pin }
    }

    pub fn thickness(&self) -> f32 {
        if self.range == 2 { 1.0 * MM } else { 0.8 * MM }
    }

    pub fn hole(&self) -> Option<Vec3> {
        let r = 0.5 * self.width;
        let reach = match self.kind {
            Tongue::Ring => r,
            Tongue::Fork => 1.3 * r,
            _ => return None,
        };
        let ro = 0.5 * WIRE_RANGES[self.range].barrel_d * MM + 0.6 * self.thickness();
        Some(Vec3::new(self.neck + reach, -ro, 0.0))
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        crimp(self, rng)
    }
}

pub fn crimp_terminal(rng: &mut Rng) -> Part {
    if rng.chance(0.18) {
        return CableLug::sample(rng).build(rng);
    }
    CrimpTerminal::sample(rng).build(rng)
}

fn crimp(s: &CrimpTerminal, rng: &mut Rng) -> Part {
    let CrimpTerminal { kind, insulated, range: heavy, .. } = *s;
    let WireRange { name: range, barrel_d, sleeve_d, color, .. } = WIRE_RANGES[heavy];
    let stud = metric::mm(s.stud, 2);
    let kind_name = match kind {
        Tongue::Ring => format!("ring terminal M{stud}"),
        Tongue::Fork => format!("fork terminal M{stud}"),
        Tongue::Blade => "blade terminal 6.3×0.8".into(),
        Tongue::Pin => "pin terminal".into(),
    };
    let mut part = Part::new("crimp_terminal", format!("{} {kind_name}, {range}", if insulated { "Insulated" } else { "Tinned copper" }));
    let metal = part.material(finish::tin(rng));
    let mm = MM;
    let ri = 0.5 * barrel_d * mm;
    let t = if heavy == 2 { 1.0 } else { 0.8 } * mm;
    let ro = ri + t * 0.6;
    let barrel_len = rng.range(&(6.0..8.5)) * mm;
    let along_x = Affine3A::from_rotation_z(-PI / 2.0);
    let barrel = tube(ri, ro, -barrel_len, 0.0, 0.15 * t, segments_for(ro).max(32)).transformed(along_x);
    part.add(metal, &barrel);
    let y0 = -ro;
    let (outline, holes, len) = tongue(kind, s.stud, s.width, s.neck, s.pin, rng);
    let mut hulls = vec![hull::transformed(&hull::cylinder(ro, -barrel_len, 0.0), along_x)];
    if kind == Tongue::Pin {
        let pr = 0.5 * rng.range(&(1.9..2.8)) * mm;
        let pin = cylinder(pr, 0.0, len, 0.3 * pr, 24).transformed(Affine3A::from_translation(Vec3::new(0.0, y0 + pr, 0.0)) * along_x);
        part.add(metal, &pin);
        part.add(
            metal,
            &revolve(&[Vec2::new(0.0, -0.5 * mm), Vec2::new(ro, -0.5 * mm), Vec2::new(pr, 1.5 * mm), Vec2::new(0.0, 1.5 * mm)], 32)
                .transformed(along_x),
        );
        hulls.push(hull::transformed(&hull::cylinder(pr, 0.0, len), Affine3A::from_translation(Vec3::new(0.0, y0 + pr, 0.0)) * along_x));
    } else {
        part.add(metal, &plate_xz(&outline, &holes, y0, y0 + t, 0.12 * t));
        let bridge = rect(Vec2::new(-0.6 * barrel_len, -ro * 0.9), Vec2::new(0.3 * mm, ro * 0.9));
        part.add(metal, &plate_xz(&bridge, &[], y0, y0 + t, 0.12 * t));
        let (lo, hi) = outline.iter().fold((Vec2::MAX, Vec2::MIN), |(lo, hi), &q| (lo.min(q), hi.max(q)));
        hulls.push(hull::cuboid(Vec3::new(lo.x, y0, lo.y), Vec3::new(hi.x, y0 + t, hi.y)));
    }
    if insulated {
        let sleeve_m = part.material(Material::plastic(color * rng.range(&(0.85..1.05)), rng.range(&(0.25..0.45))).clearcoat(0.3, 0.2));
        let sr = 0.5 * sleeve_d * mm;
        let sl = barrel_len + rng.range(&(3.0..5.0)) * mm;
        let front = rng.range(&(1.0..2.5)) * mm;
        let pts = [
            Vec2::new(ri * 1.05, -sl),
            Vec2::new(sr * 1.08, -sl),
            Vec2::new(sr * 1.08, -sl + 1.5 * mm),
            Vec2::new(sr, -sl + 2.5 * mm),
            Vec2::new(sr, front - 2.0 * mm),
            Vec2::new(ro + 0.4 * mm, front),
            Vec2::new(ri * 1.05, front),
        ];
        let corners = [
            Corner::Sharp,
            Corner::Fillet(0.4 * mm),
            Corner::Sharp,
            Corner::Fillet(1.0 * mm),
            Corner::Fillet(1.5 * mm),
            Corner::Fillet(0.3 * mm),
            Corner::Sharp,
        ];
        let sleeve = revolve_closed(&rounded(&pts, &corners, true), segments_for(sr).max(40)).transformed(along_x);
        part.add(sleeve_m, &sleeve);
        hulls.push(hull::transformed(&hull::cylinder(sr * 1.08, -sl, front), along_x));
    }
    part.hulls(hulls);
    part
}

pub const LUG_SIZES: [(f32, f32, f32, f32, f32); 7] = [
    (10.0, 7.5, 4.5, 11.0, 6.0),
    (16.0, 8.5, 5.5, 13.0, 8.0),
    (25.0, 10.0, 7.0, 15.0, 8.0),
    (35.0, 11.5, 8.2, 17.0, 10.0),
    (50.0, 13.5, 10.0, 20.0, 10.0),
    (70.0, 15.5, 11.5, 24.0, 12.0),
    (95.0, 18.0, 13.5, 28.0, 12.0),
];

#[derive(Clone, Copy, Debug)]
pub struct CableLug {
    pub size: usize,
    pub bare: bool,
    pub tube: f32,
    pub palm: f32,
}

impl CableLug {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::new(rng.below(LUG_SIZES.len()), rng)
    }

    pub fn new(size: usize, rng: &mut Rng) -> Self {
        let (_, od, _, width, _) = LUG_SIZES[size];
        let bare = rng.chance(0.3);
        Self { size, bare, tube: od * MM * rng.range(&(2.2..3.0)), palm: width * MM * rng.range(&(1.1..1.4)) }
    }

    pub fn hole(&self) -> (Vec3, f32) {
        let (_, od, _, _, stud) = LUG_SIZES[self.size];
        (Vec3::new(0.9 * od * MM + 0.5 * self.palm, 0.0, 0.0), stud * MM)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        lug(self, rng)
    }
}

fn lug(s: &CableLug, rng: &mut Rng) -> Part {
    let (section, od, id, width, stud) = LUG_SIZES[s.size];
    let bare = s.bare;
    let mut part = Part::new(
        "crimp_terminal",
        format!("Tubular cable lug DIN 46235 {section} mm² M{stud}, {}", if bare { "bare copper" } else { "tinned" }),
    );
    let metal = part.material(if bare { finish::copper(rng) } else { finish::tin(rng) });
    let mm = MM;
    let (ro, ri) = (0.5 * od * mm, 0.5 * id * mm);
    let tube_len = s.tube;
    let taper = od * mm * 0.9;
    let t = (ro - ri) * 1.6;
    let w = width * mm;
    let palm_len = s.palm;
    let along_x = Affine3A::from_rotation_z(-PI / 2.0);
    part.add(metal, &tube(ri, ro, -tube_len, 0.0, 0.2 * mm, segments_for(ro)).transformed(along_x));
    let n = 48;
    let rows: Vec<Vec<Vec3>> = (0..=8)
        .map(|i| {
            let f = i as f32 / 8.0;
            let s = f * f * (3.0 - 2.0 * f);
            (0..n)
                .map(|k| {
                    let a = TAU * k as f32 / n as f32;
                    let round = Vec2::new(a.cos(), a.sin()) * ro;
                    let flat = Vec2::new(
                        a.cos().signum() * a.cos().abs().powf(0.25) * 0.5 * w,
                        a.sin().signum() * a.sin().abs().powf(0.25) * 0.5 * t,
                    );
                    let q = round.lerp(flat, s);
                    Vec3::new(f * taper, q.y, q.x)
                })
                .collect()
        })
        .collect();
    part.add(metal, &loft(&rows));
    let c = Vec2::new(taper + 0.5 * palm_len, 0.0);
    let outline = {
        let mut o = vec![Vec2::new(taper - 0.5 * mm, -0.5 * w)];
        o.extend(arc(c + Vec2::new(0.5 * palm_len - 0.5 * w, 0.0), 0.5 * w, -PI / 2.0, PI / 2.0, 20));
        o.push(Vec2::new(taper - 0.5 * mm, 0.5 * w));
        o
    };
    let hole: Vec<Vec2> = circle(0.5 * (stud + 0.5) * mm, 28).into_iter().map(|q| q + c).collect();
    part.add(metal, &plate_xz(&outline, &[hole], -0.5 * t, 0.5 * t, 0.15 * t));
    part.hull(hull::transformed(&hull::cylinder(ro, -tube_len, 0.0), along_x));
    part.hull(transition_hull(ro, taper, w, t));
    part.hull(hull::cuboid(Vec3::new(taper, -0.5 * t, -0.5 * w), Vec3::new(taper + palm_len, 0.5 * t, 0.5 * w)));
    part.symmetry(Symmetry::cyclic(Vec3::X, 2));
    part
}

fn transition_hull(ro: f32, taper: f32, w: f32, t: f32) -> hull::Hull {
    let mut h = hull::transformed(&hull::cylinder(ro, -0.001, 0.0), Affine3A::from_rotation_z(-PI / 2.0));
    h.extend(hull::cuboid(Vec3::new(taper, -0.5 * t, -0.5 * w), Vec3::new(taper + 0.001, 0.5 * t, 0.5 * w)));
    h
}
