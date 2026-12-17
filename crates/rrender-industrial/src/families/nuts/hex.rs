use std::f32::consts::{FRAC_PI_2, PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::{
    CHAMFER_CREASE, Coating, Edge, by_d, chord, countersink, hex_radius, polygon_ring, polygon_segments, property_class, sectioned, side,
    symmetric, tapped, thread_name,
};
use crate::detail::Detail;
use crate::families::handling::shapes::hex_prism;
use crate::finish::Grain;
use crate::mesh::{Corner, Shape, arc, plate, polygon_radius, revolve, rounded, rounded_rect, segments_for, tube};
use crate::metric::{self, MM, Metric};
use crate::{Part, hull};

fn chamfer_slope() -> f32 {
    30f32.to_radians().tan()
}

fn face_radius(rng: &mut Rng, s: f32) -> f32 {
    0.5 * s * rng.range(&(0.9..0.97))
}

fn sink_radius(rng: &mut Rng, d: f32) -> f32 {
    0.5 * d * rng.range(&(1.0..1.08))
}

#[allow(clippy::too_many_arguments)]
fn plain_hex(
    detail: Detail,
    s: f32,
    m: f32,
    d: f32,
    pitch: f32,
    sink: f32,
    bottom: Edge,
    top: Edge,
    washer_face: Option<(f32, f32)>,
) -> Shape {
    let segments = polygon_segments(6, s / 3f32.sqrt());
    let c = washer_face.map_or(0.0, |w| w.1);
    let mut body = sectioned(segments, false, |theta| {
        let mut pts = vec![Vec2::new(sink, 0.0)];
        if let Some((r, h)) = washer_face {
            pts.extend([Vec2::new(r, 0.0), Vec2::new(r, h)]);
        }
        pts.extend(side(hex_radius(s, theta), c, m, bottom, top));
        pts.push(Vec2::new(sink, m));
        pts
    });
    body.append(&tapped(detail, d, pitch, 0.0, m, segments, |r, y| countersink(r, y, (0.0, sink), (m, sink))));
    body
}

fn din_hex(size: &Metric) -> f32 {
    match size.d as u32 {
        10 => 17.0,
        12 => 19.0,
        14 => 22.0,
        _ => size.hex,
    }
}

#[derive(Clone, Debug)]
pub struct HexNut {
    pub size: &'static Metric,
    pub pitch: f32,
    pub din: bool,
    pub washer_face: bool,
    pub coating: Coating,
}

impl HexNut {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = metric::sample_size(rng, 3.0, 30.0);
        let pitch = size.sample_pitch(rng);
        let din = rng.chance(0.3);
        let coating = Coating::sample_fastener(rng);
        let washer_face = !din && size.d >= 5.0 && rng.chance(0.2);
        Self { size, pitch, din, washer_face, coating }
    }

    pub fn height(&self) -> f32 {
        if self.din { 0.8 * self.size.d * MM } else { self.size.nut * MM }
    }

    pub fn across_flats(&self) -> f32 {
        if self.din { din_hex(self.size) * MM } else { self.size.hex * MM }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        self.build_with(Detail::ambient(), rng)
    }

    pub fn build_with(&self, detail: Detail, rng: &mut Rng) -> Part {
        let &Self { size, pitch, din, washer_face, coating } = self;
        let finish = coating.name();
        let class = property_class(rng, finish, &["8", "8", "10", "6"]);
        let standard = if din {
            "DIN 934"
        } else if pitch != size.pitch {
            "ISO 8673"
        } else {
            "ISO 4032"
        };
        let mut part = Part::new("hex_nut", format!("{standard} {}-{class}, {finish}", thread_name(size, pitch)));
        let steel = part.material(coating.material(rng, Grain::None));

        let (shape, s, m) = self.surface(detail, rng);
        part.add_creased(steel, &shape, CHAMFER_CREASE);
        part.hulls(polygon_ring(6, s / 3f32.sqrt(), 0.0, metric::internal_minor(size.d * MM, pitch * MM), 0.0, m));
        part.symmetry(symmetric(6, !washer_face, m));
        part
    }

    pub fn shape(&self, detail: Detail, rng: &mut Rng) -> Shape {
        self.surface(detail, rng).0
    }

    fn surface(&self, detail: Detail, rng: &mut Rng) -> (Shape, f32, f32) {
        let &Self { size, pitch, washer_face, .. } = self;
        let s = self.across_flats() * rng.range(&(0.985..1.0));
        let m = self.height() * rng.range(&(0.96..1.03));
        let (d, p) = (size.d * MM, pitch * MM);
        let sink = sink_radius(rng, d);
        let face = face_radius(rng, s);
        let washer_face = washer_face.then(|| (0.45 * s, rng.range(&(0.15..0.35)) * MM * (size.d / 8.0).sqrt()));
        let bottom = if washer_face.is_some() { Edge::Break(0.03 * s) } else { Edge::Cone(face, chamfer_slope()) };
        (plain_hex(detail, s, m, d, p, sink, bottom, Edge::Cone(face, chamfer_slope()), washer_face), s, m)
    }
}

pub fn hex_nut(rng: &mut Rng) -> Part {
    HexNut::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct JamNut {
    pub size: &'static Metric,
    pub pitch: f32,
    pub coating: Coating,
}

impl JamNut {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = metric::sample_size(rng, 3.0, 30.0);
        let pitch = if rng.chance(0.3) { size.fine_pitch } else { size.pitch };
        Self { size, pitch, coating: Coating::sample_fastener(rng) }
    }

    pub fn height(&self) -> f32 {
        self.size.thin_nut * MM
    }

    pub fn across_flats(&self) -> f32 {
        self.size.hex * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let detail = Detail::ambient();
        let &Self { size, pitch, coating } = self;
        let finish = coating.name();
        let class = property_class(rng, finish, &["04", "04", "05"]);
        let standard = if pitch != size.pitch { "ISO 8675" } else { *rng.choose(&["ISO 4035", "DIN 439"]) };
        let mut part = Part::new("jam_nut", format!("{standard} {}-{class}, {finish}", thread_name(size, pitch)));
        let steel = part.material(coating.material(rng, Grain::None));

        let s = size.hex * MM * rng.range(&(0.985..1.0));
        let m = size.thin_nut * MM * rng.range(&(0.95..1.04));
        let (d, p) = (size.d * MM, pitch * MM);
        let sink = sink_radius(rng, d);
        let face = face_radius(rng, s);
        part.add_creased(
            steel,
            &plain_hex(detail, s, m, d, p, sink, Edge::Cone(face, chamfer_slope()), Edge::Cone(face, chamfer_slope()), None),
            CHAMFER_CREASE,
        );
        part.hulls(polygon_ring(6, s / 3f32.sqrt(), 0.0, metric::internal_minor(d, p), 0.0, m));
        part.symmetry(symmetric(6, true, m));
        part
    }
}

pub fn jam_nut(rng: &mut Rng) -> Part {
    JamNut::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct CouplingNut {
    pub size: &'static Metric,
    pub coating: Coating,
}

impl CouplingNut {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = metric::sample_size(rng, 5.0, 24.0);
        Self { size, coating: Coating::sample_fastener(rng) }
    }

    pub fn height(&self) -> f32 {
        3.0 * self.size.d * MM
    }

    pub fn across_flats(&self) -> f32 {
        din_hex(self.size) * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let detail = Detail::ambient();
        let &Self { size, coating } = self;
        let finish = coating.name();
        let class = property_class(rng, finish, &["6", "8"]);
        let length = 3.0 * size.d;
        let mut part = Part::new("coupling_nut", format!("DIN 6334 {}×{length}-{class}, {finish}", size.name()));
        let steel = part.material(coating.material(rng, Grain::None));

        let s = din_hex(size) * MM * rng.range(&(0.985..1.0));
        let m = length * MM;
        let (d, p) = (size.d * MM, size.pitch * MM);
        let sink = sink_radius(rng, d);
        let face = face_radius(rng, s);
        part.add_creased(
            steel,
            &plain_hex(detail, s, m, d, p, sink, Edge::Cone(face, chamfer_slope()), Edge::Cone(face, chamfer_slope()), None),
            CHAMFER_CREASE,
        );
        part.hulls(polygon_ring(6, s / 3f32.sqrt(), 0.0, metric::internal_minor(d, p), 0.0, m));
        part.symmetry(symmetric(6, true, m));
        part
    }
}

pub fn coupling_nut(rng: &mut Rng) -> Part {
    CouplingNut::sample(rng).build(rng)
}

fn nylon(rng: &mut Rng) -> (&'static str, Material) {
    let (name, color) = match rng.below(10) {
        0..=4 => ("white", Vec3::new(0.8, 0.78, 0.7)),
        5..=7 => ("blue", Vec3::new(0.03, 0.12, 0.5)),
        8 => ("black", Vec3::splat(0.03)),
        _ => ("red", Vec3::new(0.5, 0.04, 0.03)),
    };
    (name, Material::plastic(color * rng.range(&(0.9..1.05)), rng.range(&(0.35..0.55))))
}

pub fn nylon_lock_nut(rng: &mut Rng) -> Part {
    NylonLockNut::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct NylonLockNut {
    pub size: &'static Metric,
    pub pitch: f32,
    pub thin: bool,
    pub coating: Coating,
}

impl NylonLockNut {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = metric::sample_size(rng, 3.0, 24.0);
        let pitch = if rng.chance(0.12) { size.fine_pitch } else { size.pitch };
        let thin = rng.chance(0.6);
        Self { size, pitch, thin, coating: Coating::sample_fastener(rng) }
    }

    pub fn height(&self) -> f32 {
        let d = self.size.d;
        let h = match (self.thin, d) {
            (true, d) if d < 4.0 => 4.0,
            (true, d) if d <= 5.0 => 5.0,
            (true, d) => d,
            (false, d) => self.size.nut + 0.25 * d + 1.0,
        };
        h * MM
    }

    pub fn across_flats(&self) -> f32 {
        self.size.hex * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        self.build_with(Detail::ambient(), rng)
    }

    pub fn build_with(&self, detail: Detail, rng: &mut Rng) -> Part {
        nylon_lock(self, detail, rng)
    }
}

fn nylon_lock(spec: &NylonLockNut, detail: Detail, rng: &mut Rng) -> Part {
    let &NylonLockNut { size, pitch, thin, coating } = spec;
    let finish = coating.name();
    let material = coating.material(rng, Grain::None);
    let class = property_class(rng, finish, if thin { &["8", "8", "10"] } else { &["8", "10"] });
    let (insert_name, insert) = nylon(rng);
    let standard = match (thin, rng.chance(0.4)) {
        (true, false) => "ISO 10511",
        (true, true) => "DIN 985",
        (false, false) => "ISO 7040",
        (false, true) => "DIN 982",
    };
    let mut part = Part::new("nylon_lock_nut", format!("{standard} {}-{class}, {finish}, {insert_name} insert", thread_name(size, pitch)));
    let steel = part.material(material);
    let ring = part.material(insert);

    let s = size.hex * MM * rng.range(&(0.985..1.0));
    let h = spec.height() * rng.range(&(0.97..1.03));
    let (d, p) = (size.d * MM, pitch * MM);
    let sink = sink_radius(rng, d);
    let face = face_radius(rng, s);
    let hex_top = h * rng.range(&(0.6..0.68));
    let collar = 0.5 * s * rng.range(&(0.9..0.95));
    let wall = 0.09 * s;
    let cavity = collar - wall;
    let lip = 0.85 * wall;
    let minor = metric::internal_minor(d, p);
    let insert_inner = minor * rng.range(&(0.98..1.02));
    let lip_inner = insert_inner + (cavity - insert_inner) * rng.range(&(0.4..0.55));
    let floor = hex_top - 0.08 * h;
    let floor_r = 0.5 * d;
    let round = 0.6 * wall;
    let crimp = arc(Vec2::new(collar - round, h - round), round, 0.0, FRAC_PI_2, 4);
    let slope = chamfer_slope();
    let segments = polygon_segments(6, s / 3f32.sqrt());
    part.add_creased(
        steel,
        &sectioned(segments, false, |theta| {
            let mut pts = vec![Vec2::new(sink, 0.0)];
            pts.extend(side(hex_radius(s, theta), 0.0, hex_top, Edge::Cone(face, slope), Edge::Cone(collar, slope)));
            pts.extend(&crimp);
            pts.extend([
                Vec2::new(lip_inner + 0.4 * lip, h - 0.2 * lip),
                Vec2::new(lip_inner, h - 0.55 * lip),
                Vec2::new(lip_inner + 0.35 * lip, h - lip),
                Vec2::new(cavity, h - lip),
                Vec2::new(cavity, floor),
                Vec2::new(floor_r, floor),
            ]);
            pts
        }),
        CHAMFER_CREASE,
    );
    part.add_creased(
        steel,
        &tapped(detail, d, p, 0.0, floor, segments, |r, y| countersink(r, y, (0.0, sink), (floor, floor_r))),
        CHAMFER_CREASE,
    );
    let overlap = 0.02 * MM;
    part.add(ring, &tube(insert_inner, cavity + overlap, floor - overlap, h - lip + overlap, 0.12 * (cavity - insert_inner), segments));

    part.hulls(polygon_ring(6, s / 3f32.sqrt(), 0.0, minor, 0.0, hex_top));
    part.hulls(hull::ring(insert_inner, collar, hex_top, h, 6));
    part.symmetry(Symmetry::cyclic(Vec3::Y, 6));
    part
}

pub fn all_metal_lock_nut(rng: &mut Rng) -> Part {
    AllMetalLockNut::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct AllMetalLockNut {
    pub size: &'static Metric,
    pub pitch: f32,
    pub coating: Coating,
}

impl AllMetalLockNut {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = metric::sample_size(rng, 4.0, 24.0);
        let pitch = if rng.chance(0.15) { size.fine_pitch } else { size.pitch };
        Self { size, pitch, coating: Coating::sample_fastener(rng) }
    }

    pub fn height(&self) -> f32 {
        self.size.d.max(4.2) * MM
    }

    pub fn across_flats(&self) -> f32 {
        self.size.hex * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        all_metal_lock(self, Detail::ambient(), rng)
    }
}

fn all_metal_lock(spec: &AllMetalLockNut, detail: Detail, rng: &mut Rng) -> Part {
    let &AllMetalLockNut { size, pitch, coating } = spec;
    let finish = coating.name();
    let material = coating.material(rng, Grain::None);
    let class = property_class(rng, finish, &["8", "10", "10"]);
    let standard = if rng.chance(0.6) { "ISO 7042" } else { "DIN 980" };
    let mut part = Part::new("all_metal_lock_nut", format!("{standard} {}-{class}, {finish}", thread_name(size, pitch)));
    let steel = part.material(material);

    let s = size.hex * MM * rng.range(&(0.985..1.0));
    let h = spec.height() * rng.range(&(0.98..1.04));
    let (d, p) = (size.d * MM, pitch * MM);
    let sink = sink_radius(rng, d);
    let face = face_radius(rng, s);
    let top = 0.5 * s * rng.range(&(0.72..0.8));
    let cone = rng.range(&(40f32..50.0)).to_radians().tan();
    let inset = 0.045 * s * rng.range(&(0.85..1.15));
    let length = (0.5 * s - top) * cone * rng.range(&(0.55..0.75));
    let normal = Vec2::new(length, length / cone + inset).normalize();
    let plane = normal.dot(Vec2::new(top - inset, h));
    let pressed = |theta: f32, r: f32, y: f32| {
        (0..3).fold(r, |r, k| {
            let off = (theta - PI / 6.0 - TAU * k as f32 / 3.0).cos();
            if off > 0.5 { r.min((plane - y * normal.y) / (off * normal.x)) } else { r }
        })
    };
    let segments = polygon_segments(6, s / 3f32.sqrt());
    let steps = 10;
    part.add_creased(
        steel,
        &sectioned(segments, false, |theta| {
            let r = hex_radius(s, theta);
            let (r0, h0) = Edge::Cone(face, chamfer_slope()).at(r);
            let y_cone = h - (r - top) * cone;
            let mut pts = vec![Vec2::new(sink, 0.0), Vec2::new(r0, 0.0), Vec2::new(r, h0)];
            pts.extend((0..=steps).map(|k| {
                let t = k as f32 / steps as f32;
                let (rr, y) = (r + (top - r) * t, y_cone + (h - y_cone) * t);
                Vec2::new(pressed(theta, rr, y), y)
            }));
            pts.push(Vec2::new(sink, h));
            pts
        }),
        CHAMFER_CREASE,
    );
    part.add_creased(steel, &tapped(detail, d, p, 0.0, h, segments, |r, y| countersink(r, y, (0.0, sink), (h, sink))), CHAMFER_CREASE);
    part.hulls(polygon_ring(6, s / 3f32.sqrt(), 0.0, metric::internal_minor(d, p), 0.0, h));
    part.symmetry(Symmetry::cyclic(Vec3::Y, 3));
    part
}

pub fn flange_nut(rng: &mut Rng) -> Part {
    FlangeNut::sample(rng).build(rng)
}

const FLANGE: [(f32, f32, f32, f32); 8] = [
    (5.0, 8.0, 11.8, 5.0),
    (6.0, 10.0, 14.2, 6.0),
    (8.0, 13.0, 17.9, 8.0),
    (10.0, 15.0, 21.8, 10.0),
    (12.0, 18.0, 26.0, 12.0),
    (14.0, 21.0, 29.9, 14.0),
    (16.0, 24.0, 34.5, 16.0),
    (20.0, 30.0, 42.8, 20.0),
];

#[derive(Clone, Debug)]
pub struct FlangeNut {
    pub size: &'static Metric,
    pub pitch: f32,
    pub serrated: bool,
    pub coating: Coating,
}

impl FlangeNut {
    pub fn sample(rng: &mut Rng) -> Self {
        let dn = FLANGE[[0, 1, 1, 2, 2, 2, 3, 3, 4, 4, 5, 6, 7][rng.below(13)]].0;
        let size = Metric::of(dn);
        let pitch = if rng.chance(0.1) { size.fine_pitch } else { size.pitch };
        let serrated = rng.chance(0.65);
        Self { size, pitch, serrated, coating: Coating::sample_fastener(rng) }
    }

    fn dims(&self) -> (f32, f32, f32, f32) {
        by_d(&FLANGE, self.size.d, |r| r.0, "EN 1661")
    }

    pub fn height(&self) -> f32 {
        self.dims().3 * MM
    }

    pub fn across_flats(&self) -> f32 {
        self.dims().1 * MM
    }

    pub fn bearing_diameter(&self) -> f32 {
        self.dims().2 * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        flange(self, Detail::ambient(), rng)
    }
}

fn flange(spec: &FlangeNut, detail: Detail, rng: &mut Rng) -> Part {
    let &FlangeNut { size, pitch, serrated, coating } = spec;
    let (dn, s_mm, dc_mm, m_mm) = spec.dims();
    let finish = coating.name();
    let material = coating.material(rng, Grain::None);
    let class = property_class(rng, finish, &["8", "8", "10"]);
    let standard = *rng.choose(&["EN 1661", "DIN 6923", "ISO 4161"]);
    let kind = if serrated { "serrated" } else { "smooth bearing face" };
    let mut part = Part::new("flange_nut", format!("{standard} {}-{class}, {kind}, {finish}", thread_name(size, pitch)));
    let steel = part.material(material);

    let s = s_mm * MM * rng.range(&(0.985..1.0));
    let m = m_mm * MM * rng.range(&(0.97..1.02));
    let rim = 0.5 * dc_mm * MM * rng.range(&(0.98..1.0));
    let (d, p) = (dn * MM, pitch * MM);
    let sink = sink_radius(rng, d);
    let face = face_radius(rng, s);
    let c = (0.13 * dn + 0.3) * MM * rng.range(&(0.9..1.1));
    let flange_slope = rng.range(&(18f32..26.0)).to_radians().tan();
    let teeth = ((TAU * rim / (1.2 * MM)) / 6.0).round() as u32 * 6;
    let segments = if serrated { 3 * teeth } else { polygon_segments(6, rim) };
    let bore = if serrated { teeth } else { segments };
    let depth = if serrated { rng.range(&(0.3..0.45)) * MM * (dn / 8.0).sqrt() } else { 0.0 };
    let serration_start = sink + (rim - sink) * rng.range(&(0.35..0.5));
    let edge = 0.08 * c;
    let top = Edge::Cone(face, chamfer_slope());
    part.add_creased(
        steel,
        &sectioned(segments, false, |theta| {
            let column = (theta / TAU * segments as f32).round() as u32 % 3;
            let y = depth * column as f32 * 0.5;
            let r = hex_radius(s, theta);
            let (r1, h1) = top.at(r);
            let join = c + (rim - r) * flange_slope;
            let sink = chord(sink, bore, theta);
            vec![
                Vec2::new(sink, 0.0),
                Vec2::new(serration_start, 0.0),
                Vec2::new(serration_start, y),
                Vec2::new(rim - edge, y),
                Vec2::new(rim, y + edge),
                Vec2::new(rim, c),
                Vec2::new(r, join),
                Vec2::new(r, m - h1),
                Vec2::new(r1, m),
                Vec2::new(sink, m),
            ]
        }),
        CHAMFER_CREASE,
    );
    part.add_creased(steel, &tapped(detail, d, p, 0.0, m, bore, |r, y| countersink(r, y, (0.0, sink), (m, sink))), CHAMFER_CREASE);
    let minor = metric::internal_minor(d, p);
    part.hulls(hull::ring(minor, rim, 0.0, c, 8));
    part.hulls(polygon_ring(6, s / 3f32.sqrt(), 0.0, minor, c, m));
    part.symmetry(Symmetry::cyclic(Vec3::Y, 6));
    part
}

pub fn castle_nut(rng: &mut Rng) -> Part {
    CastleNut::sample(rng).build(rng)
}

const CASTLE: [(f32, f32, f32, f32, f32); 10] = [
    (5.0, 8.0, 6.0, 4.0, 1.4),
    (6.0, 10.0, 7.5, 5.0, 2.0),
    (8.0, 13.0, 9.5, 6.5, 2.5),
    (10.0, 16.0, 12.0, 8.0, 2.8),
    (12.0, 18.0, 15.0, 10.0, 3.5),
    (14.0, 21.0, 16.0, 11.0, 3.5),
    (16.0, 24.0, 19.0, 13.0, 4.5),
    (20.0, 30.0, 22.0, 16.0, 4.5),
    (24.0, 36.0, 27.0, 19.0, 5.5),
    (30.0, 46.0, 33.0, 24.0, 7.0),
];

#[derive(Clone, Debug)]
pub struct CastleNut {
    pub size: &'static Metric,
    pub pitch: f32,
    pub thin: bool,
    pub coating: Coating,
}

impl CastleNut {
    pub fn sample(rng: &mut Rng) -> Self {
        let dn = CASTLE[[0, 1, 1, 2, 2, 2, 3, 3, 4, 4, 5, 6, 6, 7, 8, 9][rng.below(16)]].0;
        let size = Metric::of(dn);
        let pitch = if rng.chance(0.35) { size.fine_pitch } else { size.pitch };
        let thin = rng.chance(0.2);
        Self { size, pitch, thin, coating: Coating::sample_fastener(rng) }
    }

    fn dims(&self) -> (f32, f32, f32, f32, f32) {
        by_d(&CASTLE, self.size.d, |r| r.0, "DIN 935")
    }

    pub fn height(&self) -> f32 {
        self.dims().2 * MM * if self.thin { 0.72 } else { 1.0 }
    }

    pub fn hex_height(&self) -> f32 {
        self.dims().3 * MM * if self.thin { 0.62 } else { 1.0 }
    }

    pub fn slot_width(&self) -> f32 {
        self.dims().4 * MM
    }

    pub fn across_flats(&self) -> f32 {
        self.dims().1 * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        castle(self, Detail::ambient(), rng)
    }
}

fn castle(spec: &CastleNut, detail: Detail, rng: &mut Rng) -> Part {
    let &CastleNut { size, pitch, thin, coating } = spec;
    let (dn, s_mm, _, _, n_mm) = spec.dims();
    let finish = coating.name();
    let material = coating.material(rng, Grain::None);
    let class = property_class(rng, finish, &["6", "8", "8", "10"]);
    let standard = if thin { "DIN 979" } else { "DIN 935" };
    let mut part = Part::new("castle_nut", format!("{standard} {}-{class}, {finish}", thread_name(size, pitch)));
    let steel = part.material(material);

    let s = s_mm * MM * rng.range(&(0.985..1.0));
    let (m, w) = (spec.height(), spec.hex_height());
    let slot = n_mm * MM * rng.range(&(1.0..1.08));
    let (d, p) = (dn * MM, pitch * MM);
    let sink = sink_radius(rng, d);
    let face = face_radius(rng, s);
    let crown = 0.5 * s * rng.range(&(0.88..0.94));
    let crown_inner = 0.5 * d * 1.02;
    let segments = polygon_segments(6, s / 3f32.sqrt());
    part.add_creased(
        steel,
        &sectioned(segments, false, |theta| {
            let mut pts = vec![Vec2::new(sink, 0.0)];
            pts.extend(side(hex_radius(s, theta), 0.0, w, Edge::Cone(face, chamfer_slope()), Edge::Cone(0.5 * s * 0.97, chamfer_slope())));
            pts.push(Vec2::new(crown_inner, w));
            pts
        }),
        CHAMFER_CREASE,
    );
    part.add_creased(
        steel,
        &tapped(detail, d, p, 0.0, w, segments, |r, y| countersink(r, y, (0.0, sink), (w, crown_inner))),
        CHAMFER_CREASE,
    );
    let edge = 0.06 * (crown - crown_inner);
    let base = w - 0.5 * edge;
    for k in 0..6 {
        let outline = battlement(crown_inner, crown, slot, TAU * k as f32 / 6.0);
        let b = plate(&outline, &[], base, m, edge);
        part.hull(hull::of(&b));
        part.add_creased(steel, &b, CHAMFER_CREASE);
    }
    part.hulls(polygon_ring(6, s / 3f32.sqrt(), 0.0, metric::internal_minor(d, p), 0.0, w));
    part.symmetry(Symmetry::cyclic(Vec3::Y, 6));
    part
}

fn battlement(inner: f32, outer: f32, slot: f32, at: f32) -> Vec<Vec2> {
    let half = 0.5 * slot;
    let along = |r: f32| (r * r - half * half).max(0.0).sqrt();
    let wall = |a: f32, toward: f32, r: f32| {
        let (u, v) = (Vec2::from_angle(a), Vec2::from_angle(a + FRAC_PI_2));
        u * along(r) + v * (half * toward)
    };
    let (p0, p1, p2, p3) =
        (wall(-PI / 6.0, 1.0, inner), wall(-PI / 6.0, 1.0, outer), wall(PI / 6.0, -1.0, outer), wall(PI / 6.0, -1.0, inner));
    let mut pts = vec![p0];
    pts.extend(arc(Vec2::ZERO, outer, p1.to_angle(), p2.to_angle(), 10));
    pts.extend(arc(Vec2::ZERO, inner, p3.to_angle(), p0.to_angle(), 6).into_iter().take(6));
    let turn = Vec2::from_angle(at);
    pts.into_iter().map(|p| turn.rotate(p)).collect()
}

pub fn cap_nut(rng: &mut Rng) -> Part {
    CapNut::sample(rng).build(rng)
}

const CAP: [(f32, f32, f32, f32); 9] = [
    (4.0, 7.0, 8.0, 3.2),
    (5.0, 8.0, 10.0, 4.0),
    (6.0, 10.0, 12.0, 5.0),
    (8.0, 13.0, 15.0, 6.5),
    (10.0, 16.0, 18.0, 8.0),
    (12.0, 18.0, 22.0, 10.0),
    (16.0, 24.0, 28.0, 13.0),
    (20.0, 30.0, 34.0, 16.0),
    (24.0, 36.0, 42.0, 19.0),
];

#[derive(Clone, Debug)]
pub struct CapNut {
    pub size: &'static Metric,
    pub coating: Coating,
}

impl CapNut {
    pub fn sample(rng: &mut Rng) -> Self {
        let dn = CAP[[0, 1, 2, 2, 3, 3, 3, 4, 4, 5, 5, 6, 7, 8][rng.below(14)]].0;
        let coating = match rng.below(10) {
            0 | 1 => Coating::Chrome,
            2 => Coating::Nickel,
            _ => Coating::sample_fastener(rng),
        };
        Self { size: Metric::of(dn), coating }
    }

    fn dims(&self) -> (f32, f32, f32, f32) {
        by_d(&CAP, self.size.d, |r| r.0, "DIN 1587")
    }

    pub fn height(&self) -> f32 {
        self.dims().2 * MM
    }

    pub fn hex_height(&self) -> f32 {
        self.dims().3 * MM
    }

    pub fn across_flats(&self) -> f32 {
        self.dims().1 * MM
    }

    pub fn thread_depth(&self) -> f32 {
        let d = self.size.d * MM;
        self.height() - 0.17 * self.across_flats() - 0.6 * metric::internal_minor(d, self.size.pitch * MM) - 1.5 * self.size.pitch * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        cap(self, Detail::ambient(), rng)
    }
}

fn cap(spec: &CapNut, detail: Detail, rng: &mut Rng) -> Part {
    let &CapNut { size, coating } = spec;
    let (dn, s_mm, h_mm, m_mm) = spec.dims();
    let finish = coating.name();
    let material = coating.material(rng, Grain::None);
    let class = property_class(rng, finish, &["6", "6", "8"]);
    let mut part = Part::new("cap_nut", format!("DIN 1587 {}-{class}, {finish}", size.name()));
    let steel = part.material(material);

    let s = s_mm * MM * rng.range(&(0.985..1.0));
    let h = h_mm * MM * rng.range(&(0.97..1.03));
    let m = m_mm * MM * rng.range(&(0.97..1.03));
    let (d, p) = (dn * MM, size.pitch * MM);
    let sink = sink_radius(rng, d);
    let face = face_radius(rng, s);
    let dome = 0.5 * s * rng.range(&(0.9..0.96));
    let dome_center = h - dome;
    let seam = rng.chance(0.4);
    let groove = 0.04 * s;
    let seam_y = m + 0.35 * (dome_center - m).max(3.0 * groove);
    let minor = metric::internal_minor(d, p);
    let tip = 0.6 * minor;
    let blind = h - 0.17 * s - tip;
    let segments = polygon_segments(6, s / 3f32.sqrt());
    let cap = arc(Vec2::new(0.0, dome_center), dome, 0.0, FRAC_PI_2, 12);
    part.add_creased(
        steel,
        &sectioned(segments, false, |theta| {
            let mut pts = vec![Vec2::new(sink, 0.0)];
            pts.extend(side(hex_radius(s, theta), 0.0, m, Edge::Cone(face, chamfer_slope()), Edge::Cone(dome, chamfer_slope())));
            let g = if seam { groove } else { 0.0 };
            pts.extend([Vec2::new(dome, seam_y - groove), Vec2::new(dome - g, seam_y), Vec2::new(dome, seam_y + groove)]);
            pts.extend(cap.iter().map(|q| Vec2::new(q.x.max(0.0), q.y)));
            pts
        }),
        CHAMFER_CREASE,
    );
    let run_out = 1.5 * p;
    part.add_creased(
        steel,
        &tapped(detail, d, p, 0.0, blind, segments, |r, y| {
            let fade = ((blind - y) / run_out).clamp(0.0, 1.0);
            countersink(minor + (r - minor) * fade, y, (0.0, sink), (blind, 0.0))
        }),
        CHAMFER_CREASE,
    );
    part.add_creased(steel, &crate::mesh::revolve(&[Vec2::new(0.0, blind + tip), Vec2::new(minor, blind)], segments), CHAMFER_CREASE);
    part.hulls(polygon_ring(6, s / 3f32.sqrt(), 0.0, minor, 0.0, m));
    part.hull(hull::cylinder(dome, m, dome_center));
    part.hull(hull::frustum(dome, dome_center, 0.45 * dome, h - 0.1 * dome));
    part.hull(hull::frustum(0.45 * dome, h - 0.1 * dome, 0.0, h));
    part.symmetry(Symmetry::cyclic(Vec3::Y, 6));
    part
}

pub fn weld_nut(rng: &mut Rng) -> Part {
    WeldNut::sample(rng).build(rng)
}

const WELD: [(f32, f32, f32, f32, f32, f32); 7] = [
    (4.0, 7.0, 3.5, 6.0, 0.6, 0.3),
    (5.0, 9.0, 4.0, 7.0, 0.7, 0.3),
    (6.0, 10.0, 5.0, 8.0, 0.7, 0.4),
    (8.0, 14.0, 6.5, 10.5, 0.9, 0.4),
    (10.0, 17.0, 8.0, 12.5, 1.1, 0.5),
    (12.0, 19.0, 10.0, 14.8, 1.3, 0.6),
    (16.0, 24.0, 13.0, 18.8, 1.3, 0.8),
];

#[derive(Clone, Debug)]
pub struct WeldNut {
    pub size: &'static Metric,
    pub square: bool,
    pub coating: Coating,
}

impl WeldNut {
    pub fn sample(rng: &mut Rng) -> Self {
        let dn = WELD[[0, 1, 2, 2, 3, 3, 3, 4, 4, 5, 6][rng.below(11)]].0;
        let square = rng.chance(0.4);
        let coating = match rng.below(10) {
            0..=6 => Coating::Plain,
            7 | 8 => Coating::Stainless,
            _ => Coating::Zinc,
        };
        Self { size: Metric::of(dn), square, coating }
    }

    fn dims(&self) -> (f32, f32, f32, f32, f32, f32) {
        by_d(&WELD, self.size.d, |r| r.0, "DIN 929")
    }

    pub fn height(&self) -> f32 {
        self.dims().2 * MM
    }

    pub fn across_flats(&self) -> f32 {
        self.dims().1 * MM
    }

    pub fn pilot(&self) -> Option<(f32, f32)> {
        let (_, _, _, dp, hp, _) = self.dims();
        (!self.square).then_some((dp * MM, hp * MM))
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        weld(self, Detail::ambient(), rng)
    }
}

fn weld(spec: &WeldNut, detail: Detail, rng: &mut Rng) -> Part {
    let &WeldNut { size, square, coating } = spec;
    let (dn, s_mm, m_mm, pilot_mm, pilot_h_mm, proj_mm) = spec.dims();
    let finish = coating.name();
    let standard = if square { "DIN 928" } else { "DIN 929" };
    let mut part = Part::new("weld_nut", format!("{standard} {}, {finish}", size.name()));
    let steel = part.material(coating.material(rng, Grain::None));

    let s = s_mm * MM * rng.range(&(0.985..1.0));
    let m = m_mm * MM * rng.range(&(0.97..1.03));
    let (d, p) = (dn * MM, size.pitch * MM);
    let sink = sink_radius(rng, d);
    let face = face_radius(rng, s);
    let corners = if square { 4 } else { 6 };
    let corner = 0.5 * s / (PI / corners as f32).cos();
    let segments = polygon_segments(corners, corner);
    let pilot = if square { None } else { Some((0.5 * pilot_mm * MM, pilot_h_mm * MM)) };
    let y0 = -pilot.map_or(0.0, |p| p.1);
    let e = 0.04 * MM * s_mm;
    part.add_creased(
        steel,
        &sectioned(segments, false, |theta| {
            let r = polygon_radius(corners, 0.5 * s, 0.0, theta);
            let mut pts = vec![Vec2::new(sink, y0)];
            match pilot {
                Some((rp, hp)) => pts.extend([Vec2::new(rp - 0.15 * hp, -hp), Vec2::new(rp, -0.85 * hp), Vec2::new(rp, 0.0)]),
                None => pts.extend([Vec2::new(0.5 * (sink + 0.5 * d), 0.0); 3]),
            }
            pts.extend(side(r, 0.0, m, Edge::Break(e), Edge::Cone(face, chamfer_slope())));
            pts.push(Vec2::new(sink, m));
            pts
        }),
        CHAMFER_CREASE,
    );
    part.add_creased(steel, &tapped(detail, d, p, y0, m, segments, |r, y| countersink(r, y, (y0, sink), (m, sink))), CHAMFER_CREASE);
    let h = proj_mm * MM;
    let (length, width) = if square { (0.16 * s, 0.16 * s) } else { (0.24 * s, 0.17 * s) };
    let at = corner - 0.5 * length - 0.07 * s;
    let outline: Vec<Vec2> = rounded_rect(Vec2::new(length, width), 0.3 * width).into_iter().map(|q| q + Vec2::new(at, 0.0)).collect();
    let projection = plate(&outline, &[], -h, 0.3 * h, 0.45 * h);
    let count = if square { 4 } else { 3 };
    for k in 0..count {
        part.add_creased(steel, &projection.clone().transformed(Affine3A::from_rotation_y(TAU * k as f32 / count as f32)), CHAMFER_CREASE);
    }
    let minor = metric::internal_minor(d, p);
    part.hulls(polygon_ring(corners, corner, 0.0, minor, y0.min(-h), m));
    part.symmetry(Symmetry::cyclic(Vec3::Y, count));
    part
}

pub fn clamping_nut(rng: &mut Rng) -> Part {
    ClampingNut::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug)]
pub struct ClampingNut {
    pub d: f32,
    pub collar: bool,
    pub coating: Coating,
}

impl ClampingNut {
    pub fn sample(rng: &mut Rng) -> Self {
        let d = rng.weighted(&[(8.0, 1.0), (10.0, 2.0), (12.0, 3.0), (16.0, 3.0), (20.0, 1.0)]);
        let coating = if rng.chance(0.7) { Coating::BlackOxide } else { Coating::Zinc };
        Self { d, collar: rng.chance(0.75), coating }
    }

    pub fn new(d: f32) -> Self {
        Self { d, collar: true, coating: Coating::BlackOxide }
    }

    pub fn height(&self) -> f32 {
        1.5 * self.d * MM
    }

    pub fn across_flats(&self) -> f32 {
        (match self.d as u32 {
            0..=6 => 10.0,
            7..=8 => 13.0,
            9..=10 => 17.0,
            11..=12 => 19.0,
            13..=16 => 24.0,
            17..=20 => 30.0,
            _ => 36.0,
        }) * MM
    }

    pub fn collar_size(&self) -> Option<(f32, f32)> {
        self.collar.then(|| (self.across_flats() * 1.3, (0.25 * self.d + 2.0) * MM))
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let m = Metric::of(self.d);
        let (dm, p) = (m.d * MM, m.pitch * MM);
        let (s, h) = (self.across_flats(), self.height());
        let standard = if self.collar { "DIN 6331" } else { "DIN 6330" };
        let mut part = Part::new("clamping_nut", format!("{standard} {}, {}", m.name(), self.coating.name()));
        let steel = part.material(self.coating.material(rng, Grain::None));
        let minor = metric::internal_minor(dm, p);
        let hex_from = match self.collar_size() {
            Some((cd, ch)) => {
                let r = 0.5 * cd;
                let c = 0.08 * ch;
                let profile = rounded(
                    &[Vec2::new(minor + 0.1 * MM, 0.0), Vec2::new(r, 0.0), Vec2::new(r, ch), Vec2::new(minor + 0.1 * MM, ch)],
                    &[Corner::Sharp, Corner::Chamfer(c), Corner::Chamfer(2.0 * c)],
                    false,
                );
                part.add(steel, &revolve(&profile, segments_for(r)));
                ch - 0.2 * MM
            }
            None => 0.0,
        };
        part.add(
            steel,
            &hex_prism(s, h - hex_from, 0.5 * dm, !self.collar, true)
                .transformed(Affine3A::from_translation(Vec3::new(0.0, hex_from, 0.0))),
        );
        let mouth = 0.5 * dm * 1.08;
        part.add(steel, &metric::internal_thread(dm, p, 0.0, h, |r, y| r.max(mouth - y).max(mouth - (h - y))));
        match self.collar_size() {
            Some((cd, ch)) => {
                part.hull(hull::cylinder(0.5 * cd, 0.0, ch));
                part.hull(hull::cylinder(s / 3f32.sqrt(), ch, h));
                part.symmetry(Symmetry::cyclic(Vec3::Y, 6));
            }
            None => {
                part.hull(hull::cylinder(s / 3f32.sqrt(), 0.0, h));
                part.symmetry(Symmetry::dihedral(Vec3::Y, 6, Vec3::X).transformed(Affine3A::from_translation(Vec3::new(
                    0.0,
                    0.5 * h,
                    0.0,
                ))));
            }
        }
        part
    }
}
