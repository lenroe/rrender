use std::f32::consts::{FRAC_PI_2, PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::{
    CHAMFER_CREASE, Coating, Edge, block, bore_columns, by_d, chord, countersink, frame, polygon_ring, polygon_segments, property_class,
    sectioned, side, symmetric, tapped,
};
use crate::Part;
use crate::detail::Detail;
use crate::finish::Grain;
use crate::hull::{self, Hull};
use crate::mesh::{Corner, arc, densify, polygon_radius, prism, revolve, rounded, rounded_rect, segments_for, sweep};
use crate::metric::{self, MM, Metric};

pub fn square_nut(rng: &mut Rng) -> Part {
    SquareNut::sample(rng).build(rng)
}

const SQUARE: [(f32, f32, f32, f32); 8] = [
    (3.0, 5.5, 2.4, 1.8),
    (4.0, 7.0, 3.2, 2.2),
    (5.0, 8.0, 4.0, 2.7),
    (6.0, 10.0, 5.0, 3.2),
    (8.0, 13.0, 6.5, 4.0),
    (10.0, 17.0, 8.0, 5.0),
    (12.0, 19.0, 10.0, 6.0),
    (16.0, 24.0, 13.0, 8.0),
];

#[derive(Clone, Debug)]
pub struct SquareNut {
    pub size: &'static Metric,
    pub thin: bool,
    pub coating: Coating,
}

impl SquareNut {
    pub fn sample(rng: &mut Rng) -> Self {
        let dn = SQUARE[[0, 1, 2, 3, 3, 4, 4, 4, 5, 5, 6, 7][rng.below(12)]].0;
        let thin = dn < 5.0 || rng.chance(0.4);
        Self { size: Metric::of(dn), thin, coating: Coating::sample_fastener(rng) }
    }

    fn dims(&self) -> (f32, f32, f32, f32) {
        by_d(&SQUARE, self.size.d, |r| r.0, "DIN 557")
    }

    pub fn height(&self) -> f32 {
        let (_, _, m557, m562) = self.dims();
        if self.thin { m562 * MM } else { m557 * MM }
    }

    pub fn across_flats(&self) -> f32 {
        self.dims().1 * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let detail = Detail::ambient();
        let &Self { size, thin, coating } = self;
        let dn = size.d;
        let s_mm = self.dims().1;
        let finish = coating.name();
        let material = coating.material(rng, Grain::None);
        let class = property_class(rng, finish, &["5", "5", "8"]);
        let standard = if thin { "DIN 562" } else { "DIN 557" };
        let mut part = Part::new("square_nut", format!("{standard} {}-{class}, {finish}", size.name()));
        let steel = part.material(material);

        let s = s_mm * MM * rng.range(&(0.98..1.0));
        let m = self.height() * rng.range(&(0.96..1.04));
        let (d, p) = (dn * MM, size.pitch * MM);
        let sink = 0.5 * d * rng.range(&(1.0..1.08));
        let corner = 0.5 * s * 2f32.sqrt();
        let segments = polygon_segments(4, corner);
        let e = 0.03 * s;
        let top = if thin { Edge::Break(e) } else { Edge::Cone(0.5 * s * rng.range(&(0.92..0.98)), 30f32.to_radians().tan()) };
        part.add_creased(
            steel,
            &sectioned(segments, false, |theta| {
                let mut pts = vec![Vec2::new(sink, 0.0)];
                pts.extend(side(polygon_radius(4, 0.5 * s, 0.0, theta), 0.0, m, Edge::Break(e), top));
                pts.push(Vec2::new(sink, m));
                pts
            }),
            CHAMFER_CREASE,
        );
        part.add_creased(steel, &tapped(detail, d, p, 0.0, m, segments, |r, y| countersink(r, y, (0.0, sink), (m, sink))), CHAMFER_CREASE);
        part.hulls(polygon_ring(4, corner, 0.0, metric::internal_minor(d, p), 0.0, m));
        part.symmetry(symmetric(4, thin, m));
        part
    }
}

pub fn wing_nut(rng: &mut Rng) -> Part {
    WingNut::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct WingNut {
    pub size: &'static Metric,
    pub coating: Coating,
}

impl WingNut {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = metric::sample_size(rng, 4.0, 16.0);
        let coating = match rng.below(10) {
            0..=4 => Coating::Zinc,
            5 | 6 => Coating::Stainless,
            7 => Coating::Brass,
            8 => Coating::Galvanized,
            _ => Coating::BlackOxide,
        };
        Self { size, coating }
    }

    pub fn height(&self) -> f32 {
        (self.size.d + 1.5) * MM
    }

    pub fn bearing_diameter(&self) -> f32 {
        (1.8 * self.size.d + 2.0) * MM
    }

    pub fn wings(&self) -> (f32, f32) {
        ((5.0 * self.size.d + 6.0) * MM, (2.4 * self.size.d + 3.0) * MM)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        wing(self, Detail::ambient(), rng)
    }
}

fn wing(spec: &WingNut, detail: Detail, rng: &mut Rng) -> Part {
    let &WingNut { size, coating } = spec;
    let finish = coating.name();
    let mut part = Part::new("wing_nut", format!("DIN 315 {}, {finish}", size.name()));
    let metal = part.material(coating.material(rng, Grain::None));

    let dn = size.d;
    let (d, p) = (dn * MM, size.pitch * MM);
    let span = 0.5 * (5.0 * dn + 6.0) * MM * rng.range(&(0.95..1.05));
    let height = (2.4 * dn + 3.0) * MM * rng.range(&(0.95..1.05));
    let hub = 0.5 * (1.8 * dn + 2.0) * MM * rng.range(&(0.97..1.05));
    let hub_h = (dn + 1.5) * MM * rng.range(&(0.95..1.05));
    let thick = (0.35 * dn + 0.6) * MM * rng.range(&(0.9..1.1));
    let sink = 0.5 * d * 1.05;
    let segments = segments_for(hub) * 2;

    let hub_top = hub * rng.range(&(0.78..0.86));
    let profile = rounded(
        &[Vec2::new(sink, 0.0), Vec2::new(hub, 0.0), Vec2::new(hub_top, hub_h), Vec2::new(sink, hub_h)],
        &[Corner::Sharp, Corner::Chamfer(0.06 * hub), Corner::Fillet(0.35 * (hub_top - sink)), Corner::Sharp],
        false,
    );
    part.add(metal, &revolve(&profile, segments));
    part.add(metal, &tapped(detail, d, p, 0.0, hub_h, segments, |r, y| countersink(r, y, (0.0, sink), (hub_h, sink))));

    let round = rng.range(&(0.6..1.0));
    let x0 = 0.6 * hub;
    let (e, h) = (span, height);
    let corners = [
        Vec2::new(x0, 0.1 * h),
        Vec2::new(0.55 * e, 0.1 * h),
        Vec2::new(0.88 * e, 0.3 * h),
        Vec2::new(e, 0.6 * h),
        Vec2::new(0.96 * e, 0.88 * h),
        Vec2::new(0.78 * e, h),
        Vec2::new(0.6 * e, 0.95 * h),
        Vec2::new(0.5 * e, 0.72 * h),
        Vec2::new(x0, 0.92 * hub_h),
    ];
    let r = |k: f32| Corner::Fillet(k * round * e);
    let outline = densify(
        &rounded(&corners, &[Corner::Sharp, r(0.25), r(0.3), r(0.3), r(0.2), r(0.2), r(0.15), r(0.15), Corner::Sharp], true),
        0.04 * e,
        true,
    );
    let wing = prism(&outline, &[], -0.5 * thick, 0.5 * thick, 0.22 * thick).deform(|q| {
        let t = ((q.x - x0) / (e - x0)).clamp(0.0, 1.0);
        Vec3::new(q.x, q.y, q.z * (1.0 - 0.45 * t))
    });
    let middle = 0.62 * e;
    let pieces: Vec<Hull> = [(f32::MIN, middle + 0.05 * e), (middle - 0.05 * e, f32::MAX)]
        .iter()
        .map(|&(lo, hi)| wing.positions.iter().copied().filter(|q| q.x >= lo && q.x <= hi).collect())
        .collect();
    for turn in [0.0, PI] {
        let t = Affine3A::from_rotation_y(turn);
        part.add(metal, &wing.clone().transformed(t));
        part.hulls(pieces.iter().map(|h| hull::transformed(h, t)));
    }
    part.hulls(hull::ring(metric::internal_minor(d, p), hub, 0.0, hub_h, 6));
    part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
    part
}

pub fn knurled_nut(rng: &mut Rng) -> Part {
    KnurledNut::sample(rng).build(rng)
}

const KNURLED: [(f32, f32, f32, f32, f32); 6] = [
    (3.0, 12.0, 6.0, 7.5, 2.5),
    (4.0, 16.0, 8.0, 9.5, 3.5),
    (5.0, 20.0, 10.0, 11.5, 4.0),
    (6.0, 24.0, 12.0, 15.0, 5.0),
    (8.0, 30.0, 16.0, 18.0, 6.0),
    (10.0, 36.0, 20.0, 23.0, 8.0),
];

#[derive(Clone, Debug)]
pub struct KnurledNut {
    pub size: &'static Metric,
    pub high: bool,
    pub coating: Coating,
}

impl KnurledNut {
    pub fn sample(rng: &mut Rng) -> Self {
        let dn = KNURLED[[0, 1, 1, 2, 2, 3, 3, 3, 4, 4, 5][rng.below(11)]].0;
        let high = rng.chance(0.5);
        let coating = match rng.below(10) {
            0..=2 => Coating::Plain,
            3..=5 => Coating::Stainless,
            6 | 7 => Coating::Zinc,
            8 => Coating::Brass,
            _ => Coating::Nickel,
        };
        Self { size: Metric::of(dn), high, coating }
    }

    fn dims(&self) -> (f32, f32, f32, f32, f32) {
        by_d(&KNURLED, self.size.d, |r| r.0, "DIN 466")
    }

    pub fn height(&self) -> f32 {
        let (_, _, _, h466, k) = self.dims();
        if self.high { h466 * MM } else { 1.375 * k * MM }
    }

    pub fn bearing_diameter(&self) -> f32 {
        self.dims().2 * MM
    }

    pub fn knurl_diameter(&self) -> f32 {
        self.dims().1 * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        knurled(self, Detail::ambient(), rng)
    }
}

fn knurled(spec: &KnurledNut, detail: Detail, rng: &mut Rng) -> Part {
    let &KnurledNut { size, high, coating } = spec;
    let (dn, dk_mm, ds_mm, h466, k_mm) = spec.dims();
    let finish = coating.name();
    let standard = if high { "DIN 466" } else { "DIN 467" };
    let mut part = Part::new("knurled_nut", format!("{standard} {}, {finish}", size.name()));
    let metal = part.material(coating.material(rng, Grain::U));

    let (d, p) = (dn * MM, size.pitch * MM);
    let knurl = 0.5 * dk_mm * MM * rng.range(&(0.98..1.0));
    let collar = 0.5 * ds_mm * MM * rng.range(&(0.97..1.0));
    let k = k_mm * MM * rng.range(&(0.95..1.05));
    let h = if high { h466 * MM } else { k * rng.range(&(1.3..1.45)) };
    let sink = 0.5 * d * 1.06;
    let pitch = rng.range(&(0.6..1.0)) * MM;
    let teeth = (TAU * knurl / pitch).round() as u32;
    let segments = 2 * teeth;
    let bore = bore_columns(segments, d);
    let depth = 0.32 * TAU * knurl / teeth as f32;
    let c = (1.8 * depth).max(0.03 * knurl);
    let e = 0.04 * collar;
    let foot = h - k;
    part.add(
        metal,
        &sectioned(segments, false, |theta| {
            let tip = ((theta / TAU * segments as f32).round() as u32).is_multiple_of(2);
            let r = if tip { knurl } else { knurl - depth };
            let rise = r - (knurl - c);
            let sink = chord(sink, bore, theta);
            vec![
                Vec2::new(sink, 0.0),
                Vec2::new(collar - e, 0.0),
                Vec2::new(collar, e),
                Vec2::new(collar, foot),
                Vec2::new(knurl - c, foot),
                Vec2::new(r, foot + rise),
                Vec2::new(r, h - rise),
                Vec2::new(knurl - c, h),
                Vec2::new(sink, h),
            ]
        }),
    );
    part.add(metal, &tapped(detail, d, p, 0.0, h, bore, |r, y| countersink(r, y, (0.0, sink), (h, sink))));
    let minor = metric::internal_minor(d, p);
    part.hulls(hull::ring(minor, collar, 0.0, foot, 8));
    part.hulls(hull::ring(minor, knurl, foot, h, 12));
    part.symmetry(Symmetry::revolution(Vec3::Y));
    part
}

pub fn t_slot_nut(rng: &mut Rng) -> Part {
    TSlotNut::sample(rng).build(rng)
}

const T_SLOT: [(f32, f32, f32, f32, f32); 7] = [
    (6.0, 5.0, 10.0, 8.0, 4.0),
    (8.0, 6.0, 13.0, 10.0, 5.0),
    (10.0, 8.0, 15.0, 12.0, 6.0),
    (12.0, 10.0, 18.0, 14.0, 7.0),
    (14.0, 12.0, 22.0, 16.0, 8.0),
    (18.0, 16.0, 28.0, 20.0, 10.0),
    (22.0, 20.0, 35.0, 28.0, 14.0),
];

#[derive(Clone, Debug)]
pub struct TSlotNut {
    pub slot: f32,
    pub coating: Coating,
}

impl TSlotNut {
    pub fn sample(rng: &mut Rng) -> Self {
        let slot = T_SLOT[[0, 1, 2, 2, 3, 3, 4, 4, 5, 6][rng.below(10)]].0;
        let coating = match rng.below(10) {
            0..=5 => Coating::BlackOxide,
            6..=8 => Coating::Plain,
            _ => Coating::Zinc,
        };
        Self { slot, coating }
    }

    fn dims(&self) -> (f32, f32, f32, f32, f32) {
        by_d(&T_SLOT, self.slot, |r| r.0, "DIN 508 (slot width)")
    }

    pub fn size(&self) -> &'static Metric {
        Metric::of(self.dims().1)
    }

    pub fn height(&self) -> f32 {
        self.dims().3 * MM
    }

    pub fn head_height(&self) -> f32 {
        self.dims().4 * MM
    }

    pub fn head_width(&self) -> f32 {
        self.dims().2 * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        t_slot(self, Detail::ambient(), rng)
    }
}

fn t_slot(spec: &TSlotNut, detail: Detail, rng: &mut Rng) -> Part {
    let &TSlotNut { coating, .. } = spec;
    let (a_mm, dn, b_mm, h_mm, k_mm) = spec.dims();
    let size = spec.size();
    let finish = coating.name();
    let mut part = Part::new("t_slot_nut", format!("DIN 508 {a_mm}×{}-10, {finish}", size.name()));
    let steel = part.material(coating.material(rng, Grain::None));

    let (d, p) = (dn * MM, size.pitch * MM);
    let neck = (a_mm - rng.range(&(0.1..0.4))) * MM;
    let head = b_mm * MM * rng.range(&(0.98..1.0));
    let length = b_mm * MM * rng.range(&(0.95..1.1));
    let (h, k) = (h_mm * MM, k_mm * MM * rng.range(&(0.95..1.05)));
    let segments = segments_for(0.5 * d) * 2;
    let chamfer = 0.05 * head * rng.range(&(0.6..1.2));
    let neck_chamfer = (0.6 * chamfer).min(0.5 * (neck - d) - 0.35 * MM).max(0.0);
    let sink = (0.5 * d * 1.08).min(0.5 * neck - neck_chamfer - 0.15 * MM);
    let head_outline = rounded_rect(Vec2::new(head, length), 0.0);
    let neck_outline = rounded_rect(Vec2::new(neck, length), 0.0);
    part.add_creased(steel, &block(&head_outline, sink, segments, 0.0, k, chamfer), CHAMFER_CREASE);
    part.add_creased(steel, &block(&neck_outline, sink, segments, k - chamfer, h, neck_chamfer), CHAMFER_CREASE);
    part.add_creased(steel, &tapped(detail, d, p, 0.0, h, segments, |r, y| countersink(r, y, (0.0, sink), (h, sink))), CHAMFER_CREASE);
    let minor = metric::internal_minor(d, p);
    part.hulls(frame(Vec2::new(0.5 * head, 0.5 * length), minor, 0.0, k));
    part.hulls(frame(Vec2::new(0.5 * neck, 0.5 * length), minor, k, h));
    part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
    part
}

pub fn slotted_round_nut(rng: &mut Rng) -> Part {
    SlottedRoundNut::sample(rng).build(rng)
}

type KmRow = (u32, f32, f32, f32, f32, f32, f32);
const KM: [KmRow; 13] = [
    (0, 10.0, 0.75, 18.0, 4.0, 3.0, 2.0),
    (1, 12.0, 1.0, 22.0, 4.0, 3.0, 2.0),
    (2, 15.0, 1.0, 25.0, 5.0, 4.0, 2.0),
    (3, 17.0, 1.0, 28.0, 5.0, 4.0, 2.0),
    (4, 20.0, 1.0, 32.0, 6.0, 4.0, 2.0),
    (5, 25.0, 1.5, 38.0, 7.0, 5.0, 2.0),
    (6, 30.0, 1.5, 45.0, 7.0, 5.0, 2.0),
    (7, 35.0, 1.5, 52.0, 8.0, 5.0, 2.0),
    (8, 40.0, 1.5, 58.0, 9.0, 6.0, 2.5),
    (9, 45.0, 1.5, 65.0, 10.0, 6.0, 2.5),
    (10, 50.0, 1.5, 70.0, 11.0, 6.0, 2.5),
    (11, 55.0, 2.0, 75.0, 11.0, 7.0, 3.0),
    (12, 60.0, 2.0, 80.0, 11.0, 7.0, 3.0),
];

#[derive(Clone, Debug)]
pub struct SlottedRoundNut {
    pub km: u32,
    pub coating: Coating,
}

impl SlottedRoundNut {
    pub fn sample(rng: &mut Rng) -> Self {
        let km = KM[[0, 1, 2, 3, 4, 4, 5, 5, 6, 6, 7, 8, 9, 10, 11, 12][rng.below(16)]].0;
        let coating = match rng.below(10) {
            0..=4 => Coating::BlackOxide,
            5 | 6 => Coating::Phosphated,
            7 | 8 => Coating::Plain,
            _ => Coating::Stainless,
        };
        Self { km, coating }
    }

    pub fn for_thread(d: f32, coating: Coating) -> Self {
        let km = by_d(&KM, d, |r| r.1, "DIN 981 (thread)").0;
        Self { km, coating }
    }

    fn dims(&self) -> KmRow {
        *KM.get(self.km as usize).unwrap_or_else(|| panic!("DIN 981 runs from KM0 to KM12, not KM{}", self.km))
    }

    pub fn thread(&self) -> (f32, f32) {
        let (_, d, p, ..) = self.dims();
        (d * MM, p * MM)
    }

    pub fn outer_diameter(&self) -> f32 {
        self.dims().3 * MM
    }

    pub fn height(&self) -> f32 {
        self.dims().4 * MM
    }

    pub fn slot(&self) -> (f32, f32) {
        let (.., w, t) = self.dims();
        (w * MM, t * MM)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        slotted_round(self, Detail::ambient(), rng)
    }
}

fn slotted_round(spec: &SlottedRoundNut, detail: Detail, rng: &mut Rng) -> Part {
    let (km, dn, pitch, outer_mm, b_mm, slot_mm, depth_mm) = spec.dims();
    let finish = spec.coating.name();
    let mut part = Part::new("slotted_round_nut", format!("DIN 981 KM{km} M{dn}×{pitch}, {finish}"));
    let steel = part.material(spec.coating.material(rng, Grain::None));

    let (d, p) = (dn * MM, pitch * MM);
    let outer = 0.5 * outer_mm * MM * rng.range(&(0.99..1.0));
    let width = b_mm * MM * rng.range(&(0.98..1.02));
    let (slot, depth) = (slot_mm * MM, depth_mm * MM);
    let sink = 0.5 * d + 0.4 * MM;
    let segments = segments_for(outer);
    let outline = slotted_circle(outer, 4, slot, depth, segments);
    let chamfer = (0.04 * width).max(0.3 * MM);
    part.add_creased(steel, &block(&outline, sink, segments, 0.0, width, chamfer), CHAMFER_CREASE);
    part.add_creased(
        steel,
        &tapped(detail, d, p, 0.0, width, segments, |r, y| countersink(r, y, (0.0, sink), (width, sink))),
        CHAMFER_CREASE,
    );
    part.hulls(hull::ring(metric::internal_minor(d, p), outer, 0.0, width, 8));
    part.symmetry(symmetric(4, true, width));
    part
}

pub fn slotted_circle(radius: f32, n: u32, width: f32, depth: f32, segments: u32) -> Vec<Vec2> {
    let half = 0.5 * width;
    let gap = (half / radius).asin();
    let mut pts = Vec::new();
    for k in 0..n {
        let at = TAU * k as f32 / n as f32;
        let (u, v) = (Vec2::from_angle(at), Vec2::from_angle(at + FRAC_PI_2));
        let rim = (radius * radius - half * half).sqrt();
        let bottom = radius - depth;
        pts.extend([u * rim - v * half, u * bottom - v * half, u * bottom + v * half, u * rim + v * half]);
        let span = TAU / n as f32 - 2.0 * gap;
        let steps = ((span / TAU * segments as f32).ceil() as u32).max(2);
        pts.extend(arc(Vec2::ZERO, radius, at + gap, at + gap + span, steps).into_iter().skip(1).take(steps as usize - 1));
    }
    pts
}

pub fn lifting_eye_nut(rng: &mut Rng) -> Part {
    LiftingEyeNut::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EyeNutSize {
    pub thread: f32,
    pub d1: f32,
    pub d2: f32,
    pub d3: f32,
    pub h: f32,
}

const fn eye(thread: f32, d1: f32, d2: f32, d3: f32, h: f32) -> EyeNutSize {
    EyeNutSize { thread, d1, d2, d3, h }
}

pub const EYE_NUT_SIZES: &[EyeNutSize] = &[
    eye(8.0, 36.0, 20.0, 20.0, 36.0),
    eye(10.0, 45.0, 25.0, 25.0, 45.0),
    eye(12.0, 54.0, 30.0, 30.0, 53.0),
    eye(16.0, 63.0, 35.0, 35.0, 62.0),
    eye(20.0, 72.0, 40.0, 40.0, 71.0),
    eye(24.0, 90.0, 50.0, 50.0, 90.0),
    eye(30.0, 108.0, 65.0, 65.0, 109.0),
];

#[derive(Clone, Debug)]
pub struct LiftingEyeNut {
    pub size: &'static EyeNutSize,
    pub coating: Coating,
    scale: f32,
}

impl LiftingEyeNut {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = &EYE_NUT_SIZES[*rng.choose(&[0, 0, 1, 1, 2, 2, 3, 3, 4, 5, 6])];
        let coating = rng.weighted(&[(Coating::Zinc, 5.0), (Coating::Galvanized, 2.0), (Coating::AcidProof, 2.0), (Coating::Plain, 1.0)]);
        Self { size, coating, scale: rng.range(&(0.98..1.02)) }
    }

    pub fn with_thread(d: f32, rng: &mut Rng) -> Option<Self> {
        let size = EYE_NUT_SIZES.iter().find(|s| s.thread == d)?;
        Some(Self { size, ..Self::sample(rng) })
    }

    pub fn thread(&self) -> &'static Metric {
        Metric::of(self.size.thread)
    }

    fn eye(&self) -> (f32, f32, f32) {
        let (outer, inner) = (0.5 * self.size.d1 * MM * self.scale, 0.5 * self.size.d2 * MM * self.scale);
        (0.5 * (outer + inner), 0.5 * (outer - inner), self.size.h * MM - outer)
    }

    pub fn collar(&self) -> (f32, f32) {
        let (major, wire, center) = self.eye();
        (0.5 * self.size.d3 * MM, center - (major - wire) * 25f32.to_radians().cos() + 0.5 * MM)
    }

    pub fn height(&self) -> f32 {
        self.size.h * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let EyeNutSize { d1, d2, d3, h, .. } = *self.size;
        let size = self.thread();
        let mut part = Part::new("lifting_eye_nut", format!("DIN 582 {}, {}", size.name(), self.coating.name()));
        let steel = part.material(self.coating.material(rng, Grain::None));
        let s = self.scale;
        let (outer, inner, collar_r, h) = (0.5 * d1 * MM * s, 0.5 * d2 * MM * s, 0.5 * d3 * MM, h * MM);
        let major = 0.5 * (outer + inner);
        let wire = 0.5 * (outer - inner);
        let center = h - outer;
        let open = 25f32.to_radians();
        let n = 48;
        let path: Vec<Vec3> = (0..=n)
            .map(|k| {
                let a = -FRAC_PI_2 + open + (TAU - 2.0 * open) * k as f32 / n as f32;
                Vec3::new(major * a.cos(), center + major * a.sin(), 0.0)
            })
            .collect();
        let section = crate::mesh::rounded_rect(Vec2::new(2.0 * wire, 2.0 * wire * 1.06), 0.95 * wire);
        part.add(steel, &sweep(&path, &section, false, true, Vec3::Z));
        let k = center - (major - wire) * open.cos() + 0.5 * MM;
        let d = size.d * MM;
        let pitch = size.pitch * MM;
        let sink = 0.5 * d * 1.1;
        let fillet = 0.25 * wire;
        let collar = rounded(
            &[Vec2::new(sink, 0.0), Vec2::new(collar_r, 0.0), Vec2::new(collar_r, k), Vec2::new(sink, k)],
            &[Corner::Sharp, Corner::Chamfer(0.06 * collar_r), Corner::Fillet(fillet), Corner::Sharp],
            false,
        );
        part.add(steel, &revolve(&collar, segments_for(collar_r).max(64)));
        let countersink = |y: f32| (sink - y).max(sink - (k - y));
        part.add(steel, &metric::internal_thread(d, pitch, 0.0, k, |r, y| r.max(countersink(y))));

        part.hulls(hull::ring(metric::internal_minor(d, pitch), collar_r, 0.0, k, 6));
        let pieces = 6;
        let per = n / pieces;
        for p in 0..pieces {
            let pts: Vec<Vec3> = path[p * per..=((p + 1) * per).min(n)]
                .iter()
                .flat_map(|&q| {
                    let radial = Vec3::new(q.x, q.y - center, 0.0).normalize();
                    [q + radial * wire, q - radial * wire].into_iter().flat_map(move |e| [e + Vec3::Z * wire, e - Vec3::Z * wire])
                })
                .collect();
            part.hull(pts);
        }
        part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
        part
    }
}
