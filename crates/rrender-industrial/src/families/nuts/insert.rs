use std::f32::consts::{FRAC_PI_2, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::{Coating, block, bore_columns, by_d, chord, countersink, frame, sectioned, tapped};
use crate::detail::Detail;
use crate::finish::Grain;
use crate::mesh::{Corner, arc, circle, polygon_radius, revolve, rounded, rounded_rect, segments_for, sweep};
use crate::metric::{self, MM, Metric};
use crate::{Part, hull};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RivetNutHead {
    Flat,
    Countersunk,
    Small,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RivetNutBody {
    Round,
    Knurled,
    Hex,
}

const RIVET_NUT: [(f32, f32, f32, f32, f32); 7] = [
    (3.0, 5.0, 8.0, 0.8, 10.0),
    (4.0, 6.0, 9.0, 0.8, 11.0),
    (5.0, 7.0, 10.0, 1.0, 13.0),
    (6.0, 9.0, 13.0, 1.5, 15.5),
    (8.0, 11.0, 16.0, 1.5, 18.0),
    (10.0, 13.0, 19.0, 2.0, 22.0),
    (12.0, 16.0, 23.0, 2.0, 25.0),
];

#[derive(Clone, Debug)]
pub struct RivetNut {
    pub size: &'static Metric,
    pub head: RivetNutHead,
    pub body: RivetNutBody,
    pub closed: bool,
    pub length: f32,
    pub coating: Coating,
}

impl RivetNut {
    pub fn sample(rng: &mut Rng) -> Self {
        let (dn, .., l_mm) = RIVET_NUT[[0, 1, 1, 2, 2, 3, 3, 3, 4, 4, 5, 6][rng.below(12)]];
        let head = *rng.choose(&[
            RivetNutHead::Flat,
            RivetNutHead::Flat,
            RivetNutHead::Flat,
            RivetNutHead::Countersunk,
            RivetNutHead::Small,
            RivetNutHead::Small,
        ]);
        let body =
            *rng.choose(&[RivetNutBody::Round, RivetNutBody::Round, RivetNutBody::Knurled, RivetNutBody::Knurled, RivetNutBody::Hex]);
        let closed = rng.chance(0.15);
        let coating = match rng.below(8) {
            0..=3 => Coating::Zinc,
            4 | 5 => Coating::Stainless,
            _ => Coating::Aluminium,
        };
        let length = (l_mm * rng.range(&(0.85..1.3))).round();
        Self { size: Metric::of(dn), head, body, closed, length, coating }
    }

    fn dims(&self) -> (f32, f32, f32, f32, f32) {
        by_d(&RIVET_NUT, self.size.d, |r| r.0, "rivet nuts")
    }

    pub fn body_diameter(&self) -> f32 {
        self.dims().1 * MM
    }

    pub fn head_diameter(&self) -> f32 {
        let r_body = 0.5 * self.body_diameter();
        match self.head {
            RivetNutHead::Flat => self.dims().2 * MM,
            RivetNutHead::Countersunk => 2.0 * (r_body + 1.8 * MM),
            RivetNutHead::Small => 2.0 * (r_body + 0.75 * MM),
        }
    }

    pub fn head_height(&self) -> f32 {
        match self.head {
            RivetNutHead::Flat => self.dims().3 * MM,
            RivetNutHead::Countersunk => 1.8 * MM,
            RivetNutHead::Small => 0.52 * MM,
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        rivet(self, Detail::ambient(), rng)
    }
}

pub fn rivet_nut(rng: &mut Rng) -> Part {
    RivetNut::sample(rng).build(rng)
}

fn rivet(spec: &RivetNut, detail: Detail, rng: &mut Rng) -> Part {
    use RivetNutBody as Body;
    use RivetNutHead as Head;
    let &RivetNut { size, head, body, closed, length, coating } = spec;
    let (dn, body_mm, dk_mm, k_mm, _) = spec.dims();
    let finish = coating.name();
    let material = coating.material(rng, Grain::None);
    let head_name = match head {
        Head::Flat => "flat head",
        Head::Countersunk => "countersunk head",
        Head::Small => "small head",
    };
    let body_name = match body {
        Body::Round => "round",
        Body::Knurled => "knurled",
        Body::Hex => "hex",
    };
    let end = if closed { "closed end" } else { "open end" };
    let mut part =
        Part::new("rivet_nut", format!("Blind rivet nut {}×{length}, {head_name}, {body_name} body, {end}, {finish}", size.name()));
    let metal = part.material(material);

    let (d, p) = (dn * MM, size.pitch * MM);
    let r_body = 0.5 * body_mm * MM;
    let (r_head, k) = match head {
        Head::Flat => (0.5 * dk_mm * MM, k_mm * MM),
        Head::Countersunk => (r_body + 0.0015 * rng.range(&(1.0..1.4)), 0.0),
        Head::Small => (r_body + rng.range(&(0.6..0.9)) * MM, rng.range(&(0.45..0.6)) * MM),
    };
    let k = if head == Head::Countersunk { r_head - r_body } else { k };
    let l = length * MM;
    let foot = l - k;
    let wall = 0.11 * 2.0 * r_body;
    let bore = (r_body - wall).max(0.5 * d + 0.1 * MM);
    let sink = 0.5 * d * 1.06;
    let thread_len = d * rng.range(&(1.2..1.6));
    let floor = if closed { 0.8 * wall + 0.3 * d } else { 0.0 };
    let thread_top = (floor + thread_len).min(0.6 * foot);
    let minor = metric::internal_minor(d, p);
    let tip = 0.6 * minor;
    let e = 0.08 * r_body;
    let teeth = if body == Body::Knurled { (TAU * r_body / (0.9 * MM)).round() as u32 } else { 0 };
    let segments = match body {
        Body::Knurled => 2 * teeth,
        Body::Hex => super::polygon_segments(6, r_body * 1.15),
        Body::Round => segments_for(r_head) * 2,
    };
    let depth = 0.25 * TAU * r_body / teeth.max(1) as f32;
    let knurl_from = foot * rng.range(&(0.45..0.6));
    let head_pts: Vec<Vec2> = match head {
        Head::Flat | Head::Small => {
            let round = 0.5 * k;
            let mut pts = vec![Vec2::new(r_head - 0.15 * k, foot), Vec2::new(r_head, foot + 0.15 * k)];
            pts.extend(arc(Vec2::new(r_head - round, l - round), round, 0.0, FRAC_PI_2, 4));
            pts
        }
        Head::Countersunk => {
            let round = 0.15 * k;
            let mut pts = vec![Vec2::new(r_head - round, l - round)];
            pts.extend(arc(Vec2::new(r_head - 2.0 * round, l - round), round, 0.0, FRAC_PI_2, 2));
            pts
        }
    };
    let chamfer = 0.4 * (bore - 0.5 * d).max(0.1 * MM);
    part.add(
        metal,
        &sectioned(segments, false, |theta| {
            let column = (theta / TAU * segments as f32).round() as u32;
            let r = match body {
                Body::Round => r_body,
                Body::Knurled => r_body - if column % 2 == 1 { depth } else { 0.0 },
                Body::Hex => polygon_radius(6, r_body, 0.0, theta).min(1.12 * r_body),
            };
            let low = if body == Body::Knurled { r_body } else { r };
            let mut pts = if closed {
                vec![Vec2::new(0.0, 0.0), Vec2::new(low - 2.5 * e, 0.0), Vec2::new(low, 2.5 * e)]
            } else {
                vec![Vec2::new(sink, 0.0), Vec2::new(low - e, 0.0), Vec2::new(low, e)]
            };
            pts.extend([Vec2::new(low, knurl_from - (low - r)), Vec2::new(r, knurl_from), Vec2::new(r, foot)]);
            pts.extend(&head_pts);
            pts.extend([Vec2::new(bore + chamfer, l), Vec2::new(bore, l - chamfer), Vec2::new(bore, thread_top)]);
            pts
        }),
    );
    if closed {
        let run_out = 1.5 * p;
        part.add(
            metal,
            &tapped(detail, d, p, floor, thread_top, segments, |r, y| {
                let fade = ((y - floor) / run_out).clamp(0.0, 1.0);
                countersink(minor + (r - minor) * fade, y, (floor, 0.0), (thread_top, bore))
            }),
        );
        part.add(metal, &revolve(&[Vec2::new(minor, floor), Vec2::new(0.0, floor - tip)], segments));
    } else {
        part.add(metal, &tapped(detail, d, p, 0.0, thread_top, segments, |r, y| countersink(r, y, (0.0, sink), (thread_top, bore))));
    }
    let inner = if closed { 0.0 } else { minor };
    part.hulls(hull::ring(inner.max(0.4 * minor), r_body * if body == Body::Hex { 1.12 } else { 1.0 }, 0.0, foot, 6));
    if closed {
        part.hull(hull::cylinder(0.5 * minor, 0.0, floor));
    }
    part.hulls(hull::ring(bore, r_head, foot, l, 8));
    part.symmetry(if body == Body::Hex { Symmetry::cyclic(Vec3::Y, 6) } else { Symmetry::revolution(Vec3::Y) });
    part.translate(Vec3::new(0.0, -foot, 0.0));
    part
}

const CLINCH: [(f32, f32, f32); 7] = [
    (3.0, 4.22, 6.35),
    (4.0, 5.41, 7.87),
    (5.0, 6.35, 8.64),
    (6.0, 8.73, 11.05),
    (8.0, 10.47, 12.65),
    (10.0, 14.0, 17.35),
    (12.0, 16.0, 19.81),
];

#[derive(Clone, Debug)]
pub struct ClinchNut {
    pub size: &'static Metric,
    pub code: usize,
    pub coating: Coating,
}

impl ClinchNut {
    pub fn sample(rng: &mut Rng) -> Self {
        let dn = CLINCH[[0, 0, 1, 1, 2, 2, 3, 3, 4, 5, 6][rng.below(11)]].0;
        let code = rng.below(3);
        let coating = match rng.below(9) {
            0..=3 => Coating::Zinc,
            4..=6 => Coating::Stainless,
            _ => Coating::Aluminium,
        };
        Self { size: Metric::of(dn), code, coating }
    }

    fn dims(&self) -> (f32, f32, f32) {
        by_d(&CLINCH, self.size.d, |r| r.0, "clinch nuts")
    }

    pub fn hole(&self) -> f32 {
        self.dims().1 * MM
    }

    pub fn head_diameter(&self) -> f32 {
        self.dims().2 * MM
    }

    pub fn shank_length(&self) -> f32 {
        let code = *[0.77, 0.97, 1.38].get(self.code).unwrap_or_else(|| panic!("clinch nut shank codes are 0, 1 and 2, not {}", self.code));
        code * MM * (self.size.d / 6.0).sqrt().max(0.8)
    }

    pub fn height(&self) -> f32 {
        (0.4 * self.size.d + 0.5) * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        clinch(self, Detail::ambient(), rng)
    }
}

pub fn clinch_nut(rng: &mut Rng) -> Part {
    ClinchNut::sample(rng).build(rng)
}

fn clinch(spec: &ClinchNut, detail: Detail, rng: &mut Rng) -> Part {
    let &ClinchNut { size, code, coating } = spec;
    let (dn, shank_mm, head_mm) = spec.dims();
    let finish = coating.name();
    let mut part = Part::new("clinch_nut", format!("Self-clinching nut {}-{code}, {finish}", size.name()));
    let metal = part.material(coating.material(rng, Grain::None));

    let (d, p) = (dn * MM, size.pitch * MM);
    let shank = 0.5 * shank_mm * MM * 0.99;
    let head = 0.5 * head_mm * MM;
    let a = spec.shank_length();
    let h = (0.4 * dn + 0.5) * MM * rng.range(&(0.95..1.1));
    let top = a + h;
    let sink = 0.5 * d * 1.06;
    let undercut = 0.05 * shank;
    let pitch = rng.range(&(0.7..1.0)) * MM;
    let teeth = (TAU * head / pitch).round() as u32;
    let segments = 2 * teeth;
    let bore = bore_columns(segments, d);
    let depth = 0.24 * TAU * head / teeth as f32;
    let (c_low, c_top) = (1.5 * depth, (2.0 * depth).max(0.06 * head));
    let e = 0.06 * shank;
    part.add(
        metal,
        &sectioned(segments, false, |theta| {
            let tip = ((theta / TAU * segments as f32).round() as u32).is_multiple_of(2);
            let r = if tip { head } else { head - depth };
            let sink = chord(sink, bore, theta);
            vec![
                Vec2::new(sink, 0.0),
                Vec2::new(shank - e, 0.0),
                Vec2::new(shank, e),
                Vec2::new(shank, 0.4 * a),
                Vec2::new(shank - undercut, 0.6 * a),
                Vec2::new(shank - undercut, 0.9 * a),
                Vec2::new(shank - 0.5 * undercut, a),
                Vec2::new(head - c_low, a),
                Vec2::new(r, a + (r - head + c_low)),
                Vec2::new(r, top - (r - head + c_top)),
                Vec2::new(head - c_top, top),
                Vec2::new(sink, top),
            ]
        }),
    );
    part.add(metal, &tapped(detail, d, p, 0.0, top, bore, |r, y| countersink(r, y, (0.0, sink), (top, sink))));
    let minor = metric::internal_minor(d, p);
    part.hulls(hull::ring(minor, shank, 0.0, a, 6));
    part.hulls(hull::ring(minor, head, a, top, 8));
    part.symmetry(Symmetry::revolution(Vec3::Y));
    part.translate(Vec3::new(0.0, -a, 0.0));
    part
}

#[derive(Clone, Debug)]
pub struct CageNut {
    pub size: &'static Metric,
    pub rail: f32,
    pub coating: Coating,
}

impl CageNut {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = match rng.below(7) {
            0 => Metric::of(5.0),
            1 => Metric::of(4.0),
            2 => Metric::unified("10-32"),
            3 if rng.chance(0.5) => Metric::unified("12-24"),
            _ => Metric::of(6.0),
        };
        let coating = rng.weighted(&[(Coating::Zinc, 6.0), (Coating::Stainless, 2.0), (Coating::BlackZincNickel, 1.5)]);
        let rail = rng.range(&(1.5..2.5));
        Self { size, rail, coating }
    }

    pub fn hole(&self) -> f32 {
        9.5 * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        cage(self, Detail::ambient(), rng)
    }

    pub fn build_with(&self, detail: Detail, rng: &mut Rng) -> Part {
        cage(self, detail, rng)
    }
}

pub fn cage_nut(rng: &mut Rng) -> Part {
    CageNut::sample(rng).build(rng)
}

fn cage(spec: &CageNut, detail: Detail, rng: &mut Rng) -> Part {
    let &CageNut { size, rail, coating } = spec;
    let dn = size.d;
    let finish = coating.name();
    let (cage_material, nut_material) = (coating.material(rng, Grain::None), coating.material(rng, Grain::None));
    let mut part = Part::new("cage_nut", format!("Cage nut {}, 9.5 mm square hole, {rail:.1} mm rail, {finish}", size.name()));
    let cage = part.material(cage_material);
    let nut = part.material(nut_material);

    let (d, p) = (dn * MM, size.pitch * MM);
    let t = rng.range(&(0.6..0.8)) * MM;
    let w = rng.range(&(8.9..9.2)) * MM;
    let rail = rail * MM;
    let ns = w - 2.0 * t - 0.15 * MM;
    let nh = (0.45 * dn + 0.4) * MM;
    let (nut_y0, nut_y1) = (t, t + nh);
    let back = nut_y1 + 0.1 * MM;
    let front = back + rail;
    let top = front + t;

    let segments = segments_for(0.5 * d) * 2;
    let sink = 0.5 * d * 1.08;
    let collar = 0.5 * d + 1.1 * MM;
    let collar_top = nut_y1 + 0.75 * rail;
    let e = 0.15 * MM;
    part.add(nut, &block(&rounded_rect(Vec2::splat(ns), 0.6 * MM), sink, segments, nut_y0, nut_y1, 0.25 * MM));
    part.add(
        nut,
        &revolve(
            &[
                Vec2::new(collar, nut_y1 - 0.2 * MM),
                Vec2::new(collar, collar_top - e),
                Vec2::new(collar - e, collar_top),
                Vec2::new(sink, collar_top),
            ],
            segments,
        ),
    );
    part.add(nut, &tapped(detail, d, p, nut_y0, collar_top, segments, |r, y| countersink(r, y, (nut_y0, sink), (collar_top, sink))));

    let plate = Vec2::new(rng.range(&(12.0..13.0)) * MM, w);
    let hole = 0.5 * d + 0.6 * MM;
    let front_plate = crate::mesh::plate(&rounded_rect(plate, 0.8 * MM), &[circle(hole, segments)], front, top, 0.2 * t);
    part.add(cage, &front_plate);

    let strip = |pts: &[Vec2], width: f32, corners: &[Corner], plane: Plane| {
        let path: Vec<Vec3> = rounded(pts, corners, false).into_iter().map(|q| plane.at(q)).collect();
        let section = [
            Vec2::new(-0.5 * width, -0.5 * t),
            Vec2::new(0.5 * width, -0.5 * t),
            Vec2::new(0.5 * width, 0.5 * t),
            Vec2::new(-0.5 * width, 0.5 * t),
        ];
        sweep(&path, &section, false, true, plane.across())
    };
    let tab = 0.25 * ns;
    let side = w * 0.55;
    let wall_x = 0.5 * w - 0.5 * t;
    let wall = strip(
        &[Vec2::new(wall_x, top - 0.5 * t), Vec2::new(wall_x, 0.5 * t), Vec2::new(0.5 * w - tab, 0.5 * t)],
        side,
        &[Corner::Sharp, Corner::Fillet(t)],
        Plane::Xy,
    );
    let flare = rng.range(&(1.3..1.8)) * MM;
    let wing = strip(
        &[
            Vec2::new(0.5 * w - tab, 0.5 * t),
            Vec2::new(wall_x, 0.5 * t),
            Vec2::new(wall_x + flare, back - 0.6 * MM),
            Vec2::new(wall_x + 0.25 * flare, back + 0.15 * MM),
            Vec2::new(wall_x, back + 0.55 * rail),
        ],
        side * 1.1,
        &[Corner::Sharp, Corner::Fillet(t), Corner::Fillet(0.8 * MM), Corner::Fillet(0.4 * MM)],
        Plane::Zy,
    );
    let mirror_x = Affine3A::from_scale(Vec3::new(-1.0, 1.0, 1.0));
    let mirror_z = Affine3A::from_scale(Vec3::new(1.0, 1.0, -1.0));
    for (shape, mirror) in [(&wall, mirror_x), (&wing, mirror_z)] {
        for t in [Affine3A::IDENTITY, mirror] {
            let s = shape.clone().transformed(t);
            part.hull(hull::of(&s));
            part.add(cage, &s);
        }
    }
    part.hulls(frame(Vec2::new(0.5 * plate.x, 0.5 * plate.y), hole, front, top));
    part.hulls(frame(Vec2::splat(0.5 * ns), metric::internal_minor(d, p), nut_y0, nut_y1));
    part.hulls(hull::ring(metric::internal_minor(d, p), collar, nut_y1, collar_top, 6));
    part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
    part.translate(Vec3::new(0.0, -front, 0.0));
    part
}

#[derive(Clone, Copy)]
enum Plane {
    Xy,
    Zy,
}

impl Plane {
    fn at(self, q: Vec2) -> Vec3 {
        match self {
            Plane::Xy => Vec3::new(q.x, q.y, 0.0),
            Plane::Zy => Vec3::new(0.0, q.y, q.x),
        }
    }

    fn across(self) -> Vec3 {
        match self {
            Plane::Xy => Vec3::Z,
            Plane::Zy => Vec3::X,
        }
    }
}
