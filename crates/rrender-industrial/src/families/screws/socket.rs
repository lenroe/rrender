use std::f32::consts::{FRAC_PI_2, FRAC_PI_4, PI};

use glam::{Vec2, Vec3};
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::head::{Top, cap_profile, countersunk_profile, dome_profile, head_angles, knurl, seat, turned};
use super::hex::fillet;
use super::{
    Body, BodyEnd, Coating, Drive, MM, Point, Row4, angles, at, marking, pitch_suffix, revolved_hull, sample_d, sample_length, skin,
    table_row, under_head,
};
use crate::detail::Detail;
use crate::finish::Grain;
use crate::mesh::{Shape, cylinder, revolve};
use crate::metric::{self, Metric};
use crate::{Part, hull};

const SOCKET_FINISHES: &[(Coating, f32)] =
    &[(Coating::BlackOxide, 5.0), (Coating::Stainless, 2.5), (Coating::AcidProof, 0.8), (Coating::Zinc, 1.2), (Coating::ZincFlake, 0.4)];

fn socket_grade(coating: Coating, rng: &mut Rng) -> &'static str {
    match coating {
        Coating::Zinc | Coating::ZincFlake => coating.grade(rng, &["8.8", "10.9"]),
        _ => coating.grade(rng, &["12.9", "12.9", "12.9", "10.9", "8.8"]),
    }
}

fn cap_torx(d: f32) -> u32 {
    table_row(
        &[
            (2.0, 6),
            (2.5, 8),
            (3.0, 10),
            (4.0, 20),
            (5.0, 25),
            (6.0, 30),
            (8.0, 45),
            (10.0, 50),
            (12.0, 55),
            (14.0, 60),
            (16.0, 70),
            (20.0, 90),
        ],
        d,
        "ISO 14579",
    )
}

#[derive(Clone, Debug)]
pub struct CapScrew {
    pub size: &'static Metric,
    pub pitch: f32,
    pub length: f32,
    pub coating: Coating,
    pub torx: bool,
    pub knurled: bool,
}

impl CapScrew {
    pub fn sample_drive(rng: &mut Rng, torx: bool) -> Self {
        let size = metric::sample_size(rng, 3.0, 20.0);
        let pitch = if rng.chance(0.08) { size.fine_pitch } else { size.pitch };
        let length = sample_length(rng, (2.0 * size.d).max(6.0), (10.0 * size.d).min(200.0));
        let coating = rng.weighted(SOCKET_FINISHES);
        let knurled = !torx && rng.chance(0.65) || torx && rng.chance(0.3);
        Self { size, pitch, length, coating, torx, knurled }
    }

    pub fn black(size: &'static Metric, length: f32) -> Self {
        Self { size, pitch: size.pitch, length, coating: Coating::BlackOxide, torx: false, knurled: false }
    }

    pub fn sample(rng: &mut Rng) -> Self {
        let torx = rng.chance(0.2);
        Self::sample_drive(rng, torx)
    }

    pub fn head_height(&self) -> f32 {
        self.size.socket_height * MM
    }

    pub fn bearing_diameter(&self) -> f32 {
        self.size.socket_head * MM
    }

    pub fn key(&self) -> f32 {
        self.size.key * MM
    }

    pub fn thread_length(&self) -> f32 {
        let b = 2.0 * self.size.d + 12.0;
        if self.length <= b + self.size.d { self.length * MM } else { b * MM }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        self.build_with(Detail::ambient(), rng)
    }

    pub fn build_with(&self, detail: Detail, rng: &mut Rng) -> Part {
        let &Self { size, pitch, length, coating, torx, .. } = self;
        let grade = socket_grade(coating, rng);
        let (kind, standard) = if torx { ("torx_cap_screw", "ISO 14579") } else { ("socket_cap_screw", "ISO 4762") };
        let mut part = Part::new(
            kind,
            format!("{standard} M{}{}×{length}-{grade}, {}", metric::decimal(size.d, 2), pitch_suffix(size, pitch), coating.name()),
        );
        let steel = part.material(coating.material(rng, Grain::U));

        let (head, r, k, drive) = self.socket(detail, rng);
        part.add(steel, &head.shape);
        let (shank, body) = self.shank(head.seat, detail);
        part.add(steel, &shank);

        let marked = detail != Detail::Plain && mark_around(&mut part, steel, rng, size.d, grade, drive.reach(), r - head.chamfer, k);

        part.hull(revolved_hull(&[Vec2::new(r, 0.0), Vec2::new(r, k - head.chamfer), Vec2::new(r - head.chamfer, k)]));
        part.hulls(body.hulls());
        part.symmetry(if marked { Symmetry::none() } else { Symmetry::cyclic(Vec3::Y, 6) });
        part
    }

    pub fn shape(&self, detail: Detail, rng: &mut Rng) -> Shape {
        let (head, ..) = self.socket(detail, rng);
        let mut shape = head.shape;
        shape.append(&self.shank(head.seat, detail).0);
        shape
    }

    pub fn head(&self, detail: Detail, rng: &mut Rng) -> Shape {
        self.socket(detail, rng).0.shape
    }

    fn socket(&self, detail: Detail, rng: &mut Rng) -> (SocketHead, f32, f32, Drive) {
        let size = self.size;
        let d = size.d * MM;
        let r = 0.5 * size.socket_head * MM * rng.range(&(0.985..1.0));
        let k = size.socket_height * MM * rng.range(&(0.97..1.0));
        let drive = if self.torx {
            Drive::hexalobular(cap_torx(size.d), 0.45 * d)
        } else {
            Drive::Hex { s: size.key * MM * 1.01, depth: 0.55 * d }
        };
        (socket_head(rng, size, r, k, self.knurled, &drive, detail), r, k, drive)
    }

    fn shank(&self, seat: f32, detail: Detail) -> (Shape, Body) {
        let d = self.size.d * MM;
        let body = Body::metric(d, self.pitch * MM, self.length * MM, self.thread_length()).seated(seat).at(detail);
        let shape = if detail == Detail::Plain {
            let (r, c) = (0.5 * d, 0.12 * d);
            let profile = [Vec2::new(0.0, body.tip), Vec2::new(r - c, body.tip), Vec2::new(r, body.tip + c), Vec2::new(r, body.top)];
            revolve(&profile, 24)
        } else {
            body.shape()
        };
        (shape, body)
    }
}

pub fn socket_cap_screw(rng: &mut Rng) -> Part {
    CapScrew::sample_drive(rng, false).build(rng)
}

pub fn torx_cap_screw(rng: &mut Rng) -> Part {
    CapScrew::sample_drive(rng, true).build(rng)
}

struct SocketHead {
    shape: Shape,
    chamfer: f32,
    seat: f32,
}

fn socket_head(rng: &mut Rng, size: &Metric, r: f32, k: f32, knurled: bool, drive: &Drive, detail: Detail) -> SocketHead {
    let chamfer = 0.09 * r * rng.range(&(0.8..1.2));
    let edge = 0.04 * r;
    let mut profile = cap_profile(&under_head(0.5 * size.d * MM, fillet(size.d), FRAC_PI_2), r, k, edge, chamfer);
    let seat = seat(&mut profile, drive, &Top::Flat(k));
    let shape = if knurled {
        let pitch = (0.3 + 0.035 * r / MM) * MM;
        let teeth = ((PI * 2.0 * r / pitch / 6.0).round().max(4.0) as u32) * 6;
        let depth = 0.3 * pitch;
        let per_tooth = (96 / (2 * teeth)).max(1) * 2;
        turned(&profile, &angles(teeth * per_tooth), |t, _, p| Vec2::new(p.x.min(knurl(r, teeth, depth, t)), p.y), drive, &Top::Flat(k))
    } else {
        turned(&profile, &head_angles(r, detail), |_, _, p| p, drive, &Top::Flat(k))
    };
    SocketHead { shape, chamfer, seat }
}

#[allow(clippy::too_many_arguments)]
fn mark_around(part: &mut Part, slot: usize, rng: &mut Rng, d: f32, grade: &str, inner: f32, outer: f32, k: f32) -> bool {
    let band = outer - inner;
    if d < 5.0 || band < 1.0 * MM || !rng.chance(0.6) {
        return false;
    }
    let height = (0.55 * band).min(2.5 * MM);
    let radius = inner + 0.5 * band;
    let at = rng.f32() * std::f32::consts::TAU;
    let mut text = marking::emboss(grade, height, 0.05 * height, k, marking::around(radius, at));
    text.append(&marking::emboss(marking::maker(rng), height, 0.05 * height, k, marking::around(radius, at + PI)));
    part.add(slot, &text);
    true
}

const LOW_HEAD: &[(f32, Row4)] = &[
    (3.0, (5.5, 2.0, 2.0, 1.2)),
    (4.0, (7.0, 2.8, 2.5, 1.5)),
    (5.0, (8.5, 3.5, 3.0, 2.3)),
    (6.0, (10.0, 4.0, 4.0, 2.7)),
    (8.0, (13.0, 5.0, 5.0, 3.0)),
    (10.0, (16.0, 6.0, 7.0, 3.8)),
    (12.0, (18.0, 7.0, 8.0, 4.5)),
    (16.0, (24.0, 9.0, 12.0, 5.5)),
    (20.0, (30.0, 11.0, 14.0, 7.5)),
];

#[derive(Clone, Debug)]
pub struct LowHeadCapScrew {
    pub size: &'static Metric,
    pub length: f32,
    pub coating: Coating,
}

impl LowHeadCapScrew {
    pub fn sample(rng: &mut Rng) -> Self {
        let nominal = sample_d(rng, LOW_HEAD);
        let length = sample_length(rng, (1.5 * nominal).max(5.0), (6.0 * nominal).min(100.0));
        let coating = rng.weighted(SOCKET_FINISHES);
        Self { size: Metric::of(nominal), length, coating }
    }

    fn dims(&self) -> Row4 {
        table_row(LOW_HEAD, self.size.d, "DIN 7984")
    }

    pub fn head_height(&self) -> f32 {
        self.dims().1 * MM
    }

    pub fn bearing_diameter(&self) -> f32 {
        self.dims().0 * MM
    }

    pub fn key(&self) -> f32 {
        self.dims().2 * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let detail = Detail::ambient();
        let &Self { size, length, coating } = self;
        let nominal = size.d;
        let (dk, k, s, t) = self.dims();
        let grade = match coating {
            Coating::Stainless | Coating::AcidProof => coating.grade(rng, &[]),
            _ => "8.8",
        };
        let mut part =
            Part::new("low_head_cap_screw", format!("DIN 7984 M{}×{length}-{grade}, {}", metric::decimal(nominal, 2), coating.name()));
        let steel = part.material(coating.material(rng, Grain::U));

        let (r, k) = (0.5 * dk * MM * rng.range(&(0.985..1.0)), k * MM);
        let drive = Drive::Hex { s: s * MM * 1.01, depth: t * MM * rng.range(&(1.0..1.15)) };
        let head = socket_head(rng, size, r, k, false, &drive, detail);
        let chamfer = head.chamfer;
        part.add(steel, &head.shape);
        let b = 2.0 * nominal + 12.0;
        let body = Body::metric(nominal * MM, size.pitch * MM, length * MM, if length <= b + nominal { length * MM } else { b * MM })
            .seated(head.seat)
            .at(detail);
        part.add(steel, &body.shape());
        let marked = mark_around(&mut part, steel, rng, nominal, grade, drive.reach(), r - chamfer, k);
        part.hull(revolved_hull(&[Vec2::new(r, 0.0), Vec2::new(r, k - chamfer), Vec2::new(r - chamfer, k)]));
        part.hulls(body.hulls());
        part.symmetry(if marked { Symmetry::none() } else { Symmetry::cyclic(Vec3::Y, 6) });
        part
    }
}

pub fn low_head_cap_screw(rng: &mut Rng) -> Part {
    LowHeadCapScrew::sample(rng).build(rng)
}

type ButtonRow = (f32, f32, f32, f32, f32, f32);
const BUTTON: &[(f32, ButtonRow)] = &[
    (3.0, (5.7, 1.65, 2.0, 1.04, 6.9, 0.7)),
    (4.0, (7.6, 2.2, 2.5, 1.3, 9.4, 0.8)),
    (5.0, (9.5, 2.75, 3.0, 1.56, 11.8, 1.0)),
    (6.0, (10.5, 3.3, 4.0, 2.08, 13.6, 1.2)),
    (8.0, (14.0, 4.4, 5.0, 2.6, 17.8, 1.5)),
    (10.0, (17.5, 5.5, 6.0, 3.12, 21.9, 2.0)),
    (12.0, (21.0, 6.6, 8.0, 4.16, 26.0, 2.2)),
    (16.0, (28.0, 8.8, 10.0, 5.2, 34.0, 3.0)),
];

pub fn button_head_screw(rng: &mut Rng) -> Part {
    ButtonHeadScrew::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct ButtonHeadScrew {
    pub size: &'static Metric,
    pub length: f32,
    pub coating: Coating,
    pub flanged: bool,
}

impl ButtonHeadScrew {
    pub fn build_with(&self, detail: Detail, rng: &mut Rng) -> Part {
        button_head(self, detail, rng)
    }

    pub fn sample(rng: &mut Rng) -> Self {
        let nominal = sample_d(rng, BUTTON);
        let flanged = rng.chance(0.25);
        let length = sample_length(rng, (1.5 * nominal).max(5.0), (5.0 * nominal).min(60.0));
        let coating =
            rng.weighted(&[(Coating::BlackOxide, 3.0), (Coating::Stainless, 3.0), (Coating::AcidProof, 1.0), (Coating::Zinc, 2.0)]);
        Self { size: Metric::of(nominal), length, coating, flanged }
    }

    fn dims(&self) -> ButtonRow {
        table_row(BUTTON, self.size.d, "ISO 7380")
    }

    pub fn head_height(&self) -> f32 {
        self.dims().1 * MM
    }

    pub fn bearing_diameter(&self) -> f32 {
        let (dk, _, _, _, dc, _) = self.dims();
        if self.flanged { dc * MM } else { dk * MM }
    }

    pub fn key(&self) -> f32 {
        self.dims().2 * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        self.build_with(Detail::ambient(), rng)
    }
}

fn button_head(spec: &ButtonHeadScrew, detail: Detail, rng: &mut Rng) -> Part {
    let &ButtonHeadScrew { size, length, coating, flanged } = spec;
    let nominal = size.d;
    let (dk, k, s, t, dc, c) = spec.dims();
    let grade = coating.grade(rng, &["10.9", "10.9", "12.9", "8.8"]);
    let standard = if flanged { "ISO 7380-2" } else { "ISO 7380-1" };
    let mut part =
        Part::new("button_head_screw", format!("{standard} M{}×{length}-{grade}, {}", metric::decimal(nominal, 2), coating.name()));
    let steel = part.material(coating.material(rng, Grain::None));

    let r = 0.5 * dk * MM * rng.range(&(0.98..1.0));
    let k = k * MM * rng.range(&(0.96..1.02));
    let mut start = under_head(0.5 * nominal * MM, fillet(nominal), FRAC_PI_2);
    let floor = if flanged {
        let (rf, c) = (0.5 * dc * MM, c * MM);
        start.extend([Vec2::new(rf - 0.3 * c, 0.0), Vec2::new(rf, 0.3 * c), Vec2::new(rf, 0.75 * c), Vec2::new(rf - 0.25 * c, c)]);
        c
    } else {
        0.0
    };
    let rim = floor + 0.18 * (k - floor);
    let (mut profile, top) = dome_profile(&start, r, floor, rim, k);
    let drive = Drive::Hex { s: s * MM * 1.01, depth: t * MM * rng.range(&(1.0..1.12)) };
    let seat = seat(&mut profile, &drive, &top);
    part.add(steel, &turned(&profile, &head_angles(r, detail), |_, _, p| p, &drive, &top));
    let body = Body::metric(nominal * MM, size.pitch * MM, length * MM, length * MM).seated(seat).at(detail);
    part.add(steel, &body.shape());

    let reach = if flanged { 0.5 * dc * MM } else { r };
    part.hull(revolved_hull(&[Vec2::new(reach, 0.0), Vec2::new(reach, rim), Vec2::new(0.6 * r, top.at(0.6 * r)), Vec2::new(0.0, k)]));
    part.hulls(body.hulls());
    part.symmetry(Symmetry::cyclic(Vec3::Y, 6));
    part
}

const COUNTERSUNK: &[(f32, Row4)] = &[
    (3.0, (6.72, 1.86, 2.0, 1.1)),
    (4.0, (8.96, 2.48, 2.5, 1.5)),
    (5.0, (11.2, 3.1, 3.0, 1.9)),
    (6.0, (13.44, 3.72, 4.0, 2.2)),
    (8.0, (17.92, 4.96, 5.0, 3.0)),
    (10.0, (22.4, 6.2, 6.0, 3.6)),
    (12.0, (26.88, 7.44, 8.0, 4.3)),
    (16.0, (33.6, 8.8, 10.0, 5.5)),
    (20.0, (40.32, 10.16, 12.0, 5.9)),
];

#[derive(Clone, Debug)]
pub struct CountersunkSocketScrew {
    pub size: &'static Metric,
    pub length: f32,
    pub coating: Coating,
}

impl CountersunkSocketScrew {
    pub fn build_with(&self, detail: Detail, rng: &mut Rng) -> Part {
        countersunk_socket(self, detail, rng)
    }

    pub fn sample(rng: &mut Rng) -> Self {
        let nominal = sample_d(rng, COUNTERSUNK);
        let length = sample_length(rng, (2.0 * nominal).max(8.0), (8.0 * nominal).min(120.0));
        let coating =
            rng.weighted(&[(Coating::BlackOxide, 3.0), (Coating::Stainless, 3.0), (Coating::AcidProof, 0.8), (Coating::Zinc, 2.0)]);
        Self { size: Metric::of(nominal), length, coating }
    }

    fn dims(&self) -> Row4 {
        table_row(COUNTERSUNK, self.size.d, "ISO 10642")
    }

    pub fn head_height(&self) -> f32 {
        self.dims().1 * MM
    }

    pub fn bearing_diameter(&self) -> f32 {
        self.dims().0 * MM
    }

    pub fn key(&self) -> f32 {
        self.dims().2 * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        self.build_with(Detail::ambient(), rng)
    }
}

pub fn countersunk_socket_screw(rng: &mut Rng) -> Part {
    CountersunkSocketScrew::sample(rng).build(rng)
}

fn countersunk_socket(spec: &CountersunkSocketScrew, detail: Detail, rng: &mut Rng) -> Part {
    let &CountersunkSocketScrew { size, length, coating } = spec;
    let nominal = size.d;
    let (dk, k, s, t) = spec.dims();
    let grade = coating.grade(rng, &["10.9", "10.9", "8.8", "12.9"]);
    let mut part =
        Part::new("countersunk_socket_screw", format!("ISO 10642 M{}×{length}-{grade}, {}", metric::decimal(nominal, 2), coating.name()));
    let steel = part.material(coating.material(rng, Grain::None));

    let shank = 0.5 * nominal * MM;
    let k = k * MM;
    let r = (0.5 * dk * MM - shank) * rng.range(&(0.93..0.97)) + shank;
    let mut profile = countersunk_profile(&under_head(shank, fillet(nominal), FRAC_PI_4), shank, r, k);
    let drive = Drive::Hex { s: s * MM * 1.01, depth: t * MM * rng.range(&(1.0..1.1)) };
    let seat = seat(&mut profile, &drive, &Top::Flat(k));
    part.add(steel, &turned(&profile, &head_angles(r, detail), |_, _, p| p, &drive, &Top::Flat(k)));
    let shank_length = length * MM - k;
    let b = 2.0 * nominal + 12.0;
    let body = Body::metric(nominal * MM, size.pitch * MM, shank_length, if length <= b + nominal { shank_length } else { b * MM })
        .seated(seat)
        .at(detail);
    part.add(steel, &body.shape());
    part.hull(revolved_hull(&[Vec2::new(shank, 0.0), Vec2::new(r, r - shank), Vec2::new(r, k)]));
    part.hulls(body.hulls());
    part.symmetry(Symmetry::cyclic(Vec3::Y, 6));
    part
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SetPoint {
    Flat,
    Cone,
    Dog,
    Cup,
}

#[derive(Clone, Debug)]
pub struct SetScrew {
    pub size: &'static Metric,
    pub length: f32,
    pub point: SetPoint,
    pub coating: Coating,
}

impl SetScrew {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = metric::sample_size(rng, 3.0, 20.0);
        let point =
            *rng.choose(&[SetPoint::Cup, SetPoint::Cup, SetPoint::Cup, SetPoint::Flat, SetPoint::Flat, SetPoint::Cone, SetPoint::Dog]);
        let length = sample_length(rng, size.d.max(3.0), (4.0 * size.d).max(6.0));
        let coating =
            rng.weighted(&[(Coating::BlackOxide, 6.0), (Coating::Stainless, 2.0), (Coating::AcidProof, 0.5), (Coating::Zinc, 1.0)]);
        Self { size, length, point, coating }
    }

    pub fn cup(size: &'static Metric, length: f32) -> Self {
        Self { size, length, point: SetPoint::Cup, coating: Coating::BlackOxide }
    }

    pub fn key(&self) -> f32 {
        set_screw_key(self.size.d) * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        set(self, Detail::ambient(), rng)
    }

    pub fn shape(&self, detail: Detail, rng: &mut Rng) -> Shape {
        set_surface(self, detail, rng).0
    }
}

pub fn set_screw(rng: &mut Rng) -> Part {
    SetScrew::sample(rng).build(rng)
}

fn set(spec: &SetScrew, detail: Detail, rng: &mut Rng) -> Part {
    let &SetScrew { size, length, point, coating } = spec;
    let grade = match coating {
        Coating::Stainless => "A2-21H",
        Coating::AcidProof => "A4-21H",
        _ => *rng.choose(&["45H", "45H", "33H"]),
    };
    let standard = match point {
        SetPoint::Flat => "ISO 4026",
        SetPoint::Cone => "ISO 4027",
        SetPoint::Dog => "ISO 4028",
        SetPoint::Cup => "ISO 4029",
    };
    let mut part = Part::new("set_screw", format!("{standard} M{}×{length}-{grade}, {}", metric::decimal(size.d, 2), coating.name()));
    let steel = part.material(coating.material(rng, Grain::None));
    let (shape, body) = set_surface(spec, detail, rng);
    part.add(steel, &shape);
    part.hulls(body.hulls());
    part.symmetry(Symmetry::cyclic(Vec3::Y, 6));
    part
}

fn set_surface(spec: &SetScrew, detail: Detail, rng: &mut Rng) -> (Shape, Body) {
    let &SetScrew { size, length, point, .. } = spec;
    let d = size.d * MM;
    let point = match point {
        SetPoint::Flat => Point::Cone { tip: 0.35 * d * rng.range(&(0.95..1.05)), angle: FRAC_PI_4 },
        SetPoint::Cone => {
            let tip = if size.d >= 6.0 { 0.12 * d } else { 0.05 * d };
            Point::Cone { tip, angle: if length <= size.d { 60f32.to_radians() } else { FRAC_PI_4 } }
        }
        SetPoint::Dog => Point::Dog { radius: 0.35 * d, length: (0.25 * size.d).max(1.0) * MM },
        SetPoint::Cup => Point::Cup { radius: 0.27 * d * rng.range(&(0.95..1.05)), depth: 0.13 * d },
    };
    let body = Body { point, end: BodyEnd::Open, ..Body::metric(d, size.pitch * MM, length * MM, length * MM) }.at(detail);
    let mut shape = body.shape();
    let key = set_screw_key(size.d) * MM;
    let drive = Drive::Hex { s: key * 1.02, depth: (0.5 * d).min(0.6 * length * MM) };
    let angles = angles(body.segments);
    let top = Top::Flat(0.0);
    let mut rings = vec![angles.iter().map(|&t| at(t, Vec2::new(body.top_radius(), 0.0))).collect::<Vec<Vec3>>()];
    rings.extend(drive.rings(&angles, &|r| top.at(r), body.top_radius()));
    shape.append(&skin(&angles, &rings, |_, _| true));
    (shape, body)
}

fn set_screw_key(d: f32) -> f32 {
    table_row(
        &[(3.0, 1.5), (4.0, 2.0), (5.0, 2.5), (6.0, 3.0), (8.0, 4.0), (10.0, 5.0), (12.0, 6.0), (14.0, 6.0), (16.0, 8.0), (20.0, 10.0)],
        d,
        "ISO 4026",
    )
}

type ShoulderRow = (f32, f32, f32, f32, f32);
const SHOULDER: &[(f32, ShoulderRow)] = &[
    (6.0, (5.0, 10.0, 4.5, 3.0, 9.5)),
    (8.0, (6.0, 13.0, 5.5, 4.0, 11.0)),
    (10.0, (8.0, 16.0, 7.0, 5.0, 13.0)),
    (12.0, (10.0, 18.0, 8.0, 6.0, 16.0)),
    (16.0, (12.0, 24.0, 10.0, 8.0, 18.0)),
    (20.0, (16.0, 30.0, 14.0, 10.0, 22.0)),
];

#[derive(Clone, Debug)]
pub struct ShoulderScrew {
    pub shoulder: f32,
    pub shoulder_length: f32,
    pub coating: Coating,
    pub knurled: bool,
}

impl ShoulderScrew {
    pub fn sample(rng: &mut Rng) -> Self {
        let shoulder = sample_d(rng, SHOULDER);
        let shoulder_length = sample_length(rng, shoulder.max(10.0), (8.0 * shoulder).min(120.0));
        let coating = rng.weighted(&[(Coating::BlackOxide, 4.0), (Coating::Stainless, 1.5), (Coating::Plain, 0.6)]);
        let knurled = rng.chance(0.8);
        Self { shoulder, shoulder_length, coating, knurled }
    }

    fn dims(&self) -> ShoulderRow {
        table_row(SHOULDER, self.shoulder, "ISO 7379")
    }

    pub fn thread(&self) -> &'static Metric {
        Metric::of(self.dims().0)
    }

    pub fn thread_length(&self) -> f32 {
        self.dims().4 * MM
    }

    pub fn groove(&self) -> f32 {
        (1.5 * self.thread().pitch).max(1.0) * MM
    }

    pub fn head_height(&self) -> f32 {
        self.dims().2 * MM
    }

    pub fn bearing_diameter(&self) -> f32 {
        self.dims().1 * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        shoulder(self, Detail::ambient(), rng)
    }
}

pub fn shoulder_screw(rng: &mut Rng) -> Part {
    ShoulderScrew::sample(rng).build(rng)
}

fn shoulder(spec: &ShoulderScrew, detail: Detail, rng: &mut Rng) -> Part {
    let &ShoulderScrew { shoulder: ds, shoulder_length, coating, knurled } = spec;
    let (thread_d, dk, k, s, thread_length) = spec.dims();
    let size = spec.thread();
    let grade = coating.grade(rng, &["12.9"]);
    let mut part = Part::new(
        "shoulder_screw",
        format!("ISO 7379 {}×{shoulder_length} M{}-{grade}, {}", metric::decimal(ds, 2), metric::decimal(thread_d, 2), coating.name()),
    );
    let base = coating.material(rng, Grain::U);
    let ground = crate::finish::grained(rrender_model::Material { roughness: base.roughness * 0.55, ..base.clone() }, Grain::U, 0.6);
    let steel = part.material(base);
    let shoulder_slot = part.material(ground);

    let rs = 0.5 * ds * MM;
    let r = 0.5 * dk * MM * rng.range(&(0.985..1.0));
    let k = k * MM;
    let drive = Drive::Hex { s: s * MM * 1.01, depth: 0.5 * k };
    let shoulder_size = Metric { d: ds, ..*size };
    let head = socket_head(rng, &shoulder_size, r, k, knurled, &drive, detail);

    let chamfer = head.chamfer;
    part.add(steel, &head.shape);
    let ls = shoulder_length * MM;
    let c = 0.06 * rs;
    let segments = super::segments(rs);
    part.add(
        shoulder_slot,
        &revolve(&[Vec2::new(0.0, -ls), Vec2::new(rs - c, -ls), Vec2::new(rs, -ls + c), Vec2::new(rs, 0.0), Vec2::new(0.0, 0.0)], segments),
    );
    let (d, p) = (thread_d * MM, size.pitch * MM);
    let groove = spec.groove();
    let neck = 0.97 * metric::external_minor(d, p);
    part.add(steel, &cylinder(neck, -ls - groove - 0.2 * groove, -ls + 0.1 * groove, 0.0, super::segments(neck)));
    let tl = thread_length * MM;
    let body = Body { top: -ls - groove, thread_top: -ls - groove, tip: -ls - groove - tl, ..Body::metric(d, p, tl, tl) }.at(detail);
    part.add(steel, &body.shape());

    part.hull(revolved_hull(&[Vec2::new(r, 0.0), Vec2::new(r, k - chamfer), Vec2::new(r - chamfer, k)]));
    part.hull(hull::cylinder(rs, -ls, 0.0));
    part.hulls(body.hulls());
    part.symmetry(Symmetry::cyclic(Vec3::Y, 6));
    part
}
