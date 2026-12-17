use std::f32::consts::FRAC_PI_2;

use glam::Vec3;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::head::{Hex, surface};
use super::hex::fillet;
use super::machine::{Style, countersunk_head, machine_head, pan_head};
use super::{Body, Coating, Cross, Drive, Form, MM, Point, angles, row, sample_d, table_row, under_head};
use crate::Part;
use crate::detail::Detail;
use crate::finish::Grain;
use crate::metric::{self, Metric};

type TappingRow = (f32, f32, f32, f32, f32, f32, u32, f32, f32);
const TAPPING: &[(f32, TappingRow)] = &[
    (2.2, (2.24, 1.63, 0.8, 1.6, 4.0, 1.6, 0, 3.8, 1.1)),
    (2.9, (2.9, 2.18, 1.1, 2.1, 5.6, 2.4, 1, 5.5, 1.7)),
    (3.5, (3.53, 2.64, 1.3, 2.5, 7.0, 2.6, 2, 7.3, 2.35)),
    (3.9, (3.9, 2.92, 1.3, 2.7, 7.5, 2.8, 2, 8.4, 2.6)),
    (4.2, (4.22, 3.1, 1.4, 2.8, 8.0, 3.1, 2, 8.4, 2.6)),
    (4.8, (4.8, 3.58, 1.6, 3.2, 9.5, 3.7, 2, 9.3, 2.8)),
    (5.5, (5.46, 4.17, 1.8, 3.6, 11.0, 4.0, 3, 10.3, 3.0)),
    (6.3, (6.25, 4.88, 1.8, 3.6, 12.0, 4.6, 3, 11.3, 3.15)),
    (8.0, (8.0, 6.2, 2.1, 4.2, 16.0, 6.0, 4, 15.8, 4.65)),
];

const TAPPING_LENGTHS: &[f32] = &[4.5, 6.5, 9.5, 13.0, 16.0, 19.0, 22.0, 25.0, 32.0, 38.0, 45.0, 50.0];

fn pick_length(rng: &mut Rng, lengths: &[f32], min: f32, max: f32) -> f32 {
    let fits: Vec<f32> = lengths.iter().copied().filter(|&l| l >= min && l <= max).collect();
    if fits.is_empty() {
        return min;
    }
    fits[((rng.f32().powf(1.5) * fits.len() as f32) as usize).min(fits.len() - 1)]
}

pub fn self_tapping_screw(rng: &mut Rng) -> Part {
    SelfTappingScrew::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TappingHead {
    CrossPan,
    TorxPan,
    CrossCountersunk,
    TorxCountersunk,
    Hex,
}

impl TappingHead {
    fn countersunk(self) -> bool {
        matches!(self, TappingHead::CrossCountersunk | TappingHead::TorxCountersunk)
    }
}

#[derive(Clone, Debug)]
pub struct SelfTappingScrew {
    pub st: f32,
    pub length: f32,
    pub sharp: bool,
    pub head: TappingHead,
    pub cross: Cross,
    pub coating: Coating,
}

impl SelfTappingScrew {
    pub fn sample(rng: &mut Rng) -> Self {
        let st = sample_d(rng, TAPPING);
        let d1 = row(TAPPING, st).0;
        let sharp = rng.chance(0.75);
        let length = pick_length(rng, TAPPING_LENGTHS, 2.0 * d1, 12.0 * d1);
        let coating =
            rng.weighted(&[(Coating::Zinc, 4.0), (Coating::Stainless, 3.0), (Coating::Phosphated, 1.0), (Coating::YellowZinc, 0.6)]);
        let head = match rng.below(5) {
            0..=2 => TappingHead::CrossPan,
            3 => TappingHead::CrossCountersunk,
            _ => TappingHead::TorxPan,
        };
        let cross = if rng.chance(0.65) { Cross::Phillips } else { Cross::Pozidriv };
        Self { st, length, sharp, head, cross, coating }
    }

    fn dims(&self) -> TappingRow {
        table_row(TAPPING, self.st, "ISO 1478")
    }

    pub fn head_height(&self) -> f32 {
        let (_, _, _, _, _, k, _, _, k_csk) = self.dims();
        if self.head.countersunk() { k_csk * MM } else { k * MM }
    }

    pub fn bearing_diameter(&self) -> f32 {
        let (_, _, _, _, dk, _, _, dk_csk, _) = self.dims();
        if self.head.countersunk() { dk_csk * MM } else { dk * MM }
    }

    pub fn diameter(&self) -> f32 {
        self.dims().0 * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let detail = Detail::ambient();
        let &Self { st, length, sharp, head, cross, coating } = self;
        let (d1, d2, pitch, point_length, dk, k, number, dk_csk, k_csk) = self.dims();
        let (standard, head, drive, folds) = match head {
            TappingHead::CrossPan => {
                ("ISO 7049", Style::Pan { dk, k, side: 0.5, q: 2.3 }, Drive::cross(cross, number.max(1), 0.55 * dk), 4)
            }
            TappingHead::CrossCountersunk => {
                ("ISO 7050", Style::Countersunk { dk: dk_csk, k: k_csk }, Drive::cross(cross, number.max(1), 0.58 * dk_csk), 4)
            }
            TappingHead::TorxPan => {
                let torx = row(&[(2.2, 6), (2.9, 10), (3.5, 15), (3.9, 20), (4.2, 20), (4.8, 25), (5.5, 25), (6.3, 30), (8.0, 40)], st);
                ("ISO 14585", Style::Pan { dk, k, side: 0.5, q: 2.3 }, Drive::hexalobular(torx, 0.42 * k * MM), 6)
            }
            other => panic!("self-tapping screws have no {other:?} head"),
        };
        let form = if sharp { "C" } else { "F" };
        let mut part = Part::new(
            "self_tapping_screw",
            format!("{standard} ST{}×{length}-{form} {}, {}", metric::decimal(st, 2), drive.name(), coating.name()),
        );
        let steel = part.material(coating.material(rng, Grain::None));

        let seated = machine_head(rng, d1, head, &drive, detail);
        part.add(steel, &seated.shape);
        let below = match head {
            Style::Countersunk { .. } => length * MM - seated.height,
            _ => length * MM,
        };
        let p = pitch * MM;
        let point = if sharp { Point::Sharp { length: point_length * MM } } else { Point::Lead { length: 2.0 * p } };
        let body = Body { form: Form::Spaced { minor: 0.5 * d2 * MM, angle: 60.0 }, point, ..Body::metric(d1 * MM, p, below, below) }
            .seated(seated.seat)
            .at(detail);
        part.add(steel, &body.shape());
        part.hulls(seated.hulls);
        part.hulls(body.hulls());
        part.symmetry(Symmetry::cyclic(Vec3::Y, folds));
        part
    }
}

#[derive(Clone, Debug)]
pub struct ThreadRollingScrew {
    pub size: &'static Metric,
    pub length: f32,
    pub head: TappingHead,
    pub cross: Cross,
    pub coating: Coating,
}

impl ThreadRollingScrew {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = metric::sample_size(rng, 3.0, 8.0);
        let d = size.d;
        let length = super::sample_length(rng, (2.0 * d).max(6.0), (6.0 * d).min(50.0));
        let coating =
            rng.weighted(&[(Coating::Zinc, 4.0), (Coating::ZincFlake, 1.5), (Coating::Stainless, 0.8), (Coating::Phosphated, 0.6)]);
        let cross = if rng.chance(0.4) { Cross::Phillips } else { Cross::Pozidriv };
        let head = match rng.below(10) {
            0..=2 => TappingHead::CrossPan,
            3..=5 => TappingHead::TorxPan,
            6 | 7 => TappingHead::Hex,
            _ => TappingHead::CrossCountersunk,
        };
        Self { size, length, head, cross, coating }
    }

    pub fn head_height(&self) -> f32 {
        match self.head {
            TappingHead::Hex => self.size.hex_head * MM,
            TappingHead::CrossCountersunk => countersunk_head(self.size.d).1 * MM,
            _ => pan_head(self.size.d).1 * MM,
        }
    }

    pub fn bearing_diameter(&self) -> f32 {
        match self.head {
            TappingHead::Hex => 0.92 * self.size.hex * MM,
            TappingHead::CrossCountersunk => countersunk_head(self.size.d).0 * MM,
            _ => pan_head(self.size.d).0 * MM,
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let detail = Detail::ambient();
        let &Self { size, length, head, cross, coating } = self;
        let d = size.d;
        let (dk, k, number, m, torx) = pan_head(d);
        let (dk_csk, k_csk, number_csk, m_csk) = countersunk_head(d);
        let (head_name, drive) = match head {
            TappingHead::CrossPan => ("pan", Drive::cross(cross, number.max(1), m)),
            TappingHead::TorxPan => ("pan", Drive::hexalobular(torx, 0.42 * k * MM)),
            TappingHead::Hex => ("hex", Drive::None),
            TappingHead::CrossCountersunk => ("countersunk", Drive::cross(cross, number_csk.max(1), m_csk)),
            TappingHead::TorxCountersunk => panic!("thread-rolling screws have no TorxCountersunk head"),
        };
        let drive_name = if drive == Drive::None { String::new() } else { format!(" {}", drive.name()) };
        let mut part = Part::new(
            "thread_rolling_screw",
            format!("DIN 7500 M{}×{length} {head_name} head{drive_name}, {}", metric::decimal(d, 2), coating.name()),
        );
        let steel = part.material(coating.material(rng, Grain::None));

        let (head, hulls, top, seat, folds) = match head {
            TappingHead::Hex => {
                let hex = Hex::sample(size, rng);
                let angles = angles(96);
                let head = surface(&angles, &hex.rings(&angles, &under_head(0.5 * d * MM, fillet(d), FRAC_PI_2)));
                (head, hex.hulls(), 0.0, 0.0, 6)
            }
            TappingHead::CrossCountersunk => {
                let head = machine_head(rng, d, Style::Countersunk { dk: dk_csk, k: k_csk }, &drive, detail);
                (head.shape, head.hulls, head.height, head.seat, 4)
            }
            _ => {
                let head = machine_head(rng, d, Style::Pan { dk, k, side: 0.5, q: 2.3 }, &drive, detail);
                (head.shape, head.hulls, 0.0, head.seat, if matches!(drive, Drive::Hexalobular { .. }) { 6 } else { 4 })
            }
        };
        part.add(steel, &head);
        let below = length * MM - top;
        let p = size.pitch * MM;
        let body = Body { point: Point::Lead { length: 3.0 * p }, ..Body::metric(d * MM, p, below, below) }.seated(seat).at(detail);
        let lobes = 0.03;
        let shank = body.shape().deform(|q| {
            let theta = (-q.z).atan2(q.x);
            let scale = 1.0 + lobes * (3.0 * theta).cos() * (-q.y / (2.0 * p)).clamp(0.0, 1.0);
            Vec3::new(q.x * scale, q.y, q.z * scale)
        });
        part.add(steel, &shank);
        part.hulls(hulls);
        part.hull(crate::hull::cylinder(0.5 * d * MM * (1.0 + lobes), body.tip, 0.0));
        part.symmetry(Symmetry::cyclic(Vec3::Y, folds));
        part
    }
}

pub fn thread_rolling_screw(rng: &mut Rng) -> Part {
    ThreadRollingScrew::sample(rng).build(rng)
}

const PLASTIC: &[(f32, (f32, f32, u32))] = &[
    (2.2, (0.8, 1.4, 6)),
    (2.5, (0.9, 1.55, 8)),
    (3.0, (1.1, 1.85, 10)),
    (3.5, (1.25, 2.15, 15)),
    (4.0, (1.45, 2.5, 20)),
    (5.0, (1.8, 3.1, 25)),
    (6.0, (2.2, 3.7, 30)),
    (8.0, (2.9, 4.95, 40)),
];

pub fn plastic_forming_screw(rng: &mut Rng) -> Part {
    PlasticFormingScrew::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct PlasticFormingScrew {
    pub d: f32,
    pub length: f32,
    pub head: TappingHead,
    pub coating: Coating,
}

impl PlasticFormingScrew {
    pub fn sample(rng: &mut Rng) -> Self {
        let d = sample_d(rng, PLASTIC);
        let length = pick_length(rng, &[6.0, 8.0, 10.0, 12.0, 14.0, 16.0, 18.0, 20.0, 25.0, 30.0, 35.0, 40.0], 2.0 * d, 10.0 * d);
        let coating =
            rng.weighted(&[(Coating::Zinc, 4.0), (Coating::Stainless, 1.0), (Coating::BlackOxide, 1.0), (Coating::ZincFlake, 0.5)]);
        let head = match rng.below(10) {
            0..=5 => TappingHead::TorxPan,
            6 | 7 => TappingHead::CrossPan,
            _ => TappingHead::TorxCountersunk,
        };
        Self { d, length, head, coating }
    }

    pub fn head_height(&self) -> f32 {
        if self.head.countersunk() { 0.5 * self.d * MM } else { 0.7 * self.d * MM }
    }

    pub fn bearing_diameter(&self) -> f32 {
        2.0 * self.d * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        plastic_forming(self, Detail::ambient(), rng)
    }
}

fn plastic_forming(spec: &PlasticFormingScrew, detail: Detail, rng: &mut Rng) -> Part {
    let &PlasticFormingScrew { d, length, head, coating } = spec;
    let (pitch, core, torx) = table_row(PLASTIC, d, "thread-forming screws for plastics");
    let (dk, k) = (2.0 * d * rng.range(&(1.0..1.1)), 0.7 * d * rng.range(&(0.95..1.1)));
    let (head_name, style, drive) = match head {
        TappingHead::TorxPan => ("pan", Style::Pan { dk, k, side: 0.45, q: 2.2 }, Drive::hexalobular(torx, 0.45 * k * MM)),
        TappingHead::CrossPan => {
            ("pan", Style::Pan { dk, k, side: 0.45, q: 2.2 }, Drive::cross(Cross::Pozidriv, ((d - 1.0) / 1.7) as u32, 0.5 * dk))
        }
        TappingHead::TorxCountersunk => {
            ("countersunk", Style::Countersunk { dk: 2.0 * d, k: 0.5 * d }, Drive::hexalobular(torx, 0.4 * d * MM))
        }
        other => panic!("thread-forming screws for plastics have no {other:?} head"),
    };
    let mut part = Part::new(
        "plastic_forming_screw",
        format!(
            "Thread-forming screw for plastics {}×{length} {head_name} head {}, {}",
            metric::decimal(d, 1),
            drive.name(),
            coating.name()
        ),
    );
    let steel = part.material(coating.material(rng, Grain::None));

    let head = machine_head(rng, d, style, &drive, detail);
    part.add(steel, &head.shape);
    let below = length * MM - if matches!(style, Style::Countersunk { .. }) { head.height } else { 0.0 };
    let body = Body {
        form: Form::Spaced { minor: 0.5 * core * MM, angle: 30.0 },
        point: Point::Cone { tip: 0.22 * d * MM, angle: 22f32.to_radians() },
        ..Body::metric(d * MM, pitch * MM, below, below)
    }
    .seated(head.seat)
    .at(detail);
    part.add(steel, &body.shape());
    part.hulls(head.hulls);
    part.hulls(body.hulls());
    part.symmetry(Symmetry::none());
    part
}
