use std::f32::consts::{FRAC_PI_2, FRAC_PI_4};

use glam::{Vec2, Vec3};
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::head::{Top, cheese_profile, countersunk_profile, head_angles, pan_profile, seat, turned};
use super::hex::fillet;
use super::{Body, Coating, Cross, Drive, MM, Row4, revolved_hull, row, sample_d, sample_length_of, table_row, under_head};
use crate::Part;
use crate::detail::Detail;
use crate::finish::Grain;
use crate::hull::Hull;
use crate::mesh::Shape;
use crate::metric::{self, Metric, UNIFIED};

type PanRow = (f32, f32, u32, f32, u32);
const PAN: &[(f32, PanRow)] = &[
    (2.0, (4.0, 1.6, 0, 1.9, 6)),
    (2.5, (5.0, 2.1, 1, 2.7, 8)),
    (3.0, (5.6, 2.4, 1, 3.0, 10)),
    (4.0, (8.0, 3.1, 2, 4.4, 20)),
    (5.0, (9.5, 3.7, 2, 4.9, 25)),
    (6.0, (12.0, 4.6, 3, 6.9, 30)),
    (8.0, (16.0, 6.0, 4, 9.0, 40)),
    (10.0, (20.0, 7.5, 4, 10.1, 50)),
];

const PAN_INCH: &[(f32, PanRow)] =
    &[(2.845, (5.6, 2.0, 1, 2.7, 10)), (3.505, (6.9, 2.5, 2, 3.9, 15)), (4.826, (9.4, 3.5, 2, 4.8, 25)), (5.486, (10.7, 3.9, 3, 5.6, 30))];

type CountersunkRow = (f32, f32, u32, f32);
const COUNTERSUNK: &[(f32, CountersunkRow)] = &[
    (2.0, (3.8, 1.2, 0, 1.9)),
    (2.5, (4.7, 1.5, 1, 2.9)),
    (3.0, (5.5, 1.65, 1, 3.2)),
    (4.0, (8.4, 2.7, 2, 4.6)),
    (5.0, (9.3, 2.7, 2, 5.2)),
    (6.0, (11.3, 3.3, 3, 6.8)),
    (8.0, (15.8, 4.65, 4, 8.9)),
    (10.0, (18.3, 5.0, 4, 10.0)),
];

const COUNTERSUNK_INCH: &[(f32, CountersunkRow)] = &[(2.845, (5.7, 1.7, 1, 2.8)), (3.505, (7.0, 2.1, 2, 3.9))];

fn either_row<T: Copy>(metric: &[(f32, T)], inch: &[(f32, T)], d: f32, standard: &str) -> T {
    match inch.iter().find(|r| r.0 == d) {
        Some(r) => r.1,
        None => table_row(metric, d, standard),
    }
}

const CHEESE: &[(f32, Row4)] = &[
    (2.0, (3.8, 1.3, 0.5, 0.6)),
    (2.5, (4.5, 1.6, 0.6, 0.7)),
    (3.0, (5.5, 2.0, 0.8, 0.85)),
    (4.0, (7.0, 2.6, 1.2, 1.1)),
    (5.0, (8.5, 3.3, 1.2, 1.3)),
    (6.0, (10.0, 3.9, 1.6, 1.6)),
    (8.0, (13.0, 5.0, 2.0, 2.0)),
    (10.0, (16.0, 6.0, 2.5, 2.4)),
];
const SLOTTED_PAN: &[(f32, Row4)] = &[
    (2.0, (4.0, 1.3, 0.5, 0.5)),
    (2.5, (5.0, 1.5, 0.6, 0.6)),
    (3.0, (5.6, 1.8, 0.8, 0.7)),
    (4.0, (8.0, 2.4, 1.2, 1.0)),
    (5.0, (9.5, 3.0, 1.2, 1.2)),
    (6.0, (12.0, 3.6, 1.6, 1.4)),
    (8.0, (16.0, 4.8, 2.0, 1.9)),
    (10.0, (20.0, 6.0, 2.5, 2.4)),
];

#[derive(Clone, Copy, Debug)]
pub enum Style {
    Pan { dk: f32, k: f32, side: f32, q: f32 },
    Countersunk { dk: f32, k: f32 },
    Cheese { dk: f32, k: f32 },
}

pub struct MachineHead {
    pub shape: Shape,
    pub hulls: Vec<Hull>,
    pub height: f32,
    pub seat: f32,
}

pub fn machine_head(rng: &mut Rng, d: f32, style: Style, drive: &Drive, detail: Detail) -> MachineHead {
    let shank = 0.5 * d * MM;
    let (mut profile, top, r, hulls) = match style {
        Style::Pan { dk, k, side, q } => {
            let (r, k) = (0.5 * dk * MM * rng.range(&(0.97..1.0)), k * MM * rng.range(&(0.95..1.02)));
            let (profile, top) = pan_profile(&under_head(shank, fillet(d), FRAC_PI_2), r, side * k, k, q);
            let hull =
                revolved_hull(&[Vec2::new(r, 0.0), Vec2::new(0.97 * r, side * k), Vec2::new(0.6 * r, top.at(0.6 * r)), Vec2::new(0.0, k)]);
            (profile, top, r, vec![hull])
        }
        Style::Countersunk { dk, k } => {
            let k = k * MM;
            let r = (0.5 * dk * MM - shank) * rng.range(&(0.92..0.96)) + shank;
            let profile = countersunk_profile(&under_head(shank, fillet(d), FRAC_PI_4), shank, r, k);
            (profile, Top::Flat(k), r, vec![revolved_hull(&[Vec2::new(shank, 0.0), Vec2::new(r, r - shank), Vec2::new(r, k)])])
        }
        Style::Cheese { dk, k } => {
            let (r, k) = (0.5 * dk * MM * rng.range(&(0.97..1.0)), k * MM * rng.range(&(0.96..1.02)));
            let (profile, top) = cheese_profile(&under_head(shank, fillet(d), FRAC_PI_2), r, k);
            (profile, top, r, vec![revolved_hull(&[Vec2::new(r, 0.0), Vec2::new(0.96 * r, 0.85 * k), Vec2::new(0.8 * r, k)])])
        }
    };
    let seat = seat(&mut profile, drive, &top);
    MachineHead { shape: turned(&profile, &head_angles(r, detail), |_, _, p| p, drive, &top), hulls, height: top.at(0.0), seat }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MachineForm {
    CrossPan,
    TorxPan,
    CrossCountersunk,
    SlottedCheese,
    SlottedPan,
}

impl MachineForm {
    fn kind(self) -> (&'static str, &'static str) {
        match self {
            MachineForm::CrossPan => ("cross_pan_screw", "ISO 7045"),
            MachineForm::TorxPan => ("torx_pan_screw", "ISO 14583"),
            MachineForm::CrossCountersunk => ("cross_countersunk_screw", "ISO 7046"),
            MachineForm::SlottedCheese => ("slotted_cheese_screw", "ISO 1207"),
            MachineForm::SlottedPan => ("slotted_pan_screw", "ISO 1580"),
        }
    }

    fn standard(self, size: &Metric) -> &'static str {
        if size.unified_inch() { "ASME B18.6.3" } else { self.kind().1 }
    }

    fn head(self, d: f32) -> (f32, f32) {
        let standard = self.kind().1;
        match self {
            MachineForm::CrossPan | MachineForm::TorxPan => {
                let (dk, k, ..) = either_row(PAN, PAN_INCH, d, standard);
                (dk, k)
            }
            MachineForm::CrossCountersunk => {
                let (dk, k, ..) = either_row(COUNTERSUNK, COUNTERSUNK_INCH, d, standard);
                (dk, k)
            }
            MachineForm::SlottedCheese => {
                let (dk, k, ..) = table_row(CHEESE, d, standard);
                (dk, k)
            }
            MachineForm::SlottedPan => {
                let (dk, k, ..) = table_row(SLOTTED_PAN, d, standard);
                (dk, k)
            }
        }
    }
}

#[derive(Clone, Debug)]
pub struct MachineScrew {
    pub form: MachineForm,
    pub size: &'static Metric,
    pub length: f32,
    pub cross: Cross,
    pub coating: Coating,
}

impl MachineScrew {
    pub fn sample(form: MachineForm, rng: &mut Rng) -> Self {
        let size = match form {
            MachineForm::CrossPan | MachineForm::TorxPan => sample_size(rng, PAN, PAN_INCH),
            MachineForm::CrossCountersunk => sample_size(rng, COUNTERSUNK, COUNTERSUNK_INCH),
            MachineForm::SlottedCheese => Metric::of(sample_d(rng, CHEESE)),
            MachineForm::SlottedPan => Metric::of(sample_d(rng, SLOTTED_PAN)),
        };
        let d = size.d;
        let cross = cross_kind(rng);
        let coating = match form {
            MachineForm::CrossPan => machine_finish(rng, true, false),
            MachineForm::TorxPan => machine_finish(rng, false, false),
            MachineForm::CrossCountersunk => machine_finish(rng, false, true),
            MachineForm::SlottedCheese | MachineForm::SlottedPan => machine_finish(rng, true, true),
        };
        let length = sample_length_of(rng, size, (1.5 * d).max(4.0), (10.0 * d).min(60.0));
        Self { form, size, length, cross, coating }
    }

    pub fn head_height(&self) -> f32 {
        self.form.head(self.size.d).1 * MM
    }

    pub fn bearing_diameter(&self) -> f32 {
        self.form.head(self.size.d).0 * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        self.build_with(Detail::ambient(), rng)
    }

    pub fn build_with(&self, detail: Detail, rng: &mut Rng) -> Part {
        let &Self { form, size, length, cross, coating } = self;
        let d = size.d;
        let (kind, standard) = (form.kind().0, form.standard(size));
        let (dk, k) = form.head(d);
        let slot = |table: &[(f32, Row4)], rng: &mut Rng| {
            let (_, _, n, t) = row(table, d);
            Drive::Slot { width: n * MM * rng.range(&(1.0..1.15)), depth: t * MM * rng.range(&(1.0..1.25)) }
        };
        let (style, drive, folds) = match form {
            MachineForm::CrossPan => {
                let (_, _, number, m, _) = either_row(PAN, PAN_INCH, d, standard);
                (Style::Pan { dk, k, side: 0.5, q: 2.3 }, Drive::cross(cross, number.max(1), m), 4)
            }
            MachineForm::TorxPan => {
                let torx = either_row(PAN, PAN_INCH, d, standard).4;
                (Style::Pan { dk, k, side: 0.5, q: 2.3 }, Drive::hexalobular(torx, 0.42 * k * MM), 6)
            }
            MachineForm::CrossCountersunk => {
                let (_, _, number, m) = either_row(COUNTERSUNK, COUNTERSUNK_INCH, d, standard);
                (Style::Countersunk { dk, k }, Drive::cross(cross, number.max(1), m), 4)
            }
            MachineForm::SlottedCheese => (Style::Cheese { dk, k }, slot(CHEESE, rng), 2),
            MachineForm::SlottedPan => (Style::Pan { dk, k, side: 0.62, q: 3.2 }, slot(SLOTTED_PAN, rng), 2),
        };
        machine_screw(rng, kind, standard, size, length, style, drive, coating, folds, detail)
    }
}

fn sample_size<T>(rng: &mut Rng, metric: &[(f32, T)], inch: &[(f32, T)]) -> &'static Metric {
    if !inch.is_empty() && rng.chance(0.125) {
        let d = inch[rng.below(inch.len())].0;
        UNIFIED.iter().find(|u| u.d == d).expect("the inch rows are unified sizes")
    } else {
        Metric::of(sample_d(rng, metric))
    }
}

#[allow(clippy::too_many_arguments)]
fn machine_screw(
    rng: &mut Rng,
    kind: &'static str,
    standard: &str,
    size: &Metric,
    length: f32,
    style: Style,
    drive: Drive,
    coating: Coating,
    folds: u32,
    detail: Detail,
) -> Part {
    let d = size.d;
    let drive_name = match drive {
        Drive::Slot { .. } => String::new(),
        _ => format!(" {}", drive.name()),
    };
    let designation = if size.unified_inch() {
        format!("{}×{}", size.name(), metric::inches(length))
    } else {
        format!("{}×{}-{}", size.name(), metric::decimal(length, 2), coating.grade(rng, &["4.8", "4.8", "5.8", "8.8"]))
    };
    let mut part = Part::new(kind, format!("{standard} {designation}{drive_name}, {}", coating.name()));
    let slot = part.material(coating.material(rng, Grain::None));

    let head = machine_head(rng, d, style, &drive, detail);
    part.add(slot, &head.shape);
    let below = match style {
        Style::Countersunk { .. } => length * MM - head.height,
        _ => length * MM,
    };
    let thread = if length > 45.0 { 38.0 * MM } else { below };
    let body = Body::metric(d * MM, size.pitch * MM, below, thread).seated(head.seat).at(detail);
    if detail == Detail::Plain {
        part.add(slot, &crate::mesh::cylinder(0.5 * d * MM, -below, head.seat, 0.1 * d * MM, 12));
    } else {
        part.add(slot, &body.shape());
    }
    part.hulls(head.hulls);
    part.hulls(body.hulls());
    part.symmetry(Symmetry::cyclic(Vec3::Y, folds));
    part
}

fn machine_finish(rng: &mut Rng, plastic: bool, brass: bool) -> Coating {
    rng.weighted(&[
        (Coating::Zinc, 4.0),
        (Coating::Stainless, 3.0),
        (Coating::AcidProof, 0.5),
        (Coating::BlackOxide, 0.6),
        (Coating::BlackZincNickel, 0.6),
        (Coating::Brass, if brass { 1.0 } else { 0.0 }),
        (Coating::Polyamide, if plastic { 0.7 } else { 0.0 }),
    ])
}

fn cross_kind(rng: &mut Rng) -> Cross {
    if rng.chance(0.6) { Cross::Phillips } else { Cross::Pozidriv }
}

pub fn cross_pan_screw(rng: &mut Rng) -> Part {
    MachineScrew::sample(MachineForm::CrossPan, rng).build(rng)
}

pub fn torx_pan_screw(rng: &mut Rng) -> Part {
    MachineScrew::sample(MachineForm::TorxPan, rng).build(rng)
}

pub fn cross_countersunk_screw(rng: &mut Rng) -> Part {
    MachineScrew::sample(MachineForm::CrossCountersunk, rng).build(rng)
}

pub fn slotted_cheese_screw(rng: &mut Rng) -> Part {
    MachineScrew::sample(MachineForm::SlottedCheese, rng).build(rng)
}

pub fn slotted_pan_screw(rng: &mut Rng) -> Part {
    MachineScrew::sample(MachineForm::SlottedPan, rng).build(rng)
}

pub fn pan_head(d: f32) -> PanRow {
    either_row(PAN, PAN_INCH, d, "ISO 7045")
}

pub fn countersunk_head(d: f32) -> CountersunkRow {
    either_row(COUNTERSUNK, COUNTERSUNK_INCH, d, "ISO 7046")
}
