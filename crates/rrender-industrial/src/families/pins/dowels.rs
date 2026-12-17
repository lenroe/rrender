use std::f32::consts::TAU;

use glam::{Vec2, Vec3};
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::tools::{countersink, cross_drilled, tapped_hole};
use super::{Coating, MM, at_height};
use crate::finish::Grain;
use crate::mesh::smoothstep;
use crate::mesh::{Corner, densify, radial, revolve, rounded, segments_for};
use crate::metric::{self, decimal};
use crate::{Part, hull};

#[derive(Clone, Copy)]
enum End {
    Chamfer { radial: f32, axial: f32 },
    Crown { radius: f32 },
}

impl End {
    fn chamfer(rng: &mut Rng, d: f32) -> End {
        let radial = rng.range(&(0.06..0.1)) * d;
        End::Chamfer { radial, axial: radial * rng.range(&(1.0..1.8)) }
    }

    fn crown(rng: &mut Rng, d: f32) -> End {
        End::Crown { radius: rng.range(&(0.9..1.5)) * d }
    }

    fn profile(self, r: f32, y: f32, up: bool) -> Vec<Vec2> {
        let local = match self {
            End::Chamfer { radial, axial } => {
                let edge = 0.6 * axial;
                rounded(
                    &[Vec2::new(r, axial + 2.5 * edge), Vec2::new(r, axial), Vec2::new(r - radial, 0.0), Vec2::new(0.0, 0.0)],
                    &[Corner::Sharp, Corner::Fillet(edge), Corner::Fillet(0.3 * radial), Corner::Sharp],
                    false,
                )
            }
            End::Crown { radius } => {
                let radius = radius.max(1.05 * r);
                let a0 = (r / radius).asin();
                let cap = radius * (1.0 - a0.cos());
                let edge = 0.08 * r;
                let mut pts = vec![Vec2::new(r, cap + 2.5 * edge), Vec2::new(r, cap)];
                pts.extend((1..=8).map(|k| {
                    let a = a0 * (1.0 - k as f32 / 8.0);
                    Vec2::new(radius * a.sin(), radius * (1.0 - a.cos()))
                }));
                let mut corners = vec![Corner::Sharp; pts.len()];
                corners[1] = Corner::Fillet(edge);
                rounded(&pts, &corners, false)
            }
        };
        if up {
            local.iter().map(|p| Vec2::new(p.x, y - p.y)).collect()
        } else {
            local.iter().rev().map(|p| Vec2::new(p.x, y + p.y)).collect()
        }
    }
}

fn extraction_thread(d: f32) -> Option<&'static metric::Metric> {
    let t = match d as u32 {
        6 => 4.0,
        8 => 5.0,
        10 | 12 => 6.0,
        16 => 8.0,
        20 => 10.0,
        25 => 12.0,
        _ => return None,
    };
    metric::size(t)
}

fn tap_top(profile: &mut Vec<Vec2>, part: &mut Part, slot: usize, thread: &metric::Metric, y: f32, rng: &mut Rng) {
    let (d, p) = (thread.d * MM, thread.pitch * MM);
    let sink = 0.5 * d * rng.range(&(1.05..1.15));
    profile.pop();
    profile.extend(countersink(d, sink, y, true));
    let depth = d * rng.range(&(1.4..2.0));
    part.add(slot, &tapped_hole(d, p, y, depth, sink, true, Some(d * rng.range(&(0.4..0.8)))));
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DowelForm {
    Plain,
    Hardened,
    Extractable,
}

#[derive(Clone, Debug)]
pub struct DowelPin {
    pub d: f32,
    pub length: f32,
    pub form: DowelForm,
    pub vent: bool,
    pub coating: Coating,
}

impl DowelPin {
    pub fn sample(rng: &mut Rng) -> Self {
        let d: f32 =
            rng.weighted(&[(3.0, 1.0), (4.0, 2.0), (5.0, 2.0), (6.0, 3.0), (8.0, 3.0), (10.0, 3.0), (12.0, 2.0), (16.0, 2.0), (20.0, 1.0)]);
        let length = *rng.choose(&metric::lengths((2.0 * d).max(8.0), (8.0 * d).clamp(30.0, 120.0)));
        let u = rng.f32();
        let form = if u > 0.8 && extraction_thread(d).is_some() {
            DowelForm::Extractable
        } else if u < 0.42 {
            DowelForm::Plain
        } else {
            DowelForm::Hardened
        };
        let vent = form == DowelForm::Extractable && rng.chance(0.4);
        let coating = if form != DowelForm::Plain {
            Coating::Ground
        } else if rng.chance(0.3) {
            Coating::Stainless
        } else {
            Coating::Plain
        };
        Self { d, length, form, vent, coating }
    }

    pub fn diameter(&self) -> f32 {
        self.d * MM
    }

    pub fn thread(&self) -> Option<&'static metric::Metric> {
        match self.form {
            DowelForm::Extractable => Some(extraction_thread(self.d).unwrap_or_else(|| panic!("ISO 8735 has no {} mm dowel", self.d))),
            _ => None,
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        dowel(self, rng)
    }
}

pub fn dowel_pin(rng: &mut Rng) -> Part {
    DowelPin::sample(rng).build(rng)
}

fn dowel(spec: &DowelPin, rng: &mut Rng) -> Part {
    let &DowelPin { d, length, form, vent, coating } = spec;
    let thread = spec.thread();
    let (standard, hardened) = match form {
        DowelForm::Extractable => ("ISO 8735", true),
        DowelForm::Plain => ("ISO 2338", false),
        DowelForm::Hardened => ("ISO 8734", true),
    };
    let material_name = coating.name();
    let material = coating.material(rng, Grain::U);
    let tolerance = if hardened { "m6" } else { *rng.choose(&["m6", "h8"]) };
    let extra = match (thread, vent) {
        (Some(t), true) => format!(" ({}), vent flat", t.name()),
        (Some(t), false) => format!(" ({})", t.name()),
        _ => String::new(),
    };
    let mut part =
        Part::new("dowel_pin", format!("{standard} {} {tolerance}×{}{extra}, {material_name}", decimal(d, 2), decimal(length, 2)));
    let steel = part.material(material);

    let (r, l) = (0.5 * d * MM, length * MM);
    let (bottom, top) = if hardened {
        (End::crown(rng, d * MM), End::chamfer(rng, d * MM))
    } else if rng.chance(0.6) {
        let e = End::chamfer(rng, d * MM);
        (e, e)
    } else {
        let e = End::crown(rng, d * MM);
        (e, e)
    };
    let mut profile = bottom.profile(r, 0.0, false);
    profile.extend(top.profile(r, l, true));
    if let Some(t) = thread {
        tap_top(&mut profile, &mut part, steel, t, l, rng);
    }
    if vent {
        let flat = r * rng.range(&(0.88..0.93));
        let shape = radial(profile.len(), 128, false, |theta, i| {
            let p = profile[i];
            let c = theta.cos();
            Vec2::new(if c > 0.05 { p.x.min(flat / c) } else { p.x }, p.y)
        });
        part.add_creased(steel, &shape, 20.0);
        part.symmetry(Symmetry::none());
    } else {
        part.add(steel, &revolve(&profile, segments_for(r)));
        part.symmetry(if hardened {
            Symmetry::revolution(Vec3::Y)
        } else {
            at_height(Symmetry::revolution_flip(Vec3::Y, Vec3::X), 0.5 * l)
        });
    }
    part.hull(hull::cylinder(r, 0.0, l));
    part
}

pub fn taper_pin(rng: &mut Rng) -> Part {
    TaperPin::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct TaperPin {
    pub d: f32,
    pub length: f32,
    pub ground: bool,
    pub threaded: bool,
    pub coating: Coating,
}

impl TaperPin {
    pub fn sample(rng: &mut Rng) -> Self {
        let d: f32 =
            rng.weighted(&[(3.0, 1.0), (4.0, 2.0), (5.0, 2.0), (6.0, 3.0), (8.0, 3.0), (10.0, 3.0), (12.0, 2.0), (16.0, 1.0), (20.0, 1.0)]);
        let length = *rng.choose(&metric::lengths((3.0 * d).max(12.0), (12.0 * d).min(160.0)));
        let ground = rng.chance(0.6);
        let threaded = extraction_thread(d).is_some() && rng.chance(0.25);
        let coating = if rng.chance(0.2) {
            Coating::Stainless
        } else if ground {
            Coating::Ground
        } else {
            Coating::Plain
        };
        Self { d, length, ground, threaded, coating }
    }

    pub fn diameters(&self) -> (f32, f32) {
        (self.d * MM, (self.d + self.length / 50.0) * MM)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        taper(self, rng)
    }
}

fn taper(spec: &TaperPin, rng: &mut Rng) -> Part {
    let &TaperPin { d, length, ground, threaded, coating } = spec;
    let thread = threaded.then(|| extraction_thread(d).unwrap_or_else(|| panic!("ISO 8736 has no {d} mm taper pin")));
    let material_name = coating.name();
    let material = coating.material(rng, Grain::U);
    let standard = if thread.is_some() { "ISO 8736" } else { "ISO 2339" };
    let form = if ground { "A" } else { "B" };
    let extra = thread.map_or(String::new(), |t| format!(" ({})", t.name()));
    let mut part = Part::new("taper_pin", format!("{standard} {form} {}×{}{extra}, {material_name}", decimal(d, 2), decimal(length, 2)));
    let steel = part.material(material);

    let l = length * MM;
    let (r0, r1) = (0.5 * d * MM, 0.5 * (d + length / 50.0) * MM);
    let mut profile = End::crown(rng, d * MM).profile(r0, 0.0, false);
    let top = if thread.is_some() { End::chamfer(rng, 2.0 * r1) } else { End::crown(rng, 2.0 * r1) };
    profile.extend(top.profile(r1, l, true));
    if let Some(t) = thread {
        tap_top(&mut profile, &mut part, steel, t, l, rng);
    }
    part.add(steel, &revolve(&profile, segments_for(r1)));
    part.hull(hull::frustum(r0, 0.0, r1, l));
    part.symmetry(Symmetry::revolution(Vec3::Y));
    part
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Grooves {
    Full,
    HalfReverse,
    ThirdCenter,
    HalfCenter,
    FullTaper,
    HalfTaper,
}

impl Grooves {
    fn depth(self, t: f32) -> f32 {
        match self {
            Grooves::Full => 1.0,
            Grooves::HalfReverse => (2.0 * t).min(1.0) * (1.0 - smoothstep(0.47, 0.53, t)),
            Grooves::ThirdCenter => smoothstep(0.3, 0.36, t) * (1.0 - smoothstep(0.64, 0.7, t)),
            Grooves::HalfCenter => smoothstep(0.22, 0.28, t) * (1.0 - smoothstep(0.72, 0.78, t)),
            Grooves::FullTaper => 1.0 - t,
            Grooves::HalfTaper => (1.0 - 2.0 * t).max(0.0),
        }
    }

    fn symmetric(self) -> bool {
        matches!(self, Grooves::Full | Grooves::ThirdCenter | Grooves::HalfCenter)
    }
}

pub fn grooved_pin(rng: &mut Rng) -> Part {
    GroovedPin::sample(rng).build(rng)
}

impl Grooves {
    fn standard(self) -> &'static str {
        match self {
            Grooves::Full => "ISO 8740",
            Grooves::HalfReverse => "ISO 8741",
            Grooves::ThirdCenter => "ISO 8742",
            Grooves::HalfCenter => "ISO 8743",
            Grooves::FullTaper => "ISO 8744",
            Grooves::HalfTaper => "ISO 8745",
        }
    }
}

#[derive(Clone, Debug)]
pub struct GroovedPin {
    pub d: f32,
    pub length: f32,
    pub grooves: Grooves,
    pub coating: Coating,
}

impl GroovedPin {
    pub fn sample(rng: &mut Rng) -> Self {
        let d: f32 =
            rng.weighted(&[(3.0, 1.0), (4.0, 2.0), (5.0, 2.0), (6.0, 3.0), (8.0, 3.0), (10.0, 3.0), (12.0, 2.0), (16.0, 2.0), (20.0, 1.0)]);
        let length = *rng.choose(&metric::lengths((3.0 * d).max(10.0), (10.0 * d).min(120.0)));
        let grooves = rng.weighted(&[
            (Grooves::Full, 3.0),
            (Grooves::HalfReverse, 1.0),
            (Grooves::ThirdCenter, 1.0),
            (Grooves::HalfCenter, 1.0),
            (Grooves::FullTaper, 1.0),
            (Grooves::HalfTaper, 1.0),
        ]);
        let coating = match rng.below(10) {
            0..=5 => Coating::Plain,
            6..=8 => Coating::Stainless,
            _ => Coating::Zinc,
        };
        Self { d, length, grooves, coating }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        grooved(self, rng)
    }
}

fn grooved(spec: &GroovedPin, rng: &mut Rng) -> Part {
    let &GroovedPin { d, length, grooves, coating } = spec;
    let standard = grooves.standard();
    let material_name = coating.name();
    let material = coating.material(rng, Grain::V);
    let mut part = Part::new("grooved_pin", format!("{standard} {}×{}, {material_name}", decimal(d, 2), decimal(length, 2)));
    let steel = part.material(material);

    let (r, l) = (0.5 * d * MM, length * MM);
    let end = End::chamfer(rng, d * MM);
    let mut profile = end.profile(r, 0.0, false);
    let top = end.profile(r, l, true);
    let (from, to) = (profile[profile.len() - 1], top[0]);
    profile.pop();
    profile.extend(densify(&[from, to], (0.15 * d * MM).min(0.02 * l), false));
    profile.extend(&top[1..]);
    let depth = r * rng.range(&(0.2..0.28));
    let bead = r * rng.range(&(0.07..0.1));
    let half = rng.range(&(0.4..0.5));
    let groove = |a: f32| {
        let s = (a / half).abs();
        if s < 0.5 {
            let (v, e) = (s / 0.5, 0.25f32);
            -depth * (1.0 - ((v * v + e * e).sqrt() - e) / ((1.0 + e * e).sqrt() - e))
        } else if s < 1.0 {
            bead * (std::f32::consts::PI * (s - 0.5) / 0.5).sin()
        } else {
            0.0
        }
    };
    let shape = radial(profile.len(), 192, false, |theta, i| {
        let p = profile[i];
        let a = (theta + TAU / 6.0).rem_euclid(TAU / 3.0) - TAU / 6.0;
        let k = grooves.depth((p.y / l).clamp(0.0, 1.0));
        let grooved = r + k * groove(a);
        Vec2::new(if p.x >= 0.999 * r { grooved } else { p.x.min(grooved) }, p.y)
    });
    part.add_creased(steel, &shape, 25.0);
    part.hull(hull::cylinder(r + bead, 0.0, l));
    part.symmetry(if grooves.symmetric() {
        at_height(Symmetry::dihedral(Vec3::Y, 3, Vec3::X), 0.5 * l)
    } else {
        Symmetry::cyclic(Vec3::Y, 3)
    });
    part
}

pub fn clevis_pin(rng: &mut Rng) -> Part {
    ClevisPin::sample(rng).build(rng)
}

const CLEVIS: [((f32, f32, f32, f32), f32); 11] = [
    ((4.0, 6.0, 1.0, 1.0), 0.5),
    ((5.0, 8.0, 1.6, 1.2), 1.0),
    ((6.0, 10.0, 2.0, 1.6), 2.0),
    ((8.0, 14.0, 3.0, 2.0), 3.0),
    ((10.0, 18.0, 4.0, 3.2), 3.0),
    ((12.0, 20.0, 4.0, 3.2), 3.0),
    ((14.0, 22.0, 4.0, 4.0), 1.0),
    ((16.0, 25.0, 4.5, 4.0), 2.0),
    ((18.0, 28.0, 5.0, 5.0), 1.0),
    ((20.0, 30.0, 5.0, 5.0), 1.0),
    ((24.0, 36.0, 6.0, 6.3), 0.5),
];

#[derive(Clone, Debug)]
pub struct ClevisPin {
    pub d: f32,
    pub length: f32,
    pub drilled: bool,
    pub hole_from_end: f32,
    pub coating: Coating,
}

impl ClevisPin {
    pub fn sample(rng: &mut Rng) -> Self {
        let (d, _, _, dh) = rng.weighted(&CLEVIS);
        let length = *rng.choose(&metric::lengths((2.0 * d).max(10.0), (7.0 * d).min(120.0)));
        let drilled = rng.chance(0.65);
        let coating = Coating::sample_fastener(rng);
        let hole_from_end = 0.3 * d + 0.5 * dh * rng.range(&(1.6..2.2));
        Self { d, length, drilled, hole_from_end, coating }
    }

    fn dims(&self) -> (f32, f32, f32, f32) {
        CLEVIS.iter().map(|r| r.0).find(|r| r.0 == self.d).unwrap_or_else(|| panic!("ISO 2341 has no {} mm clevis pin", self.d))
    }

    pub fn head(&self) -> (f32, f32) {
        let (_, dk, k, _) = self.dims();
        (dk * MM, k * MM)
    }

    pub fn hole_diameter(&self) -> f32 {
        self.dims().3 * MM
    }

    pub fn hole_center(&self) -> Vec3 {
        Vec3::new(0.0, (self.hole_from_end - self.length) * MM, 0.0)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        clevis(self, rng)
    }
}

fn clevis(spec: &ClevisPin, rng: &mut Rng) -> Part {
    let &ClevisPin { d, length, drilled, coating, .. } = spec;
    let (_, dk, k, dh) = spec.dims();
    let finish_name = coating.name();
    let material = coating.material(rng, Grain::U);
    let form = if drilled { "B" } else { "A" };
    let mut part = Part::new("clevis_pin", format!("ISO 2341 {form} {}×{}, {finish_name}", decimal(d, 2), decimal(length, 2)));
    let steel = part.material(material);

    let (r, l) = (0.5 * d * MM, length * MM);
    let (head_r, head_h) = (0.5 * dk * MM * rng.range(&(0.98..1.0)), k * MM * rng.range(&(0.95..1.05)));
    let segments = segments_for(head_r);
    let hole_r = 0.5 * dh * MM;
    let hole_y = spec.hole_center().y;
    let end = match End::chamfer(rng, d * MM) {
        End::Chamfer { radial, axial } if drilled => {
            let axial = axial.min((hole_y + l - 1.2 * hole_r) / 2.5);
            End::Chamfer { radial: radial.min(axial), axial }
        }
        end => end,
    };
    let mut bottom = end.profile(r, -l, false);
    let mut head = vec![Vec2::new(r, 0.0), Vec2::new(head_r, 0.0), Vec2::new(head_r, head_h), Vec2::new(0.0, head_h)];
    let corners = [Corner::Fillet(0.1 * r), Corner::Chamfer(0.04 * head_h), Corner::Chamfer(rng.range(&(0.15..0.3)) * head_h)];
    if drilled {
        let (y0, y1) = ((hole_y - r).max(bottom[bottom.len() - 1].y), hole_y + r);
        bottom.push(Vec2::new(r, y0));
        part.add(steel, &cross_drilled(r, y0, y1, hole_y, hole_r, segments));
        head.insert(0, Vec2::new(r, y1));
        part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
    } else {
        head.insert(0, bottom[bottom.len() - 1]);
        part.symmetry(Symmetry::revolution(Vec3::Y));
    }
    let mut spec = vec![Corner::Sharp];
    spec.extend(corners);
    part.add(steel, &revolve(&bottom, segments));
    part.add(steel, &revolve(&rounded(&head, &spec, false), segments));
    part.hull(hull::cylinder(r, -l, 0.0));
    part.hull(hull::cylinder(head_r, 0.0, head_h));
    part
}
