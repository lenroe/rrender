use glam::{Affine3A, Vec3};
use rrender_model::{Rng, Symmetry};

use super::Size;
use super::grip::{Grip, GripStock, Mount};
use super::handle::{Border, Handle, Pattern, domes};
use super::metal::{self, Plating};
use super::shape::{Curve, Ease, Layout, SMOOTH_CREASE, Span, Surface, body_rows, extend_span, hulls_of, ring, skin};
use crate::Part;
use crate::finish::Grain;
use crate::mesh::smoothstep;
use crate::metric::MM;
use crate::{hull, mesh, text};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum KnifeForm {
    Monobloc,
    Stamped,
    Hafted,
    Steak,
    Fish,
    Butter,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BladeForm {
    Round,
    Spear,
    Scimitar,
    Fish,
    Spreader,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Serration {
    pub pitch: f32,
    pub depth: f32,
    pub from: f32,
    pub to: f32,
}

#[derive(Clone, Debug)]
pub struct Knife {
    pub form: KnifeForm,
    pub blade_form: BladeForm,
    pub size: Size,
    pub length: f32,
    pub blade: f32,
    pub width: f32,
    pub spine: f32,
    pub spine_tip: f32,
    pub edge: f32,
    pub grind_from: f32,
    pub serration: Option<Serration>,
    pub handle: Option<Handle>,
    pub grip: Option<Grip>,
    pub bolster: f32,
    pub plating: Plating,
    pub handle_thick: f32,
}

impl KnifeForm {
    fn sample(rng: &mut Rng) -> Self {
        rng.weighted(&[
            (Self::Monobloc, 4.0),
            (Self::Stamped, 2.5),
            (Self::Hafted, 1.8),
            (Self::Steak, 2.5),
            (Self::Fish, 1.0),
            (Self::Butter, 1.2),
        ])
    }

    fn name(self) -> &'static str {
        match self {
            Self::Monobloc => "Monobloc table knife",
            Self::Stamped => "Stamped table knife",
            Self::Hafted => "Hafted table knife",
            Self::Steak => "Steak knife",
            Self::Fish => "Fish knife",
            Self::Butter => "Butter knife",
        }
    }
}

fn knife_size(rng: &mut Rng, form: KnifeForm) -> Size {
    match form {
        KnifeForm::Butter | KnifeForm::Fish => Size::Small,
        KnifeForm::Steak => Size::Table,
        _ => rng.weighted(&[(Size::Table, 4.0), (Size::Small, 1.5)]),
    }
}

fn knife_length(rng: &mut Rng, form: KnifeForm, size: Size) -> f32 {
    let (lo, hi) = match (form, size) {
        (KnifeForm::Steak, _) => (212.0, 250.0),
        (KnifeForm::Butter, _) => (150.0, 190.0),
        (KnifeForm::Fish, _) => (195.0, 225.0),
        (_, Size::Table) => (210.0, 258.0),
        _ => (178.0, 208.0),
    };
    rng.range(&(lo..hi)) * MM
}

fn serrated(rng: &mut Rng, form: KnifeForm) -> Option<Serration> {
    match form {
        KnifeForm::Steak => Some(Serration {
            pitch: rng.range(&(1.8..4.2)) * MM,
            depth: rng.range(&(0.5..1.2)) * MM,
            from: rng.range(&(0.0..0.1)),
            to: rng.range(&(0.72..0.92)),
        }),
        KnifeForm::Stamped | KnifeForm::Monobloc if rng.chance(0.35) => Some(Serration {
            pitch: rng.range(&(0.9..1.6)) * MM,
            depth: rng.range(&(0.2..0.4)) * MM,
            from: rng.range(&(0.25..0.5)),
            to: rng.range(&(0.8..0.92)),
        }),
        _ => None,
    }
}

fn knife_plating(rng: &mut Rng, form: KnifeForm) -> Plating {
    match form {
        KnifeForm::Hafted => rng.weighted(&[(Plating::SilverPlate, 3.0), (Plating::AgedSilver, 3.0), (Plating::SatinStainless, 1.0)]),
        KnifeForm::Fish | KnifeForm::Butter => {
            rng.weighted(&[(Plating::SilverPlate, 3.0), (Plating::AgedSilver, 2.0), (Plating::MirrorStainless, 3.0)])
        }
        KnifeForm::Stamped => rng.weighted(&[
            (Plating::MirrorStainless, 3.0),
            (Plating::SatinStainless, 3.0),
            (Plating::BlackTone, 0.8),
            (Plating::GoldTone, 0.6),
        ]),
        _ => rng.weighted(&[
            (Plating::MirrorStainless, 4.0),
            (Plating::SatinStainless, 3.0),
            (Plating::SilverPlate, 2.0),
            (Plating::GoldTone, 0.5),
        ]),
    }
}

fn blade_form(rng: &mut Rng, form: KnifeForm) -> BladeForm {
    match form {
        KnifeForm::Steak => BladeForm::Spear,
        KnifeForm::Fish => BladeForm::Fish,
        KnifeForm::Butter => BladeForm::Spreader,
        KnifeForm::Hafted => rng.weighted(&[(BladeForm::Round, 3.0), (BladeForm::Scimitar, 2.0), (BladeForm::Spear, 1.0)]),
        _ => rng.weighted(&[(BladeForm::Round, 8.0), (BladeForm::Spear, 1.0)]),
    }
}

fn sample_mount(rng: &mut Rng, form: KnifeForm, handle_length: f32, k: f32, handle_thick: f32) -> (Option<Handle>, Option<Grip>) {
    match form {
        KnifeForm::Hafted => {
            let stock = *rng.choose(&[GripStock::Bone, GripStock::Horn, GripStock::Pearl, GripStock::Ebony]);
            let (w, t) = (rng.range(&(15.0..20.0)) * MM, rng.range(&(9.0..13.0)) * MM);
            (None, Some(Grip::sample(rng, stock, Mount::Collar, handle_length, w, t)))
        }
        KnifeForm::Steak => {
            let stock = *rng.choose(&[GripStock::Pakka, GripStock::Wood, GripStock::Ebony, GripStock::Resin, GripStock::Horn]);
            let (w, t) = (rng.range(&(17.0..23.0)) * MM, rng.range(&(11.0..15.0)) * MM);
            let mount = Mount::Rivets(*rng.choose(&[2, 3]));
            (None, Some(Grip::sample(rng, stock, mount, handle_length, w, t)))
        }
        KnifeForm::Stamped => {
            let pattern = rng.weighted(&[(Pattern::Modern, 4.0), (Pattern::Hammered, 1.0), (Pattern::Reed, 1.0)]);
            let mut h = Handle::sample(rng, pattern, handle_length, k);
            h.thick_end = rng.range(&(1.8..2.6)) * MM;
            h.thick_waist = rng.range(&(2.2..3.2)) * MM;
            h.thick_neck = rng.range(&(2.5..3.6)) * MM;
            h.neck = rng.range(&(9.0..13.0)) * MM;
            h.end = h.end.min(rng.range(&(17.0..23.0)) * MM);
            h.rebuild();
            (Some(h), None)
        }
        _ => {
            let pattern = if form == KnifeForm::Monobloc {
                Pattern::sample(rng)
            } else {
                rng.weighted(&[(Pattern::OldEnglish, 2.0), (Pattern::Thread, 2.0), (Pattern::Beaded, 1.0), (Pattern::Fiddle, 1.0)])
            };
            let mut h = Handle::sample(rng, pattern, handle_length, k);
            h.thick_end = handle_thick * rng.range(&(0.75..0.95));
            h.thick_waist = handle_thick * rng.range(&(0.8..1.0));
            h.thick_neck = handle_thick * rng.range(&(0.8..1.0));
            h.edge = (rng.range(&(0.42..0.5)) * h.thick_waist).max(h.edge);
            h.neck = rng.range(&(10.0..14.0)) * MM;
            h.waist = (h.waist * rng.range(&(1.15..1.45))).min(0.8 * h.end);
            h.end = h.end.min(rng.range(&(19.0..25.0)) * MM);
            h.rebuild();
            (Some(h), None)
        }
    }
}

impl Knife {
    pub fn sample(rng: &mut Rng) -> Self {
        let form = KnifeForm::sample(rng);
        let size = knife_size(rng, form);
        let length = knife_length(rng, form, size);
        let k = length / (230.0 * MM);
        let blade_form = blade_form(rng, form);
        let width_range = match blade_form {
            BladeForm::Round | BladeForm::Spear => 16.0..24.0,
            BladeForm::Scimitar => 18.0..26.0,
            BladeForm::Fish => 24.0..33.0,
            BladeForm::Spreader => 20.0..30.0,
        };
        let blade_share = match form {
            KnifeForm::Butter => rng.range(&(0.4..0.48)),
            KnifeForm::Steak => rng.range(&(0.46..0.54)),
            _ => rng.range(&(0.45..0.54)),
        };
        let handle_length = length * (1.0 - blade_share);
        let handle_thick = rng.range(&(8.0..11.5)) * MM * k.sqrt();
        let (handle, grip) = sample_mount(rng, form, handle_length, k, handle_thick);
        let width = rng.range(&width_range) * MM * k.sqrt();
        let (spine, spine_tip) = match form {
            KnifeForm::Stamped => (rng.range(&(1.8..2.6)) * MM, rng.range(&(1.0..1.5)) * MM),
            KnifeForm::Butter => (rng.range(&(1.3..2.0)) * MM, rng.range(&(0.8..1.2)) * MM),
            _ => (rng.range(&(2.0..3.2)) * MM, rng.range(&(1.0..1.6)) * MM),
        };
        Self {
            form,
            blade_form,
            size,
            length,
            blade: blade_share,
            width,
            spine,
            spine_tip,
            edge: rng.range(&(0.3..0.7)) * MM,
            grind_from: rng.range(&(0.55..0.8)),
            serration: serrated(rng, form),
            handle,
            grip,
            bolster: rng.range(&(2.5..6.0)) * MM,
            plating: knife_plating(rng, form),
            handle_thick,
        }
    }

    fn handle_end(&self) -> f32 {
        self.length * (1.0 - self.blade)
    }

    fn blade_len(&self) -> f32 {
        self.length - self.handle_end()
    }

    fn back_edge(&self, x: f32) -> (f32, f32) {
        let b = self.handle_end();
        let u = ((x - b) / self.blade_len()).clamp(0.0, 1.0);
        let w = self.width;
        let ramp = |from: f32| ((u - from) / (1.0 - from)).clamp(0.0, 1.0);
        let (spine, edge) = match self.blade_form {
            BladeForm::Round => (0.5 * w - 0.05 * w * ramp(0.7).powi(2), -0.5 * w + 0.86 * w * ramp(0.58).powf(2.3)),
            BladeForm::Spear => (0.5 * w - 0.96 * w * ramp(0.52).powf(1.7), -0.5 * w + 0.02 * w * u),
            BladeForm::Scimitar => (
                0.5 * w + 0.14 * w * (3.1 * u).sin().powi(2) - 0.5 * w * ramp(0.7).powi(2),
                -0.5 * w + 0.72 * w * ramp(0.55).powf(1.6) - 0.1 * w * (3.1 * u).sin(),
            ),
            BladeForm::Fish => {
                let notch = 0.2 * w * smoothstep(0.6, 0.72, u) * smoothstep(0.92, 0.8, u);
                (0.5 * w - notch - 0.28 * w * ramp(0.8).powi(2), -0.5 * w + 0.6 * w * ramp(0.62).powf(1.7))
            }
            BladeForm::Spreader => (0.5 * w - 0.2 * w * ramp(0.55).powi(2), -0.5 * w + 0.72 * w * ramp(0.38).powf(1.8)),
        };
        let start = smoothstep(0.0, 0.08, u);
        let root = 0.5 * self.root_width();
        (root + (spine - root) * start, -root + (edge + root) * start)
    }

    fn root_width(&self) -> f32 {
        match (&self.handle, &self.grip) {
            (Some(h), _) => 0.9 * h.neck,
            (_, Some(g)) => 0.75 * g.neck,
            _ => 0.6 * self.width,
        }
    }

    fn tip_factor(&self, x: f32) -> f32 {
        let reach = if self.blade_form == BladeForm::Spear { 0.05 } else { 0.11 };
        let to_tip = (self.length - x) / (reach * self.blade_len());
        (1.0 - (1.0 - to_tip.clamp(0.0, 1.0)).powi(2)).max(0.0).sqrt().max(0.03)
    }

    fn serrated_edge(&self, x: f32) -> f32 {
        let Some(s) = self.serration else { return 0.0 };
        let b = self.handle_end();
        let u = (x - b) / self.blade_len();
        let window = smoothstep(s.from, s.from + 0.04, u) * smoothstep(s.to + 0.04, s.to, u);
        s.depth * window * (1.0 - (std::f32::consts::PI * x / s.pitch).sin().abs()).powf(0.55)
    }

    fn blade_rows(&self) -> Vec<Vec<Vec3>> {
        let layout = Layout::new(9, 3, 0.55);
        let b = self.handle_end() - 6.0 * MM;
        let mut xs = Vec::new();
        extend_span(&mut xs, b, self.handle_end() + 0.04 * self.blade_len(), 8, Ease::Even);
        let tip_zone = self.length - 0.12 * self.blade_len();
        match self.serration {
            Some(s) => {
                let start = self.handle_end() + 0.04 * self.blade_len();
                let count = ((tip_zone - start) / (s.pitch / 8.0)).min(1000.0) as usize;
                extend_span(&mut xs, start, tip_zone, count, Ease::Even);
            }
            None => extend_span(&mut xs, self.handle_end() + 0.04 * self.blade_len(), tip_zone, 60, Ease::Even),
        }
        extend_span(&mut xs, tip_zone, self.length, 30, Ease::End);
        let surface = BladeSurface { knife: self };
        let last = self.length - 1e-5;
        xs.iter()
            .map(|&x| {
                let x = x.min(last);
                let (spine, edge) = self.back_edge(x);
                let tip = self.tip_factor(x);
                let center = 0.5 * (spine + edge);
                let (z0, z1) = (center + (edge - center) * tip + self.serrated_edge(x), center + (spine - center) * tip);
                let span = Span { z0, z1, r0: (0.3 * MM).min(0.3 * (z1 - z0)), r1: (0.5 * self.spine_at(x)).min(0.35 * (z1 - z0)) };
                ring(&surface, x, span, &layout)
            })
            .collect()
    }

    fn spine_at(&self, x: f32) -> f32 {
        let u = ((x - self.handle_end()) / self.blade_len()).clamp(0.0, 1.0);
        self.spine + (self.spine_tip - self.spine) * u
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let mat = metal::plating(rng, self.plating, Grain::V);
        let mut part = Part::new("knife", self.title());
        let m = part.material(mat);
        if let Some(grip) = &self.grip {
            let stock = grip.stock.material(rng);
            grip.build(&mut part, stock, m);
        }
        if let Some(h) = &self.handle {
            self.add_handle(&mut part, m, h);
        }
        let rows = self.blade_rows();
        part.add_creased(m, &skin(&rows, true, true).outward(), SMOOTH_CREASE);
        part.hulls(hulls_of(&rows, 14));
        self.add_mark(&mut part);
        part.hull(hull::cuboid(
            Vec3::new(self.handle_end() - 2.0 * MM, -MM, -3.0 * MM),
            Vec3::new(self.handle_end() + 2.0 * MM, 1.0 * MM, 3.0 * MM),
        ));
        part.symmetry(Symmetry::none());
        part
    }

    fn add_handle(&self, part: &mut Part, m: usize, h: &Handle) {
        let surface =
            HandleSurface { handle: h, camber: Curve::new(&[(0.0, h.lift.abs().min(2.0 * MM)), (0.7 * h.length, 0.0), (h.length, 0.0)]) };
        let layout = Layout::new(if h.has_relief() { 41 } else { 19 }, 9, 0.25);
        let mut xs = Vec::new();
        let relief = h.has_relief();
        extend_span(&mut xs, 0.0, 0.14 * h.length, if relief { 60 } else { 16 }, Ease::Start);
        extend_span(&mut xs, 0.14 * h.length, 0.85 * h.length, if relief { 180 } else { 42 }, Ease::Even);
        extend_span(&mut xs, 0.85 * h.length, h.length, if relief { 40 } else { 12 }, Ease::Even);
        let rows = body_rows(&surface, &xs, &layout);
        part.add_creased(m, &skin(&rows, true, true).outward(), SMOOTH_CREASE);
        part.hulls(hulls_of(&rows, 10));
        if let Border::Beads { radius, .. } = h.border {
            part.add(m, &domes(&h.bead_points(), &surface, radius, 0.7 * radius));
        }
        if self.form != KnifeForm::Stamped {
            self.add_collar(part, m, h);
        }
    }

    fn add_collar(&self, part: &mut Part, m: usize, h: &Handle) {
        let x = h.length;
        let (w, t) = (0.5 * h.neck + 0.2 * MM, 0.5 * h.thick_neck + 0.2 * MM);
        let loop_at = |x: f32, grow: f32| {
            (0..24)
                .map(|k| {
                    let a = std::f32::consts::TAU * k as f32 / 24.0;
                    Vec3::new(x, t * grow * a.sin(), w * grow * a.cos())
                })
                .collect::<Vec<_>>()
        };
        let rows: Vec<Vec<Vec3>> = vec![
            loop_at(x - 0.8 * MM, 0.98),
            loop_at(x, 1.07),
            loop_at(x + 0.6 * self.bolster, 1.04),
            loop_at(x + self.bolster, 0.78),
            loop_at(x + 1.1 * self.bolster, 0.55),
        ];
        part.add(m, &mesh::loft(&rows).outward());
    }

    fn add_mark(&self, part: &mut Part) {
        let ink = part.material(metal::stamp_ink());
        let x = self.handle_end() + 0.1 * self.blade_len();
        let y = 0.5 * self.spine + 0.02 * MM;
        let z = -0.1 * self.width;
        let at = Affine3A::from_translation(Vec3::new(x, y, z));
        part.add(ink, &text::marking(&[self.plating.stamp().to_string()], 1.6 * MM, at));
    }

    fn title(&self) -> String {
        let serr = if self.serration.is_some() { ", serrated" } else { "" };
        let handle = match (&self.handle, &self.grip) {
            (Some(h), _) => h.pattern.name().to_string(),
            (_, Some(g)) => g.stock.name().to_string(),
            _ => String::new(),
        };
        format!("{} {:.0} mm, {handle}{serr}, {}", self.form.name(), self.length / MM, self.plating.name())
    }
}

pub fn knife(rng: &mut Rng) -> Part {
    Knife::sample(rng).build(rng)
}

struct BladeSurface<'a> {
    knife: &'a Knife,
}

impl Surface for BladeSurface<'_> {
    fn half_width(&self, _x: f32) -> f32 {
        0.0
    }

    fn mid(&self, _x: f32, _z: f32) -> f32 {
        0.0
    }

    fn thick(&self, x: f32, z: f32) -> f32 {
        let k = self.knife;
        let (spine, edge) = k.back_edge(x);
        let s = ((spine - z) / (spine - edge).max(1e-5)).clamp(0.0, 1.0);
        let body = k.spine_at(x);
        let g = k.grind_from;
        if s < g {
            body * (1.0 - 0.35 * s / g)
        } else {
            let t = (s - g) / (1.0 - g);
            (0.65 * body + (k.edge - 0.65 * body) * t).max(k.edge * 0.6)
        }
    }

    fn edge(&self, _x: f32) -> f32 {
        0.0
    }
}

struct HandleSurface<'a> {
    handle: &'a Handle,
    camber: Curve,
}

impl Surface for HandleSurface<'_> {
    fn half_width(&self, x: f32) -> f32 {
        self.handle.half_width(x)
    }

    fn mid(&self, x: f32, _z: f32) -> f32 {
        self.camber.at(x)
    }

    fn thick(&self, x: f32, z: f32) -> f32 {
        let h = self.handle;
        let t = if x < 0.55 * h.length {
            h.thick_end + (h.thick_waist - h.thick_end) * (x / (0.55 * h.length))
        } else {
            h.thick_waist + (h.thick_neck - h.thick_waist) * ((x - 0.55 * h.length) / (0.45 * h.length))
        };
        let half = self.half_width(x).max(1e-5);
        t * (1.0 - h.crown * (z / half).powi(2))
    }

    fn edge(&self, x: f32) -> f32 {
        self.handle.edge.min(self.half_width(x))
    }

    fn relief(&self, x: f32, z: f32) -> f32 {
        self.handle.relief(x, z)
    }
}
