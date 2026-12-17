use std::f32::consts::PI;

use glam::{Affine3A, Vec3};
use rrender_model::{Material, Rng, Symmetry};

use super::Size;
use super::handle::{Border, Handle, Pattern, domes};
use super::metal::{self, Plating};
use super::shape::{Curve, Ease, Layout, SMOOTH_CREASE, Surface, body_rows, extend_span, hulls_of, skin};
use crate::Part;
use crate::finish::Grain;
use crate::mesh::smoothstep;
use crate::metric::MM;
use crate::text;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SpoonStyle {
    Flatware,
    Wood,
    Horn,
    Disposable,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BowlShape {
    Egg,
    Oval,
    Round,
    Fig,
    Pointed,
}

impl BowlShape {
    pub fn name(self) -> &'static str {
        match self {
            Self::Egg => "egg bowl",
            Self::Oval => "oval bowl",
            Self::Round => "round bowl",
            Self::Fig => "fig bowl",
            Self::Pointed => "pointed bowl",
        }
    }

    fn widest_at(self) -> f32 {
        match self {
            Self::Egg => 0.36,
            Self::Oval => 0.48,
            Self::Round => 0.5,
            Self::Fig => 0.62,
            Self::Pointed => 0.3,
        }
    }

    fn tip_power(self) -> f32 {
        match self {
            Self::Round => 2.0,
            Self::Pointed => 1.45,
            Self::Fig => 2.6,
            _ => 2.0,
        }
    }
}

#[derive(Clone, Debug)]
pub struct Spoon {
    pub style: SpoonStyle,
    pub size: Size,
    pub handle: Handle,
    pub length: f32,
    pub bowl_shape: BowlShape,
    pub bowl: Vec3,
    pub rim_thick: f32,
    pub floor_thick: f32,
    pub drop: f32,
    pub tip_lift: f32,
    pub rat_tail: f32,
    pub plating: Plating,
}

fn spoon_size(rng: &mut Rng, style: SpoonStyle) -> Size {
    match style {
        SpoonStyle::Wood => rng.weighted(&[(Size::Table, 1.0), (Size::Serving, 5.0)]),
        SpoonStyle::Horn => rng.weighted(&[(Size::Small, 2.0), (Size::Table, 2.0)]),
        SpoonStyle::Disposable => Size::Table,
        SpoonStyle::Flatware => rng.weighted(&[(Size::Table, 4.0), (Size::Small, 4.0), (Size::Serving, 1.5)]),
    }
}

fn spoon_length(rng: &mut Rng, style: SpoonStyle, size: Size) -> f32 {
    let (lo, hi) = match (style, size) {
        (SpoonStyle::Wood, Size::Table) => (200.0, 250.0),
        (SpoonStyle::Wood, _) => (250.0, 350.0),
        (_, Size::Table) => (180.0, 215.0),
        (_, Size::Small) => (120.0, 158.0),
        (_, Size::Serving) => (225.0, 275.0),
    };
    rng.range(&(lo..hi)) * MM
}

fn sample_bowl(rng: &mut Rng, size: Size, length: f32, shape: BowlShape, style: SpoonStyle) -> Vec3 {
    let (len_range, width_range, depth_range) = match size {
        Size::Table => (0.31..0.37, 40.0..50.0, 5.5..9.0),
        Size::Small => (0.32..0.38, 26.0..34.0, 4.0..6.5),
        Size::Serving => (0.29..0.35, 53.0..70.0, 8.0..13.0),
    };
    let mut bowl = Vec3::new(rng.range(&len_range) * length, rng.range(&width_range) * MM, rng.range(&depth_range) * MM);
    match shape {
        BowlShape::Round => {
            bowl.x = bowl.y * rng.range(&(1.0..1.15));
            bowl.z *= rng.range(&(1.1..1.35));
        }
        BowlShape::Fig | BowlShape::Oval => {
            bowl.y *= rng.range(&(0.8..0.95));
        }
        _ => {}
    }
    if style == SpoonStyle::Wood {
        bowl.y *= rng.range(&(0.85..1.05));
        bowl.z *= rng.range(&(0.9..1.3));
    }
    bowl
}

fn sample_plating(rng: &mut Rng, pattern: Pattern) -> Plating {
    match pattern {
        Pattern::Modern | Pattern::Bistro => rng.weighted(&[
            (Plating::MirrorStainless, 5.0),
            (Plating::SatinStainless, 4.0),
            (Plating::GoldTone, 1.0),
            (Plating::BlackTone, 1.0),
            (Plating::CopperTone, 0.6),
            (Plating::Pewter, 0.5),
        ]),
        Pattern::Hammered => rng.weighted(&[
            (Plating::SatinStainless, 3.0),
            (Plating::MirrorStainless, 2.0),
            (Plating::GoldTone, 1.0),
            (Plating::Pewter, 1.0),
        ]),
        Pattern::Reed => rng.weighted(&[(Plating::MirrorStainless, 3.0), (Plating::SilverPlate, 3.0)]),
        _ => rng.weighted(&[
            (Plating::SilverPlate, 4.0),
            (Plating::AgedSilver, 3.0),
            (Plating::MirrorStainless, 2.0),
            (Plating::Pewter, 0.8),
            (Plating::GoldTone, 0.5),
        ]),
    }
}

impl Spoon {
    pub fn sample(rng: &mut Rng) -> Self {
        let style =
            rng.weighted(&[(SpoonStyle::Flatware, 8.0), (SpoonStyle::Wood, 2.5), (SpoonStyle::Horn, 0.8), (SpoonStyle::Disposable, 0.6)]);
        let size = spoon_size(rng, style);
        let length = spoon_length(rng, style, size);
        let k = length / (195.0 * MM);
        let pattern = if style == SpoonStyle::Flatware { Pattern::sample(rng) } else { Pattern::Modern };
        let shape = match (style, pattern) {
            (SpoonStyle::Wood | SpoonStyle::Horn, _) => *rng.choose(&[BowlShape::Oval, BowlShape::Egg, BowlShape::Round]),
            (_, Pattern::Fiddle | Pattern::Thread | Pattern::Shell) => *rng.choose(&[BowlShape::Egg, BowlShape::Egg, BowlShape::Fig]),
            (_, Pattern::OldEnglish) => *rng.choose(&[BowlShape::Fig, BowlShape::Egg]),
            _ => rng.weighted(&[(BowlShape::Egg, 4.0), (BowlShape::Oval, 2.0), (BowlShape::Round, 2.0), (BowlShape::Pointed, 1.0)]),
        };
        let bowl = sample_bowl(rng, size, length, shape, style);
        let handle_length = length - bowl.x - rng.range(&(8.0..18.0)) * MM;
        let mut handle = Handle::sample(rng, pattern, handle_length, k);
        let (rim_thick, floor_thick) = match style {
            SpoonStyle::Wood => {
                handle.thick_end = rng.range(&(5.0..8.0)) * MM;
                handle.thick_waist = rng.range(&(7.0..11.0)) * MM;
                handle.thick_neck = rng.range(&(7.0..10.0)) * MM;
                handle.edge = rng.range(&(2.5..4.0)) * MM;
                handle.crown = 0.4;
                (rng.range(&(2.0..3.5)) * MM, rng.range(&(3.0..5.0)) * MM)
            }
            SpoonStyle::Horn => {
                handle.thick_end = rng.range(&(2.5..4.0)) * MM;
                handle.thick_waist = rng.range(&(3.0..5.0)) * MM;
                handle.thick_neck = rng.range(&(3.5..5.5)) * MM;
                handle.edge = rng.range(&(1.2..2.0)) * MM;
                (rng.range(&(1.0..1.8)) * MM, rng.range(&(1.8..3.0)) * MM)
            }
            SpoonStyle::Disposable => {
                handle.thick_end = rng.range(&(1.0..1.8)) * MM;
                handle.thick_waist = rng.range(&(1.3..2.2)) * MM;
                handle.thick_neck = rng.range(&(1.5..2.5)) * MM;
                handle.edge = rng.range(&(0.4..0.7)) * MM;
                (rng.range(&(0.6..1.1)) * MM, rng.range(&(0.8..1.3)) * MM)
            }
            SpoonStyle::Flatware => {
                let floor = rng.range(&(1.3..2.2)) * MM;
                (floor * rng.range(&(0.6..0.9)), floor)
            }
        };
        let rat_tail = if style == SpoonStyle::Flatware && matches!(pattern, Pattern::OldEnglish | Pattern::Fiddle) && rng.chance(0.4) {
            rng.range(&(0.5..1.1)) * MM
        } else {
            0.0
        };
        let plating = if style == SpoonStyle::Flatware { sample_plating(rng, pattern) } else { Plating::SatinStainless };
        Self {
            style,
            size,
            handle,
            length,
            bowl_shape: shape,
            bowl,
            rim_thick,
            floor_thick,
            drop: rng.range(&(0.8..1.25)) * bowl.z,
            tip_lift: rng.range(&(0.6..2.5)) * MM,
            rat_tail,
            plating,
        }
    }

    fn bowl_start(&self) -> f32 {
        self.length - self.bowl.x
    }

    fn plan(&self) -> Curve {
        let b0 = self.bowl_start();
        let mut keys = self.handle.tail_keys();
        keys.extend([
            (0.5 * (self.handle.length + b0), 0.9 * self.handle.neck),
            (b0, 0.8 * self.handle.neck),
            (self.length, 0.5 * self.handle.neck),
        ]);
        Curve::new(&keys)
    }

    fn surface(&self) -> SpoonSurface<'_> {
        let h = self.handle.length;
        let b0 = self.bowl_start();
        let camber = Curve::new(&[
            (0.0, self.handle.lift),
            (0.34 * h, 0.15 * self.handle.lift),
            (0.92 * h, -0.2 * self.drop),
            (b0 + 0.08 * self.bowl.x, -0.75 * self.drop),
            (b0 + 0.45 * self.bowl.x, -self.drop),
            (self.length, -self.drop + self.tip_lift),
        ]);
        let thickness = Curve::new(&[
            (0.0, self.handle.thick_end),
            (0.55 * h, self.handle.thick_waist),
            (h, self.handle.thick_neck),
            (b0 + 0.1 * self.bowl.x, 0.5 * (self.handle.thick_neck + self.floor_thick)),
            (b0 + 0.4 * self.bowl.x, self.floor_thick),
            (self.length, self.rim_thick),
        ]);
        SpoonSurface { spoon: self, plan: self.plan(), camber, thickness }
    }

    fn xs(&self) -> Vec<f32> {
        let h = self.handle.length;
        let b0 = self.bowl_start();
        let relief = self.handle.has_relief();
        let mut xs = Vec::new();
        extend_span(&mut xs, 0.0, 0.14 * h, if relief { 60 } else { 16 }, Ease::Start);
        extend_span(&mut xs, 0.14 * h, 0.82 * h, if relief { 170 } else { 42 }, Ease::Even);
        extend_span(&mut xs, 0.82 * h, h, if relief { 50 } else { 14 }, Ease::Even);
        extend_span(&mut xs, h, b0, 18, Ease::Even);
        extend_span(&mut xs, b0, self.length - 8.0 * MM, 70, Ease::Even);
        extend_span(&mut xs, self.length - 8.0 * MM, self.length - 1e-5, 18, Ease::End);
        xs
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (mat, material_name) = self.material(rng);
        let mut part = Part::new("spoon", self.title(&material_name));
        let m = part.material(mat);
        let surface = self.surface();
        let layout = Layout::new(if self.handle.has_relief() { 41 } else { 31 }, 6, 0.3);
        let rows = body_rows(&surface, &self.xs(), &layout);
        part.add_creased(m, &skin(&rows, true, true).outward(), SMOOTH_CREASE);
        part.hulls(hulls_of(&rows, 12));
        if let Border::Beads { radius, .. } = self.handle.border {
            part.add(m, &domes(&self.handle.bead_points(), &surface, radius, 0.7 * radius));
        }
        if self.style == SpoonStyle::Flatware {
            let x = 0.32 * self.handle.length;
            let y = surface.mid(x, 0.0) - 0.5 * surface.thick(x, 0.0) - 0.05 * MM;
            let at = Affine3A::from_translation(Vec3::new(x, y, 0.0)) * Affine3A::from_rotation_x(PI);
            let ink = part.material(metal::stamp_ink());
            part.add(ink, &text::marking(&[self.plating.stamp().to_string()], 1.5 * MM, at));
        }
        part.symmetry(Symmetry::none());
        part
    }

    fn material(&self, rng: &mut Rng) -> (Material, String) {
        match self.style {
            SpoonStyle::Wood => {
                let (name, m) = if rng.chance(0.5) { metal::pale_wood(rng, Grain::V) } else { crate::finish::wood(rng, Grain::V) };
                (m, name.to_string())
            }
            SpoonStyle::Horn => (metal::horn(rng), "horn".to_string()),
            SpoonStyle::Disposable => {
                let shade = if rng.chance(0.7) { rng.range(&(0.8..0.92)) } else { rng.range(&(0.02..0.05)) };
                (Material::plastic(Vec3::splat(shade), rng.range(&(0.2..0.5))), "plastic".to_string())
            }
            SpoonStyle::Flatware => {
                let mat = metal::plating(rng, self.plating, Grain::V);
                (mat, self.plating.name().to_string())
            }
        }
    }

    fn title(&self, material: &str) -> String {
        let form = match self.style {
            SpoonStyle::Flatware => self.handle.pattern.name().to_string(),
            SpoonStyle::Wood => "cooking".to_string(),
            SpoonStyle::Horn => "horn".to_string(),
            SpoonStyle::Disposable => "disposable".to_string(),
        };
        format!(
            "{} {:.0} mm, {form}, {}, {material}",
            self.size.spoon_name(self.style == SpoonStyle::Wood),
            self.length / MM,
            self.bowl_shape.name()
        )
    }
}

fn bowl_half(s: &Spoon, u: f32) -> f32 {
    let c = s.bowl_shape.widest_at();
    let half = 0.5 * s.bowl.y;
    if u < 0.0 {
        0.0
    } else if u < c {
        half * (1.0 - ((c - u) / c).powf(2.3)).max(0.0).powf(1.0 / 2.3)
    } else {
        let p = s.bowl_shape.tip_power();
        half * (1.0 - ((u - c) / (1.0 - c)).min(1.0).powf(p)).max(0.0).powf(1.0 / p)
    }
}

pub fn spoon(rng: &mut Rng) -> Part {
    Spoon::sample(rng).build(rng)
}

struct SpoonSurface<'a> {
    spoon: &'a Spoon,
    plan: Curve,
    camber: Curve,
    thickness: Curve,
}

impl Surface for SpoonSurface<'_> {
    fn half_width(&self, x: f32) -> f32 {
        let s = self.spoon;
        if x < s.handle.length {
            s.handle.half_width(x)
        } else {
            let u = (x - s.bowl_start()) / s.bowl.x;
            let neck = 0.5 * self.plan.at(x) * (1.0 - smoothstep(0.0, 0.3, u));
            bowl_half(s, u).powi(3).max(1e-14).max(neck.powi(3)).powf(1.0 / 3.0).min(0.5 * s.bowl.y).max(0.012 * s.bowl.y)
        }
    }

    fn mid(&self, x: f32, z: f32) -> f32 {
        let s = self.spoon;
        let u = ((x - s.bowl_start()) / s.bowl.x).clamp(0.0, 1.0);
        let dish = s.bowl.z * (PI * u.powf(0.72)).sin().max(0.0).powf(0.72);
        let half = self.half_width(x).max(1e-6);
        let t = (z / half).abs().min(1.0);
        self.camber.at(x) + dish * (t.powf(2.5) - 1.0) * smoothstep(0.0, 0.22, u)
    }

    fn thick(&self, x: f32, z: f32) -> f32 {
        let s = self.spoon;
        let base = self.thickness.at(x);
        if x >= s.handle.length {
            let half = self.half_width(x).max(1e-5);
            let t = (z / half).abs().min(1.0);
            let u = ((x - s.bowl_start()) / s.bowl.x).clamp(0.0, 1.0);
            return base + (s.rim_thick - base) * t * t * smoothstep(0.0, 0.3, u);
        }
        let half = self.half_width(x).max(1e-5);
        base * (1.0 - s.handle.crown * (z / half).powi(2))
    }

    fn edge(&self, x: f32) -> f32 {
        let s = self.spoon;
        let half = self.half_width(x);
        if x < s.handle.length { s.handle.edge.min(half) } else { (0.75 * self.thickness.at(x)).max(0.5 * MM).min(half) }
    }

    fn relief(&self, x: f32, z: f32) -> f32 {
        self.spoon.handle.relief(x, z)
    }

    fn back_relief(&self, x: f32, z: f32) -> f32 {
        let s = self.spoon;
        if s.rat_tail <= 0.0 {
            return 0.0;
        }
        let u = (x - s.bowl_start()) / s.bowl.x;
        if !(-0.02..0.4).contains(&u) {
            return 0.0;
        }
        let width = (1.8 * MM + 2.5 * MM * (u.max(0.0))).max(0.5 * MM);
        -s.rat_tail * (-(z / width).powi(2)).exp() * smoothstep(0.42, 0.02, u) * smoothstep(-0.02, 0.05, u)
    }
}
