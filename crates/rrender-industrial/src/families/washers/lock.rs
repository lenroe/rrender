use std::f32::consts::{FRAC_PI_4, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;
use rrender_model::articulation::Joint;

use super::{Coating, MM, sector_hulls};
use crate::families::nuts::sectioned;
use crate::finish::Grain;
use crate::hull::Hull;
use crate::mesh::{Corner, LAY_FLAT, Shape, arc, grid, plate, prism, revolve_closed, rounded, rounded_rect, segments_for, tube};
use crate::metric::{self, Metric};
use crate::{Part, hull};

fn spring_finish(rng: &mut Rng) -> Coating {
    match rng.below(10) {
        0..=3 => Coating::Zinc,
        4 | 5 => Coating::Stainless,
        6 => Coating::Phosphated,
        7 => Coating::Galvanized,
        _ => Coating::SpringSteel,
    }
}

fn spring_material(coating: Coating, rng: &mut Rng) -> Material {
    coating.material(rng, if coating == Coating::SpringSteel { Grain::U } else { Grain::None })
}

const SPRING: [(f32, f32, f32, f32); 12] = [
    (3.0, 3.1, 6.2, 0.8),
    (4.0, 4.1, 7.6, 0.9),
    (5.0, 5.1, 9.2, 1.2),
    (6.0, 6.1, 11.8, 1.6),
    (8.0, 8.2, 14.8, 2.0),
    (10.0, 10.2, 18.1, 2.2),
    (12.0, 12.2, 21.1, 2.5),
    (14.0, 14.2, 24.1, 3.0),
    (16.0, 16.2, 27.4, 3.5),
    (20.0, 20.2, 33.6, 4.0),
    (24.0, 24.5, 40.0, 5.0),
    (30.0, 30.5, 48.2, 6.0),
];

#[derive(Clone, Debug)]
pub struct SpringWasher {
    pub size: &'static Metric,
    pub tanged: bool,
    pub coating: Coating,
}

impl SpringWasher {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = metric::sample_size(rng, 3.0, 30.0);
        let tanged = rng.chance(0.25);
        Self { size, tanged, coating: spring_finish(rng) }
    }

    fn dims(&self) -> (f32, f32, f32) {
        let &(_, d1, d2, s) = SPRING.iter().find(|s| s.0 == self.size.d).unwrap_or_else(|| panic!("DIN 127 has no size M{}", self.size.d));
        (d1, d2, s)
    }

    pub fn thickness(&self) -> f32 {
        self.dims().2 * MM
    }

    pub fn free_height(&self) -> f32 {
        1.95 * self.thickness()
    }

    pub fn diameters(&self) -> (f32, f32) {
        let (d1, d2, _) = self.dims();
        (d1 * MM, d2 * MM)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        spring(self, rng)
    }
}

pub fn spring_washer(rng: &mut Rng) -> Part {
    SpringWasher::sample(rng).build(rng)
}

fn spring(spec: &SpringWasher, rng: &mut Rng) -> Part {
    let &SpringWasher { size, tanged, coating } = spec;
    let (d1, d2, s_mm) = spec.dims();
    let finish = coating.name();
    let form = if tanged { "A" } else { "B" };
    let mut part = Part::new("spring_washer", format!("DIN 127 {form} {}, {finish}", size.d));
    let steel = part.material(spring_material(coating, rng));

    let (inner, outer) = (0.5 * d1 * MM, 0.5 * d2 * MM * rng.range(&(0.98..1.01)));
    let s = s_mm * MM * rng.range(&(0.95..1.05));
    let (b, mid) = (outer - inner, 0.5 * (outer + inner));
    let lift = s * rng.range(&(0.8..1.1));
    let gap = s * rng.range(&(0.4..0.8)) / mid;
    let (a0, a1) = (0.5 * gap, TAU - 0.5 * gap);
    let slant = rng.range(&(0.3..0.7)) * s / mid;
    let tang = if tanged { 0.35 * s } else { 0.0 };
    let section = rounded_rect(Vec2::new(b, s), 0.22 * b.min(s));
    let rows = segments_for(outer) * 2;
    let height = |a: f32| {
        let t = (a - a0) / (a1 - a0);
        let bend = tang * ((1.0 - t * 12.0).max(0.0) - (t * 12.0 - 11.0).max(0.0));
        0.5 * s + lift * t - bend
    };
    let rings: Vec<Vec<Vec3>> = (0..=rows)
        .map(|i| {
            let a = a0 + (a1 - a0) * i as f32 / rows as f32;
            section
                .iter()
                .map(|q| {
                    let angle = a + slant * q.y / s;
                    let r = mid + q.x;
                    Vec3::new(r * angle.cos(), height(a) + q.y, -r * angle.sin())
                })
                .collect()
        })
        .collect();
    let mut shape = grid(&rings, true);
    shape.fan(&rings[0], true);
    shape.fan(&rings[rows as usize], false);
    part.add(steel, &shape);
    let pieces = 8;
    let o = outer / (TAU / (4.0 * pieces as f32)).cos();
    let (h0, h1) = (a0 - 0.5 * slant, a1 + 0.5 * slant);
    let margin = lift * slant / TAU;
    part.hulls((0..pieces).map(|k| {
        let (b0, b1) = (h0 + (h1 - h0) * k as f32 / pieces as f32, h0 + (h1 - h0) * (k + 1) as f32 / pieces as f32);
        let mut h: Hull = Vec::new();
        for a in [b0, 0.5 * (b0 + b1), b1] {
            let centre = height(a.clamp(a0, a1));
            for y in [centre - 0.5 * s - margin, centre + 0.5 * s + margin] {
                h.push(Vec3::new(o * a.cos(), y, -o * a.sin()));
                h.push(Vec3::new(inner * a.cos(), y, -inner * a.sin()));
            }
        }
        h
    }));
    part.symmetry(Symmetry::cyclic(Vec3::X, 2).transformed(Affine3A::from_translation(Vec3::new(0.0, 0.5 * s + 0.5 * lift, 0.0))));
    part
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Teeth {
    External,
    Internal,
    Countersunk,
}

const TOOTHED: [(f32, f32, f32, f32, u32, u32); 8] = [
    (3.0, 3.2, 6.0, 0.4, 6, 9),
    (4.0, 4.3, 8.0, 0.5, 8, 11),
    (5.0, 5.3, 10.0, 0.6, 8, 11),
    (6.0, 6.4, 11.0, 0.7, 9, 12),
    (8.0, 8.4, 15.0, 0.8, 10, 14),
    (10.0, 10.5, 18.0, 0.9, 12, 16),
    (12.0, 13.0, 20.5, 1.0, 12, 16),
    (16.0, 17.0, 26.0, 1.2, 14, 18),
];

#[derive(Clone, Debug)]
pub struct ToothLockWasher {
    pub size: &'static Metric,
    pub serrated: bool,
    pub teeth: Teeth,
    pub coating: Coating,
}

impl ToothLockWasher {
    pub fn sample(rng: &mut Rng) -> Self {
        let dn = TOOTHED[[0, 1, 2, 2, 3, 3, 3, 4, 4, 4, 5, 5, 6, 7][rng.below(14)]].0;
        let serrated = rng.chance(0.5);
        let teeth = match rng.below(10) {
            0..=5 => Teeth::External,
            6..=8 => Teeth::Internal,
            _ => Teeth::Countersunk,
        };
        let coating = if rng.chance(0.1) { Coating::Bronze } else { spring_finish(rng) };
        Self { size: Metric::of(dn), serrated, teeth, coating }
    }

    fn dims(&self) -> (f32, f32, f32, f32, u32, u32) {
        *TOOTHED.iter().find(|r| r.0 == self.size.d).unwrap_or_else(|| panic!("DIN 6797 has no size M{}", self.size.d))
    }

    pub fn thickness(&self) -> f32 {
        self.dims().3 * MM
    }

    pub fn diameters(&self) -> (f32, f32) {
        let (_, d1, d2, ..) = self.dims();
        (d1 * MM, d2 * MM)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        toothed(self, rng)
    }
}

pub fn tooth_lock_washer(rng: &mut Rng) -> Part {
    ToothLockWasher::sample(rng).build(rng)
}

fn toothed(spec: &ToothLockWasher, rng: &mut Rng) -> Part {
    let &ToothLockWasher { serrated, teeth: form, coating, .. } = spec;
    let (dn, d1, d2, s_mm, n97, n98) = spec.dims();
    let finish = coating.name();
    let material = spring_material(coating, rng);
    let standard = if serrated { "DIN 6798" } else { "DIN 6797" };
    let letter = match form {
        Teeth::External => "A",
        Teeth::Internal => "J",
        Teeth::Countersunk => "V",
    };
    let mut part = Part::new("tooth_lock_washer", format!("{standard} {letter} {dn}, {finish}"));
    let steel = part.material(material);

    let s = s_mm * MM * rng.range(&(0.95..1.05));
    let inner = 0.5 * d1 * MM;
    let outer = 0.5 * d2 * MM * if form == Teeth::Countersunk { 1.12 } else { 1.0 } * rng.range(&(0.98..1.01));
    let n = if serrated { n98 } else { n97 } + if rng.chance(0.3) { 1 } else { 0 };
    let fill = if serrated { rng.range(&(0.68..0.8)) } else { rng.range(&(0.5..0.62)) };
    let twist = if serrated { rng.range(&(14f32..22.0)) } else { rng.range(&(8f32..14.0)) }.to_radians();
    let ring_width = (outer - inner) * rng.range(&(0.28..0.36));
    let segments = segments_for(outer) * 2;
    let chamfer = 0.08 * s;
    let overlap = 0.25 * ring_width;
    let (ring, teeth_from, teeth_to) = match form {
        Teeth::External | Teeth::Countersunk => ((inner, inner + ring_width), inner + ring_width - overlap, outer),
        Teeth::Internal => ((outer - ring_width, outer), inner, outer - ring_width + overlap),
    };
    let cone = form == Teeth::Countersunk;
    let mut shapes = Vec::new();
    if cone {
        let n_ = Vec2::new(1.0, 1.0).normalize() * 0.5 * s;
        let fall = |r: f32| Vec2::new(r, -(r - ring.0));
        let (a, b) = (fall(ring.0), fall(ring.1));
        shapes.push(revolve_closed(&[a - n_, b - n_, b + n_, a + n_], segments));
    } else {
        shapes.push(tube(ring.0, ring.1, -0.5 * s, 0.5 * s, chamfer, segments));
    }
    let span = fill * TAU / n as f32;
    let tooth_outline = |r0: f32, r1: f32| {
        let half = 0.5 * span;
        let mut pts = vec![Vec2::from_angle(-half) * r0];
        pts.extend(arc(Vec2::ZERO, r1, -half, half, 6));
        pts.push(Vec2::from_angle(half) * r0);
        pts
    };
    let tooth = if cone {
        let pivot = teeth_from;
        let length = (teeth_to - pivot) / FRAC_PI_4.cos();
        let half = (0.5 * span).tan();
        let (w0, w1) = (pivot * half, teeth_to * half);
        let outline = rounded(
            &[Vec2::new(pivot, -w0), Vec2::new(pivot + length, -w1), Vec2::new(pivot + length, w1), Vec2::new(pivot, w0)],
            &[Corner::Sharp, Corner::Fillet(0.3 * w1), Corner::Fillet(0.3 * w1), Corner::Sharp],
            true,
        );
        let plate = plate(&outline, &[], -0.5 * s, 0.5 * s, chamfer);
        plate.transformed(
            Affine3A::from_translation(Vec3::new(pivot, -(pivot - ring.0), 0.0))
                * Affine3A::from_rotation_z(-FRAC_PI_4)
                * Affine3A::from_translation(Vec3::new(-pivot, 0.0, 0.0))
                * Affine3A::from_rotation_x(twist),
        )
    } else {
        prism(&tooth_outline(teeth_from, teeth_to), &[], -0.5 * s, 0.5 * s, chamfer)
            .transformed(Affine3A::from_rotation_x(twist) * LAY_FLAT)
    };
    for k in 0..n {
        shapes.push(tooth.clone().transformed(Affine3A::from_rotation_y(TAU * k as f32 / n as f32)));
    }
    let mut points = Vec::new();
    for shape in &shapes {
        part.add(steel, shape);
        points.extend_from_slice(&shape.positions);
    }
    part.hulls(sector_hulls(&points, 8));
    part.symmetry(if cone { Symmetry::cyclic(Vec3::Y, n) } else { Symmetry::dihedral(Vec3::Y, n, Vec3::X) });
    part
}

const WEDGE: [(f32, &str, f32, f32, f32); 11] = [
    (3.0, "NL3", 3.4, 7.0, 1.8),
    (4.0, "NL4", 4.4, 7.6, 1.8),
    (5.0, "NL5", 5.4, 9.0, 1.8),
    (6.0, "NL6", 6.5, 10.8, 1.8),
    (8.0, "NL8", 8.7, 13.5, 2.5),
    (10.0, "NL10", 10.7, 16.6, 2.5),
    (12.0, "NL12", 13.0, 19.5, 2.5),
    (14.0, "NL14", 15.2, 23.0, 3.4),
    (16.0, "NL16", 17.0, 25.4, 3.4),
    (20.0, "NL20", 21.4, 30.7, 3.4),
    (24.0, "NL24", 25.3, 39.0, 5.0),
];

#[derive(Clone, Debug)]
pub struct WedgeLockWasher {
    pub size: &'static Metric,
    pub wide: bool,
    pub coating: Coating,
}

impl WedgeLockWasher {
    pub fn sample(rng: &mut Rng) -> Self {
        let dn = WEDGE[[0, 1, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 8, 9, 10][rng.below(15)]].0;
        let wide = rng.chance(0.2);
        let coating = if rng.chance(0.7) { Coating::ZincFlake } else { Coating::Stainless };
        Self { size: Metric::of(dn), wide, coating }
    }

    fn dims(&self) -> (f32, &'static str, f32, f32, f32) {
        *WEDGE.iter().find(|r| r.0 == self.size.d).unwrap_or_else(|| panic!("no wedge-locking washer for M{}", self.size.d))
    }

    pub fn thickness(&self) -> f32 {
        self.dims().4 * MM
    }

    pub fn diameters(&self) -> (f32, f32) {
        let (_, _, d1, d2, _) = self.dims();
        (d1 * MM, d2 * MM * if self.wide { 1.3 } else { 1.0 })
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        wedge_lock(self, rng)
    }
}

pub fn wedge_lock_washer(rng: &mut Rng) -> Part {
    WedgeLockWasher::sample(rng).build(rng)
}

fn wedge_lock(spec: &WedgeLockWasher, rng: &mut Rng) -> Part {
    let &WedgeLockWasher { wide, coating, .. } = spec;
    let (d, name, d1, d2, t_mm) = spec.dims();
    let finish = coating.name();
    let material = coating.material(rng, Grain::None);
    let mut part =
        Part::new("wedge_lock_washer", format!("Wedge-locking washer pair {name}{} (M{d}), {finish}", if wide { "sp" } else { "" }));
    let steel = part.material(material.clone());

    let (inner, outer) = (0.5 * d1 * MM, 0.5 * d2 * MM * if wide { 1.3 } else { 1.0 });
    let t = t_mm * MM;
    let cams = ((2.0 * outer / MM * 0.7).round() as u32).clamp(6, 24);
    let per_cam = ((TAU * outer / (0.9 * MM)) / cams as f32).round().max(2.0) as u32;
    let segments = 2 * per_cam * cams;
    let period = 2 * per_cam;
    let rise = 0.14 * t;
    let depth = 0.1 * t;
    let base = 0.5 * t - 0.5 * rise;
    let e = 0.12 * t;
    let column = |theta: f32| (theta / TAU * segments as f32).round() as u32 % segments;
    let cam = |theta: f32| base + rise * (column(theta) % period) as f32 / (period - 1) as f32;
    let ridge = |theta: f32| if column(theta) % 2 == 0 { 0.0 } else { depth };
    let half = |bottom: &dyn Fn(f32) -> f32, top: &dyn Fn(f32) -> f32| {
        sectioned(segments, true, |theta| {
            let (y0, y1) = (bottom(theta), top(theta));
            vec![
                Vec2::new(inner + e, y0),
                Vec2::new(outer - e, y0),
                Vec2::new(outer, y0 + e),
                Vec2::new(outer, y1 - e),
                Vec2::new(outer - e, y1),
                Vec2::new(inner + e, y1),
                Vec2::new(inner, y1 - e),
                Vec2::new(inner, y0 + e),
            ]
        })
    };
    let lower: Shape = half(&ridge, &cam);
    let upper: Shape = half(&cam, &|theta| t - ridge(theta));
    let ramp = TAU * (period - 1) as f32 / segments as f32;
    let pitch = rise * TAU / ramp;
    let cams_joint = Joint::screw("cams", 0, 0, Vec3::Y, Vec3::ZERO, pitch, 0.0..ramp).spread(0.25);
    let top_link = part.joint("upper", cams_joint);
    let upper_steel = part.material_on(top_link, material);
    part.add(steel, &lower);
    part.add(upper_steel, &upper);
    part.hulls(hull::ring(inner, outer, 0.0, base + rise, 8));
    for h in hull::ring(inner, outer, base, t, 8) {
        part.hull_on(top_link, h);
    }
    part.symmetry(Symmetry::dihedral(Vec3::Y, cams, Vec3::X).transformed(Affine3A::from_translation(Vec3::new(0.0, 0.5 * t, 0.0))));
    part
}
