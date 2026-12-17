use std::collections::HashMap;
use std::f32::consts::TAU;
use std::ops::{BitAnd, BitOr, Sub};
use std::sync::Arc;

use glam::{Affine3A, Quat, UVec3, Vec2, Vec3};
use rrender_model::Aabb;

use crate::hull::Hull;
use crate::mesh::Shape;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Axis {
    X,
    Y,
    Z,
}

impl Axis {
    pub fn index(self) -> usize {
        self as usize
    }

    pub fn unit(self) -> Vec3 {
        Vec3::AXES[self.index()]
    }

    pub fn across(self, p: Vec3) -> Vec2 {
        match self {
            Axis::X => Vec2::new(p.y, p.z),
            Axis::Y => Vec2::new(p.x, p.z),
            Axis::Z => Vec2::new(p.x, p.y),
        }
    }

    pub fn point(self, uv: Vec2, h: f32) -> Vec3 {
        match self {
            Axis::X => Vec3::new(h, uv.x, uv.y),
            Axis::Y => Vec3::new(uv.x, h, uv.y),
            Axis::Z => Vec3::new(uv.x, uv.y, h),
        }
    }
}

#[derive(Clone, Debug)]
pub struct Sdf2(Arc<Op2>);

#[derive(Debug)]
enum Op2 {
    Circle { center: Vec2, radius: f32 },
    Rect { center: Vec2, half: Vec2, radius: f32 },
    Segment { a: Vec2, b: Vec2, radius: f32 },
    Polygon(Vec<Vec2>),
    Union(Vec<Sdf2>),
    Subtract(Sdf2, Sdf2),
    Offset(Sdf2, f32),
}

impl Sdf2 {
    pub fn circle(center: Vec2, radius: f32) -> Self {
        Self(Arc::new(Op2::Circle { center, radius }))
    }

    pub fn rect(center: Vec2, size: Vec2, radius: f32) -> Self {
        let half = 0.5 * size;
        Self(Arc::new(Op2::Rect { center, half, radius: radius.clamp(0.0, half.min_element()) }))
    }

    pub fn slot(a: Vec2, b: Vec2, radius: f32) -> Self {
        Self(Arc::new(Op2::Segment { a, b, radius }))
    }

    pub fn polygon(points: &[Vec2]) -> Self {
        Self(Arc::new(Op2::Polygon(points.to_vec())))
    }

    pub fn union(self, other: Sdf2) -> Self {
        let mut list = match &*self.0 {
            Op2::Union(list) => list.clone(),
            _ => vec![self],
        };
        list.push(other);
        Self(Arc::new(Op2::Union(list)))
    }

    pub fn subtract(self, other: Sdf2) -> Self {
        Self(Arc::new(Op2::Subtract(self, other)))
    }

    pub fn offset(self, distance: f32) -> Self {
        Self(Arc::new(Op2::Offset(self, distance)))
    }

    pub fn eval(&self, p: Vec2) -> f32 {
        match &*self.0 {
            Op2::Circle { center, radius } => p.distance(*center) - radius,
            Op2::Rect { center, half, radius } => {
                let q = (p - *center).abs() - *half + Vec2::splat(*radius);
                q.max(Vec2::ZERO).length() + q.max_element().min(0.0) - radius
            }
            Op2::Segment { a, b, radius } => {
                let (pa, ba) = (p - *a, *b - *a);
                let t = (pa.dot(ba) / ba.length_squared().max(1e-20)).clamp(0.0, 1.0);
                (pa - ba * t).length() - radius
            }
            Op2::Polygon(v) => polygon_distance(v, p),
            Op2::Union(list) => list.iter().map(|s| s.eval(p)).fold(f32::INFINITY, f32::min),
            Op2::Subtract(a, b) => a.eval(p).max(-b.eval(p)),
            Op2::Offset(s, d) => s.eval(p) - d,
        }
    }

    pub fn bounds(&self) -> (Vec2, Vec2) {
        match &*self.0 {
            Op2::Circle { center, radius } => (*center - *radius, *center + *radius),
            Op2::Rect { center, half, .. } => (*center - *half, *center + *half),
            Op2::Segment { a, b, radius } => (a.min(*b) - *radius, a.max(*b) + *radius),
            Op2::Polygon(v) => v.iter().fold((Vec2::INFINITY, Vec2::NEG_INFINITY), |(lo, hi), &p| (lo.min(p), hi.max(p))),
            Op2::Union(list) => {
                list.iter().map(Sdf2::bounds).fold((Vec2::INFINITY, Vec2::NEG_INFINITY), |(lo, hi), (a, b)| (lo.min(a), hi.max(b)))
            }
            Op2::Subtract(a, _) => a.bounds(),
            Op2::Offset(s, d) => {
                let (lo, hi) = s.bounds();
                (lo - *d, hi + *d)
            }
        }
    }

    fn hull_points(&self) -> Vec<Vec2> {
        match &*self.0 {
            Op2::Polygon(v) => v.clone(),
            Op2::Circle { center, radius } => regular(*center, *radius, 12),
            Op2::Segment { a, b, radius } => [regular(*a, *radius, 12), regular(*b, *radius, 12)].concat(),
            Op2::Union(list) => list.iter().flat_map(Sdf2::hull_points).collect(),
            Op2::Subtract(a, _) => a.hull_points(),
            _ => {
                let (lo, hi) = self.bounds();
                vec![lo, Vec2::new(hi.x, lo.y), hi, Vec2::new(lo.x, hi.y)]
            }
        }
    }
}

fn regular(center: Vec2, radius: f32, n: u32) -> Vec<Vec2> {
    let r = radius / (std::f32::consts::PI / n as f32).cos();
    (0..n).map(|k| center + Vec2::from_angle(TAU * k as f32 / n as f32) * r).collect()
}

fn polygon_distance(v: &[Vec2], p: Vec2) -> f32 {
    let n = v.len();
    let mut d = f32::INFINITY;
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let (a, b) = (v[j], v[i]);
        let (e, w) = (b - a, p - a);
        let t = (w.dot(e) / e.length_squared().max(1e-30)).clamp(0.0, 1.0);
        d = d.min((w - e * t).length_squared());
        if (a.y > p.y) != (b.y > p.y) && p.x < a.x + (p.y - a.y) * e.x / e.y {
            inside = !inside;
        }
        j = i;
    }
    if inside { -d.sqrt() } else { d.sqrt() }
}

#[derive(Clone, Debug)]
pub struct Sdf(Arc<Node>);

#[derive(Debug)]
struct Node {
    op: Op,
    bounds: Aabb,
}

#[derive(Debug)]
enum Op {
    Sphere { center: Vec3, radius: f32 },
    Box { center: Vec3, half: Vec3, radius: f32 },
    Cylinder { a: Vec3, b: Vec3, radius: f32 },
    Cone { a: Vec3, b: Vec3, ra: f32, rb: f32 },
    Capsule { a: Vec3, b: Vec3, radius: f32 },
    Torus { center: Vec3, axis: Vec3, major: f32, minor: f32 },
    HalfSpace { normal: Vec3, offset: f32 },
    Extrude { outline: Sdf2, axis: Axis, from: f32, to: f32, slope: f32 },
    Revolve(Sdf2),
    Union(Vec<Sdf>),
    Intersect(Vec<Sdf>),
    Subtract(Sdf, Sdf),
    SmoothUnion(Sdf, Sdf, f32),
    SmoothSubtract(Sdf, Sdf, f32),
    Offset(Sdf, f32),
    Shell(Sdf, f32),
    Transform { child: Sdf, inverse: Affine3A, scale: f32 },
    Mirror(Sdf, Vec3),
    Repeat { child: Sdf, step: Vec3, count: u32 },
    Polar { child: Sdf, count: u32 },
    Draft { child: Sdf, slope: f32, base: f32 },
    Complement(Sdf),
}

const FAR: f32 = 1.0e3;

fn far_box() -> Aabb {
    Aabb { min: Vec3::splat(-FAR), max: Vec3::splat(FAR) }
}

fn intersection(a: Aabb, b: Aabb) -> Aabb {
    Aabb { min: a.min.max(b.min), max: a.max.min(b.max) }
}

fn expand(b: Aabb, d: f32) -> Aabb {
    Aabb { min: b.min - d, max: b.max + d }
}

fn box_distance(b: &Aabb, p: Vec3) -> f32 {
    (b.min - p).max(p - b.max).max(Vec3::ZERO).length()
}

fn segment_bounds(a: Vec3, b: Vec3, ra: f32, rb: f32) -> Aabb {
    let axis = (b - a).normalize_or(Vec3::Y);
    let reach = (Vec3::ONE - axis * axis).max(Vec3::ZERO).map(f32::sqrt);
    Aabb { min: (a - reach * ra).min(b - reach * rb), max: (a + reach * ra).max(b + reach * rb) }
}

fn smooth_min(a: f32, b: f32, r: f32) -> f32 {
    let h = (r - (a - b).abs()).max(0.0) / r;
    a.min(b) - 0.5 * r * (1.0 + h - (1.0 - h * (h - 2.0)).max(0.0).sqrt())
}

impl Sdf {
    fn new(op: Op, bounds: Aabb) -> Self {
        Self(Arc::new(Node { op, bounds }))
    }

    pub fn sphere(center: Vec3, radius: f32) -> Self {
        Self::new(Op::Sphere { center, radius }, Aabb { min: center - radius, max: center + radius })
    }

    pub fn cuboid(min: Vec3, max: Vec3) -> Self {
        Self::rounded_box(0.5 * (min + max), max - min, 0.0)
    }

    pub fn rounded_box(center: Vec3, size: Vec3, radius: f32) -> Self {
        let half = 0.5 * size;
        Self::new(Op::Box { center, half, radius: radius.clamp(0.0, half.min_element()) }, Aabb { min: center - half, max: center + half })
    }

    pub fn cylinder(a: Vec3, b: Vec3, radius: f32) -> Self {
        Self::new(Op::Cylinder { a, b, radius }, segment_bounds(a, b, radius, radius))
    }

    pub fn cone(a: Vec3, b: Vec3, ra: f32, rb: f32) -> Self {
        Self::new(Op::Cone { a, b, ra, rb }, segment_bounds(a, b, ra, rb))
    }

    pub fn capsule(a: Vec3, b: Vec3, radius: f32) -> Self {
        Self::new(Op::Capsule { a, b, radius }, Aabb { min: a.min(b) - radius, max: a.max(b) + radius })
    }

    pub fn torus(center: Vec3, axis: Vec3, major: f32, minor: f32) -> Self {
        let axis = axis.normalize();
        let reach = (Vec3::ONE - axis * axis).max(Vec3::ZERO).map(f32::sqrt) * major + minor;
        Self::new(Op::Torus { center, axis, major, minor }, Aabb { min: center - reach, max: center + reach })
    }

    pub fn half_space(normal: Vec3, offset: f32) -> Self {
        let normal = normal.normalize();
        let mut b = far_box();
        for i in 0..3 {
            if (normal[i].abs() - 1.0).abs() < 1e-6 {
                if normal[i] > 0.0 {
                    b.max[i] = offset;
                } else {
                    b.min[i] = -offset;
                }
            }
        }
        Self::new(Op::HalfSpace { normal, offset }, b)
    }

    #[must_use]
    pub fn complement(self) -> Self {
        match &self.0.op {
            Op::HalfSpace { normal, offset } => Self::half_space(-*normal, -offset),
            Op::Complement(inner) => inner.clone(),
            _ => Self::new(Op::Complement(self), far_box()),
        }
    }

    pub fn extrude(outline: Sdf2, axis: Axis, from: f32, to: f32) -> Self {
        Self::extrude_drafted(outline, axis, from, to, 0.0)
    }

    pub fn extrude_drafted(outline: Sdf2, axis: Axis, from: f32, to: f32, angle: f32) -> Self {
        let (lo, hi) = outline.bounds();
        let taper = angle.tan();
        let grow = (-taper).max(0.0) * (to - from).abs();
        let (lo, hi) = (lo - grow, hi + grow);
        let b = Aabb { min: axis.point(lo, from.min(to)), max: axis.point(hi, from.max(to)) };
        Self::new(Op::Extrude { outline, axis, from, to, slope: taper * (to - from).signum() }, b)
    }

    pub fn revolve(profile: Sdf2) -> Self {
        let (lo, hi) = profile.bounds();
        let r = hi.x.max(-lo.x).max(0.0);
        Self::new(Op::Revolve(profile), Aabb { min: Vec3::new(-r, lo.y, -r), max: Vec3::new(r, hi.y, r) })
    }

    pub fn union_all(parts: impl IntoIterator<Item = Sdf>) -> Self {
        let mut list = Vec::new();
        for p in parts {
            match &p.0.op {
                Op::Union(inner) => list.extend(inner.iter().cloned()),
                _ => list.push(p),
            }
        }
        let b = list.iter().fold(Aabb::EMPTY, |b, s| b.union(s.0.bounds));
        Self::new(Op::Union(list), b)
    }

    #[must_use]
    pub fn union(self, other: Sdf) -> Self {
        Self::union_all([self, other])
    }

    #[must_use]
    pub fn intersect(self, other: Sdf) -> Self {
        let mut list = match &self.0.op {
            Op::Intersect(inner) => inner.clone(),
            _ => vec![self],
        };
        list.push(other);
        let b = list.iter().fold(far_box(), |b, s| intersection(b, s.0.bounds));
        Self::new(Op::Intersect(list), b)
    }

    #[must_use]
    pub fn subtract(self, other: Sdf) -> Self {
        let b = self.0.bounds;
        Self::new(Op::Subtract(self, other), b)
    }

    #[must_use]
    pub fn smooth_union(self, other: Sdf, radius: f32) -> Self {
        if radius <= 0.0 {
            return self.union(other);
        }
        let b = self.0.bounds.union(other.0.bounds);
        Self::new(Op::SmoothUnion(self, other, radius), b)
    }

    #[must_use]
    pub fn smooth_subtract(self, other: Sdf, radius: f32) -> Self {
        if radius <= 0.0 {
            return self.subtract(other);
        }
        let b = self.0.bounds;
        Self::new(Op::SmoothSubtract(self, other, radius), b)
    }

    #[must_use]
    pub fn offset(self, distance: f32) -> Self {
        let b = expand(self.0.bounds, distance.max(0.0));
        Self::new(Op::Offset(self, distance), b)
    }

    #[must_use]
    pub fn shell(self, thickness: f32) -> Self {
        let b = self.0.bounds;
        Self::new(Op::Shell(self, thickness), b)
    }

    #[must_use]
    pub fn transform(self, t: Affine3A) -> Self {
        let scale = t.matrix3.determinant().abs().cbrt();
        let b = self.0.bounds.transform(&t);
        Self::new(Op::Transform { child: self, inverse: t.inverse(), scale }, b)
    }

    #[must_use]
    pub fn translate(self, offset: Vec3) -> Self {
        self.transform(Affine3A::from_translation(offset))
    }

    #[must_use]
    pub fn rotate(self, rotation: Quat) -> Self {
        self.transform(Affine3A::from_quat(rotation))
    }

    #[must_use]
    pub fn mirror(self, normal: Vec3) -> Self {
        let normal = normal.normalize();
        let reflect = Affine3A::from_mat3(
            glam::Mat3::IDENTITY - 2.0 * glam::Mat3::from_cols(normal * normal.x, normal * normal.y, normal * normal.z),
        );
        let b = self.0.bounds.union(self.0.bounds.transform(&reflect));
        Self::new(Op::Mirror(self, normal), b)
    }

    #[must_use]
    pub fn repeat(self, step: Vec3, count: u32) -> Self {
        let count = count.max(1);
        let b = self.0.bounds;
        let b = b.union(Aabb { min: b.min + step * (count - 1) as f32, max: b.max + step * (count - 1) as f32 });
        Self::new(Op::Repeat { child: self, step, count }, b)
    }

    #[must_use]
    pub fn polar(self, count: u32) -> Self {
        let count = count.max(1);
        let b = self.0.bounds;
        let r = Vec2::new(b.min.x, b.min.z).abs().max(Vec2::new(b.max.x, b.max.z).abs()).length();
        let b = Aabb { min: Vec3::new(-r, b.min.y, -r), max: Vec3::new(r, b.max.y, r) };
        Self::new(Op::Polar { child: self, count }, b)
    }

    #[must_use]
    pub fn draft(self, angle: f32, base: f32) -> Self {
        let slope = angle.tan();
        let b = self.0.bounds;
        let grow = slope.abs() * (b.max.y - base).abs().max((b.min.y - base).abs());
        let b = Aabb { min: b.min - Vec3::new(grow, 0.0, grow), max: b.max + Vec3::new(grow, 0.0, grow) };
        Self::new(Op::Draft { child: self, slope, base }, b)
    }

    pub fn bounds(&self) -> Aabb {
        self.0.bounds
    }

    pub fn eval(&self, p: Vec3) -> f32 {
        match &self.0.op {
            Op::Sphere { center, radius } => p.distance(*center) - radius,
            Op::Box { center, half, radius } => {
                let q = (p - *center).abs() - *half + Vec3::splat(*radius);
                q.max(Vec3::ZERO).length() + q.max_element().min(0.0) - radius
            }
            Op::Cylinder { a, b, radius } => capped_cylinder(p, *a, *b, *radius),
            Op::Cone { a, b, ra, rb } => capped_cone(p, *a, *b, *ra, *rb),
            Op::Capsule { a, b, radius } => {
                let (pa, ba) = (p - *a, *b - *a);
                let t = (pa.dot(ba) / ba.length_squared().max(1e-20)).clamp(0.0, 1.0);
                (pa - ba * t).length() - radius
            }
            Op::Torus { center, axis, major, minor } => {
                let q = p - *center;
                let h = q.dot(*axis);
                Vec2::new((q - *axis * h).length() - major, h).length() - minor
            }
            Op::HalfSpace { normal, offset } => normal.dot(p) - offset,
            Op::Complement(inner) => -inner.eval(p),
            Op::Extrude { outline, axis, from, to, slope } => {
                let h = p[axis.index()];
                let d2 = (outline.eval(axis.across(p)) + (h - from) * slope) / (1.0 + slope * slope).sqrt();
                let (mid, half) = (0.5 * (from + to), 0.5 * (to - from).abs());
                let w = Vec2::new(d2, (h - mid).abs() - half);
                w.max(Vec2::ZERO).length() + w.max_element().min(0.0)
            }
            Op::Revolve(profile) => profile.eval(Vec2::new(Vec2::new(p.x, p.z).length(), p.y)),
            Op::Union(list) => {
                let mut d = f32::INFINITY;
                for s in list {
                    let skip = box_distance(&s.0.bounds, p);
                    if skip > 0.0 && skip >= d {
                        continue;
                    }
                    d = d.min(s.eval(p));
                }
                d
            }
            Op::Intersect(list) => list.iter().map(|s| s.eval(p)).fold(f32::NEG_INFINITY, f32::max),
            Op::Subtract(a, b) => {
                let da = a.eval(p);
                let skip = box_distance(&b.0.bounds, p);
                if skip > 0.0 && da >= -skip { da } else { da.max(-b.eval(p)) }
            }
            Op::SmoothUnion(a, b, r) => {
                let da = a.eval(p);
                let skip = box_distance(&b.0.bounds, p);
                if skip > 0.0 && skip >= da + r { da } else { smooth_min(da, b.eval(p), *r) }
            }
            Op::SmoothSubtract(a, b, r) => {
                let da = a.eval(p);
                let skip = box_distance(&b.0.bounds, p);
                if skip > 0.0 && da >= r - skip { da } else { -smooth_min(-da, b.eval(p), *r) }
            }
            Op::Offset(s, d) => s.eval(p) - d,
            Op::Shell(s, t) => {
                let d = s.eval(p);
                d.max(-d - t)
            }
            Op::Transform { child, inverse, scale } => child.eval(inverse.transform_point3(p)) * scale,
            Op::Mirror(s, n) => s.eval(p - 2.0 * n.dot(p).min(0.0) * *n),
            Op::Repeat { child, step, count } => {
                let t = ((p - child.0.bounds.center()).dot(*step) / step.length_squared().max(1e-20)).round();
                let k = t.clamp(0.0, (*count - 1) as f32) as i64;
                (k - 1..=k + 1)
                    .filter(|&i| i >= 0 && i < *count as i64)
                    .map(|i| child.eval(p - *step * i as f32))
                    .fold(f32::INFINITY, f32::min)
            }
            Op::Polar { child, count } => {
                let sector = TAU / *count as f32;
                let k = ((-p.z).atan2(p.x) / sector).round() as i64;
                (k - 1..=k + 1).map(|i| child.eval(Quat::from_rotation_y(-sector * i as f32) * p)).fold(f32::INFINITY, f32::min)
            }
            Op::Draft { child, slope, base } => (child.eval(p) + (p.y - base) * slope) / (1.0 + slope.abs()),
        }
    }

    pub fn gradient(&self, p: Vec3, step: f32) -> Vec3 {
        const K: [Vec3; 4] = [Vec3::new(1.0, -1.0, -1.0), Vec3::new(-1.0, -1.0, 1.0), Vec3::new(-1.0, 1.0, -1.0), Vec3::new(1.0, 1.0, 1.0)];
        K.iter().map(|&k| k * self.eval(p + k * step)).sum::<Vec3>() / (4.0 * step)
    }

    pub fn prune(&self, center: Vec3, radius: f32) -> Sdf {
        self.pruned(center, radius).0
    }

    fn pruned(&self, c: Vec3, r: f32) -> (Sdf, f32) {
        let gap = |s: &Sdf| box_distance(&s.0.bounds, c);
        match &self.0.op {
            Op::Union(list) => {
                let d = self.eval(c);
                let keep: Vec<Sdf> = list.iter().filter(|s| gap(s) - r <= (d + r).max(0.0)).map(|s| s.prune(c, r)).collect();
                match keep.len() {
                    0 => (self.clone(), d),
                    1 => (keep.into_iter().next().expect("one"), d),
                    _ => (Sdf::union_all(keep), d),
                }
            }
            Op::Subtract(a, b) => {
                let (pa, da) = a.pruned(c, r);
                if gap(b) > r.max(2.0 * r - da) {
                    return (pa, da);
                }
                let (pb, db) = b.pruned(c, r);
                (pa.subtract(pb), da.max(-db))
            }
            Op::SmoothUnion(a, b, k) => {
                let (pa, da) = a.pruned(c, r);
                if gap(b) - r > (da + r + k).max(0.0) {
                    return (pa, da);
                }
                let (pb, db) = b.pruned(c, r);
                if gap(a) - r > (db + r + k).max(0.0) {
                    return (pb, db);
                }
                (pa.smooth_union(pb, *k), smooth_min(da, db, *k))
            }
            Op::SmoothSubtract(a, b, k) => {
                let (pa, da) = a.pruned(c, r);
                if gap(b) > r.max(2.0 * r - da + k) {
                    return (pa, da);
                }
                let (pb, db) = b.pruned(c, r);
                (pa.smooth_subtract(pb, *k), -smooth_min(-da, db, *k))
            }
            Op::Intersect(list) => {
                let kids: Vec<(Sdf, f32)> = list.iter().map(|s| s.pruned(c, r)).collect();
                let d = kids.iter().map(|k| k.1).fold(f32::NEG_INFINITY, f32::max);
                let mut it = kids.into_iter().map(|k| k.0);
                let first = it.next().expect("non-empty intersection");
                (it.fold(first, Sdf::intersect), d)
            }
            Op::Offset(s, d) => {
                let (ps, v) = s.pruned(c, r);
                (ps.offset(*d), v - d)
            }
            Op::Shell(s, t) => {
                let (ps, v) = s.pruned(c, r);
                (ps.shell(*t), v.max(-v - t))
            }
            Op::Transform { child, inverse, scale } => {
                let (pc, v) = child.pruned(inverse.transform_point3(c), r / scale);
                (Self::new(Op::Transform { child: pc, inverse: *inverse, scale: *scale }, self.0.bounds), v * scale)
            }
            Op::Mirror(s, n) => {
                let (ps, v) = s.pruned(c - 2.0 * n.dot(c).min(0.0) * *n, r);
                (Self::new(Op::Mirror(ps, *n), self.0.bounds), v)
            }
            Op::Draft { child, slope, base } => {
                let (pc, v) = child.pruned(c, r * (1.0 + slope.abs()));
                (
                    Self::new(Op::Draft { child: pc, slope: *slope, base: *base }, self.0.bounds),
                    (v + (c.y - base) * slope) / (1.0 + slope.abs()),
                )
            }
            Op::Repeat { child, step, count } => {
                Sdf::union_all((0..*count).map(|k| child.clone().translate(*step * k as f32))).pruned(c, r)
            }
            Op::Polar { child, count } => {
                Sdf::union_all((0..*count).map(|k| child.clone().rotate(Quat::from_rotation_y(TAU * k as f32 / *count as f32))))
                    .pruned(c, r)
            }
            _ => (self.clone(), self.eval(c)),
        }
    }

    pub fn mesh(&self, cell: f32) -> Shape {
        Mesher::new(cell).mesh(self)
    }
}

impl BitOr for Sdf {
    type Output = Sdf;
    fn bitor(self, other: Sdf) -> Sdf {
        self.union(other)
    }
}

impl Sub for Sdf {
    type Output = Sdf;
    fn sub(self, other: Sdf) -> Sdf {
        self.subtract(other)
    }
}

impl BitAnd for Sdf {
    type Output = Sdf;
    fn bitand(self, other: Sdf) -> Sdf {
        self.intersect(other)
    }
}

fn capped_cylinder(p: Vec3, a: Vec3, b: Vec3, r: f32) -> f32 {
    let (ba, pa) = (b - a, p - a);
    let baba = ba.dot(ba);
    let paba = pa.dot(ba);
    let x = (pa * baba - ba * paba).length() - r * baba;
    let y = (paba - baba * 0.5).abs() - baba * 0.5;
    let (x2, y2) = (x * x, y * y * baba);
    let d = if x.max(y) < 0.0 { -x2.min(y2) } else { (if x > 0.0 { x2 } else { 0.0 }) + (if y > 0.0 { y2 } else { 0.0 }) };
    d.signum() * d.abs().sqrt() / baba
}

fn capped_cone(p: Vec3, a: Vec3, b: Vec3, ra: f32, rb: f32) -> f32 {
    let rba = rb - ra;
    let baba = (b - a).dot(b - a);
    let papa = (p - a).dot(p - a);
    let paba = (p - a).dot(b - a) / baba;
    let x = (papa - paba * paba * baba).max(0.0).sqrt();
    let cax = (x - if paba < 0.5 { ra } else { rb }).max(0.0);
    let cay = (paba - 0.5).abs() - 0.5;
    let k = rba * rba + baba;
    let f = ((rba * (x - ra) + paba * baba) / k).clamp(0.0, 1.0);
    let cbx = x - ra - f * rba;
    let cby = paba - f;
    let s = if cbx < 0.0 && cay < 0.0 { -1.0 } else { 1.0 };
    s * (cax * cax + cay * cay * baba).min(cbx * cbx + cby * cby * baba).sqrt()
}

const HULL_POINTS: usize = 64;

impl Sdf {
    pub fn hulls(&self, max: usize) -> Vec<Hull> {
        let mut pieces: Vec<Hull> = self.pieces().into_iter().filter(|h| h.len() >= 4).collect();
        let volume = |b: Aabb| (b.max - b.min).max(Vec3::ZERO).element_product();
        while pieces.len() > max.max(1) {
            let boxes: Vec<Aabb> = pieces.iter().map(|h| Aabb::from_points(h)).collect();
            let mut best = (f32::INFINITY, 0, 1);
            for i in 0..boxes.len() {
                for j in i + 1..boxes.len() {
                    let growth = volume(boxes[i].union(boxes[j])) - volume(boxes[i]) - volume(boxes[j]);
                    if growth < best.0 {
                        best = (growth, i, j);
                    }
                }
            }
            let merged = pieces.swap_remove(best.2);
            pieces[best.1].extend(merged);
            pieces[best.1] = reduce(&pieces[best.1]);
        }
        pieces
    }

    fn pieces(&self) -> Vec<Hull> {
        let b = self.0.bounds;
        match &self.0.op {
            Op::Sphere { .. } | Op::Torus { .. } | Op::Box { .. } => vec![crate::hull::cuboid(b.min, b.max)],
            Op::Cylinder { a, b, radius } => vec![prism_about(*a, *b, *radius, *radius)],
            Op::Cone { a, b, ra, rb } => vec![prism_about(*a, *b, *ra, *rb)],
            Op::Capsule { a, b, radius } => {
                let d = (*b - *a).normalize_or(Vec3::Y) * *radius;
                vec![prism_about(*a - d, *b + d, *radius, *radius)]
            }
            Op::HalfSpace { .. } | Op::Complement(_) => Vec::new(),
            Op::Extrude { outline, axis, from, to, .. } => {
                let outline = outline.hull_points();
                vec![reduce(&outline.iter().flat_map(|&p| [axis.point(p, *from), axis.point(p, *to)]).collect::<Vec<_>>())]
            }
            Op::Revolve(_) => vec![prism_about(Vec3::new(0.0, b.min.y, 0.0), Vec3::new(0.0, b.max.y, 0.0), b.max.x, b.max.x)],
            Op::Union(list) => list.iter().flat_map(Sdf::pieces).collect(),
            Op::SmoothUnion(a, b, _) => [a.pieces(), b.pieces()].concat(),
            Op::Intersect(list) => {
                let smallest = list.iter().min_by(|x, y| x.0.bounds.half_area().total_cmp(&y.0.bounds.half_area())).expect("non-empty");
                let mut pieces = smallest.pieces();
                for s in list {
                    if let Op::HalfSpace { normal, offset } = s.0.op {
                        pieces = pieces.iter().map(|h| clip(h, normal, offset)).collect();
                    }
                }
                pieces.iter().map(|h| clip_box(h, b)).collect()
            }
            Op::Subtract(a, cut) | Op::SmoothSubtract(a, cut, _) => {
                let pieces = a.pieces();
                match cut.0.op {
                    Op::HalfSpace { normal, offset } => pieces.iter().map(|h| clip(h, -normal, -offset)).collect(),
                    _ => pieces,
                }
            }
            Op::Offset(s, d) => s
                .pieces()
                .iter()
                .map(|h| {
                    let hb = expand(Aabb::from_points(h), d.max(0.0));
                    crate::hull::cuboid(hb.min, hb.max)
                })
                .collect(),
            Op::Shell(s, t) => shell_pieces(s, *t),
            Op::Transform { child, inverse, .. } => {
                let t = inverse.inverse();
                child.pieces().iter().map(|h| crate::hull::transformed(h, t)).collect()
            }
            Op::Mirror(s, n) => {
                let reflect = |p: Vec3| p - 2.0 * n.dot(p) * *n;
                let half: Vec<Hull> = s.pieces().iter().map(|h| clip(h, -*n, 0.0)).collect();
                let mirrored: Vec<Hull> = half.iter().map(|h| h.iter().map(|&p| reflect(p)).collect()).collect();
                [half, mirrored].concat()
            }
            Op::Repeat { child, step, count } => {
                let one = child.pieces();
                (0..*count).flat_map(|k| one.iter().map(move |h| h.iter().map(|&p| p + *step * k as f32).collect())).collect()
            }
            Op::Polar { child, count } => {
                let one = child.pieces();
                (0..*count)
                    .flat_map(|k| {
                        let q = Quat::from_rotation_y(TAU * k as f32 / *count as f32);
                        one.iter().map(move |h| h.iter().map(|&p| q * p).collect())
                    })
                    .collect()
            }
            Op::Draft { child, .. } => child.pieces(),
        }
    }
}

fn boxlike(s: &Sdf) -> Option<(Aabb, f32)> {
    match &s.0.op {
        Op::Box { center, half, radius } => Some((Aabb { min: *center - *half, max: *center + *half }, *radius)),
        Op::Extrude { outline, from, to, slope, .. } => match &*outline.0 {
            Op2::Rect { radius, .. } => Some((s.0.bounds, radius + slope.abs() * (to - from).abs())),
            _ => None,
        },
        Op::Offset(child, d) => boxlike(child).map(|(b, r)| (expand(b, *d), r + d.max(0.0))),
        _ => None,
    }
}

fn shell_pieces(s: &Sdf, t: f32) -> Vec<Hull> {
    if let Some((b, reach)) = boxlike(s) {
        return (0..6)
            .map(|f| {
                let axis = f / 2;
                let depth = (t + reach).min(b.max[axis] - b.min[axis]);
                let (mut lo, mut hi) = (b.min, b.max);
                if f % 2 == 0 {
                    lo[axis] = hi[axis] - depth;
                } else {
                    hi[axis] = lo[axis] + depth;
                }
                crate::hull::cuboid(lo, hi)
            })
            .collect();
    }
    match &s.0.op {
        Op::Cylinder { a, b, radius } => {
            let axis = (*b - *a).normalize_or(Vec3::Y);
            let (u, v) = axis.any_orthonormal_pair();
            let sectors = 8;
            let outer = radius / (TAU / (4.0 * sectors as f32)).cos();
            let inner = (radius - t).max(0.0);
            let mut pieces: Vec<Hull> = (0..sectors)
                .map(|k| {
                    let (a0, a1) = (TAU * k as f32 / sectors as f32, TAU * (k + 1) as f32 / sectors as f32);
                    let ring = [(outer, a0), (outer, 0.5 * (a0 + a1)), (outer, a1), (inner, a0), (inner, a1)];
                    [*a, *b].iter().flat_map(|&end| ring.map(|(r, an)| end + (u * an.cos() + v * an.sin()) * r)).collect()
                })
                .collect();
            let len = a.distance(*b);
            for (end, inward) in [(*a, axis), (*b, -axis)] {
                pieces.push(prism_about(end, end + inward * t.min(len), *radius, *radius));
            }
            pieces
        }
        _ => s.pieces(),
    }
}

fn prism_about(a: Vec3, b: Vec3, ra: f32, rb: f32) -> Hull {
    let axis = (b - a).normalize_or(Vec3::Y);
    let (u, v) = axis.any_orthonormal_pair();
    let n = 12;
    let scale = 1.0 / (std::f32::consts::PI / n as f32).cos();
    let mut h = Vec::with_capacity(2 * n);
    for (c, r) in [(a, ra), (b, rb)] {
        h.extend((0..n).map(|k| {
            let an = TAU * k as f32 / n as f32;
            c + (u * an.cos() + v * an.sin()) * r * scale
        }));
    }
    h
}

fn clip(points: &[Vec3], normal: Vec3, offset: f32) -> Hull {
    let side: Vec<f32> = points.iter().map(|p| normal.dot(*p) - offset).collect();
    if side.iter().all(|&s| s <= 0.0) {
        return points.to_vec();
    }
    let mut out: Hull = points.iter().zip(&side).filter(|(_, s)| **s <= 0.0).map(|(p, _)| *p).collect();
    for i in 0..points.len() {
        for j in i + 1..points.len() {
            if (side[i] > 0.0) != (side[j] > 0.0) {
                out.push(points[i].lerp(points[j], side[i] / (side[i] - side[j])));
            }
        }
    }
    reduce(&out)
}

fn clip_box(points: &[Vec3], b: Aabb) -> Hull {
    (0..3).fold(points.to_vec(), |h, i| clip(&clip(&h, Vec3::AXES[i], b.max[i]), -Vec3::AXES[i], -b.min[i]))
}

fn reduce(points: &[Vec3]) -> Hull {
    let mut out: Hull = Vec::with_capacity(points.len().min(HULL_POINTS));
    let push = |p: Vec3, out: &mut Hull| {
        if !out.iter().any(|q| q.distance_squared(p) < 1e-14) {
            out.push(p);
        }
    };
    if points.len() <= HULL_POINTS {
        for &p in points {
            push(p, &mut out);
        }
        return out;
    }
    let n = HULL_POINTS;
    for k in 0..n {
        let z = 1.0 - (2.0 * k as f32 + 1.0) / n as f32;
        let a = k as f32 * 2.399_963;
        let d = Vec3::new((1.0 - z * z).sqrt() * a.cos(), z, (1.0 - z * z).sqrt() * a.sin());
        let p = *points.iter().max_by(|x, y| x.dot(d).total_cmp(&y.dot(d))).expect("points");
        push(p, &mut out);
    }
    out
}

#[derive(Clone, Copy, Debug)]
pub struct Mesher {
    pub cell: f32,
    pub tolerance: f32,
}

const BRICK_LEVELS: u32 = 4;
const BRICK_CELLS: u32 = 1 << BRICK_LEVELS;
const BRICK_POINTS: u32 = BRICK_CELLS + 1;
const HALF_DIAGONAL: f32 = 0.867;

const CORNERS: [UVec3; 8] = [
    UVec3::new(0, 0, 0),
    UVec3::new(1, 0, 0),
    UVec3::new(0, 1, 0),
    UVec3::new(1, 1, 0),
    UVec3::new(0, 0, 1),
    UVec3::new(1, 0, 1),
    UVec3::new(0, 1, 1),
    UVec3::new(1, 1, 1),
];

const AROUND: [(usize, usize); 4] = [(0, 0), (1, 0), (1, 1), (0, 1)];

fn others(axis: usize) -> (usize, usize) {
    ((axis + 1) % 3, (axis + 2) % 3)
}

fn manifold(inside: u8) -> bool {
    let connected = |set: u8| {
        if set == 0 {
            return true;
        }
        let mut reached = 1u8 << set.trailing_zeros();
        loop {
            let mut grown = reached;
            for c in 0..8 {
                if reached & (1 << c) != 0 {
                    for axis in 0..3 {
                        grown |= (1 << (c ^ (1 << axis))) & set;
                    }
                }
            }
            if grown == reached {
                return reached == set;
            }
            reached = grown;
        }
    };
    connected(inside) && connected(!inside)
}

#[derive(Clone, Copy, Debug)]
enum Cell {
    Empty(bool),
    Leaf { vertex: u32, inside: u8 },
    Branch([u32; 8]),
}

#[derive(Clone, Copy, Debug, Default)]
struct Qef {
    ata: [f64; 6],
    atb: [f64; 3],
    btb: f64,
    mass: [f64; 3],
    count: u32,
}

impl Qef {
    fn add(&mut self, p: Vec3, n: Vec3) {
        let (p, n) = (p.as_dvec3(), n.as_dvec3());
        let d = n.dot(p);
        self.ata[0] += n.x * n.x;
        self.ata[1] += n.x * n.y;
        self.ata[2] += n.x * n.z;
        self.ata[3] += n.y * n.y;
        self.ata[4] += n.y * n.z;
        self.ata[5] += n.z * n.z;
        for i in 0..3 {
            self.atb[i] += n[i] * d;
            self.mass[i] += p[i];
        }
        self.btb += d * d;
        self.count += 1;
    }

    fn merge(&mut self, o: &Qef) {
        for i in 0..6 {
            self.ata[i] += o.ata[i];
        }
        for i in 0..3 {
            self.atb[i] += o.atb[i];
            self.mass[i] += o.mass[i];
        }
        self.btb += o.btb;
        self.count += o.count;
    }

    fn solve(&self, lo: Vec3, hi: Vec3) -> (Vec3, f64, u32, bool) {
        use glam::{DMat3, DVec3};
        let n = self.count.max(1) as f64;
        let mass = DVec3::from_array(self.mass) / n;
        let a = &self.ata;
        let m = DMat3::from_cols(DVec3::new(a[0], a[1], a[2]), DVec3::new(a[1], a[3], a[4]), DVec3::new(a[2], a[4], a[5]));
        let rhs = DVec3::from_array(self.atb) - m * mass;
        let (values, vectors) = symmetric_eigen(m);
        let top = values.max_element();
        let mut x = mass;
        let mut rank = 0;
        let mut free = DVec3::ZERO;
        for i in 0..3 {
            let v = vectors.col(i);
            if top > 0.0 && values[i] > 0.05 * top {
                x += v * (v.dot(rhs) / values[i]);
                rank += 1;
            } else {
                free = v;
            }
        }
        let margin = 1e-3 * (hi - lo).min_element() as f64;
        let (lo, hi) = (lo.as_dvec3() + margin, hi.as_dvec3() - margin);
        if rank == 2 {
            let (mut t0, mut t1) = (f64::NEG_INFINITY, f64::INFINITY);
            for i in 0..3 {
                if free[i].abs() > 1e-12 {
                    let (a, b) = ((lo[i] - x[i]) / free[i], (hi[i] - x[i]) / free[i]);
                    t0 = t0.max(a.min(b));
                    t1 = t1.min(a.max(b));
                } else if x[i] < lo[i] || x[i] > hi[i] {
                    t0 = f64::INFINITY;
                }
            }
            if t0 <= t1 {
                x += free * 0.0f64.clamp(t0, t1);
            }
        }
        let clamped = x.clamp(lo, hi);
        let error = clamped.dot(m * clamped) - 2.0 * clamped.dot(DVec3::from_array(self.atb)) + self.btb;
        (clamped.as_vec3(), error.max(0.0) / n, rank, clamped != x)
    }
}

fn symmetric_eigen(mut a: glam::DMat3) -> (glam::DVec3, glam::DMat3) {
    let mut v = glam::DMat3::IDENTITY;
    for _ in 0..12 {
        let off = a.y_axis.x.abs() + a.z_axis.x.abs() + a.z_axis.y.abs();
        if off <= 1e-14 * (a.x_axis.x.abs() + a.y_axis.y.abs() + a.z_axis.z.abs()) {
            break;
        }
        for (p, q) in [(0, 1), (0, 2), (1, 2)] {
            let apq = a.col(q)[p];
            if apq.abs() < 1e-300 {
                continue;
            }
            let theta = (a.col(q)[q] - a.col(p)[p]) / (2.0 * apq);
            let t = if theta == 0.0 { 1.0 } else { theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt()) };
            let c = 1.0 / (t * t + 1.0).sqrt();
            let s = t * c;
            let mut r = glam::DMat3::IDENTITY;
            r.col_mut(p)[p] = c;
            r.col_mut(p)[q] = -s;
            r.col_mut(q)[p] = s;
            r.col_mut(q)[q] = c;
            a = r.transpose() * a * r;
            v *= r;
        }
    }
    (glam::DVec3::new(a.x_axis.x, a.y_axis.y, a.z_axis.z), v)
}

struct Grid {
    origin: Vec3,
    cell: f32,
    levels: u32,
}

impl Grid {
    fn point(&self, g: UVec3) -> Vec3 {
        self.origin + g.as_vec3() * self.cell
    }

    fn top(&self, sdf: &Sdf, cells: &mut Vec<Cell>, bricks: &mut Vec<(UVec3, u32)>, lo: UVec3, depth: u32) -> u32 {
        let span = 1u32 << (self.levels - depth);
        let d = sdf.eval(self.point(lo) + Vec3::splat(0.5 * span as f32 * self.cell));
        let index = cells.len() as u32;
        cells.push(Cell::Empty(d < 0.0));
        if d.abs() > HALF_DIAGONAL * span as f32 * self.cell {
            return index;
        }
        if span == BRICK_CELLS {
            bricks.push((lo, index));
            return index;
        }
        let children = CORNERS.map(|o| self.top(sdf, cells, bricks, lo + o * (span / 2), depth + 1));
        cells[index as usize] = Cell::Branch(children);
        index
    }
}

struct Brick {
    cells: Vec<Cell>,
    vertices: Vec<Vec3>,
    root: u32,
}

struct BrickBuilder {
    sdf: Sdf,
    origin: Vec3,
    lo: UVec3,
    cell: f32,
    tolerance: f32,
    values: Vec<f32>,
    crossings: HashMap<u32, (Vec3, Vec3)>,
    cells: Vec<Cell>,
    qefs: Vec<Qef>,
    vertices: Vec<Vec3>,
    features: Vec<bool>,
}

impl BrickBuilder {
    fn build(sdf: &Sdf, grid: &Grid, lo: UVec3, tolerance: f32) -> Brick {
        let half = 0.5 * BRICK_CELLS as f32 * grid.cell;
        let sdf = sdf.prune(grid.point(lo) + Vec3::splat(half), half * 3f32.sqrt() + grid.cell);
        let mut b = BrickBuilder {
            sdf,
            origin: grid.origin,
            lo,
            cell: grid.cell,
            tolerance,
            values: vec![f32::NAN; BRICK_POINTS.pow(3) as usize],
            crossings: HashMap::new(),
            cells: Vec::new(),
            qefs: Vec::new(),
            vertices: Vec::new(),
            features: vec![false; BRICK_CELLS.pow(3) as usize],
        };
        let root = b.subtree(UVec3::ZERO, BRICK_CELLS);
        let root = if tolerance > 0.0 { b.simplify(root, UVec3::ZERO, BRICK_CELLS) } else { root };
        Brick { cells: b.cells, vertices: b.vertices, root }
    }

    fn index(g: UVec3) -> usize {
        (g.x + BRICK_POINTS * (g.y + BRICK_POINTS * g.z)) as usize
    }

    fn point(&self, g: UVec3) -> Vec3 {
        self.origin + (self.lo + g).as_vec3() * self.cell
    }

    fn value(&mut self, g: UVec3) -> f32 {
        let i = Self::index(g);
        if self.values[i].is_nan() {
            self.values[i] = self.sdf.eval(self.point(g));
        }
        self.values[i]
    }

    fn push(&mut self, cell: Cell, qef: Qef) -> u32 {
        self.cells.push(cell);
        self.qefs.push(qef);
        self.cells.len() as u32 - 1
    }

    fn subtree(&mut self, lo: UVec3, span: u32) -> u32 {
        if span == 1 {
            return self.leaf(lo);
        }
        let half = span / 2;
        let d = self.value(lo + UVec3::splat(half));
        if d.abs() > HALF_DIAGONAL * span as f32 * self.cell {
            return self.push(Cell::Empty(d < 0.0), Qef::default());
        }
        let children = CORNERS.map(|o| self.subtree(lo + o * half, half));
        self.push(Cell::Branch(children), Qef::default())
    }

    fn simplify(&mut self, cell: u32, lo: UVec3, span: u32) -> u32 {
        let Cell::Branch(children) = self.cells[cell as usize] else { return cell };
        let half = span / 2;
        let children: [u32; 8] = std::array::from_fn(|i| self.simplify(children[i], lo + CORNERS[i] * half, half));
        self.cells[cell as usize] = Cell::Branch(children);
        self.merge(lo, span, &children).unwrap_or(cell)
    }

    fn leaf(&mut self, lo: UVec3) -> u32 {
        let mut inside = 0u8;
        for (i, &o) in CORNERS.iter().enumerate() {
            if self.value(lo + o) < 0.0 {
                inside |= 1 << i;
            }
        }
        if inside == 0 || inside == 255 {
            return self.push(Cell::Empty(inside == 255), Qef::default());
        }
        let mut qef = Qef::default();
        let mut crossings = Vec::with_capacity(6);
        for (i, &o) in CORNERS.iter().enumerate() {
            for axis in 0..3 {
                let j = i | (1 << axis);
                if j != i && (inside >> i & 1) != (inside >> j & 1) {
                    let (p, n) = self.crossing(lo + o, axis);
                    qef.add(p, n);
                    crossings.push(p);
                }
            }
        }
        let low = self.point(lo);
        let (vertex, _, rank, clamped) = qef.solve(low, low + Vec3::splat(self.cell));
        let vertex = if clamped { self.settle(vertex, &qef, &crossings, low, low + Vec3::splat(self.cell)) } else { vertex };
        self.features[(lo.x + BRICK_CELLS * (lo.y + BRICK_CELLS * lo.z)) as usize] = rank > 1;
        self.vertices.push(vertex);
        self.push(Cell::Leaf { vertex: self.vertices.len() as u32 - 1, inside }, qef)
    }

    fn settle(&self, v: Vec3, qef: &Qef, crossings: &[Vec3], lo: Vec3, hi: Vec3) -> Vec3 {
        let margin = 1e-3 * self.cell;
        let project = |mut v: Vec3| {
            for _ in 0..4 {
                let d = self.sdf.eval(v);
                if d.abs() < 1e-3 * self.cell {
                    return Some(v);
                }
                let g = self.sdf.gradient(v, 1e-3 * self.cell);
                v = (v - g * (d / g.length_squared().max(1e-12))).clamp(lo + margin, hi - margin);
            }
            (self.sdf.eval(v).abs() < 1e-2 * self.cell).then_some(v)
        };
        let mass = (glam::DVec3::from_array(qef.mass) / qef.count.max(1) as f64).as_vec3();
        let nearest = crossings.iter().copied().min_by(|a, b| a.distance_squared(v).total_cmp(&b.distance_squared(v)));
        project(v).or_else(|| project(mass)).or(nearest).unwrap_or(v)
    }

    fn crossing(&mut self, g: UVec3, axis: usize) -> (Vec3, Vec3) {
        let key = axis as u32 * BRICK_POINTS.pow(3) + Self::index(g) as u32;
        if let Some(&c) = self.crossings.get(&key) {
            return c;
        }
        let g1 = g + CORNERS[1 << axis];
        let (p0, p1) = (self.point(g), self.point(g1));
        let (f0, f1) = (self.value(g), self.value(g1));
        let (mut a, mut fa, mut b, mut fb) = (0.0f32, f0, 1.0f32, f1);
        let mut t = 0.5;
        let mut kept = 0;
        for _ in 0..8 {
            t = (a * fb - b * fa) / (fb - fa);
            let f = self.sdf.eval(p0.lerp(p1, t));
            if f.abs() < 2e-4 * self.cell {
                break;
            }
            if (f < 0.0) == (fb < 0.0) {
                (b, fb) = (t, f);
                if kept == -1 {
                    fa *= 0.5;
                }
                kept = -1;
            } else {
                (a, fa) = (t, f);
                if kept == 1 {
                    fb *= 0.5;
                }
                kept = 1;
            }
        }
        let p = p0.lerp(p1, t);
        let outward = if f0 < 0.0 { Vec3::AXES[axis] } else { -Vec3::AXES[axis] };
        let n = self.sdf.gradient(p, 1e-3 * self.cell).normalize_or(outward);
        self.crossings.insert(key, (p, n));
        (p, n)
    }

    fn merge(&mut self, lo: UVec3, span: u32, children: &[u32; 8]) -> Option<u32> {
        let mut qef = Qef::default();
        let mut crossed = false;
        let mut sign = false;
        for &c in children {
            match self.cells[c as usize] {
                Cell::Branch(_) => return None,
                Cell::Leaf { inside, .. } => {
                    if !manifold(inside) {
                        return None;
                    }
                    qef.merge(&self.qefs[c as usize]);
                    crossed = true;
                }
                Cell::Empty(s) => sign = s,
            }
        }
        if !crossed {
            return Some(self.push(Cell::Empty(sign), Qef::default()));
        }
        let half = span / 2;
        let mut signs = [false; 27];
        for (k, s) in signs.iter_mut().enumerate() {
            let g = UVec3::new(k as u32 % 3, k as u32 / 3 % 3, k as u32 / 9);
            *s = self.value(lo + g * half) < 0.0;
        }
        let at = |g: UVec3| signs[(g.x + 3 * g.y + 9 * g.z) as usize];
        let mut inside = 0u8;
        for (i, &o) in CORNERS.iter().enumerate() {
            if at(o * 2) {
                inside |= 1 << i;
            }
        }
        if inside == 0 || inside == 255 || !manifold(inside) {
            return None;
        }
        for k in 0..27u32 {
            let g = UVec3::new(k % 3, k / 3 % 3, k / 9);
            let free: Vec<usize> = (0..3).filter(|&i| g[i] == 1).collect();
            if free.is_empty() {
                continue;
            }
            let agrees = (0..1u32 << free.len()).any(|m| {
                let mut c = g;
                for (j, &axis) in free.iter().enumerate() {
                    c[axis] = 2 * (m >> j & 1);
                }
                at(c) == at(g)
            });
            if !agrees {
                return None;
            }
        }
        let low = self.point(lo);
        let (vertex, error, _, clamped) = qef.solve(low, low + Vec3::splat(span as f32 * self.cell));
        let vertex = if clamped { self.settle(vertex, &qef, &[], low, low + Vec3::splat(span as f32 * self.cell)) } else { vertex };
        let limit = (self.tolerance * self.cell) as f64;
        if error > limit * limit {
            return None;
        }
        let (from, to) = (lo.saturating_sub(UVec3::ONE), (lo + UVec3::splat(span + 1)).min(UVec3::splat(BRICK_CELLS)));
        for z in from.z..to.z {
            for y in from.y..to.y {
                for x in from.x..to.x {
                    if self.features[(x + BRICK_CELLS * (y + BRICK_CELLS * z)) as usize] {
                        return None;
                    }
                }
            }
        }
        self.vertices.push(vertex);
        Some(self.push(Cell::Leaf { vertex: self.vertices.len() as u32 - 1, inside }, qef))
    }
}

struct Contour<'a> {
    cells: &'a [Cell],
    quads: Vec<[u32; 4]>,
}

type At = (u32, u32);

impl Contour<'_> {
    fn branch(&self, (c, _): At) -> bool {
        matches!(self.cells[c as usize], Cell::Branch(_))
    }

    fn child(&self, (c, depth): At, i: usize) -> At {
        match self.cells[c as usize] {
            Cell::Branch(children) => (children[i], depth + 1),
            _ => (c, depth),
        }
    }

    fn cell(&mut self, at: At) {
        if !self.branch(at) {
            return;
        }
        for i in 0..8 {
            self.cell(self.child(at, i));
        }
        for axis in 0..3 {
            for i in (0..8).filter(|i| i & (1 << axis) == 0) {
                self.face([self.child(at, i), self.child(at, i | 1 << axis)], axis);
            }
        }
        for axis in 0..3 {
            let (b, c) = others(axis);
            for t in 0..2 {
                let around = AROUND.map(|(sb, sc)| self.child(at, t << axis | sb << b | sc << c));
                self.edge(around, axis);
            }
        }
    }

    fn face(&mut self, pair: [At; 2], axis: usize) {
        if !self.branch(pair[0]) && !self.branch(pair[1]) {
            return;
        }
        let (b, c) = others(axis);
        for sb in 0..2 {
            for sc in 0..2 {
                let rest = sb << b | sc << c;
                self.face([self.child(pair[0], 1 << axis | rest), self.child(pair[1], rest)], axis);
            }
        }
        for (e, f) in [(b, c), (c, b)] {
            let (e1, e2) = others(e);
            for t in 0..2 {
                let around = AROUND.map(|(s1, s2)| {
                    let mut side = [0usize; 3];
                    side[e1] = s1;
                    side[e2] = s2;
                    self.child(pair[side[axis]], t << e | (1 - side[axis]) << axis | side[f] << f)
                });
                self.edge(around, e);
            }
        }
    }

    fn edge(&mut self, around: [At; 4], axis: usize) {
        let (b, c) = others(axis);
        if !around.iter().any(|&a| self.branch(a)) {
            self.quad(around, axis);
            return;
        }
        for t in 0..2 {
            let sub = std::array::from_fn(|k| {
                let (sb, sc) = AROUND[k];
                self.child(around[k], t << axis | (1 - sb) << b | (1 - sc) << c)
            });
            self.edge(sub, axis);
        }
    }

    fn quad(&mut self, around: [At; 4], axis: usize) {
        let (b, c) = others(axis);
        let k = (0..4).max_by_key(|&k| (around[k].1, std::cmp::Reverse(k))).expect("four");
        let Cell::Leaf { inside, .. } = self.cells[around[k].0 as usize] else { return };
        let (sb, sc) = AROUND[k];
        let start = (1 - sb) << b | (1 - sc) << c;
        let (in0, in1) = (inside >> start & 1, inside >> (start | 1 << axis) & 1);
        if in0 == in1 {
            return;
        }
        let mut v = [0u32; 4];
        for (j, &(cell, _)) in around.iter().enumerate() {
            match self.cells[cell as usize] {
                Cell::Leaf { vertex, .. } => v[j] = vertex,
                _ => return,
            }
        }
        if in0 == 0 {
            v.reverse();
        }
        self.quads.push(v);
    }
}

impl Mesher {
    pub fn new(cell: f32) -> Self {
        Self { cell, tolerance: 0.06 }
    }

    pub fn mesh(&self, sdf: &Sdf) -> Shape {
        let h = self.cell;
        let bounds = expand(sdf.bounds(), 2.0 * h);
        let extent = (bounds.max - bounds.min).max_element();
        let levels = ((extent / h).log2().ceil().max(0.0) as u32).max(BRICK_LEVELS);
        let size = h * (1u64 << levels) as f32;
        let shift = Vec3::new(0.3819, 0.2763, 0.4142) * h;
        let grid = Grid { origin: bounds.center() - Vec3::splat(0.5 * size) + shift, cell: h, levels };
        let mut cells = Vec::new();
        let mut bricks = Vec::new();
        let root = grid.top(sdf, &mut cells, &mut bricks, UVec3::ZERO, 0);
        let built = rrender_model::par_map(&bricks, |&(lo, _)| BrickBuilder::build(sdf, &grid, lo, self.tolerance));
        let mut vertices: Vec<Vec3> = Vec::new();
        for (&(_, slot), brick) in bricks.iter().zip(built) {
            let (base, vbase) = (cells.len() as u32, vertices.len() as u32);
            let moved = |c: Cell| match c {
                Cell::Branch(children) => Cell::Branch(children.map(|i| i + base)),
                Cell::Leaf { vertex, inside } => Cell::Leaf { vertex: vertex + vbase, inside },
                empty => empty,
            };
            cells.extend(brick.cells.iter().map(|&c| moved(c)));
            cells[slot as usize] = moved(brick.cells[brick.root as usize]);
            vertices.extend(brick.vertices);
        }
        let mut contour = Contour { cells: &cells, quads: Vec::new() };
        contour.cell((root, 0));
        let chunks: Vec<&[[u32; 4]]> = contour.quads.chunks(4096).collect();
        let triangles: Vec<Vec<[u32; 3]>> = rrender_model::par_map(&chunks, |chunk| {
            let mut out = Vec::with_capacity(2 * chunk.len());
            for q in chunk.iter() {
                let mut ring: Vec<u32> = Vec::with_capacity(4);
                for &v in q {
                    if ring.last() != Some(&v) && ring.first() != Some(&v) {
                        ring.push(v);
                    }
                }
                match ring.len() {
                    3 => out.push([ring[0], ring[1], ring[2]]),
                    4 => {
                        let p: Vec<Vec3> = ring.iter().map(|&i| vertices[i as usize]).collect();
                        let facing = (p[2] - p[0]).cross(p[3] - p[1]);
                        let folds = |a: usize, b: usize, c: usize| (p[b] - p[a]).cross(p[c] - p[a]).dot(facing) < 0.0;
                        let fold02 = folds(0, 1, 2) || folds(0, 2, 3);
                        let fold13 = folds(0, 1, 3) || folds(1, 2, 3);
                        let across = |a: usize, b: usize| sdf.eval(0.5 * (p[a] + p[b])).abs();
                        if fold13 && !fold02 || fold02 == fold13 && across(0, 2) <= across(1, 3) {
                            out.extend([[ring[0], ring[1], ring[2]], [ring[0], ring[2], ring[3]]]);
                        } else {
                            out.extend([[ring[0], ring[1], ring[3]], [ring[1], ring[2], ring[3]]]);
                        }
                    }
                    _ => {}
                }
            }
            out
        });
        let mut shape = Shape::new();
        let mut index = vec![[u32::MAX; 3]; vertices.len()];
        for t in triangles.into_iter().flatten() {
            let [a, b, c] = t.map(|i| vertices[i as usize]);
            let n = (b - a).cross(c - a).abs();
            let axis = if n.x >= n.y && n.x >= n.z {
                0
            } else if n.y >= n.z {
                1
            } else {
                2
            };
            let ids = t.map(|i| {
                let slot = &mut index[i as usize][axis];
                if *slot == u32::MAX {
                    let p = vertices[i as usize];
                    let uv = match axis {
                        0 => Vec2::new(p.z, p.y),
                        1 => Vec2::new(p.x, p.z),
                        _ => Vec2::new(p.x, p.y),
                    };
                    *slot = shape.vertex(p, uv);
                }
                *slot
            });
            shape.triangle(ids[0], ids[1], ids[2]);
        }
        shape
    }
}

#[cfg(test)]
mod tests {
    use std::f32::consts::PI;

    use super::*;

    const MM: f32 = 0.001;

    fn edges(shape: &Shape) -> (usize, usize) {
        let mut ids: HashMap<glam::IVec3, u32> = HashMap::new();
        let welded: Vec<u32> = shape
            .positions
            .iter()
            .map(|p| {
                let n = ids.len() as u32;
                *ids.entry((*p * 1.0e7).round().as_ivec3()).or_insert(n)
            })
            .collect();
        let mut directed: HashMap<(u32, u32), i32> = HashMap::new();
        for t in shape.indices.as_chunks::<3>().0 {
            let w = t.map(|i| welded[i as usize]);
            if w[0] == w[1] || w[1] == w[2] || w[2] == w[0] {
                continue;
            }
            for k in 0..3 {
                *directed.entry((welded[t[k] as usize], welded[t[(k + 1) % 3] as usize])).or_default() += 1;
            }
        }
        let open = directed.iter().filter(|&(&(a, b), &n)| directed.get(&(b, a)) != Some(&n)).count();
        let shared = directed.values().filter(|&&n| n > 1).count();
        (open, shared)
    }

    fn folded(shape: &Shape, sdf: &Sdf, cell: f32) -> (f32, f32) {
        let mut area = (0.0, 0.0);
        for t in shape.indices.as_chunks::<3>().0 {
            let [a, b, c] = t.map(|i| shape.positions[i as usize]);
            let n = (b - a).cross(c - a);
            area.1 += 0.5 * n.length();
            if n.length() > 1e-14 && n.dot(sdf.gradient((a + b + c) / 3.0, 0.01 * cell)) < 0.0 {
                area.0 += 0.5 * n.length();
            }
        }
        area
    }

    fn assert_volume(sdf: &Sdf, cell: f32, expect: f32, tolerance: f32, what: &str) {
        let shape = sdf.mesh(cell);
        let v = shape.signed_volume();
        let (open, shared) = edges(&shape);
        assert_eq!(open, 0, "{what}: not closed");
        assert!(shared * 100 <= shape.triangle_count(), "{what}: {shared} edges of more than two triangles");
        assert!((v / expect - 1.0).abs() < tolerance, "{what}: volume {v} vs {expect}");
    }

    #[test]
    fn primitives_mesh_closed_with_their_volume() {
        let h = 0.5 * MM;
        assert_volume(&Sdf::sphere(Vec3::new(1.0, 2.0, 3.0) * MM, 20.0 * MM), h, 4.0 / 3.0 * PI * (0.02f32).powi(3), 0.005, "sphere");
        let size = Vec3::new(40.0, 30.0, 20.0) * MM;
        assert_volume(&Sdf::cuboid(-0.5 * size, 0.5 * size), h, size.element_product(), 1e-3, "box");
        let r = 4.0 * MM;
        let core = size - 2.0 * r;
        let rounded = core.element_product()
            + 2.0 * r * (core.x * core.y + core.y * core.z + core.z * core.x)
            + PI * r * r * core.element_sum()
            + 4.0 / 3.0 * PI * r * r * r;
        assert_volume(&Sdf::rounded_box(Vec3::ZERO, size, r), h, rounded, 0.005, "rounded box");
        let (a, b) = (Vec3::new(-10.0, -12.0, 5.0) * MM, Vec3::new(15.0, 20.0, -8.0) * MM);
        assert_volume(&Sdf::cylinder(a, b, 8.0 * MM), h, PI * 64e-6 * a.distance(b), 0.005, "slanted cylinder");
        assert_volume(&Sdf::cone(a, b, 8.0 * MM, 3.0 * MM), h, PI / 3.0 * a.distance(b) * (64.0 + 24.0 + 9.0) * 1e-6, 0.01, "cone");
        assert_volume(
            &Sdf::torus(Vec3::ZERO, Vec3::new(1.0, 1.0, 0.0), 20.0 * MM, 5.0 * MM),
            h,
            2.0 * PI * PI * 0.02 * 25e-6,
            0.01,
            "torus",
        );
        let outline =
            Sdf2::polygon(&[Vec2::new(0.0, 0.0), Vec2::new(30.0, 0.0), Vec2::new(30.0, 10.0), Vec2::new(10.0, 25.0)].map(|p| p * MM));
        assert_volume(&Sdf::extrude(outline, Axis::Z, 0.0, 12.0 * MM), h, 475e-6 * 0.012, 0.005, "prism");
    }

    #[test]
    fn booleans_keep_their_volume() {
        let h = 0.5 * MM;
        let size = Vec3::new(40.0, 30.0, 20.0) * MM;
        let block = Sdf::cuboid(-0.5 * size, 0.5 * size);
        let (r, rb) = (5.0 * MM, 4.0 * MM);
        let cross = Sdf::cylinder(Vec3::new(-30.0, 0.0, 0.0) * MM, Vec3::new(30.0, 0.0, 0.0) * MM, r);
        let bore = Sdf::cylinder(Vec3::new(10.0, 6.0, 0.0) * MM, Vec3::new(10.0, 20.0, 0.0) * MM, rb);
        let expect = size.element_product() - PI * r * r * size.x - PI * rb * rb * 0.009;
        assert_volume(&(block.clone() - cross - bore), h, expect, 0.005, "block with cross hole and bore");
        let other = Sdf::cuboid(Vec3::ZERO, size);
        assert_volume(&(block.clone() | other.clone()), h, 2.0 * size.element_product() - 0.125 * size.element_product(), 1e-3, "union");
        assert_volume(&(block & other), h, 0.125 * size.element_product(), 1e-3, "intersection");
        let fin = Sdf::cuboid(Vec3::new(-30.0, 0.0, 0.0) * MM, Vec3::new(-28.0, 10.0, 20.0) * MM);
        assert_volume(&fin.clone().repeat(Vec3::X * 6.0 * MM, 7), h, 7.0 * 400e-9, 2e-3, "row");
        let spoke = Sdf::cuboid(Vec3::new(10.0, 0.0, -1.0) * MM, Vec3::new(30.0, 5.0, 1.0) * MM);
        assert_volume(&spoke.polar(5), h, 5.0 * 200e-9, 2e-3, "star");
        let (f, len) = (3.0 * MM, 16.0 * MM);
        let plate = Sdf::cuboid(Vec3::new(-20.0, 0.0, -10.0) * MM, Vec3::new(20.0, 5.0, 10.0) * MM);
        let wall = Sdf::cuboid(Vec3::new(-2.5, 4.0, -10.0) * MM, Vec3::new(2.5, 20.0, 10.0) * MM);
        let slab = Sdf::cuboid(Vec3::new(-30.0, -10.0, -8.0) * MM, Vec3::new(30.0, 30.0, 8.0) * MM);
        let section = 40.0 * 5.0 * 1e-6 + 5.0 * 15.0 * 1e-6 + 2.0 * (1.0 - PI / 4.0) * f * f;
        assert_volume(&(plate.smooth_union(wall, f) & slab), 0.25 * MM, section * len, 0.005, "fillets");
    }

    #[test]
    fn fillets_are_circular_arcs_of_their_radius() {
        let r = 2.0 * MM;
        let corner = Sdf::half_space(Vec3::X, 0.0).smooth_union(Sdf::half_space(Vec3::Y, 0.0), r);
        let d = r - r / 2f32.sqrt();
        assert!(corner.eval(Vec3::new(d, d, 0.0)).abs() < 1e-7, "{}", corner.eval(Vec3::new(d, d, 0.0)));
        for k in 0..=8 {
            let a = 0.5 * PI * k as f32 / 8.0;
            let p = Vec3::new(r - r * a.cos(), r - r * a.sin(), 0.0);
            assert!(corner.eval(p).abs() < 1e-7, "{k}: {}", corner.eval(p));
        }
    }

    fn off_faces(shape: &Shape, faces: &[Vec3], degrees: f32) -> (f32, f32) {
        let mut area = (0.0, 0.0);
        for t in shape.indices.as_chunks::<3>().0 {
            let [a, b, c] = t.map(|i| shape.positions[i as usize]);
            let n = (b - a).cross(c - a);
            area.1 += 0.5 * n.length();
            if faces.iter().all(|f| f.dot(n.normalize()) < degrees.to_radians().cos()) {
                area.0 += 0.5 * n.length();
            }
        }
        area
    }

    #[test]
    fn sharp_edges_and_flat_faces_survive() {
        let h = 0.5 * MM;
        let size = Vec3::new(40.0, 25.0, 15.0) * MM;
        let block = Sdf::cuboid(-0.5 * size + 0.123 * MM, 0.5 * size + 0.123 * MM);
        let shape = block.mesh(h);
        assert_eq!(edges(&shape), (0, 0));
        let worst = shape.positions.iter().map(|&p| block.eval(p).abs()).fold(0.0, f32::max);
        assert!(worst < 0.005 * h, "aligned: a vertex {} cells off", worst / h);
        assert_eq!(off_faces(&shape, &Vec3::AXES.iter().flat_map(|&a| [a, -a]).collect::<Vec<_>>(), 0.1).0, 0.0);
        let rotation = Quat::from_euler(glam::EulerRot::XYZ, 0.3, 0.7, -0.2);
        let block = Sdf::cuboid(-0.5 * size, 0.5 * size).rotate(rotation);
        let shape = block.mesh(h);
        let (open, shared) = edges(&shape);
        assert!(open == 0 && shared * 100 <= shape.triangle_count(), "{open} open, {shared} shared edges");
        let corners: Vec<Vec3> = CORNERS.iter().map(|c| rotation * ((c.as_vec3() - 0.5) * size)).collect();
        for &p in &shape.positions {
            let near = corners.iter().any(|c| c.distance(p) < 1.5 * h);
            let off = block.eval(p).abs() / h;
            assert!(off < if near { 0.35 } else { 0.05 }, "a vertex {off} cells off the surface");
        }
        let faces: Vec<Vec3> = (0..6).map(|f| rotation * Vec3::AXES[f / 2] * if f % 2 == 0 { 1.0 } else { -1.0 }).collect();
        let (bevels, area) = off_faces(&shape, &faces, 3.0);
        let (tilted, _) = off_faces(&shape, &faces, 0.5);
        assert!(bevels < 0.01 * area && tilted < 0.012 * area);
        let sphere = Sdf::sphere(Vec3::ZERO, 10.0 * MM).mesh(h).mesh(crate::mesh::CREASE);
        assert!(sphere.positions.iter().zip(&sphere.normals).all(|(p, n)| p.normalize().dot(*n) > 0.999));
    }

    fn housing(wall: f32) -> Sdf {
        let size = Vec3::new(150.0, 60.0, 100.0) * MM;
        let shell = Sdf::rounded_box(Vec3::new(0.0, 0.5 * size.y, 0.0), size, 6.0 * MM).shell(wall)
            - Sdf::half_space(Vec3::NEG_Y, -(size.y - 8.0 * MM));
        let floor = 0.9 * wall;
        let end = 0.5 * size.z - 0.9 * wall;
        let rib = Sdf::cuboid(Vec3::new(-0.6 * wall, floor, -end), Vec3::new(0.6 * wall, 25.0 * MM, end));
        let ribs = rib.translate(Vec3::new(-45.0, 0.0, 0.0) * MM).repeat(Vec3::new(15.0, 0.0, 0.0) * MM, 7);
        let boss_at = Vec3::new(65.0 * MM, floor, 40.0 * MM);
        let boss = Sdf::cylinder(boss_at, boss_at + Vec3::Y * 45.0 * MM, 4.0 * MM);
        let hole = Sdf::cylinder(boss_at + Vec3::Y * 4.0 * MM, boss_at + Vec3::Y * 46.0 * MM, 1.3 * MM);
        let bosses = boss.mirror(Vec3::X).mirror(Vec3::Z);
        let holes = hole.mirror(Vec3::X).mirror(Vec3::Z);
        shell.smooth_union(ribs | bosses, 1.0 * MM) - holes
    }

    #[test]
    fn thin_walls_stay_solid() {
        for (wall, cell) in [(1.5 * MM, 0.5 * MM), (2.5 * MM, 0.8 * MM)] {
            let sdf = housing(wall);
            let shape = sdf.mesh(cell);
            let (open, shared) = edges(&shape);
            let (folds, area) = folded(&shape, &sdf, cell);
            assert_eq!(open, 0, "{wall}: not closed");
            assert!(shared * 100 <= shape.triangle_count(), "{wall}: {shared} edges of more than two triangles");
            assert!(folds < 1e-6 * area, "{wall}: {folds} m² folded");
            let size = Vec3::new(150.0, 52.0, 100.0) * MM;
            let walls = size.element_product() - (size.x - 2.0 * wall) * (size.y - wall) * (size.z - 2.0 * wall);
            let v = shape.signed_volume();
            assert!(v > 0.9 * walls && v < 1.6 * walls, "{wall}: {v} vs walls {walls}");
        }
    }

    #[test]
    fn hulls_cover_the_solid() {
        let sdf = housing(2.0 * MM);
        let hulls = sdf.hulls(12);
        assert!(!hulls.is_empty() && hulls.len() <= 12);
        assert!(hulls.iter().all(|h| h.len() >= 4 && h.len() <= HULL_POINTS));
        let b = sdf.mesh(1.0 * MM).bounds();
        let covered = hulls.iter().flatten().fold(Aabb::EMPTY, |c, &p| c.grow(p));
        assert!(covered.min.cmple(b.min + 1e-3).all() && covered.max.cmpge(b.max - 1e-3).all(), "{covered:?} of {b:?}");
        assert!(covered.min.cmpge(b.min - 2e-3).all() && covered.max.cmple(b.max + 2e-3).all(), "{covered:?} of {b:?}");
        let inside = Vec3::new(0.0, 45.0 * MM, 0.0);
        let near = |h: &Hull| Aabb::from_points(h);
        assert!(hulls.iter().all(|h| {
            let hb = near(h);
            !(hb.min.cmple(inside).all() && hb.max.cmpge(inside).all())
        }));
    }

    #[test]
    fn drafted_extrusions_narrow_from_their_start_whichever_way_they_run() {
        let (half, length, angle) = (20.0 * MM, 50.0 * MM, 5f32.to_radians());
        let outline = || Sdf2::rect(Vec2::ZERO, Vec2::splat(2.0 * half), 0.0);
        let narrowed = half - length * angle.tan();
        for (from, to) in [(0.0, length), (length, 0.0), (-10.0 * MM, -10.0 * MM - length)] {
            let sdf = Sdf::extrude_drafted(outline(), Axis::Y, from, to, angle);
            let wall = |y: f32, x: f32| sdf.eval(Vec3::new(x, y, 0.0));
            let (start, end) = (from + 0.02 * (to - from), to - 0.02 * (to - from));
            assert!(wall(start, half - 0.2 * MM) < 0.0 && wall(start, half + 0.1 * MM) > 0.0, "{from}..{to}: full size at the start");
            assert!(wall(end, narrowed - 0.2 * MM) < 0.0 && wall(end, narrowed + 0.3 * MM) > 0.0, "{from}..{to}: narrow at the end");
            let widened = Sdf::extrude_drafted(outline(), Axis::Y, from, to, -angle);
            assert!(widened.eval(Vec3::new(half + 0.9 * length * angle.tan(), end, 0.0)) < 0.0, "{from}..{to}: wide at the end");
            for sdf in [sdf, widened] {
                let b = expand(sdf.bounds(), 1e-6);
                let mut rng = rrender_model::Rng::new(4);
                for _ in 0..4000 {
                    let p = Vec3::new(rng.range(&(-0.04..0.04)), rng.range(&(-0.08..0.08)), rng.range(&(-0.04..0.04)));
                    assert!(sdf.eval(p) > 0.0 || box_distance(&b, p) <= 0.0, "{from}..{to}: solid at {p} is outside the bounds");
                }
            }
        }
        let volume =
            (2.0 * half).powi(2) * length - 4.0 * half * length * length * angle.tan() + 4.0 / 3.0 * length.powi(3) * angle.tan().powi(2);
        assert_volume(&Sdf::extrude_drafted(outline(), Axis::Y, length, 0.0, angle), 0.5 * MM, volume, 0.01, "downward draft");
    }

    #[test]
    fn complement_inverts_any_shape() {
        let ball = Sdf::sphere(Vec3::ZERO, 10.0 * MM);
        let outside = ball.clone().complement();
        for p in [Vec3::ZERO, Vec3::X * 9.0 * MM, Vec3::Y * 12.0 * MM, Vec3::splat(0.03)] {
            assert_eq!(outside.eval(p), -ball.eval(p));
            assert_eq!(outside.clone().complement().eval(p), ball.eval(p));
        }
        let plane = Sdf::half_space(Vec3::Y, 2.0 * MM);
        assert_eq!(plane.clone().complement().eval(Vec3::Y * 5.0 * MM), -plane.eval(Vec3::Y * 5.0 * MM));
        let slab = Sdf::cuboid(Vec3::splat(-20.0 * MM), Vec3::splat(20.0 * MM)) - outside;
        assert_volume(&slab, 0.5 * MM, 4.0 / 3.0 * PI * (0.01f32).powi(3), 0.01, "box minus everything but a ball");
    }

    #[test]
    fn pruning_keeps_values_near_the_point() {
        let sdf = housing(2.0 * MM);
        let mut rng = rrender_model::Rng::new(3);
        for _ in 0..200 {
            let c = Vec3::new(rng.range(&(-0.08..0.08)), rng.range(&(-0.01..0.07)), rng.range(&(-0.06..0.06)));
            let r = 0.004;
            let pruned = sdf.prune(c, r);
            for _ in 0..10 {
                let p = c + Vec3::new(rng.range(&(-1.0..1.0)), rng.range(&(-1.0..1.0)), rng.range(&(-1.0..1.0))).clamp_length_max(1.0) * r;
                assert!((pruned.eval(p) - sdf.eval(p)).abs() < 1e-7, "{c} {p}: {} vs {}", pruned.eval(p), sdf.eval(p));
            }
        }
    }
}
