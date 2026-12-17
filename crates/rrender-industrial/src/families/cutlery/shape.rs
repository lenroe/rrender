use std::f32::consts::PI;

use glam::Vec3;

use crate::detail::Detail;
use crate::hull::Hull;
use crate::mesh::{self, Shape};

pub const SMOOTH_CREASE: f32 = 75.0;

#[derive(Clone, Debug)]
pub struct Curve {
    x: Vec<f32>,
    y: Vec<f32>,
    slope: Vec<f32>,
}

impl Curve {
    pub fn new(points: &[(f32, f32)]) -> Self {
        let (mut x, mut y) = (Vec::with_capacity(points.len()), Vec::with_capacity(points.len()));
        for &(px, py) in points {
            if x.last().is_none_or(|&last| px > last + 1e-7) {
                x.push(px);
                y.push(py);
            }
        }
        let n = x.len();
        let delta: Vec<f32> = (0..n - 1).map(|i| (y[i + 1] - y[i]) / (x[i + 1] - x[i])).collect();
        let mut slope = vec![0.0; n];
        slope[0] = delta[0];
        slope[n - 1] = delta[n - 2];
        for i in 1..n - 1 {
            slope[i] = if delta[i - 1] * delta[i] <= 0.0 {
                0.0
            } else {
                let (h0, h1) = (x[i] - x[i - 1], x[i + 1] - x[i]);
                3.0 * (h0 + h1) / ((2.0 * h1 + h0) / delta[i - 1] + (h1 + 2.0 * h0) / delta[i])
            };
        }
        Self { x, y, slope }
    }

    pub fn at(&self, at: f32) -> f32 {
        let n = self.x.len();
        let t = at.clamp(self.x[0], self.x[n - 1]);
        let k = self.x.partition_point(|&v| v <= t).clamp(1, n - 1) - 1;
        let h = self.x[k + 1] - self.x[k];
        let u = (t - self.x[k]) / h;
        let (u2, u3) = (u * u, u * u * u);
        self.y[k] * (2.0 * u3 - 3.0 * u2 + 1.0)
            + h * self.slope[k] * (u3 - 2.0 * u2 + u)
            + self.y[k + 1] * (3.0 * u2 - 2.0 * u3)
            + h * self.slope[k + 1] * (u3 - u2)
    }
}

pub fn rounded_end(x: f32, length: f32, power: f32) -> f32 {
    if x >= length {
        return 1.0;
    }
    (1.0 - (1.0 - (x / length).max(0.0)).powf(power)).max(0.0).powf(1.0 / power)
}

pub fn mesh_density() -> f32 {
    if Detail::ambient().coarse() { 0.4 } else { 1.0 }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Ease {
    Even,
    Start,
    End,
    Both,
}

pub fn extend_span(out: &mut Vec<f32>, from: f32, to: f32, steps: usize, ease: Ease) {
    let steps = ((steps as f32 * mesh_density()) as usize).max(2);
    for k in 0..=steps {
        let t = k as f32 / steps as f32;
        let e = match ease {
            Ease::Even => t,
            Ease::Start => (0.5 * PI * t).sin() * 0.7 + t * 0.3,
            Ease::End => 1.0 - (0.5 * PI * (1.0 - t)).sin() * 0.7 - (1.0 - t) * 0.3,
            Ease::Both => 0.5 - 0.5 * (PI * t).cos(),
        };
        let x = from + (to - from) * e;
        if out.last().is_none_or(|&last| x > last + 1e-6) {
            out.push(x);
        }
    }
}

pub trait Surface {
    fn half_width(&self, x: f32) -> f32;
    fn center(&self, _x: f32) -> f32 {
        0.0
    }
    fn mid(&self, x: f32, z: f32) -> f32;
    fn thick(&self, x: f32, z: f32) -> f32;
    fn edge(&self, x: f32) -> f32;
    fn relief(&self, _x: f32, _z: f32) -> f32 {
        0.0
    }
    fn back_relief(&self, _x: f32, _z: f32) -> f32 {
        0.0
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Span {
    pub z0: f32,
    pub z1: f32,
    pub r0: f32,
    pub r1: f32,
}

impl Span {
    pub fn body(center: f32, half: f32, edge: f32) -> Self {
        let r = edge.min(half.max(0.0));
        Self { z0: center - half, z1: center + half, r0: r, r1: r }
    }
}

#[derive(Clone, Debug)]
pub struct Layout {
    pub columns: Vec<f32>,
    pub arc: usize,
}

impl Layout {
    pub fn new(top: usize, arc: usize, cluster: f32) -> Self {
        let top = ((top as f32 * mesh_density().sqrt()) as usize).max(3);
        Self { columns: clustered_columns(top, cluster), arc }
    }

    pub fn len(&self) -> usize {
        2 * self.columns.len() + 2 * (self.arc - 1)
    }

    pub fn is_empty(&self) -> bool {
        self.columns.is_empty()
    }
}

pub fn clustered_columns(n: usize, cluster: f32) -> Vec<f32> {
    (0..n)
        .map(|k| {
            let t = -1.0 + 2.0 * k as f32 / (n - 1) as f32;
            (1.0 - cluster) * t + cluster * (0.5 * PI * t).sin()
        })
        .collect()
}

pub fn ring(surface: &dyn Surface, x: f32, span: Span, layout: &Layout) -> Vec<Vec3> {
    let (lo, hi) = (span.z0 + span.r0, span.z1 - span.r1);
    let (lo, hi) = if lo < hi { (lo, hi) } else { (0.5 * (lo + hi), 0.5 * (lo + hi)) };
    let columns = &layout.columns;
    let mut out = Vec::with_capacity(layout.len());
    let top = |z: f32| surface.mid(x, z) + 0.5 * surface.thick(x, z) + surface.relief(x, z);
    let bottom = |z: f32| surface.mid(x, z) - 0.5 * surface.thick(x, z) + surface.back_relief(x, z);
    let at = |c: f32| lo + (hi - lo) * 0.5 * (c + 1.0);
    for &c in columns {
        let z = at(c);
        out.push(Vec3::new(x, top(z), z));
    }
    let arc = layout.arc;
    for m in 1..arc {
        let a = PI * m as f32 / arc as f32;
        let z = hi + span.r1 * a.sin();
        out.push(Vec3::new(x, surface.mid(x, z) + 0.5 * surface.thick(x, z) * a.cos(), z));
    }
    for &c in columns.iter().rev() {
        let z = at(c);
        out.push(Vec3::new(x, bottom(z), z));
    }
    for m in 1..arc {
        let a = PI - PI * m as f32 / arc as f32;
        let z = lo - span.r0 * a.sin();
        out.push(Vec3::new(x, surface.mid(x, z) + 0.5 * surface.thick(x, z) * a.cos(), z));
    }
    out
}

pub fn body_rows(surface: &dyn Surface, xs: &[f32], layout: &Layout) -> Vec<Vec<Vec3>> {
    xs.iter()
        .map(|&x| {
            let half = surface.half_width(x);
            ring(surface, x, Span::body(surface.center(x), half, surface.edge(x)), layout)
        })
        .collect()
}

pub fn skin(rows: &[Vec<Vec3>], cap_start: bool, cap_end: bool) -> Shape {
    let mut s = mesh::grid(rows, true);
    if cap_start {
        s.fan(&rows[0], true);
    }
    if cap_end {
        s.fan(&rows[rows.len() - 1], false);
    }
    s
}

pub fn hulls_of(rows: &[Vec<Vec3>], per: usize) -> Vec<Hull> {
    let per = per.max(1);
    let mut out = Vec::new();
    let mut start = 0;
    while start + 1 < rows.len() {
        let end = (start + per).min(rows.len() - 1);
        let points: Vec<Vec3> = rows[start..=end].iter().flat_map(|r| r.iter().step_by((r.len() / 8).max(1)).copied()).collect();
        out.push(points);
        start = end;
    }
    out
}

pub fn path_rows(path: &[Vec3], up: Vec3, section: impl Fn(usize) -> Vec<glam::Vec2>) -> Vec<Vec<Vec3>> {
    let n = path.len();
    (0..n)
        .map(|i| {
            let t = (path[(i + 1).min(n - 1)] - path[i.saturating_sub(1)]).normalize_or(Vec3::X);
            let a = (up - t * up.dot(t)).normalize_or(t.any_orthonormal_vector());
            let b = t.cross(a);
            section(i).into_iter().map(|s| path[i] + a * s.x + b * s.y).collect()
        })
        .collect()
}

pub fn pillow(half_width: f32, half_thick: f32, power: f32, sides: u32) -> Vec<glam::Vec2> {
    (0..sides)
        .map(|k| {
            let (s, c) = (std::f32::consts::TAU * k as f32 / sides as f32).sin_cos();
            glam::Vec2::new(half_width * c.signum() * c.abs().powf(2.0 / power), half_thick * s.signum() * s.abs().powf(2.0 / power))
        })
        .collect()
}
