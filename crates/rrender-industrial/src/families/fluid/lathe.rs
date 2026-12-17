use std::f32::consts::PI;

use glam::{Affine3A, Vec2, Vec3};

use crate::hull::{self, Hull};
use crate::mesh::{Corner, Shape, helical, polygon_radius, radial, rounded, segments_for};
use crate::metric;

pub fn up(y: f32) -> Affine3A {
    Affine3A::from_translation(Vec3::new(0.0, y, 0.0))
}

pub fn segments(radius: f32) -> u32 {
    segments_for(radius).div_ceil(24).max(2) * 24
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ThreadForm {
    Metric,
    Whitworth,
    Npt,
}

#[derive(Clone, Copy, Debug)]
pub struct Thread {
    pub form: ThreadForm,
    pub d: f32,
    pub pitch: f32,
    pub taper: f32,
    pub gauge_y: f32,
}

impl Thread {
    pub fn metric(d: f32, pitch: f32) -> Self {
        Self { form: ThreadForm::Metric, d: d * 0.001, pitch: pitch * 0.001, taper: 0.0, gauge_y: 0.0 }
    }

    pub fn depth(&self) -> f32 {
        let p = self.pitch.abs();
        match self.form {
            ThreadForm::Metric => metric::external_depth(p),
            ThreadForm::Whitworth => 0.6403 * p,
            ThreadForm::Npt => 0.8 * p,
        }
    }

    pub fn inner_depth(&self) -> f32 {
        if self.form == ThreadForm::Metric { metric::internal_depth(self.pitch.abs()) } else { self.depth() }
    }

    pub fn major(&self, y: f32) -> f32 {
        0.5 * self.d + self.taper * (y - self.gauge_y)
    }

    pub fn minor(&self, y: f32) -> f32 {
        self.major(y) - self.depth()
    }

    fn crest(&self, phase: f32) -> f32 {
        let u = (phase.rem_euclid(1.0) - 0.5).abs() * 2.0;
        match self.form {
            ThreadForm::Metric => metric::profile(phase, 0.0, 1.0),
            ThreadForm::Whitworth => 0.35 * u + 0.65 * (0.5 - 0.5 * (PI * u).cos()),
            ThreadForm::Npt => ((u - 0.04) / 0.92).clamp(0.0, 1.0),
        }
    }

    fn rows(&self) -> u32 {
        10
    }

    pub fn outside(&self, y0: f32, y1: f32, shape: impl Fn(f32, f32) -> f32) -> Shape {
        let depth = self.depth();
        helical(self.pitch, y0, y1, self.rows(), segments_for(0.5 * self.d), false, |phase, y| {
            shape(self.major(y) - depth * (1.0 - self.crest(phase)), y)
        })
    }

    pub fn inside(&self, y0: f32, y1: f32, shape: impl Fn(f32, f32) -> f32) -> Shape {
        let depth = self.inner_depth();
        helical(self.pitch, y0, y1, self.rows(), segments_for(0.5 * self.d), true, |phase, y| {
            shape(self.major(y) - depth * self.crest(phase), y)
        })
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Flats {
    pub sides: u32,
    pub apothem: f32,
    pub y0: f32,
    pub y1: f32,
    pub phase: f32,
    pub reach: f32,
}

#[derive(Clone, Copy, Debug)]
pub struct Ribs {
    pub ridges: u32,
    pub depth: f32,
    pub y0: f32,
    pub y1: f32,
    pub from: f32,
}

#[derive(Clone, Debug, Default)]
pub struct Lathe {
    runs: Vec<Vec<(Vec2, Corner)>>,
    flats: Vec<Flats>,
    ribs: Vec<Ribs>,
    cuts: Shape,
}

impl Lathe {
    pub fn at(x: f32, y: f32) -> Self {
        Self { runs: vec![vec![(Vec2::new(x, y), Corner::Sharp)]], ..Default::default() }
    }

    pub fn last(&self) -> Vec2 {
        self.runs.last().and_then(|r| r.last()).map_or(Vec2::ZERO, |p| p.0)
    }

    pub fn to(&mut self, x: f32, y: f32) -> &mut Self {
        self.corner(x, y, Corner::Sharp)
    }

    pub fn bevel(&mut self, x: f32, y: f32, c: f32) -> &mut Self {
        self.corner(x, y, Corner::Chamfer(c))
    }

    pub fn round(&mut self, x: f32, y: f32, r: f32) -> &mut Self {
        self.corner(x, y, Corner::Fillet(r))
    }

    pub fn corner(&mut self, x: f32, y: f32, corner: Corner) -> &mut Self {
        let p = Vec2::new(x, y);
        let run = self.runs.last_mut().expect("a run");
        if run.last().is_none_or(|q| q.0.distance(p) > 1e-7) {
            run.push((p, corner));
        }
        self
    }

    pub fn flats(&mut self, f: Flats) -> &mut Self {
        self.flats.push(f);
        self
    }

    pub fn ribs(&mut self, r: Ribs) -> &mut Self {
        self.ribs.push(r);
        self
    }

    pub fn polygon(&mut self, sides: u32, across: f32, y0: f32, y1: f32, chamfers: (bool, bool)) -> &mut Self {
        let corner = 0.5 * across / (PI / sides as f32).cos();
        let wide = corner * 1.02;
        let face = 0.5 * across * 0.95;
        let low = ((wide - face) * 30f32.to_radians().tan()).min(0.3 * (y1 - y0));
        if chamfers.0 {
            self.to(face, y0).to(wide, y0 + low);
        } else {
            self.to(wide, y0);
        }
        if chamfers.1 {
            self.to(wide, y1 - low).to(face, y1);
        } else {
            self.to(wide, y1);
        }
        self.flats(Flats { sides, apothem: 0.5 * across, y0, y1, phase: 0.0, reach: f32::INFINITY })
    }

    pub fn hex(&mut self, across: f32, y0: f32, y1: f32) -> &mut Self {
        self.polygon(6, across, y0, y1, (true, true))
    }

    pub fn cut(&mut self, shape: Shape, resume: Vec2) -> &mut Self {
        self.cuts.append(&shape);
        self.runs.push(vec![(resume, Corner::Sharp)]);
        self
    }

    pub fn male(&mut self, t: &Thread, base: f32, tip: f32) -> &mut Self {
        let p = t.pitch.abs();
        let low = t.minor(base) - 0.2 * p;
        let tip_r = t.minor(tip) - 0.15 * p;
        let shape = t.outside(base.min(tip), base.max(tip), |r, y| r.min(low + (y - base).abs()).min(tip_r + (tip - y).abs()));
        let (first, then) = if tip > base { ((low, base), (tip_r, tip)) } else { ((tip_r, tip), (low, base)) };
        self.to(first.0, first.1);
        self.cut(shape, Vec2::from(then))
    }

    pub fn female(&mut self, t: &Thread, mouth_y: f32, deep_y: f32, mouth_r: f32) -> &mut Self {
        let bottom = t.major(deep_y) - t.inner_depth() - 0.02 * t.pitch.abs();
        let shape = t
            .inside(mouth_y.min(deep_y), mouth_y.max(deep_y), |r, y| r.max(mouth_r - (y - mouth_y).abs()).min(bottom + (y - deep_y).abs()));
        let (first, then) = if mouth_y > deep_y { ((mouth_r, mouth_y), (bottom, deep_y)) } else { ((bottom, deep_y), (mouth_r, mouth_y)) };
        self.to(first.0, first.1);
        self.cut(shape, Vec2::from(then))
    }

    pub fn mouth(t: &Thread, y: f32) -> f32 {
        t.major(y) + 0.3 * t.pitch.abs()
    }

    pub fn drill(t: &Thread, y: f32) -> f32 {
        t.major(y) - t.inner_depth() - 0.02 * t.pitch.abs()
    }

    pub fn shape(&self, segments: u32) -> Shape {
        let mut s = self.cuts.clone();
        for run in &self.runs {
            if run.len() < 2 {
                continue;
            }
            let points: Vec<Vec2> = run.iter().map(|p| p.0).collect();
            let corners: Vec<Corner> = run.iter().map(|p| p.1).collect();
            let points = self.densified(&rounded(&points, &corners, false));
            s.append(&radial(points.len(), segments, false, |theta, i| self.clip(points[i], theta)));
        }
        s
    }

    fn clip(&self, p: Vec2, theta: f32) -> Vec2 {
        let mut x = p.x;
        for f in &self.flats {
            if p.y >= f.y0 - 1e-7 && p.y <= f.y1 + 1e-7 && p.x <= f.reach {
                let r = polygon_radius(f.sides, f.apothem, f.phase, theta);
                if r > 0.0 {
                    x = x.min(r);
                }
            }
        }
        for r in &self.ribs {
            if p.y >= r.y0 - 1e-7 && p.y <= r.y1 + 1e-7 && p.x >= r.from {
                x = ribbed(x, r.ridges, r.depth, theta);
            }
        }
        Vec2::new(x, p.y)
    }

    fn densified(&self, points: &[Vec2]) -> Vec<Vec2> {
        let mut out = Vec::with_capacity(points.len() * 2);
        for (i, &b) in points.iter().enumerate() {
            if i > 0 {
                let a = points[i - 1];
                let step = self
                    .flats
                    .iter()
                    .filter(|f| a.y.max(b.y) >= f.y0 - 1e-7 && a.y.min(b.y) <= f.y1 + 1e-7)
                    .filter(|f| a.x.max(b.x) > 0.75 * f.apothem && a.x.min(b.x) <= f.reach)
                    .map(|f| 0.08 * f.apothem)
                    .fold(f32::INFINITY, f32::min);
                if step.is_finite() {
                    let k = (a.distance(b) / step).ceil().max(1.0) as u32;
                    out.extend((1..k).map(|j| a.lerp(b, j as f32 / k as f32)));
                }
            }
            out.push(b);
        }
        out
    }
}

pub fn nut_lathe(sides: u32, across: f32, y0: f32, y1: f32, bore: f32) -> Lathe {
    let mut l = Lathe::at(bore, y0);
    l.polygon(sides, across, y0, y1, (true, true)).to(bore, y1).to(bore, y0);
    l
}

pub fn bands(shape: &Shape, cuts: &[f32]) -> Vec<Hull> {
    let dirs: Vec<Vec2> = (0..16).map(|k| Vec2::from_angle(2.0 * PI * k as f32 / 16.0)).collect();
    let widen = 1.0 / (PI / 16.0).cos();
    cuts.windows(2)
        .filter_map(|w| {
            let mut reach = [f32::MIN; 16];
            for p in shape.positions.iter().filter(|p| p.y >= w[0] - 1e-6 && p.y <= w[1] + 1e-6) {
                let q = Vec2::new(p.x, -p.z);
                for (r, d) in reach.iter_mut().zip(&dirs) {
                    *r = r.max(q.dot(*d));
                }
            }
            (reach[0] > f32::MIN).then(|| {
                [w[0], w[1]]
                    .iter()
                    .flat_map(|&y| dirs.iter().zip(reach).map(move |(d, r)| Vec3::new(d.x * r * widen, y, -d.y * r * widen)))
                    .collect()
            })
        })
        .collect()
}

pub fn tangent_bands(shape: &Shape, cuts: &[f32]) -> Vec<Hull> {
    let step = 2.0 * PI / 16.0;
    let dirs: Vec<Vec2> = (0..16).map(|k| Vec2::from_angle(step * k as f32)).collect();
    cuts.windows(2)
        .filter_map(|w| {
            let mut reach = [f32::MIN; 16];
            for p in shape.positions.iter().filter(|p| p.y >= w[0] - 1e-6 && p.y <= w[1] + 1e-6) {
                let q = Vec2::new(p.x, -p.z);
                for (r, d) in reach.iter_mut().zip(&dirs) {
                    *r = r.max(q.dot(*d));
                }
            }
            (reach[0] > f32::MIN).then(|| {
                let corners: Vec<Vec2> = (0..16)
                    .map(|k| {
                        let (a, b) = (dirs[k], dirs[(k + 1) % 16]);
                        let (ra, rb) = (reach[k], reach[(k + 1) % 16]);
                        Vec2::new(ra * b.y - rb * a.y, rb * a.x - ra * b.x) / step.sin()
                    })
                    .collect();
                [w[0], w[1]].iter().flat_map(|&y| corners.iter().map(move |c| Vec3::new(c.x, y, -c.y))).collect()
            })
        })
        .collect()
}

pub fn bands_at(shape: &Shape, cuts: &[f32], t: Affine3A) -> Vec<Hull> {
    bands(shape, cuts).iter().map(|h| hull::transformed(h, t)).collect()
}

pub fn ribbed(r: f32, ridges: u32, depth: f32, theta: f32) -> f32 {
    let u = (theta * ridges as f32 / (2.0 * PI)).rem_euclid(1.0);
    r - depth * (0.5 - 0.5 * (2.0 * PI * u).cos()).powf(0.6)
}
