use glam::{Affine3A, Mat3, Mat3A, Vec2, Vec3, Vec3A};

use crate::detail::Detail;
use crate::hull::{self, Hull};
use crate::mesh::{Shape, area2, cap, circle, circle_at, fillet_arc, helical, lathe, rect, revolve, segments_for, slot, xz};
use crate::metric::{self, Fit, MM, Metric};

#[derive(Clone, Copy, Debug)]
pub enum Step {
    Bore { r: f32, depth: f32 },
    Cone { r: f32, depth: f32 },
    Shoulder { r: f32 },
    Thread { d: f32, pitch: f32, depth: f32 },
}

#[derive(Clone, Debug)]
pub struct Bore {
    pub mouth: f32,
    pub steps: Vec<Step>,
}

fn edge_break(r: f32) -> f32 {
    (0.12 * r).clamp(0.2 * MM, 1.0 * MM)
}

impl Bore {
    pub fn new(mouth: f32) -> Self {
        Self { mouth, steps: Vec::new() }
    }

    pub fn then(mut self, step: Step) -> Self {
        self.steps.push(step);
        self
    }

    pub fn through(r: f32, depth: f32, chamfer: f32) -> Self {
        if chamfer > 0.0 {
            Self::new(r + chamfer).then(Step::Cone { r, depth: chamfer }).then(Step::Bore { r, depth: depth - chamfer })
        } else {
            Self::new(r).then(Step::Bore { r, depth })
        }
    }

    pub fn drilled(r: f32, depth: f32) -> Self {
        Self::through(r, depth, edge_break(r).min(0.3 * depth))
    }

    pub fn blind(r: f32, depth: f32, chamfer: f32) -> Self {
        let b = if chamfer > 0.0 { Self::new(r + chamfer).then(Step::Cone { r, depth: chamfer }) } else { Self::new(r) };
        b.then(Step::Bore { r, depth: depth - chamfer }).then(Step::Cone { r: 0.0, depth: 0.6 * r })
    }

    pub fn tapped(d: f32, pitch: f32, depth: f32) -> Self {
        let minor = metric::internal_minor(d, pitch);
        Self::new(0.55 * d)
            .then(Step::Thread { d, pitch, depth })
            .then(Step::Bore { r: minor, depth: 2.5 * pitch })
            .then(Step::Cone { r: 0.0, depth: minor * 0.6 })
    }

    pub fn tapped_through(d: f32, pitch: f32, depth: f32) -> Self {
        Self::new(0.55 * d).then(Step::Thread { d, pitch, depth })
    }

    pub fn tapped_for(screw: &Metric, depth: Option<f32>, through: f32) -> Self {
        let (d, pitch) = (screw.d * MM, screw.pitch * MM);
        match depth {
            Some(depth) if depth + 3.5 * pitch + d < through => Self::tapped(d, pitch, depth),
            _ => Self::tapped_through(d, pitch, through),
        }
    }

    pub fn counterbored(size: &Metric, thickness: f32) -> Self {
        let (cr, c) = (0.5 * size.counterbore().0, 0.3 * MM);
        let ct = Self::counterbore_depth(size, thickness);
        let r = 0.5 * size.clearance_hole(Fit::Medium);
        Self::new(cr + c)
            .then(Step::Cone { r: cr, depth: c })
            .then(Step::Bore { r: cr, depth: ct - c })
            .then(Step::Shoulder { r })
            .then(Step::Bore { r, depth: thickness - ct })
    }

    pub fn counterbore_mouth(size: &Metric) -> f32 {
        Self::counterbored(size, 1.0).mouth
    }

    pub fn counterbore_depth(size: &Metric, thickness: f32) -> f32 {
        size.counterbore().1.min(thickness - 1.0 * MM)
    }

    pub fn exit(&self) -> f32 {
        let mut r = self.mouth;
        for s in &self.steps {
            r = match *s {
                Step::Bore { r, .. } | Step::Cone { r, .. } | Step::Shoulder { r } => r,
                Step::Thread { d, pitch, .. } => metric::internal_minor(d, pitch),
            };
        }
        r
    }

    pub fn depth(&self) -> f32 {
        self.steps
            .iter()
            .map(|s| if let Step::Bore { depth, .. } | Step::Cone { depth, .. } | Step::Thread { depth, .. } = *s { depth } else { 0.0 })
            .sum()
    }

    pub fn shape(&self, segments: u32) -> Shape {
        let mut s = Shape::new();
        let mut profile = vec![Vec2::new(self.mouth, 0.0)];
        let flush = |s: &mut Shape, profile: &mut Vec<Vec2>| {
            if profile.len() > 1 {
                s.append(&revolve(profile, segments));
            }
            let last = *profile.last().expect("non-empty");
            profile.clear();
            profile.push(last);
        };
        for step in &self.steps {
            let at = *profile.last().expect("non-empty");
            match *step {
                Step::Bore { r, depth } => {
                    if (r - at.x).abs() > 1e-7 {
                        profile.push(Vec2::new(r, at.y));
                    }
                    profile.push(Vec2::new(r, at.y - depth));
                }
                Step::Cone { r, depth } => profile.push(Vec2::new(r, at.y - depth)),
                Step::Shoulder { r } => profile.push(Vec2::new(r, at.y)),
                Step::Thread { d, pitch, depth } => {
                    flush(&mut s, &mut profile);
                    let (y1, y0) = (at.y, at.y - depth);
                    let (major, minor) = (0.5 * d, metric::internal_minor(d, pitch));
                    let sink = at.x;
                    let rows = if Detail::ambient().coarse() { 3 } else { 8 };
                    s.append(&helical(pitch, y0, y1, rows, segments, true, |phase, y| {
                        let r = major + minor - metric::profile(phase, minor, major);
                        let fade = ((y - y0) / pitch).clamp(0.0, 1.0);
                        (minor + (r - minor) * fade).max(sink - (y1 - y))
                    }));
                    profile.clear();
                    profile.push(Vec2::new(minor, y0));
                }
            }
        }
        flush(&mut s, &mut profile);
        s
    }
}

pub fn thread_surface(m: &Metric, y0: f32, y1: f32, segments: u32) -> Shape {
    let (d, p) = (m.d * MM, m.pitch * MM);
    let major = 0.5 * d;
    let minor = major - metric::internal_depth(p);
    helical(p, y0, y1, 5, segments, true, |phase, _| major + minor - metric::profile(phase, minor, major))
}

pub fn bores(y: f32, up: bool, holes: &[(Vec2, &Bore)], segments: u32) -> (Vec<Vec<Vec2>>, Shape) {
    let mut rims = Vec::new();
    let mut s = Shape::new();
    let turn = if up { Affine3A::IDENTITY } else { Affine3A::from_rotation_x(std::f32::consts::PI) };
    for &(at, bore) in holes {
        rims.push(circle_at(at, bore.mouth, segments));
        s.append_at(&bore.shape(segments), Affine3A::from_translation(xz(at, y)) * turn);
    }
    (rims, s)
}

pub fn exits(holes: &[(Vec2, &Bore)], segments: u32) -> Vec<Vec<Vec2>> {
    holes.iter().filter(|(_, b)| b.exit() > 0.0).map(|&(at, b)| circle_at(at, b.exit(), segments)).collect()
}

#[derive(Clone, Debug)]
pub struct Feature {
    pub rim: Vec<Vec2>,
    pub surface: Shape,
    pub exit: Option<Vec<Vec3>>,
}

impl Feature {
    pub fn bore(bore: &Bore, at: Vec2, segments: u32) -> Self {
        let place = Affine3A::from_translation(xz(at, 0.0));
        let surface = bore.shape(segments).transformed(place);
        let exit = (bore.exit() > 0.0).then(|| circle(bore.exit(), segments).into_iter().map(|p| xz(p + at, -bore.depth())).collect());
        Self { rim: circle_at(at, bore.mouth, segments), surface, exit }
    }

    pub fn pocket(outline: &[Vec2], depth: f32, fillet: f32) -> Self {
        let f = fillet.min(0.5 * depth);
        let mut profile = Vec::new();
        if f > 0.0 {
            profile.extend(fillet_arc(Vec2::new(-f, -depth), Vec2::new(0.0, -depth + f), Vec2::new(-f, -depth + f), 4));
        } else {
            profile.push(Vec2::new(0.0, -depth));
        }
        profile.push(Vec2::new(0.0, 0.0));
        let mut plug = lathe(outline, &profile);
        plug.append(&cap(outline, -f, -depth, false, &[]));
        Self { rim: outline.to_vec(), surface: plug.flipped(), exit: None }
    }

    pub fn through(outline: &[Vec2], depth: f32) -> Self {
        let mut lp = outline.to_vec();
        if area2(&lp) > 0.0 {
            lp.reverse();
        }
        let rows: Vec<Vec<Vec3>> = [-depth, 0.0].iter().map(|&z| lp.iter().map(|p| p.extend(z)).collect()).collect();
        let wall = crate::mesh::grid(&rows, true).flipped();
        let surface = wall.transformed(Affine3A::from_mat3(Mat3::from_cols(Vec3::X, Vec3::NEG_Z, Vec3::Y)));
        let exit = lp.iter().map(|p| Vec3::new(p.x, -depth, -p.y)).collect();
        Self { rim: outline.to_vec(), surface, exit: Some(exit) }
    }
}

pub struct Block {
    pub size: Vec3,
    pub chamfer: f32,
    pub center: Vec3,
    features: [Vec<Feature>; 6],
    exits: [Vec<Vec<Vec2>>; 6],
}

impl Block {
    pub fn new(size: Vec3, chamfer: f32) -> Self {
        Self { size, chamfer, center: Vec3::ZERO, features: Default::default(), exits: Default::default() }
    }

    pub fn between(min: Vec3, max: Vec3, chamfer: f32) -> Self {
        Self { center: 0.5 * (min + max), ..Self::new(max - min, chamfer) }
    }

    pub fn axes(face: usize) -> (Vec3, Vec3, Vec3) {
        match face {
            0 => (Vec3::X, Vec3::NEG_Z, Vec3::Y),
            1 => (Vec3::NEG_X, Vec3::Z, Vec3::Y),
            2 => (Vec3::Y, Vec3::X, Vec3::NEG_Z),
            3 => (Vec3::NEG_Y, Vec3::X, Vec3::Z),
            4 => (Vec3::Z, Vec3::X, Vec3::Y),
            _ => (Vec3::NEG_Z, Vec3::NEG_X, Vec3::Y),
        }
    }

    pub fn half(&self, face: usize) -> Vec2 {
        let (_, a, b) = Self::axes(face);
        let h = 0.5 * self.size;
        Vec2::new(a.abs().dot(h), b.abs().dot(h))
    }

    pub fn local(&self, face: usize) -> Affine3A {
        let (n, a, b) = Self::axes(face);
        let origin = n * n.abs().dot(0.5 * self.size);
        Affine3A { matrix3: Mat3A::from_cols(a.into(), n.into(), (-b).into()), translation: Vec3A::from(origin) }
    }

    pub fn add(&mut self, face: usize, feature: Feature) {
        if let Some(exit) = &feature.exit {
            let to_block = self.local(face);
            let world: Vec<Vec3> = exit.iter().map(|&p| to_block.transform_point3(p)).collect();
            let c = world.iter().sum::<Vec3>() / world.len() as f32;
            let off = |i: usize| {
                let n = Self::axes(i).0;
                (n.dot(c) - n.abs().dot(0.5 * self.size)).abs()
            };
            let other = (0..6).min_by(|&i, &j| off(i).total_cmp(&off(j))).expect("six faces");
            let back = self.local(other).inverse();
            self.exits[other].push(
                world
                    .iter()
                    .map(|&p| {
                        let q = back.transform_point3(p);
                        Vec2::new(q.x, -q.z)
                    })
                    .collect(),
            );
        }
        self.features[face].push(feature);
    }

    pub fn depth(&self, face: usize) -> f32 {
        Self::axes(face).0.abs().dot(self.size)
    }

    pub fn at(&self, face: usize, p: Vec3) -> Vec2 {
        let (_, a, b) = Self::axes(face);
        let q = p - self.center;
        Vec2::new(q.dot(a), q.dot(b))
    }

    pub fn bore(&mut self, face: usize, p: Vec3, bore: &Bore) {
        let segments = segments_for(bore.mouth).clamp(24, 96) / 4 * 4;
        let at = self.at(face, p);
        self.add(face, Feature::bore(bore, at, segments));
    }

    pub fn drill(&mut self, face: usize, p: Vec3, d: f32) {
        let depth = self.depth(face);
        self.bore(face, p, &Bore::drilled(0.5 * d, depth));
    }

    pub fn seat(&mut self, face: usize, p: Vec3, seat: f32, seat_depth: f32, r: f32) {
        let depth = self.depth(face);
        let c = (0.04 * seat).clamp(0.3 * MM, 1.0 * MM);
        let cr = (0.1 * r).clamp(0.2 * MM, 0.8 * MM);
        self.bore(
            face,
            p,
            &Bore::new(seat + c)
                .then(Step::Cone { r: seat, depth: c })
                .then(Step::Bore { r: seat, depth: seat_depth - c })
                .then(Step::Shoulder { r: r + cr })
                .then(Step::Cone { r, depth: cr })
                .then(Step::Bore { r, depth: depth - seat_depth - cr }),
        );
    }

    pub fn counterbore(&mut self, face: usize, p: Vec3, screw: &Metric) {
        let depth = self.depth(face);
        self.bore(face, p, &Bore::counterbored(screw, depth));
    }

    pub fn clearance(&mut self, face: usize, p: Vec3, screw: &Metric) {
        self.drill(face, p, screw.clearance_hole(Fit::Medium));
    }

    pub fn tap(&mut self, face: usize, p: Vec3, screw: &Metric, depth: Option<f32>) {
        let through = self.depth(face);
        self.bore(face, p, &Bore::tapped_for(screw, depth, through));
    }

    pub fn slot(&mut self, face: usize, a: Vec3, b: Vec3, width: f32) {
        let (a, b) = (self.at(face, a), self.at(face, b));
        let depth = self.depth(face);
        self.add(face, Feature::through(&slot(a, b, 0.5 * width, 12), depth));
    }

    pub fn hull(&self) -> Hull {
        hull::cuboid(self.center - 0.5 * self.size, self.center + 0.5 * self.size)
    }

    pub fn shape(&self) -> Shape {
        let mut s = Shape::new();
        let h = 0.5 * self.size;
        let c = self.chamfer;
        for face in 0..6 {
            let half = self.half(face) - Vec2::splat(c);
            let holes: Vec<Vec<Vec2>> = self.features[face].iter().map(|f| f.rim.clone()).chain(self.exits[face].iter().cloned()).collect();
            let t = self.local(face);
            s.append(&cap(&rect(-half, half), 0.0, 0.0, true, &holes).transformed(t));
            for f in &self.features[face] {
                s.append_at(&f.surface, t);
            }
        }
        if c > 0.0 {
            let vertex = |sign: Vec3, axis: usize| {
                let mut p = sign * (h - Vec3::splat(c));
                p[axis] = sign[axis] * h[axis];
                p
            };
            let tri = |a: Vec3, b: Vec3, d: Vec3, out: Vec3, s: &mut Shape| {
                let (a, b) = if (b - a).cross(d - a).dot(out) < 0.0 { (b, a) } else { (a, b) };
                let i = s.vertex(a, Vec2::new(a.x + a.z, a.y));
                let j = s.vertex(b, Vec2::new(b.x + b.z, b.y));
                let k = s.vertex(d, Vec2::new(d.x + d.z, d.y));
                s.triangle(i, j, k);
            };
            for corner in 0..8 {
                let sign = Vec3::new(
                    if corner & 1 == 0 { -1.0 } else { 1.0 },
                    if corner & 2 == 0 { -1.0 } else { 1.0 },
                    if corner & 4 == 0 { -1.0 } else { 1.0 },
                );
                tri(vertex(sign, 0), vertex(sign, 1), vertex(sign, 2), sign, &mut s);
                for axis in 0..3 {
                    if sign[axis] > 0.0 {
                        continue;
                    }
                    let mut far = sign;
                    far[axis] = 1.0;
                    let (p, q) = ((axis + 1) % 3, (axis + 2) % 3);
                    let mut out = sign;
                    out[axis] = 0.0;
                    let quad = [vertex(sign, p), vertex(sign, q), vertex(far, q), vertex(far, p)];
                    tri(quad[0], quad[1], quad[2], out, &mut s);
                    tri(quad[0], quad[2], quad[3], out, &mut s);
                }
            }
        }
        if self.center == Vec3::ZERO { s } else { s.transformed(Affine3A::from_translation(self.center)) }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn blocks_with_holes_are_closed() {
        let mut block = Block::new(Vec3::new(0.06, 0.04, 0.05), 0.001);
        block.add(2, Feature::bore(&Bore::tapped(0.008, 0.00125, 0.012), Vec2::new(0.01, 0.0), 32));
        block.add(4, Feature::bore(&Bore::blind(0.004, 0.02, 0.0), Vec2::ZERO, 24));
        let m = Metric::of(6.0);
        block.add(2, Feature::bore(&Bore::counterbored(m, 0.04), Vec2::new(-0.015, 0.0), 24));
        block.add(0, Feature::pocket(&crate::mesh::rounded_rect(Vec2::new(0.02, 0.02), 0.004), 0.005, 0.002));
        let v = block.shape().signed_volume();
        assert!(v > 0.9 * 0.06 * 0.04 * 0.05 && v < 0.06 * 0.04 * 0.05, "{v}");
        let mut plate = Block::between(Vec3::new(0.1, 0.0, 0.0), Vec3::new(0.16, 0.01, 0.04), 0.0005);
        plate.drill(2, Vec3::new(0.12, 0.01, 0.02), 0.006);
        plate.slot(2, Vec3::new(0.135, 0.01, 0.01), Vec3::new(0.145, 0.01, 0.01), 0.005);
        let v = plate.shape().signed_volume();
        let solid = 0.06 * 0.01 * 0.04;
        assert!(v > 0.95 * solid && v < solid, "{v}");
        assert!((plate.shape().bounds().min - Vec3::new(0.1, 0.0, 0.0)).length() < 1e-6);
    }

    #[test]
    fn counterbores_seat_the_head_as_din_974_sinks_it() {
        let m6 = Metric::of(6.0);
        let b = Bore::counterbored(m6, 0.02);
        assert!((b.depth() - 0.02).abs() < 1e-6 && (b.exit() - 0.0033).abs() < 1e-6);
        assert!((Bore::counterbore_depth(m6, 0.02) - 0.0064).abs() < 1e-6);
        assert!((Bore::counterbore_depth(m6, 0.006) - 0.005).abs() < 1e-6);
    }

    #[test]
    fn holes_in_a_face_turned_down_open_upward() {
        let bore = Bore::drilled(0.003, 0.01);
        let (rims, s) = bores(0.0, false, &[(Vec2::new(0.02, 0.0), &bore)], 24);
        assert_eq!(rims.len(), 1);
        let b = s.bounds();
        assert!(b.min.y > -1e-6 && (b.max.y - 0.01).abs() < 1e-6, "{b:?}");
    }
}
