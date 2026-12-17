use std::f32::consts::{FRAC_PI_2, PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::build::{extrude, flat_face};
use super::clearance;
use super::spec::{BoltHole, Finish};
use crate::families::fluid::{CETOP, Cetop, PIPES, Pipe, Port};
use crate::finish::{self, Grain};
use crate::hole::{Block, Bore, Feature, Step};
use crate::mesh::{Corner, LAY_FLAT, Shape, circle, revolve, revolve_closed, rounded, rounded_rect, segments_for};
use crate::metric::{Fit, MM, Metric};
use crate::{Part, hull, metric};

struct Layout {
    half: Vec2,
    taken: Vec<(Vec2, Vec2)>,
}

impl Layout {
    fn new(half: Vec2) -> Self {
        Self { half, taken: Vec::new() }
    }

    fn take(&mut self, at: Vec2, extent: Vec2, margin: f32) -> bool {
        let e = extent + Vec2::splat(margin);
        if (at.abs() + e).cmpgt(self.half).any() {
            return false;
        }
        if self.taken.iter().any(|(c, h)| ((*c - at).abs() - (*h + e)).cmplt(Vec2::ZERO).all()) {
            return false;
        }
        self.taken.push((at, extent));
        true
    }

    fn place(&mut self, rng: &mut Rng, extent: Vec2, margin: f32) -> Option<Vec2> {
        for _ in 0..40 {
            let room = (self.half - extent - Vec2::splat(margin)).max(Vec2::ZERO);
            let at = Vec2::new(rng.range(&(-room.x..room.x)), rng.range(&(-room.y..room.y)));
            if self.take(at, extent, margin) {
                return Some(at);
            }
        }
        None
    }
}

fn tap_size(rng: &mut Rng, max: f32) -> &'static metric::Metric {
    metric::sample_size(rng, 3.0, max.clamp(3.0, 12.0))
}

fn top_face(p: Vec2) -> Vec2 {
    Vec2::new(p.x, -p.y)
}

#[derive(Clone, Debug, PartialEq)]
pub enum Machining {
    Counterbored { at: Vec2, size: &'static Metric },
    Tapped { at: Vec2, size: &'static Metric, depth: f32 },
    Through { at: Vec2, d: f32 },
    Dowel { at: Vec2, d: f32, depth: f32 },
    Pocket { at: Vec2, size: Vec2, radius: f32, depth: f32, fillet: f32 },
}

impl Machining {
    pub fn at(&self) -> Vec2 {
        match *self {
            Machining::Counterbored { at, .. }
            | Machining::Tapped { at, .. }
            | Machining::Through { at, .. }
            | Machining::Dowel { at, .. }
            | Machining::Pocket { at, .. } => at,
        }
    }

    fn feature(&self, thickness: f32, face: impl Fn(Vec2) -> Vec2) -> Feature {
        match *self {
            Machining::Counterbored { at, size } => Feature::bore(&Bore::counterbored(size, thickness), face(at), 32),
            Machining::Tapped { at, size, depth } => Feature::bore(&Bore::tapped(size.d * MM, size.pitch * MM, depth), face(at), 24),
            Machining::Through { at, d } => Feature::bore(&Bore::through(0.5 * d, thickness, 0.3 * MM), face(at), 24),
            Machining::Dowel { at, d, depth } => Feature::bore(&Bore::blind(0.5 * d, depth, 0.3 * MM), face(at), 24),
            Machining::Pocket { at, size, radius, depth, fillet } => {
                let c = face(at);
                let outline: Vec<Vec2> = rounded_rect(size, radius).into_iter().map(|p| p + c).collect();
                Feature::pocket(&outline, depth, fillet)
            }
        }
    }

    fn mapped(&self, f: impl Fn(Vec2) -> Vec2, quarter: bool) -> Self {
        let mut m = self.clone();
        match &mut m {
            Machining::Counterbored { at, .. }
            | Machining::Tapped { at, .. }
            | Machining::Through { at, .. }
            | Machining::Dowel { at, .. } => *at = f(*at),
            Machining::Pocket { at, size, .. } => {
                *at = f(*at);
                if quarter {
                    *size = Vec2::new(size.y, size.x);
                }
            }
        }
        m
    }

    fn matches(&self, other: &Machining) -> bool {
        let near = |a: Vec2, b: Vec2| a.distance(b) < 1e-6;
        let same = |a: f32, b: f32| (a - b).abs() < 1e-6;
        match (self, other) {
            (Machining::Counterbored { at, size }, Machining::Counterbored { at: a2, size: s2 }) => near(*at, *a2) && size.d == s2.d,
            (Machining::Tapped { at, size, depth }, Machining::Tapped { at: a2, size: s2, depth: d2 }) => {
                near(*at, *a2) && size.d == s2.d && same(*depth, *d2)
            }
            (Machining::Through { at, d }, Machining::Through { at: a2, d: d2 }) => near(*at, *a2) && same(*d, *d2),
            (Machining::Dowel { at, d, depth }, Machining::Dowel { at: a2, d: d2, depth: e2 }) => {
                near(*at, *a2) && same(*d, *d2) && same(*depth, *e2)
            }
            (
                Machining::Pocket { at, size, radius, depth, fillet },
                Machining::Pocket { at: a2, size: s2, radius: r2, depth: d2, fillet: f2 },
            ) => near(*at, *a2) && near(*size, *s2) && same(*radius, *r2) && same(*depth, *d2) && same(*fillet, *f2),
            _ => false,
        }
    }
}

fn maps_onto(from: &[Machining], to: &[Machining], f: impl Fn(Vec2) -> Vec2, quarter: bool) -> bool {
    from.len() == to.len() && from.iter().all(|m| to.iter().any(|o| o.matches(&m.mapped(&f, quarter))))
}

#[derive(Clone, Debug)]
pub struct BasePlate {
    pub width: f32,
    pub depth: f32,
    pub thickness: f32,
    pub chamfer: f32,
    pub finish: Finish,
    pub top: Vec<Machining>,
    pub bottom: Vec<Machining>,
}

impl BasePlate {
    pub fn new(width: f32, depth: f32, thickness: f32, screw: &'static Metric, rng: &mut Rng) -> Self {
        let finish = Self::sample_finish(rng);
        let mut plate = Self { width, depth, thickness, chamfer: 0.8 * MM, finish, top: Vec::new(), bottom: Vec::new() };
        let e = Bore::counterbore_mouth(screw) + 4.0 * MM;
        plate.top = plate.corners(e).into_iter().map(|at| Machining::Counterbored { at, size: screw }).collect();
        plate
    }

    pub fn corners(&self, e: f32) -> [Vec2; 4] {
        let h = Vec2::new(0.5 * self.width - e, 0.5 * self.depth - e);
        [Vec2::new(h.x, h.y), Vec2::new(-h.x, h.y), Vec2::new(-h.x, -h.y), Vec2::new(h.x, -h.y)]
    }

    fn sample_finish(rng: &mut Rng) -> Finish {
        let (alloy, material) = if rng.chance(0.35) {
            match rng.below(3) {
                0 => ("S355, black oxide", finish::black_oxide(rng)),
                _ => ("S355", finish::machined_steel(rng, Grain::V)),
            }
        } else if rng.chance(0.3) {
            let color = finish::anodize_color(rng);
            ("EN AW-6082, anodized", finish::anodized(rng, color))
        } else {
            ("EN AW-5083", finish::aluminium(rng, Grain::V))
        };
        Finish { name: alloy, material }
    }

    pub fn sample(rng: &mut Rng) -> Self {
        let w = rng.log_range(&(60.0..300.0)) * MM;
        let d = (w * rng.range(&(0.4..1.0))).max(40.0 * MM);
        let t = rng.range(&(8.0..30.0)) * MM;
        let finish = Self::sample_finish(rng);
        let chamfer = rng.range(&(0.4..1.2)) * MM;
        let mut plate = Self { width: w, depth: d, thickness: t, chamfer, finish, top: Vec::new(), bottom: Vec::new() };
        let half = Vec2::new(0.5 * w, 0.5 * d);
        let mut top = Layout::new(half);
        let screw = metric::sample_size(rng, 4.0, (t / MM / 2.0).clamp(4.0, 12.0));
        let cb = Bore::counterbored(screw, t);
        let e = cb.mouth + 4.0 * MM;
        for s in [Vec2::new(1.0, 1.0), Vec2::new(-1.0, 1.0), Vec2::new(-1.0, -1.0), Vec2::new(1.0, -1.0)] {
            let at = (half - Vec2::splat(e)) * s;
            top.take(at, Vec2::splat(cb.mouth), 0.0);
            plate.top.push(Machining::Counterbored { at: top_face(at), size: screw });
        }
        for _ in 0..rng.below(3) {
            let size = Vec2::new(rng.range(&(0.15..0.45)) * w, rng.range(&(0.15..0.45)) * d);
            let r = rng.range(&(2.0..8.0)) * MM;
            if size.min_element() < 2.5 * r + 4.0 * MM {
                continue;
            }
            if let Some(at) = top.place(rng, 0.5 * size, 5.0 * MM) {
                let depth = rng.range(&(0.2..0.6)) * t;
                let fillet = rng.range(&(0.0..0.8)) * r.min(depth);
                plate.top.push(Machining::Pocket { at: top_face(at), size, radius: r, depth, fillet });
            }
        }
        for _ in 0..rng.count(&(1..4)) {
            let size = tap_size(rng, t / MM / 1.8);
            let dd = size.d * MM;
            let depth = (2.0 * dd).min(t - 2.0 * MM) - 0.6 * dd;
            let mouth = 0.55 * dd;
            let spacing = Vec2::new(rng.range(&(3.0..12.0)), rng.range(&(3.0..12.0))) * dd;
            let row = rng.chance(0.4);
            let extent = if row { Vec2::new(1.5 * spacing.x, 0.0) } else { 0.5 * spacing } + Vec2::splat(mouth);
            if let Some(at) = top.place(rng, extent, 3.0 * MM) {
                let spots: Vec<Vec2> = if row {
                    (0..4).map(|k| at + Vec2::new((k as f32 - 1.5) * spacing.x, 0.0)).collect()
                } else {
                    [Vec2::new(-1.0, -1.0), Vec2::new(1.0, -1.0), Vec2::new(1.0, 1.0), Vec2::new(-1.0, 1.0)]
                        .iter()
                        .map(|s| at + 0.5 * spacing * *s)
                        .collect()
                };
                plate.top.extend(spots.into_iter().map(|s| Machining::Tapped { at: top_face(s), size, depth }));
            }
        }
        if rng.chance(0.6) {
            let r = 0.5 * *rng.choose(&[4.0, 5.0, 6.0, 8.0]) * MM;
            for _ in 0..2 {
                if let Some(at) = top.place(rng, Vec2::splat(r), 4.0 * MM) {
                    plate.top.push(Machining::Dowel { at: top_face(at), d: 2.0 * r, depth: (2.0 * r).max(0.5 * t) });
                }
            }
        }
        let mut bottom = Layout::new(half);
        for s in [Vec2::new(1.0, 1.0), Vec2::new(-1.0, 1.0), Vec2::new(-1.0, -1.0), Vec2::new(1.0, -1.0)] {
            let at = (half - Vec2::splat(e)) * s;
            bottom.take(Vec2::new(at.x, -at.y), Vec2::splat(cb.mouth), 0.0);
        }
        if rng.chance(0.5) {
            let size = tap_size(rng, t / MM / 2.0);
            let depth = (1.5 * size.d * MM).min(0.4 * t);
            for _ in 0..rng.count(&(2..5)) {
                if let Some(at) = bottom.place(rng, Vec2::splat(0.55 * size.d * MM), 4.0 * MM) {
                    plate.bottom.push(Machining::Tapped { at, size, depth });
                }
            }
        }
        plate
    }

    pub fn holes(&self) -> Vec<BoltHole> {
        let t = self.thickness;
        let faces = [(&self.top, t, Vec3::NEG_Y), (&self.bottom, 0.0, Vec3::Y)];
        let mut out = Vec::new();
        for (features, y, axis) in faces {
            for f in features {
                let at = f.at();
                let mouth = Vec3::new(at.x, y, at.y);
                out.push(match *f {
                    Machining::Counterbored { size, .. } => {
                        let head = Bore::counterbore_depth(size, t);
                        BoltHole { at: mouth + axis * head, axis, d: size.clearance_hole(Fit::Medium), depth: t - head, thread: None }
                    }
                    Machining::Tapped { size, depth, .. } => BoltHole { at: mouth, axis, d: size.d * MM, depth, thread: Some(size) },
                    Machining::Through { d, .. } => BoltHole { at: mouth, axis, d, depth: t, thread: None },
                    Machining::Dowel { d, depth, .. } => BoltHole { at: mouth, axis, d, depth, thread: None },
                    Machining::Pocket { .. } => continue,
                });
            }
        }
        out
    }

    pub fn build(&self, _rng: &mut Rng) -> Part {
        let (w, d, t) = (self.width, self.depth, self.thickness);
        let mut part = Part::new("base_plate", format!("base plate {:.0}×{:.0}×{:.0}, {}", w / MM, d / MM, t / MM, self.finish.name));
        let m = part.material(self.finish.material.clone());
        let mut plate = Block::new(Vec3::new(w, t, d), self.chamfer);
        for f in &self.top {
            plate.add(2, f.feature(t, top_face));
        }
        for f in &self.bottom {
            plate.add(3, f.feature(t, |p| p));
        }
        part.add(m, &plate.shape().transformed(Affine3A::from_translation(Vec3::Y * 0.5 * t)));
        part.hull(hull::cuboid(Vec3::new(-0.5 * w, 0.0, -0.5 * d), Vec3::new(0.5 * w, t, 0.5 * d)));
        let half_turn = |p: Vec2| -p;
        let quarter_turn = |p: Vec2| Vec2::new(p.y, -p.x);
        let invariant = |f: &dyn Fn(Vec2) -> Vec2, quarter: bool| {
            maps_onto(&self.top, &self.top, f, quarter) && maps_onto(&self.bottom, &self.bottom, f, quarter)
        };
        let n = if (w - d).abs() < 1e-6 && invariant(&quarter_turn, true) {
            4
        } else if invariant(&half_turn, false) {
            2
        } else {
            1
        };
        let mirror = |p: Vec2| Vec2::new(p.x, -p.y);
        let flips = maps_onto(&self.top, &self.bottom, mirror, false) && maps_onto(&self.bottom, &self.top, mirror, false);
        let symmetry = match (n, flips) {
            (1, false) => Symmetry::none(),
            (1, true) => Symmetry::dihedral(Vec3::Y, 1, Vec3::X),
            (n, false) => Symmetry::cyclic(Vec3::Y, n),
            (n, true) => Symmetry::dihedral(Vec3::Y, n, Vec3::X),
        };
        part.symmetry(symmetry.transformed(Affine3A::from_translation(Vec3::Y * 0.5 * t)));
        part
    }
}

pub fn base_plate(rng: &mut Rng) -> Part {
    BasePlate::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bspp {
    pub name: &'static str,
    pub d: f32,
    pub pitch: f32,
    pub spot: f32,
}

pub const BSPP: [Bspp; 4] =
    [bspp("G1/8", &PIPES[0], 19.0), bspp("G1/4", &PIPES[1], 25.0), bspp("G3/8", &PIPES[2], 28.0), bspp("G1/2", &PIPES[3], 34.0)];

const fn bspp(name: &'static str, pipe: &Pipe, spot: f32) -> Bspp {
    Bspp { name, d: pipe.g, pitch: 25.4 / pipe.g_tpi, spot }
}

fn socket_plug(collar: f32, height: f32, key: f32) -> Shape {
    let n = 48;
    let c = 0.4 * MM;
    let side = revolve(&[Vec2::new(collar, 0.0), Vec2::new(collar, height - c), Vec2::new(collar - c, height)], n);
    let hex: Vec<Vec2> = (0..6).map(|k| Vec2::from_angle(TAU * k as f32 / 6.0) * (0.5 * key / (PI / 6.0).cos())).collect();
    let mut s = side;
    let top = flat_face(&circle(collar - c, n), std::slice::from_ref(&hex), 0.0, true);
    s.append(&top.transformed(Affine3A::from_translation(Vec3::Y * height) * LAY_FLAT));
    s.append(&Feature::pocket(&hex, 0.6 * height + 0.5 * key, 0.0).surface.transformed(Affine3A::from_translation(Vec3::Y * height)));
    s
}

#[derive(Clone, Debug, PartialEq)]
pub struct ManifoldPort {
    pub face: usize,
    pub at: Vec2,
    pub thread: Bspp,
    pub plugged: bool,
}

const SPOT_DEPTH: f32 = 0.6 * MM;

const ISO_4401_03: &Cetop = &CETOP[0];

const ISO_4401_PIN: Vec2 = Vec2::new(12.75 * MM, 15.875 * MM);

#[derive(Clone, Debug)]
pub struct ManifoldBlock {
    pub size: Vec3,
    pub chamfer: f32,
    pub finish: Finish,
    pub plugs: Material,
    pub valve: bool,
    pub bolt: &'static Metric,
    pub mounting: Vec<Vec2>,
    pub ports: Vec<ManifoldPort>,
}

impl ManifoldBlock {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = Vec3::new(rng.range(&(50.0..160.0)), rng.range(&(30.0..80.0)), rng.range(&(40.0..120.0))) * MM;
        let steel = rng.chance(0.3);
        let (alloy, material) = if steel {
            if rng.chance(0.5) { ("C45, phosphated", finish::phosphated(rng)) } else { ("C45", finish::machined_steel(rng, Grain::V)) }
        } else if rng.chance(0.25) {
            ("EN AW-6082, anodized", finish::anodized(rng, None))
        } else {
            ("EN AW-6082", finish::aluminium(rng, Grain::V))
        };
        let valve = size.x > 75.0 * MM && size.z > 55.0 * MM && rng.chance(0.4);
        let plugs = if rng.chance(0.6) { finish::zinc_plated(rng) } else { finish::black_oxide(rng) };
        let chamfer = rng.range(&(0.5..1.5)) * MM;
        let block = Block::new(size, chamfer);
        let mut layouts: Vec<Layout> = (0..6).map(|f| Layout::new(block.half(f))).collect();
        if valve {
            layouts[2].take(Vec2::ZERO, Vec2::new(24.0, 19.0) * MM, 2.0 * MM);
        }
        let mut bolt = Metric::of(8.0);
        let mut mounting = Vec::new();
        if rng.chance(0.7) {
            bolt = metric::sample_size(rng, 6.0, 10.0);
            let r = 0.5 * clearance(bolt.d) * MM;
            let e = Vec2::new(0.5 * size.x - r - 6.0 * MM, 0.5 * size.z - r - 6.0 * MM);
            let spots: Vec<Vec2> = if rng.chance(0.5) {
                vec![Vec2::new(e.x, e.y), Vec2::new(-e.x, -e.y)]
            } else {
                vec![Vec2::new(e.x, e.y), Vec2::new(-e.x, e.y), Vec2::new(-e.x, -e.y), Vec2::new(e.x, -e.y)]
            };
            for at in spots {
                if layouts[2].take(at, Vec2::splat(r + 0.5 * MM), 1.0 * MM) {
                    layouts[3].take(Vec2::new(at.x, -at.y), Vec2::splat(r + 0.5 * MM), 1.0 * MM);
                    mounting.push(top_face(at));
                }
            }
        }
        let thick = size.min_element();
        let faces: Vec<usize> = if valve { vec![0, 1, 4, 5] } else { vec![0, 1, 2, 4, 5] };
        let mut ports = Vec::new();
        for &face in &faces {
            for _ in 0..rng.below(4) {
                let fits: Vec<&Bspp> =
                    BSPP.iter().filter(|p| p.spot * MM < 0.8 * block.half(face).min_element() * 2.0 && p.d * MM < 0.45 * thick).collect();
                if fits.is_empty() {
                    break;
                }
                let thread = **rng.choose(&fits);
                let Some(at) = layouts[face].place(rng, Vec2::splat(0.5 * thread.spot * MM), 2.0 * MM) else { continue };
                ports.push(ManifoldPort { face, at, thread, plugged: rng.chance(0.35) });
            }
        }
        Self { size, chamfer, finish: Finish { name: alloy, material }, plugs, valve, bolt, mounting, ports }
    }

    pub fn on_face(&self, face: usize, at: Vec2, depth: f32) -> (Vec3, Vec3) {
        let (n, a, b) = Block::axes(face);
        let center = n * n.abs().dot(0.5 * self.size) + Vec3::Y * 0.5 * self.size.y;
        (center + a * at.x + b * at.y - n * depth, n)
    }

    pub fn open_ports(&self) -> Vec<Port> {
        let mut out: Vec<Port> = self
            .ports
            .iter()
            .filter(|p| !p.plugged)
            .map(|p| {
                let (at, dir) = self.on_face(p.face, p.at, SPOT_DEPTH);
                Port { at, dir, name: p.thread.name.into(), d: p.thread.d * MM, male: false }
            })
            .collect();
        if self.valve {
            for (name, at) in ISO_4401_03.port_points() {
                let (at, dir) = self.on_face(2, top_face(at), 0.0);
                out.push(Port { at, dir, name: format!("ISO 4401-03 {name}"), d: 2.0 * ISO_4401_03.port_r * MM, male: false });
            }
        }
        out
    }

    pub fn holes(&self) -> Vec<BoltHole> {
        let top = self.size.y;
        let mut out: Vec<BoltHole> = self
            .mounting
            .iter()
            .map(|p| BoltHole { at: Vec3::new(p.x, top, p.y), axis: Vec3::NEG_Y, d: clearance(self.bolt.d) * MM, depth: top, thread: None })
            .collect();
        if self.valve {
            let bolt = ISO_4401_03.bolt_size();
            for b in ISO_4401_03.bolt_holes() {
                let (at, axis) = self.on_face(2, top_face(b), 0.0);
                out.push(BoltHole { at, axis: -axis, d: bolt.d * MM, depth: 10.0 * MM, thread: Some(bolt) });
            }
        }
        out
    }

    pub fn build(&self, _rng: &mut Rng) -> Part {
        let size = self.size;
        let mut part = Part::new(
            "hydraulic_manifold",
            format!(
                "manifold block {:.0}×{:.0}×{:.0}, {}{}",
                size.x / MM,
                size.z / MM,
                size.y / MM,
                self.finish.name,
                if self.valve { ", ISO 4401-03 interface" } else { "" }
            ),
        );
        let m = part.material(self.finish.material.clone());
        let plugs_m = part.material(self.plugs.clone());
        let mut block = Block::new(size, self.chamfer);
        let mut plugs = Shape::new();
        let lift = Affine3A::from_translation(Vec3::Y * 0.5 * size.y);
        if self.valve {
            let r = ISO_4401_03.port_r * MM;
            let port = Bore::new(r + 0.25 * MM)
                .then(Step::Cone { r, depth: 0.25 * MM })
                .then(Step::Bore { r, depth: 0.45 * size.y })
                .then(Step::Cone { r: 0.0, depth: 2.2 * MM });
            for (_, at) in ISO_4401_03.port_points() {
                block.add(2, Feature::bore(&port, top_face(at), 32));
            }
            let bolt = ISO_4401_03.bolt_size();
            let tapped = Bore::tapped(bolt.d * MM, bolt.pitch * MM, 10.0 * MM);
            for b in ISO_4401_03.bolt_holes() {
                block.add(2, Feature::bore(&tapped, top_face(b), 24));
            }
            block.add(2, Feature::bore(&Bore::blind(2.0 * MM, 6.0 * MM, 0.0), top_face(ISO_4401_PIN), 16));
        }
        let r = 0.5 * clearance(self.bolt.d) * MM;
        let bore = Bore::through(r, size.y, 0.5 * MM);
        for &at in &self.mounting {
            block.add(2, Feature::bore(&bore, top_face(at), 24));
        }
        let thick = size.min_element();
        for port in &self.ports {
            let (dd, pitch, spot) = (port.thread.d * MM, port.thread.pitch * MM, 0.5 * port.thread.spot * MM);
            let depth = 1.1 * dd + 2.0 * MM;
            let minor = metric::internal_minor(dd, pitch);
            let bore = Bore::new(spot)
                .then(Step::Bore { r: spot, depth: SPOT_DEPTH })
                .then(Step::Shoulder { r: 0.55 * dd })
                .then(Step::Thread { d: dd, pitch, depth })
                .then(Step::Bore { r: minor, depth: 2.0 * MM })
                .then(Step::Shoulder { r: 0.3 * dd })
                .then(Step::Bore { r: 0.3 * dd, depth: (0.5 * thick - depth).max(3.0 * MM) })
                .then(Step::Cone { r: 0.0, depth: 0.2 * dd });
            block.add(port.face, Feature::bore(&bore, port.at, 32));
            if port.plugged {
                let key = (0.45 * dd / MM).round().max(3.0) * MM;
                let (collar, height) = (spot - 1.5 * MM, 0.25 * dd + 2.0 * MM);
                let place = lift * block.local(port.face) * Affine3A::from_translation(Vec3::new(port.at.x, -SPOT_DEPTH, -port.at.y));
                plugs.append_at(&socket_plug(collar, height, key), place);
                part.hull(hull::transformed(&hull::cylinder(collar, 0.0, height), place));
            }
        }
        part.add(m, &block.shape().transformed(lift));
        part.add(plugs_m, &plugs);
        part.hull(hull::cuboid(Vec3::new(-0.5 * size.x, 0.0, -0.5 * size.z), Vec3::new(0.5 * size.x, size.y, 0.5 * size.z)));
        part
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Fins {
    Straight { count: u32, root: f32, tip: f32 },
    Pins { pitch: f32, radius: f32 },
}

#[derive(Clone, Debug)]
pub struct HeatSink {
    pub width: f32,
    pub length: f32,
    pub base: f32,
    pub height: f32,
    pub fins: Fins,
    pub finish: Finish,
    pub tap: &'static Metric,
    pub holes: Vec<Vec2>,
}

impl HeatSink {
    pub fn tap_depth(&self) -> f32 {
        (0.75 * self.base).min(2.0 * self.tap.d * MM)
    }

    pub fn sample(rng: &mut Rng) -> Self {
        let width = rng.log_range(&(30.0..200.0)) * MM;
        let length = rng.log_range(&(30.0..200.0)) * MM;
        let base = rng.range(&(3.0..10.0)) * MM;
        let height = (rng.range(&(10.0..60.0)) * MM).min(1.2 * width);
        let pins = rng.chance(0.2) && width < 120.0 * MM && length < 120.0 * MM;
        let finish: Finish = match rng.below(5) {
            0 | 1 => ("black anodized", finish::anodized(rng, Some(Vec3::splat(0.03)))),
            2 | 3 => ("natural anodized", finish::anodized(rng, None)),
            _ => ("mill finish", finish::aluminium(rng, Grain::V)),
        }
        .into();
        let tap = Metric::of(*rng.choose(&[3.0, 3.0, 4.0]));
        let mut layout = Layout::new(Vec2::new(0.5 * width, 0.5 * length));
        let mut holes = Vec::new();
        for _ in 0..rng.count(&(2..6)) {
            if let Some(at) = layout.place(rng, Vec2::splat(0.55 * tap.d * MM), 4.0 * MM) {
                holes.push(at);
            }
        }
        let fins = if pins {
            let pitch = rng.range(&(4.0..8.0)) * MM;
            Fins::Pins { pitch, radius: pitch * rng.range(&(0.2..0.32)) }
        } else {
            let count = ((width / MM / rng.range(&(4.0..10.0))).round() as u32).clamp(4, 40);
            let pitch = width / count as f32;
            let root = (pitch * rng.range(&(0.25..0.45))).max(1.0 * MM);
            let tip = (root * rng.range(&(0.4..0.8))).max(0.6 * MM);
            Fins::Straight { count, root, tip }
        };
        Self { width, length, base, height, fins, finish, tap, holes }
    }

    pub fn bolt_holes(&self) -> Vec<BoltHole> {
        let depth = self.tap_depth();
        self.holes
            .iter()
            .map(|p| BoltHole { at: Vec3::new(p.x, 0.0, p.y), axis: Vec3::Y, d: self.tap.d * MM, depth, thread: Some(self.tap) })
            .collect()
    }

    pub fn build(&self, _rng: &mut Rng) -> Part {
        let (width, length, base, height) = (self.width, self.length, self.base, self.height);
        let pins = matches!(self.fins, Fins::Pins { .. });
        let mut part = Part::new(
            "heat_sink",
            format!(
                "{} heat sink {:.0}×{:.0}×{:.0}, EN AW-6063, {}",
                if pins { "pin fin" } else { "extruded" },
                width / MM,
                length / MM,
                height / MM,
                self.finish.name
            ),
        );
        let m = part.material(self.finish.material.clone());
        let mut block = Block::new(Vec3::new(width, base, length), 0.2 * MM);
        let bore = Bore::tapped(self.tap.d * MM, self.tap.pitch * MM, self.tap_depth());
        for &at in &self.holes {
            block.add(3, Feature::bore(&bore, at, 24));
        }
        let lift = Affine3A::from_translation(Vec3::Y * 0.5 * base);
        part.add(m, &block.shape().transformed(lift));
        part.hull(hull::cuboid(Vec3::new(-0.5 * width, 0.0, -0.5 * length), Vec3::new(0.5 * width, base, 0.5 * length)));
        let fin_h = height - base;
        match self.fins {
            Fins::Pins { pitch, radius: r0 } => {
                let (nx, nz) = ((width / pitch).floor() as i32, (length / pitch).floor() as i32);
                let tip = 0.4 * r0;
                let profile = rounded(
                    &[Vec2::new(0.0, -0.2 * MM), Vec2::new(r0, -0.2 * MM), Vec2::new(0.8 * r0, fin_h), Vec2::new(0.0, fin_h)],
                    &[Corner::Sharp, Corner::Sharp, Corner::Fillet(tip), Corner::Sharp],
                    false,
                );
                let pin = revolve(&profile, 12);
                for i in 0..nx {
                    for k in 0..nz {
                        let at = Vec3::new((i as f32 - 0.5 * (nx - 1) as f32) * pitch, base, (k as f32 - 0.5 * (nz - 1) as f32) * pitch);
                        part.add(m, &pin.clone().transformed(Affine3A::from_translation(at)));
                    }
                }
            }
            Fins::Straight { count, root, tip } => {
                let pitch = width / count as f32;
                let fillet = (0.4 * (pitch - root)).min(2.0 * MM);
                for i in 0..count {
                    let x = (i as f32 - 0.5 * (count - 1) as f32) * pitch;
                    let mut section =
                        vec![Vec2::new(-0.5 * root - fillet, base - 0.3 * MM), Vec2::new(0.5 * root + fillet, base - 0.3 * MM)];
                    section.extend(
                        crate::mesh::arc(Vec2::new(0.5 * root + fillet, base + fillet), fillet, -FRAC_PI_2, -PI, 4).into_iter().skip(1),
                    );
                    section.extend(crate::mesh::arc(Vec2::new(0.0, height - 0.5 * tip), 0.5 * tip, 0.0, PI, 6));
                    section.extend(
                        crate::mesh::arc(Vec2::new(-0.5 * root - fillet, base + fillet), fillet, 0.0, -FRAC_PI_2, 4).into_iter().take(4),
                    );
                    let section: Vec<Vec2> = section.into_iter().map(|p| p + Vec2::new(x, 0.0)).collect();
                    let (mut fin, caps) = extrude(&section, &[], -0.5 * length, 0.5 * length);
                    fin.append(&caps);
                    part.add(m, &fin);
                }
            }
        }
        part.hull(hull::cuboid(Vec3::new(-0.5 * width, base, -0.5 * length), Vec3::new(0.5 * width, height, 0.5 * length)));
        part.symmetry(Symmetry::none());
        part
    }
}

pub fn heat_sink(rng: &mut Rng) -> Part {
    HeatSink::sample(rng).build(rng)
}

pub fn spacer(rng: &mut Rng) -> Part {
    if rng.chance(0.65) { RoundSpacer::sample(rng).build(rng) } else { FlangedSleeve::sample(rng).build(rng) }
}

pub fn spacer_finish(rng: &mut Rng) -> Finish {
    let finish = match rng.below(8) {
        0 | 1 => ("steel, zinc plated", finish::zinc_plated(rng)),
        2 => ("stainless A2", finish::stainless(rng, Grain::U)),
        3 => ("aluminium", finish::aluminium(rng, Grain::U)),
        4 => ("brass", finish::brass(rng, Grain::U)),
        5 => ("PA6.6", Material::plastic(Vec3::new(0.82, 0.8, 0.72), 0.45)),
        6 => ("steel", finish::machined_steel(rng, Grain::U)),
        _ => ("POM black", Material::plastic(Vec3::splat(0.025), 0.35)),
    };
    finish.into()
}

#[derive(Clone, Debug)]
pub struct RoundSpacer {
    pub bore: f32,
    pub od: f32,
    pub length: f32,
    pub finish: Finish,
}

impl RoundSpacer {
    pub fn for_screw(screw: f32, length: f32, rng: &mut Rng) -> Self {
        let bore = clearance(screw) * MM;
        Self { bore, od: bore * rng.range(&(1.6..3.2)), length, finish: spacer_finish(rng) }
    }

    pub fn sample(rng: &mut Rng) -> Self {
        let screw = metric::sample_size(rng, 3.0, 20.0);
        let bore = clearance(screw.d) * MM;
        let od = bore * rng.range(&(1.6..3.2));
        let length = (rng.log_range(&(3.0..80.0)) * MM).max(0.15 * od);
        Self { bore, od, length, finish: spacer_finish(rng) }
    }

    pub fn build(&self, _rng: &mut Rng) -> Part {
        let (inner, outer, length) = (0.5 * self.bore, 0.5 * self.od, self.length);
        let mut part = Part::new(
            "spacer",
            format!("spacer Ø{:.0}/{:.1}×{:.0}, {}", 2.0 * outer / MM, 2.0 * inner / MM, length / MM, self.finish.name),
        );
        let m = part.material(self.finish.material.clone());
        let c = (0.08 * (outer - inner)).min(1.0 * MM);
        part.add(m, &crate::mesh::tube(inner, outer, 0.0, length, c, segments_for(outer)));
        part.hulls(hull::ring(inner, outer, 0.0, length, 8));
        part.symmetry(Symmetry::revolution_flip(Vec3::Y, Vec3::X).transformed(Affine3A::from_translation(Vec3::Y * 0.5 * length)));
        part
    }
}

#[derive(Clone, Debug)]
pub struct FlangedSleeve {
    pub bore: f32,
    pub od: f32,
    pub flange: f32,
    pub flange_thickness: f32,
    pub length: f32,
    pub finish: Finish,
}

impl FlangedSleeve {
    pub fn sample(rng: &mut Rng) -> Self {
        let screw = metric::sample_size(rng, 4.0, 20.0);
        let inner = 0.5 * clearance(screw.d) * MM * rng.range(&(1.0..1.4));
        let outer = inner + rng.range(&(1.0..4.0)) * MM;
        let flange = outer + rng.range(&(2.0..6.0)) * MM;
        let ft = rng.range(&(1.5..4.0)) * MM;
        let length = rng.range(&(6.0..50.0)) * MM;
        Self { bore: 2.0 * inner, od: 2.0 * outer, flange: 2.0 * flange, flange_thickness: ft, length, finish: spacer_finish(rng) }
    }

    pub fn build(&self, _rng: &mut Rng) -> Part {
        let (inner, outer, flange, ft, length) = (0.5 * self.bore, 0.5 * self.od, 0.5 * self.flange, self.flange_thickness, self.length);
        let mut part = Part::new(
            "spacer",
            format!("flanged sleeve Ø{:.0}×{:.0}, flange Ø{:.0}, {}", 2.0 * outer / MM, length / MM, 2.0 * flange / MM, self.finish.name),
        );
        let m = part.material(self.finish.material.clone());
        let c = 0.4 * MM;
        let pts = [
            Vec2::new(inner, 0.0),
            Vec2::new(flange, 0.0),
            Vec2::new(flange, ft),
            Vec2::new(outer, ft),
            Vec2::new(outer, length),
            Vec2::new(inner, length),
        ];
        let corners =
            [Corner::Chamfer(c), Corner::Chamfer(c), Corner::Chamfer(c), Corner::Fillet(0.5 * c), Corner::Chamfer(c), Corner::Chamfer(c)];
        part.add(m, &revolve_closed(&rounded(&pts, &corners, true), segments_for(flange)));
        part.hulls(hull::ring(inner, flange, 0.0, ft, 8));
        part.hulls(hull::ring(inner, outer, ft, length, 8));
        part.symmetry(Symmetry::revolution(Vec3::Y));
        part
    }
}
