use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;

use crate::families::handling::shapes::{ChamferedHole, plate};
use crate::finish::{self, Grain};
use crate::hole::thread_surface;
use crate::mesh::{self, Corner, LAY_FLAT, Shape, circle, prism, revolve, rounded, rounded_rect, segments_for};
use crate::metric::{MM, Metric, mm};
use crate::{Part, hull};

#[derive(Clone, Debug)]
pub enum JigHole {
    Through(f32),
    Counterbored { r: f32, cb: f32, depth: f32 },
    CounterboredBelow { r: f32, cb: f32, depth: f32 },
    BlindTapped(f32, f32),
    Pocket(Vec<Vec2>, f32),
    Floor(f32, f32, f32),
}

impl JigHole {
    fn outline(&self, y: f32, t: f32) -> Option<Vec<Vec2>> {
        let round = |r: f32| Some(circle(r, segments_for(r).clamp(24, 64)));
        let eps = 1e-6;
        match self {
            JigHole::Through(r) => round(*r),
            JigHole::Counterbored { r, cb, depth } => round(if y >= t - depth - eps { *cb } else { *r }),
            JigHole::CounterboredBelow { r, cb, depth } => round(if y < *depth - eps { *cb } else { *r }),
            JigHole::BlindTapped(d, depth) => {
                (y >= t - depth - eps).then(|| circle(0.5 * d * MM, segments_for(0.5 * d * MM).clamp(24, 64)))
            }
            JigHole::Pocket(outline, depth) => (y >= t - depth - eps).then(|| outline.clone()),
            JigHole::Floor(d, floor, depth) => (y >= floor - depth - eps && y < floor - eps).then(|| circle(0.5 * d * MM, 24)),
        }
    }

    fn breaks(&self, t: f32) -> Option<f32> {
        match self {
            JigHole::Counterbored { depth, .. } | JigHole::BlindTapped(_, depth) | JigHole::Pocket(_, depth) => Some(t - depth),
            JigHole::CounterboredBelow { depth, .. } => Some(*depth),
            JigHole::Floor(_, floor, depth) => Some(floor - depth),
            _ => None,
        }
    }
}

pub struct JigPlate {
    pub size: Vec2,
    pub t: f32,
    pub corner: f32,
    pub holes: Vec<(Vec2, JigHole)>,
}

impl JigPlate {
    pub fn new(size: Vec2, t: f32) -> Self {
        Self { size, t, corner: 1.0 * MM, holes: Vec::new() }
    }

    pub fn hole(&mut self, at: Vec2, bore: JigHole) {
        self.holes.push((at, bore));
    }

    pub fn shape(&self) -> Shape {
        let t = self.t;
        let mut levels = vec![0.0, t];
        levels.extend(self.holes.iter().filter_map(|(_, b)| b.breaks(t)).filter(|&y| y > 1e-4 && y < t - 1e-4));
        levels.sort_by(f32::total_cmp);
        levels.dedup_by(|a, b| (*a - *b).abs() < 1e-5);
        let outline = rounded_rect(self.size, self.corner);
        let edge = (0.08 * t).clamp(0.3 * MM, 1.5 * MM);
        let mut s = Shape::new();
        for w in levels.windows(2) {
            let (y0, y1) = (w[0], w[1]);
            let (top, bottom) = (y1 >= t - 1e-6, y0 <= 1e-6);
            let holes: Vec<ChamferedHole> = self
                .holes
                .iter()
                .filter_map(|(c, b)| {
                    let o = b.outline(y0 + 1e-5, t)?;
                    let c2 = 0.4 * MM;
                    let outline = o.iter().map(|p| Vec2::new(c.x + p.x, -(c.y + p.y))).rev().collect();
                    Some(ChamferedHole { outline, bottom: if bottom { c2 } else { 0.0 }, top: if top { c2 } else { 0.0 } })
                })
                .collect();
            s.append(&plate(&outline, &holes, y0, y1, if bottom { edge } else { 0.0 }, if top { edge } else { 0.0 }).transformed(LAY_FLAT));
        }
        for (c, b) in &self.holes {
            let at = Affine3A::from_translation(Vec3::new(c.x, 0.0, c.y));
            match b {
                JigHole::BlindTapped(d, depth) => {
                    let m = Metric::of(*d);
                    s.append(&thread(m, (t - depth).max(t - 3.0 * m.pitch * MM), t - 0.3 * MM).transformed(at));
                }
                JigHole::Floor(d, floor, depth) => {
                    let m = Metric::of(*d);
                    s.append(&thread(m, (floor - depth).max(floor - 3.0 * m.pitch * MM), floor - 0.3 * MM).transformed(at));
                }
                _ => {}
            }
        }
        s
    }

    pub fn build(&self, kind: &'static str, name: String, material: Material) -> Part {
        let mut part = Part::new(kind, name);
        let slot = part.material(material);
        part.add(slot, &self.shape());
        let h = 0.5 * self.size;
        part.hull(hull::cuboid(Vec3::new(-h.x, 0.0, -h.y), Vec3::new(h.x, self.t, h.y)));
        part
    }
}

fn thread(m: &Metric, y0: f32, y1: f32) -> Shape {
    thread_surface(m, y0, y1.max(y0 + 0.5 * (m.pitch * MM)), 24)
}

pub fn plate_metal(rng: &mut Rng) -> (&'static str, Material) {
    match rng.below(5) {
        0 => ("C45, black oxide", finish::black_oxide(rng)),
        1 => ("S355, ground", finish::machined_steel(rng, Grain::U)),
        2 => ("EN AW-6082", finish::aluminium(rng, Grain::U)),
        3 => ("EN AW-5083, anodized", finish::anodized(rng, None)),
        _ => ("S355, blued", finish::black_oxide(rng)),
    }
}

pub fn stock_block(size: Vec3, rng: &mut Rng) -> Part {
    let (name, material) = match rng.below(5) {
        0 | 1 => ("EN AW-6082", finish::aluminium(rng, Grain::U)),
        2 => ("C45", finish::machined_steel(rng, Grain::U)),
        3 => ("S235, mill scale", Material::metal(finish::f0::IRON * 0.32, 0.6)),
        _ => ("CuZn39Pb3", finish::brass(rng, Grain::U)),
    };
    let mut part = Part::new("workpiece", format!("Workpiece {}×{}×{}, {name}", mm(size.x, 1), mm(size.z, 1), mm(size.y, 1)));
    let slot = part.material(material);
    let c = (0.04 * size.min_element()).clamp(0.3 * MM, 1.5 * MM);
    let outline = rounded_rect(Vec2::new(size.x, size.z), 0.0);
    part.add_creased(slot, &mesh::plate(&outline, &[], 0.0, size.y, c), 20.0);
    part.hull(hull::cuboid(Vec3::new(-0.5 * size.x, 0.0, -0.5 * size.z), Vec3::new(0.5 * size.x, size.y, 0.5 * size.z)));
    part
}

pub fn rhs_tube(w: f32, h: f32, wall: f32, length: f32, rng: &mut Rng) -> Part {
    let (name, material) = if rng.chance(0.6) {
        ("S235, mill scale", Material::metal(finish::f0::IRON * rng.range(&(0.25..0.35)), rng.range(&(0.5..0.7))))
    } else {
        ("S235, bright", finish::machined_steel(rng, Grain::V))
    };
    let mut part = Part::new("workpiece", format!("Tube {}×{}×{}, {} long, {name}", mm(w, 1), mm(h, 1), mm(wall, 1), mm(length, 1)));
    let slot = part.material(material);
    let r = 1.5 * wall;
    let outer = rounded_rect(Vec2::new(w, h), r);
    let mut inner = rounded_rect(Vec2::new(w - 2.0 * wall, h - 2.0 * wall), (r - wall).max(0.3 * wall));
    inner.reverse();
    let tube = prism(&outer, &[inner], 0.0, length, 0.2 * MM);
    part.add(slot, &tube.transformed(Affine3A::from_translation(Vec3::new(0.0, 0.5 * h, 0.0))));
    part.hull(hull::cuboid(Vec3::new(-0.5 * w, 0.0, 0.0), Vec3::new(0.5 * w, h, length)));
    part
}

pub fn parallel(thickness: f32, height: f32, length: f32, rng: &mut Rng) -> Part {
    let mut part = Part::new("parallel", format!("Parallel {}×{}×{}, hardened and ground", mm(length, 1), mm(height, 1), mm(thickness, 1)));
    let slot = part.material(finish::ground_steel(rng, Grain::V));
    let outline = rounded_rect(Vec2::new(thickness, height), 0.0);
    let bar = prism(&outline, &[], -0.5 * length, 0.5 * length, 0.3 * MM);
    part.add_creased(slot, &bar.transformed(Affine3A::from_translation(Vec3::new(0.5 * thickness, 0.5 * height, 0.0))), 20.0);
    part.hull(hull::cuboid(Vec3::new(0.0, 0.0, -0.5 * length), Vec3::new(thickness, height, 0.5 * length)));
    part
}

pub fn pillar(d: f32, length: f32, thread_d: f32, material: (&'static str, Material)) -> Part {
    let r = 0.5 * d;
    let m = Metric::of(thread_d);
    let mouth = 0.5 * m.d * MM + 0.4 * MM;
    let c = 0.8 * MM;
    let depth = (2.0 * m.d * MM).min(0.4 * length);
    let profile = rounded(
        &[
            Vec2::new(mouth, 0.0),
            Vec2::new(r, 0.0),
            Vec2::new(r, length),
            Vec2::new(mouth, length),
            Vec2::new(0.5 * m.d * MM, length - 0.4 * MM),
            Vec2::new(0.5 * m.d * MM, length - depth),
            Vec2::new(0.0, length - depth),
            Vec2::new(0.0, depth),
            Vec2::new(0.5 * m.d * MM, depth),
            Vec2::new(0.5 * m.d * MM, 0.4 * MM),
            Vec2::new(mouth, 0.0),
        ],
        &[Corner::Sharp, Corner::Chamfer(c), Corner::Chamfer(c)],
        false,
    );
    let mut part = Part::new("pillar", format!("Jig pillar Ø{}×{}, {} both ends, {}", mm(d, 1), mm(length, 1), m.name(), material.0));
    let slot = part.material(material.1);
    part.add(slot, &revolve(&profile, segments_for(r)));
    part.add(slot, &thread(m, 0.4 * MM, depth));
    part.add(slot, &thread(m, length - depth, length - 0.4 * MM));
    part.hull(hull::cylinder(r, 0.0, length));
    part
}
