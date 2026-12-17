use std::f32::consts::{FRAC_PI_2, FRAC_PI_4, TAU};

use glam::{Affine3A, Mat3, Quat, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;
use rrender_model::articulation::Joint;

use super::build::{Frame, Sheet, extrude, mitred, perforated};
use super::sheet_metal::SheetFlange;
use super::spec::{BoltHole, Cut, Finish, maps_onto};
use super::{clearance, laser_edge, mill_scale, polycarbonate, sheet_finish};
use crate::finish::{self, Grain};
use crate::hole::{Block, Bore, Feature, Step};
use crate::mesh::{Corner, LAY_FLAT, Shape, circle, cylinder, lathe, plate, rect, revolve, rounded, rounded_rect, sweep};
use crate::metric::{MM, Metric};
use crate::{Part, hull};

fn flat_hole(cut: &Cut, top: f32, t: f32) -> Option<BoltHole> {
    let d = match *cut {
        Cut::Hole { d, .. } => d,
        Cut::Slot { width, .. } => width,
        _ => return None,
    };
    let p = cut.center();
    Some(BoltHole { at: Vec3::new(p.x, top, -p.y), axis: Vec3::NEG_Y, d, depth: t, thread: None })
}

#[derive(Clone, Debug)]
pub struct PlateFinish {
    pub name: String,
    pub face: Material,
    pub edge: Option<Material>,
}

impl PlateFinish {
    pub fn sample(rng: &mut Rng) -> Self {
        let (name, face, edge) = match rng.below(10) {
            0..=2 => ("S235JR".into(), mill_scale(rng), Some(laser_edge(rng, false))),
            3 => ("1.4301".into(), finish::stainless(rng, Grain::None), Some(laser_edge(rng, true))),
            4 => ("EN AW-5754".into(), finish::blasted_aluminium(rng), Some(laser_edge(rng, true))),
            _ => {
                let (name, m) = sheet_finish(rng);
                let alloy = if name == "aluminium" { "EN AW-5754".into() } else { format!("S235JR, {name}") };
                (alloy, m, None)
            }
        };
        Self { name, face, edge }
    }
}

fn bolt_circle(center: Vec2, bc: f32, count: u32, phase: f32, r: f32) -> Vec<Cut> {
    (0..count).map(|k| Cut::hole(center + Vec2::from_angle(phase + TAU * k as f32 / count as f32) * bc, 2.0 * r)).collect()
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PlateShape {
    Rect { corner: Corner },
    Round,
    Gusset { crop: f32 },
    L { arm: f32 },
}

#[derive(Clone, Debug)]
pub struct LaserPlate {
    pub shape: PlateShape,
    pub w: f32,
    pub h: f32,
    pub thickness: f32,
    pub finish: PlateFinish,
    pub cuts: Vec<Cut>,
}

impl LaserPlate {
    pub fn new(shape: PlateShape, w: f32, h: f32, thickness: f32, rng: &mut Rng) -> Self {
        Self { shape, w, h, thickness, finish: PlateFinish::sample(rng), cuts: Vec::new() }
    }

    pub fn sample(rng: &mut Rng) -> Self {
        let t = *rng.choose(&[2.0, 3.0, 4.0, 5.0, 5.0, 6.0, 8.0, 10.0, 12.0]) * MM;
        let finish = PlateFinish::sample(rng);
        let w = rng.log_range(&(40.0..300.0)) * MM;
        let h = if rng.chance(0.3) { w } else { (w * rng.range(&(0.4..1.0))).max(30.0 * MM) };
        let bolts: Vec<f32> = [5.0, 6.0, 8.0, 10.0, 12.0, 16.0].into_iter().filter(|&b| b * MM * 5.0 < h.min(w)).collect();
        let bolt = if bolts.is_empty() { 4.0 } else { *rng.choose(&bolts) };
        let hr = 0.5 * clearance(bolt) * MM;
        let edge_dist = (2.0 * hr + 0.5 * t).max(hr + 6.0 * MM);
        let mut cuts: Vec<Cut> = Vec::new();
        let shape = match rng.below(10) {
            6 => {
                let crop = rng.range(&(0.08..0.2));
                if rng.chance(0.4) && w.min(h) > 80.0 * MM {
                    cuts.push(Cut::hole(Vec2::new(0.28 * w, 0.28 * h), 0.24 * w.min(h)));
                }
                PlateShape::Gusset { crop }
            }
            7 => {
                let r = 0.5 * w;
                let count = *rng.choose(&[3u32, 4, 4, 6, 6, 8]);
                let bc = r - edge_dist;
                cuts.extend(bolt_circle(Vec2::ZERO, bc, count, 0.0, hr));
                let bore = bc - edge_dist;
                if bore > 6.0 * MM && rng.chance(0.8) {
                    cuts.push(Cut::hole(Vec2::ZERO, 2.0 * bore * rng.range(&(0.5..1.0))));
                }
                PlateShape::Round
            }
            8 => {
                let arm = rng.range(&(0.35..0.6));
                let (aw, ah) = (w * arm, h * arm);
                for p in [Vec2::new(w - edge_dist, 0.5 * ah), Vec2::new(0.5 * aw, h - edge_dist), Vec2::new(0.5 * aw, 0.5 * ah)] {
                    cuts.push(Cut::hole(p, 2.0 * hr));
                }
                PlateShape::L { arm }
            }
            _ => {
                let corner = if rng.chance(0.3) {
                    Corner::Chamfer(rng.range(&(0.03..0.1)) * h)
                } else {
                    Corner::Fillet(rng.range(&(0.0..0.12)) * h)
                };
                let half = 0.5 * Vec2::new(w, h);
                let e = half - Vec2::splat(edge_dist);
                let slotted = rng.chance(0.25) && e.x >= 5.0 * hr;
                for s in [Vec2::new(-1.0, -1.0), Vec2::new(1.0, -1.0), Vec2::new(1.0, 1.0), Vec2::new(-1.0, 1.0)] {
                    let c = e * s;
                    if slotted {
                        cuts.push(Cut::Slot { a: c, b: c - Vec2::new(s.x * 3.0 * hr, 0.0), width: 2.0 * hr });
                    } else {
                        cuts.push(Cut::hole(c, 2.0 * hr));
                    }
                }
                let inner = half - Vec2::splat(2.0 * edge_dist + hr);
                if inner.min_element() > 8.0 * MM {
                    match rng.below(4) {
                        0 => cuts.push(Cut::hole(Vec2::ZERO, 2.0 * inner.min_element() * rng.range(&(0.5..0.95)))),
                        1 => {
                            let size = 2.0 * inner * rng.range(&(0.5..0.9));
                            cuts.push(Cut::Rect { center: Vec2::ZERO, size, radius: rng.range(&(0.05..0.3)) * size.min_element() });
                        }
                        2 => {
                            let count = *rng.choose(&[4u32, 6, 8]);
                            let bc = inner.min_element() - hr;
                            let small = (hr * 0.8).min(0.4 * bc);
                            cuts.extend(bolt_circle(Vec2::ZERO, bc, count, FRAC_PI_4, small));
                            let bore = bc - small - 3.0 * MM;
                            if bore > 5.0 * MM {
                                cuts.push(Cut::hole(Vec2::ZERO, 2.0 * bore));
                            }
                        }
                        _ => {}
                    }
                }
                PlateShape::Rect { corner }
            }
        };
        Self { shape, w, h, thickness: t, finish, cuts }
    }

    fn outline(&self) -> (Vec<Vec2>, Vec<(Vec2, Vec2)>) {
        let (w, h) = (self.w, self.h);
        match self.shape {
            PlateShape::Gusset { crop } => {
                let c = crop * w.min(h);
                let o = rounded(
                    &[Vec2::ZERO, Vec2::new(w, 0.0), Vec2::new(0.0, h)],
                    &[Corner::Chamfer(0.5 * c), Corner::Chamfer(c), Corner::Chamfer(c)],
                    true,
                );
                (o, Vec::new())
            }
            PlateShape::Round => {
                let r = 0.5 * w;
                (circle(r, crate::mesh::segments_for(r).max(64)), Vec::new())
            }
            PlateShape::L { arm } => {
                let (aw, ah) = (w * arm, h * arm);
                let f = |r: f32| Corner::Fillet(r);
                let o = rounded(
                    &[Vec2::ZERO, Vec2::new(w, 0.0), Vec2::new(w, ah), Vec2::new(aw, ah), Vec2::new(aw, h), Vec2::new(0.0, h)],
                    &[f(2.0 * MM), f(4.0 * MM), f(4.0 * MM), f(0.3 * aw.min(ah)), f(4.0 * MM), f(4.0 * MM)],
                    true,
                );
                (o, vec![(Vec2::ZERO, Vec2::new(w, ah)), (Vec2::ZERO, Vec2::new(aw, h))])
            }
            PlateShape::Rect { corner } => {
                let half = 0.5 * Vec2::new(w, h);
                (rounded(&rect(-half, half), &[corner; 4], true), Vec::new())
            }
        }
    }

    fn symmetry(&self) -> Symmetry {
        let cuts = &self.cuts;
        let turns = |n: u32| maps_onto(cuts, cuts, |p| Vec2::from_angle(TAU / n as f32).rotate(p));
        let folds: &[u32] = match self.shape {
            PlateShape::Rect { .. } if (self.w - self.h).abs() < 1e-6 => &[4, 2],
            PlateShape::Rect { .. } => &[2],
            PlateShape::Round => &[12, 8, 6, 5, 4, 3, 2],
            _ => return Symmetry::none(),
        };
        let flip = maps_onto(cuts, cuts, |p| Vec2::new(p.x, -p.y));
        let lift = Affine3A::from_translation(Vec3::new(0.0, 0.5 * self.thickness, 0.0));
        if self.shape == PlateShape::Round && maps_onto(cuts, cuts, |p| Vec2::from_angle(1.0).rotate(p)) {
            let s = if flip { Symmetry::revolution_flip(Vec3::Y, Vec3::X) } else { Symmetry::revolution(Vec3::Y) };
            return s.transformed(lift);
        }
        let n = folds.iter().copied().find(|&n| turns(n)).unwrap_or(1);
        let s = if flip { Symmetry::dihedral(Vec3::Y, n, Vec3::X) } else { Symmetry::cyclic(Vec3::Y, n) };
        s.transformed(lift)
    }

    pub fn holes(&self) -> Vec<BoltHole> {
        self.cuts.iter().filter_map(|c| flat_hole(c, self.thickness, self.thickness)).collect()
    }

    pub fn build(&self, _rng: &mut Rng) -> Part {
        let t = self.thickness;
        let (outline, pieces) = self.outline();
        let holes: Vec<Vec<Vec2>> = self.cuts.iter().map(Cut::outline).collect();
        let (what, dims) = match self.shape {
            PlateShape::Round => ("round plate", format!("Ø{:.0}×{}", self.w / MM, t / MM)),
            shape => (
                match shape {
                    PlateShape::Gusset { .. } => "gusset plate",
                    PlateShape::L { .. } => "L plate",
                    _ => "plate",
                },
                format!("{:.0}×{:.0}×{}", self.w / MM, self.h / MM, t / MM),
            ),
        };
        let mut part = Part::new("laser_plate", format!("laser-cut {what} {dims}, {}", self.finish.name));
        let place = LAY_FLAT;
        let (walls, caps) = extrude(&outline, &holes, 0.0, t);
        let faces = part.material(self.finish.face.clone());
        part.add(faces, &caps.transformed(place));
        let edges = match &self.finish.edge {
            Some(e) => part.material(e.clone()),
            None => faces,
        };
        part.add(edges, &walls.transformed(place));
        if pieces.is_empty() {
            part.hull(hull::transformed(&hull::prism(&outline, 0.0, t), place));
        } else {
            for (lo, hi) in pieces {
                part.hull(hull::transformed(&hull::cuboid(lo.extend(0.0), hi.extend(t)), place));
            }
        }
        part.symmetry(self.symmetry());
        part
    }
}

pub fn laser_plate(rng: &mut Rng) -> Part {
    LaserPlate::sample(rng).build(rng)
}

struct Tray<'a> {
    w: f32,
    h: f32,
    sides: [bool; 4],
    angle: f32,
    depth: f32,
    holes: &'a [Vec<Vec2>],
    field: Option<(u32, u32, f32, f32)>,
    flange_holes: &'a [Vec<Vec<Vec2>>; 4],
}

impl Tray<'_> {
    fn flanges(&self, sheet: &Sheet) -> [Option<(Vec2, Vec2, f32)>; 4] {
        let g = sheet.radius + sheet.thickness + 1.0 * MM;
        let corners = [Vec2::ZERO, Vec2::new(self.w, 0.0), Vec2::new(self.w, self.h), Vec2::new(0.0, self.h)];
        std::array::from_fn(|i| {
            let (p, q) = (corners[i], corners[(i + 1) % 4]);
            let d = (q - p).normalize();
            self.sides[i].then(|| (p + d * g, q - d * g, self.depth - (sheet.radius + sheet.thickness)))
        })
    }

    fn build(&self, sheet: &mut Sheet, base: &Frame) -> [Option<SheetFlange>; 4] {
        let t = sheet.thickness;
        let corners = [Vec2::ZERO, Vec2::new(self.w, 0.0), Vec2::new(self.w, self.h), Vec2::new(0.0, self.h)];
        let flanges = self.flanges(sheet);
        let mut outline = Vec::new();
        for i in 0..4 {
            outline.push(corners[i]);
            if let Some((a, b, _)) = flanges[i] {
                outline.extend([a, b]);
            }
        }
        match self.field {
            Some((nx, ny, pitch, radius)) => {
                let center = 0.5 * Vec2::new(self.w, self.h);
                sheet.shape.append_at(&perforated(&outline, self.holes, center, nx, ny, pitch, radius, 0.0, t), base.affine());
                sheet.hulls.push(corners.iter().flat_map(|&p| [base.at(p, 0.0), base.at(p, t)]).collect());
            }
            None => sheet.flange(base, &outline, self.holes),
        }
        std::array::from_fn(|i| {
            flanges[i].map(|(a, b, flat)| {
                let len = (b - a).length();
                let next = sheet.bend(base, a, b, self.angle);
                sheet.flange(&next, &rect(Vec2::ZERO, Vec2::new(flat, len)), &self.flange_holes[i]);
                SheetFlange { frame: next, length: flat, width: len, reversed: false }
            })
        })
    }
}

fn bar_handle(at: Vec3, span: f32, rise: f32, d: f32) -> Shape {
    let bend = 1.5 * d;
    let corners = [Vec2::new(-0.5 * span, 0.0), Vec2::new(-0.5 * span, rise), Vec2::new(0.5 * span, rise), Vec2::new(0.5 * span, 0.0)];
    let path2 = rounded(&corners, &[Corner::Sharp, Corner::Fillet(bend), Corner::Fillet(bend), Corner::Sharp], false);
    let path: Vec<Vec3> = crate::mesh::densify(&path2, 0.25 * span, false).iter().map(|p| at + Vec3::new(p.x, p.y, 0.0)).collect();
    let mut s = sweep(&path, &circle(0.5 * d, 16), false, true, Vec3::Z);
    for x in [-0.5 * span, 0.5 * span] {
        s.append(
            &revolve(
                &rounded(
                    &[Vec2::ZERO, Vec2::new(0.8 * d, 0.0), Vec2::new(0.8 * d, 0.6 * d), Vec2::new(0.0, 0.6 * d)],
                    &[Corner::Sharp, Corner::Sharp, Corner::Fillet(0.3 * d)],
                    false,
                ),
                24,
            )
            .transformed(Affine3A::from_translation(at + Vec3::new(x, 0.0, 0.0))),
        );
    }
    s
}

#[derive(Clone, Debug)]
pub enum CoverPanel {
    Tray(TrayCover),
    Access(AccessPanel),
}

impl CoverPanel {
    pub fn sample(rng: &mut Rng) -> Self {
        let (w, h) = cover_size(rng);
        if rng.chance(0.6) { CoverPanel::Tray(TrayCover::sized(rng, w, h)) } else { CoverPanel::Access(AccessPanel::sized(rng, w, h)) }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        match self {
            CoverPanel::Tray(c) => c.build(rng),
            CoverPanel::Access(c) => c.build(rng),
        }
    }

    pub fn holes(&self) -> Vec<BoltHole> {
        match self {
            CoverPanel::Tray(c) => c.holes(),
            CoverPanel::Access(c) => c.holes(),
        }
    }
}

fn cover_size(rng: &mut Rng) -> (f32, f32) {
    let w = rng.log_range(&(80.0..350.0)) * MM;
    (w, (w * rng.range(&(0.4..1.0))).max(60.0 * MM))
}

#[derive(Clone, Debug)]
pub struct CoverHandle {
    pub d: f32,
    pub span: f32,
    pub material: Material,
}

#[derive(Clone, Debug)]
pub struct TrayCover {
    pub w: f32,
    pub h: f32,
    pub thickness: f32,
    pub radius: f32,
    pub depth: f32,
    pub sides: [bool; 4],
    pub finish: Finish,
    pub cuts: Vec<Cut>,
    pub flange_cuts: [Vec<Cut>; 4],
    pub vent: Option<(u32, u32, f32, f32)>,
    pub handle: Option<CoverHandle>,
}

impl TrayCover {
    pub fn sample(rng: &mut Rng) -> Self {
        let (w, h) = cover_size(rng);
        Self::sized(rng, w, h)
    }

    pub fn sized(rng: &mut Rng, w: f32, h: f32) -> Self {
        let t = *rng.choose(&[1.0, 1.5, 1.5, 2.0, 2.0, 3.0]) * MM;
        let r = t * rng.range(&(1.0..2.0));
        let depth = rng.range(&(10.0..35.0)) * MM;
        let four = rng.chance(0.65);
        let sides = if four { [true; 4] } else { [false, true, false, true] };
        let finish = Finish::from(sheet_finish(rng));
        let hd = clearance(*rng.choose(&[4.0, 5.0, 6.0])) * MM;
        let hr = 0.5 * hd;
        let top_holes = !four || rng.chance(0.5);
        let e = (2.0 * hr).max(8.0 * MM) + if top_holes && four { depth.min(12.0 * MM) } else { 0.0 };
        let cuts: Vec<Cut> = if top_holes {
            [Vec2::new(e, e), Vec2::new(w - e, e), Vec2::new(w - e, h - e), Vec2::new(e, h - e)].iter().map(|&c| Cut::hole(c, hd)).collect()
        } else {
            Vec::new()
        };
        let mut spec =
            Self { w, h, thickness: t, radius: r, depth, sides, finish, cuts, flange_cuts: Default::default(), vent: None, handle: None };
        let flat = depth - (r + t);
        if !top_holes && flat >= 2.5 * hr + 2.0 * t {
            for (i, f) in spec.flanges().iter().enumerate() {
                if let Some(f) = f {
                    spec.flange_cuts[i] = [0.2, 0.8].iter().map(|k| Cut::hole(Vec2::new(0.55 * flat, k * f.width), hd)).collect();
                }
            }
        }
        let vent = rng.chance(0.35) && w > 120.0 * MM && h > 80.0 * MM;
        spec.vent = vent.then(|| {
            let pitch = rng.range(&(5.0..9.0)) * MM;
            let radius = pitch * rng.range(&(0.25..0.38));
            let nx = ((w * rng.range(&(0.3..0.6))) / pitch) as u32;
            let ny = ((h * rng.range(&(0.3..0.5))) / pitch) as u32;
            (nx.max(3), ny.max(3), pitch, radius)
        });
        if !vent && rng.chance(0.3) && w > 140.0 * MM {
            let d = *rng.choose(&[8.0, 10.0]) * MM;
            let span = (*rng.choose(&[100.0, 117.0, 140.0]) * MM).min(0.7 * w);
            let material = if rng.chance(0.5) { Material::plastic(Vec3::splat(0.02), 0.4) } else { finish::chrome(rng) };
            spec.handle = Some(CoverHandle { d, span, material });
        }
        spec
    }

    fn tray<'a>(&self, holes: &'a [Vec<Vec2>], flange_holes: &'a [Vec<Vec<Vec2>>; 4], field: Option<(u32, u32, f32, f32)>) -> Tray<'a> {
        Tray { w: self.w, h: self.h, sides: self.sides, angle: -FRAC_PI_2, depth: self.depth, holes, field, flange_holes }
    }

    pub fn flanges(&self) -> [Option<SheetFlange>; 4] {
        let none = Default::default();
        self.tray(&[], &none, None).build(&mut Sheet::new(self.thickness, self.radius), &Frame::flat(Vec3::ZERO))
    }

    pub fn holes(&self) -> Vec<BoltHole> {
        let t = self.thickness;
        let mut out: Vec<BoltHole> = self.cuts.iter().filter_map(|c| flat_hole(c, t, t)).collect();
        for (f, cuts) in self.flanges().iter().zip(&self.flange_cuts) {
            let Some(f) = f else { continue };
            for c in cuts {
                if let Cut::Hole { d, .. } | Cut::Slot { width: d, .. } = *c {
                    out.push(BoltHole { at: f.at(c.center(), t), axis: -f.frame.n, d, depth: t, thread: None });
                }
            }
        }
        out
    }

    pub fn build(&self, _rng: &mut Rng) -> Part {
        let (t, w, h) = (self.thickness, self.w, self.h);
        let mut part = Part::new(
            "cover_panel",
            format!("cover {:.0}×{:.0}×{:.0}, {} mm sheet, {}", w / MM, h / MM, self.depth / MM, t / MM, self.finish.name),
        );
        let m = part.material(self.finish.material.clone());
        let mut sheet = Sheet::new(t, self.radius);
        let holes: Vec<Vec<Vec2>> = self.cuts.iter().map(Cut::outline).collect();
        let flange_holes: [Vec<Vec<Vec2>>; 4] = std::array::from_fn(|i| self.flange_cuts[i].iter().map(Cut::outline).collect());
        self.tray(&holes, &flange_holes, self.vent).build(&mut sheet, &Frame::flat(Vec3::ZERO));
        part.add(m, &sheet.shape);
        part.hulls(sheet.hulls);
        let center = Vec3::new(0.5 * w, t, -0.5 * h);
        if let Some(handle) = &self.handle {
            let (d, span) = (handle.d, handle.span);
            let slot = part.material(handle.material.clone());
            part.add(slot, &bar_handle(center, span, 4.0 * d, d));
            part.hull(hull::cuboid(
                center + Vec3::new(-0.5 * span - d, 0.0, -0.5 * d),
                center + Vec3::new(0.5 * span + d, 4.5 * d, 0.5 * d),
            ));
        }
        let turned = maps_onto(&self.cuts, &self.cuts, |p| Vec2::new(w, h) - p)
            && (0..2).all(|i| self.sides[i] == self.sides[i + 2] && maps_onto(&self.flange_cuts[i], &self.flange_cuts[i + 2], |p| p));
        if turned {
            part.symmetry(Symmetry::cyclic(Vec3::Y, 2).transformed(Affine3A::from_translation(center)));
        }
        part
    }
}

#[derive(Clone, Debug)]
pub struct AccessPanel {
    pub w: f32,
    pub h: f32,
    pub thickness: f32,
    pub finish: Finish,
    pub quarter_turn: bool,
    pub size: &'static Metric,
    pub fasteners: Vec<Vec2>,
    pub gasket: Finish,
    pub gasket_height: f32,
    pub gasket_width: f32,
}

impl AccessPanel {
    pub fn sample(rng: &mut Rng) -> Self {
        let (w, h) = cover_size(rng);
        Self::sized(rng, w, h)
    }

    pub fn sized(rng: &mut Rng, w: f32, h: f32) -> Self {
        let t = *rng.choose(&[2.0, 3.0, 3.0, 4.0, 5.0]) * MM;
        let finish = match rng.below(4) {
            0 => Finish { name: "stainless 1.4301", material: finish::stainless(rng, Grain::U) },
            1 => Finish { name: "aluminium", material: finish::aluminium(rng, Grain::U) },
            _ => {
                let c = finish::machine_color(rng);
                Finish { name: "powder coated", material: finish::powder_coat(rng, c) }
            }
        };
        let quarter_turn = rng.chance(0.35);
        let size = Metric::of(*rng.choose(&[4.0, 5.0, 6.0]));
        let gasket = Finish::from(finish::elastomer(rng));
        let gasket_height = rng.range(&(2.0..4.0)) * MM;
        let gasket_width = rng.range(&(6.0..12.0)) * MM;
        let mut spec = Self { w, h, thickness: t, finish, quarter_turn, size, fasteners: Vec::new(), gasket, gasket_height, gasket_width };
        spec.fasteners = spec.edge_pattern();
        spec
    }

    fn edge(&self) -> f32 {
        10.0 * MM + self.size.d * MM
    }

    pub fn edge_pattern(&self) -> Vec<Vec2> {
        let (w, h, e) = (self.w, self.h, self.edge());
        let per_side = |len: f32| ((len - 2.0 * e) / 120.0 / MM).ceil().max(1.0) as u32;
        let (nx, nz) = if self.quarter_turn { (1, 1) } else { (per_side(w), per_side(h)) };
        let mut spots = Vec::new();
        for i in 0..=nx {
            for j in 0..=nz {
                if i == 0 || j == 0 || i == nx || j == nz {
                    spots.push(Vec2::new(
                        -0.5 * w + e + (w - 2.0 * e) * i as f32 / nx as f32,
                        -0.5 * h + e + (h - 2.0 * e) * j as f32 / nz as f32,
                    ));
                }
            }
        }
        spots
    }

    pub fn holes(&self) -> Vec<BoltHole> {
        let d = clearance(self.size.d) * MM;
        let t = self.thickness;
        self.fasteners
            .iter()
            .map(|p| BoltHole { at: Vec3::new(p.x, 0.5 * t, -p.y), axis: Vec3::NEG_Y, d, depth: t, thread: None })
            .collect()
    }

    pub fn seat(&self) -> f32 {
        -0.5 * self.thickness - self.gasket_height
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (w, h, t) = (self.w, self.h, self.thickness);
        let quarter_turn = self.quarter_turn;
        let mut panel = Block::new(Vec3::new(w, t, h), 0.3 * MM);
        let e = self.edge();
        let mut part = Part::new(
            "cover_panel",
            format!(
                "access panel {:.0}×{:.0}×{}, {}, {}",
                w / MM,
                h / MM,
                t / MM,
                self.finish.name,
                if quarter_turn { "quarter-turn fasteners" } else { "countersunk screws" }
            ),
        );
        let m = part.material(self.finish.material.clone());
        let hole = 0.5 * clearance(self.size.d) * MM;
        let head = if quarter_turn { 0.5 * 16.0 * MM } else { 0.5 * (2.0 * self.size.d + 0.5) * MM };
        let sink = (head - hole).min(0.8 * t);
        let screws_m = if quarter_turn { Material::plastic(Vec3::splat(0.03), 0.4) } else { finish::stainless(rng, Grain::None) };
        let screws = part.material(screws_m.clone());
        let gh = self.gasket_height;
        let y0 = -0.5 * t;
        for (k, &at) in self.fasteners.iter().enumerate() {
            if quarter_turn {
                panel.add(
                    2,
                    Feature::bore(
                        &Bore::new(head)
                            .then(Step::Bore { r: head, depth: 0.0 })
                            .then(Step::Shoulder { r: hole })
                            .then(Step::Bore { r: hole, depth: t }),
                        at,
                        32,
                    ),
                );
                let base = Vec3::new(at.x, 0.5 * t, -at.y);
                let mut joint = Joint::revolute(format!("fastener_{k}"), 0, 0, Vec3::Y, base, 0.0..FRAC_PI_2);
                if k > 0 {
                    joint = joint.mimic(0, 1.0, 0.0);
                }
                let link = part.joint(format!("fastener_{k}"), joint);
                let slot = part.material_on(link, screws_m.clone());
                let profile = rounded(
                    &[Vec2::new(0.0, 0.0), Vec2::new(head * 1.1, 0.0), Vec2::new(head * 1.1, 0.25 * head), Vec2::new(0.0, 0.45 * head)],
                    &[Corner::Sharp, Corner::Sharp, Corner::Fillet(0.3 * head)],
                    false,
                );
                part.add(slot, &revolve(&profile, 32).transformed(Affine3A::from_translation(base)));
                let (wing_lo, wing_hi) =
                    (base + Vec3::new(-0.8 * head, 0.3 * head, -0.12 * head), base + Vec3::new(0.8 * head, 0.62 * head, 0.12 * head));
                part.add(slot, &crate::mesh::cuboid(wing_lo, wing_hi));
                let stud = hole - 0.3 * MM;
                let bottom = y0 - 0.8 * gh;
                part.add(
                    slot,
                    &cylinder(stud, bottom, 0.5 * t + 0.1 * MM, 0.3 * MM, 20)
                        .transformed(Affine3A::from_translation(Vec3::new(at.x, 0.0, -at.y))),
                );
                let pin = 0.6 * MM;
                let (pin_lo, pin_hi) = (
                    Vec3::new(at.x - hole - 1.5 * MM, bottom + 0.4 * MM, -at.y - pin),
                    Vec3::new(at.x + hole + 1.5 * MM, bottom + 0.4 * MM + 2.0 * pin, -at.y + pin),
                );
                part.add(slot, &crate::mesh::cuboid(pin_lo, pin_hi));
                part.hull_on(link, hull::transformed(&hull::cylinder(1.1 * head, 0.0, 0.62 * head), Affine3A::from_translation(base)));
                part.hull_on(
                    link,
                    hull::cuboid(
                        Vec3::new(at.x - hole - 1.5 * MM, bottom, -at.y - stud),
                        Vec3::new(at.x + hole + 1.5 * MM, y0, -at.y + stud),
                    ),
                );
            } else {
                panel.add(2, Feature::bore(&Bore::through(hole, t, sink), at, 24));
                let k = sink * 0.98;
                let profile = [Vec2::new(0.0, -k), Vec2::new(hole + sink - 0.02 * MM, 0.0), Vec2::new(0.0, 0.0)];
                let base = Vec3::new(at.x, 0.5 * t - 0.05 * MM, -at.y);
                part.add(screws, &revolve(&[profile[0], profile[1], profile[2]], 32).transformed(Affine3A::from_translation(base)));
            }
        }
        part.add(m, &panel.shape());
        let gasket = part.material(self.gasket.material.clone());
        let gw = self.gasket_width;
        let inset = e + hole + 0.5 * gw + 2.0 * MM;
        let ring = rounded_rect(Vec2::new(w - 2.0 * inset, h - 2.0 * inset), gw);
        let mut section = rounded(
            &[
                Vec2::new(-0.5 * gw, y0 - gh),
                Vec2::new(0.5 * gw, y0 - gh),
                Vec2::new(0.5 * gw, y0 + 0.2 * MM),
                Vec2::new(-0.5 * gw, y0 + 0.2 * MM),
            ],
            &[Corner::Fillet(0.3 * gh), Corner::Fillet(0.3 * gh), Corner::Sharp, Corner::Sharp],
            true,
        );
        section.push(section[0]);
        part.add(gasket, &lathe(&ring, &section));
        part.name = format!("{}, {} gasket", part.name, self.gasket.name);
        part.hull(hull::cuboid(Vec3::new(-0.5 * w, y0 - gh, -0.5 * h), Vec3::new(0.5 * w, 0.5 * t, 0.5 * h)));
        let spots: Vec<Cut> = self.fasteners.iter().map(|&p| Cut::hole(p, 1.0 * MM)).collect();
        if maps_onto(&spots, &spots, |p| -p) {
            part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
        }
        part
    }
}

pub fn cover_panel(rng: &mut Rng) -> Part {
    CoverPanel::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum GuardInfill {
    Mesh { wire: f32, pitch: f32 },
    Perforated { pitch: f32, radius: f32 },
    Polycarbonate { thickness: f32 },
}

#[derive(Clone, Debug)]
pub struct GuardPanel {
    pub w: f32,
    pub h: f32,
    pub tube: f32,
    pub wall: f32,
    pub finish: Finish,
    pub infill: GuardInfill,
    pub infill_material: Material,
}

impl GuardPanel {
    pub fn sample(rng: &mut Rng) -> Self {
        let w = rng.range(&(200.0..400.0)) * MM;
        let h = rng.range(&(150.0..400.0)) * MM;
        let tube = *rng.choose(&[20.0, 20.0, 25.0, 30.0]) * MM;
        let wall = *rng.choose(&[1.5, 2.0]) * MM;
        let color = match rng.below(4) {
            0 => Vec3::new(0.75, 0.55, 0.02),
            1 => Vec3::splat(0.02),
            2 => Vec3::new(0.62, 0.64, 0.62),
            _ => finish::machine_color(rng),
        };
        let galvanized = rng.chance(0.15);
        let finish = if galvanized {
            Finish { name: "galvanized", material: finish::galvanized(rng) }
        } else {
            Finish { name: "powder coated", material: finish::powder_coat(rng, color) }
        };
        let (infill, infill_material) = match rng.below(3) {
            0 => {
                let wire = *rng.choose(&[2.0, 2.5, 3.0, 4.0]) * MM;
                let pitch = *rng.choose(&[20.0, 25.0, 30.0, 40.0, 50.0]) * MM;
                let m = if galvanized || rng.chance(0.3) { finish::galvanized(rng) } else { finish.material.clone() };
                (GuardInfill::Mesh { wire, pitch }, m)
            }
            1 => {
                let pitch = *rng.choose(&[8.0, 10.0, 12.0, 15.0]) * MM;
                let radius = pitch * rng.range(&(0.25..0.4));
                let m = if galvanized { finish::galvanized(rng) } else { finish.material.clone() };
                (GuardInfill::Perforated { pitch, radius }, m)
            }
            _ => {
                let thickness = *rng.choose(&[4.0, 5.0, 6.0]) * MM;
                (GuardInfill::Polycarbonate { thickness }, polycarbonate(rng))
            }
        };
        Self { w, h, tube, wall, finish, infill, infill_material }
    }

    pub fn opening(&self) -> Vec2 {
        Vec2::new(self.w - 2.0 * self.tube, self.h - 2.0 * self.tube)
    }

    pub fn build(&self, _rng: &mut Rng) -> Part {
        let (w, h, tube, wall) = (self.w, self.h, self.tube, self.wall);
        let infill_name = match self.infill {
            GuardInfill::Mesh { .. } => "welded mesh",
            GuardInfill::Perforated { .. } => "perforated sheet",
            GuardInfill::Polycarbonate { .. } => "polycarbonate",
        };
        let mut part = Part::new(
            "guard_panel",
            format!("guard panel {:.0}×{:.0}, {}×{} tube frame, {infill_name}", w / MM, h / MM, tube / MM, tube / MM),
        );
        let frame = part.material(self.finish.material.clone());
        let half = 0.5 * tube;
        let section = rounded_rect(Vec2::splat(tube), 1.5 * wall);
        let bore = rounded_rect(Vec2::splat(tube - 2.0 * wall), 0.5 * wall);
        let shift = |s: &[Vec2]| s.iter().map(|p| *p - Vec2::new(half, 0.0)).collect::<Vec<_>>();
        let (section, bore) = (shift(&section), shift(&bore));
        for (out, along, reach, length) in [
            (Vec3::X, Vec3::Z, 0.5 * w, h),
            (Vec3::NEG_X, Vec3::NEG_Z, 0.5 * w, h),
            (Vec3::Z, Vec3::NEG_X, 0.5 * h, w),
            (Vec3::NEG_Z, Vec3::X, 0.5 * h, w),
        ] {
            let member = mitred(&section, std::slice::from_ref(&bore), length);
            let place = Affine3A::from_mat3_translation(Mat3::from_cols(out, Vec3::Y, along), out * reach);
            part.add(frame, &member.transformed(place));
            part.hull(hull::transformed(&hull::cuboid(Vec3::new(-tube, -half, -0.5 * length), Vec3::new(0.0, half, 0.5 * length)), place));
        }
        let inner = self.opening();
        let fill = part.material(self.infill_material.clone());
        match self.infill {
            GuardInfill::Mesh { wire: d, pitch } => {
                let seg = 10;
                let reach = Vec2::new(0.5 * w - 0.5 * tube, 0.5 * h - 0.5 * tube);
                let nx = (inner.x / pitch).floor() as i32;
                let nz = (inner.y / pitch).floor() as i32;
                for i in 0..nx {
                    let x = (i as f32 - 0.5 * (nx - 1) as f32) * pitch;
                    let c = cylinder(0.5 * d, -reach.y, reach.y, 0.0, seg);
                    part.add(
                        fill,
                        &c.transformed(Affine3A::from_rotation_translation(Quat::from_rotation_x(FRAC_PI_2), Vec3::new(x, -0.5 * d, 0.0))),
                    );
                }
                for j in 0..nz {
                    let z = (j as f32 - 0.5 * (nz - 1) as f32) * pitch;
                    let c = cylinder(0.5 * d, -reach.x, reach.x, 0.0, seg);
                    part.add(
                        fill,
                        &c.transformed(Affine3A::from_rotation_translation(Quat::from_rotation_z(FRAC_PI_2), Vec3::new(0.0, 0.5 * d, z))),
                    );
                }
                part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
            }
            GuardInfill::Perforated { pitch, radius } => {
                let t = 1.5 * MM;
                let edge = inner + Vec2::splat(tube);
                let nx = ((inner.x - 4.0 * MM) / pitch).floor() as u32;
                let ny = ((inner.y - 4.0 * MM) / pitch).floor() as u32;
                let sheet = perforated(&rect(-0.5 * edge, 0.5 * edge), &[], Vec2::ZERO, nx, ny, pitch, radius, -0.5 * t, 0.5 * t);
                part.add(fill, &sheet.transformed(LAY_FLAT));
                part.symmetry(Symmetry::dihedral(Vec3::Y, 2, Vec3::X));
            }
            GuardInfill::Polycarbonate { thickness: t } => {
                let pane = inner + Vec2::splat(tube);
                part.add(fill, &plate(&rect(-0.5 * pane, 0.5 * pane), &[], -0.5 * t, 0.5 * t, 0.3 * MM));
                part.symmetry(Symmetry::dihedral(Vec3::Y, 2, Vec3::X));
            }
        }
        part
    }
}

pub fn guard_panel(rng: &mut Rng) -> Part {
    GuardPanel::sample(rng).build(rng)
}
