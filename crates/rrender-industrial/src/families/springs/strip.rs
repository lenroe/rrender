use std::f32::consts::{FRAC_PI_2, PI, TAU};

use glam::{Affine3A, Mat3, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::{MM, SpringFinish, coil_hulls};
use crate::Part;
use crate::finish::Grain;
use crate::hull::{self, Hull};
use crate::mesh::{Corner, Shape, circle, circle_at, prism, revolve_closed, rounded, segments_for, sweep};
use crate::metric;

fn strip_section(width: f32, thickness: f32) -> Vec<Vec2> {
    let (w, t) = (0.5 * width, 0.5 * thickness);
    vec![Vec2::new(-w, -t), Vec2::new(w, -t), Vec2::new(w, t), Vec2::new(-w, t)]
}

fn flat_strip(outline: &[Vec2], holes: &[Vec<Vec2>], thickness: f32, at: Vec3, dir: Vec3, width_dir: Vec3) -> Shape {
    let frame = Affine3A::from_mat3_translation(Mat3::from_cols(dir, width_dir, dir.cross(width_dir)), at);
    prism(outline, holes, -0.5 * thickness, 0.5 * thickness, 0.0).transformed(frame)
}

pub(super) fn constant_force_spring(rng: &mut Rng) -> Part {
    ConstantForceSpring::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct ConstantForceSpring {
    pub width: f32,
    pub thickness: f32,
    pub inner: f32,
    pub turns: f32,
    pub tab: f32,
    pub drum: bool,
    pub finish: SpringFinish,
}

impl ConstantForceSpring {
    pub fn sample(rng: &mut Rng) -> Self {
        let width = *rng.choose(&[6.0, 8.0, 10.0, 12.7, 15.0, 19.0, 25.4, 32.0, 50.0]);
        let thickness = rng.range(&(0.1..0.45));
        let inner = (rng.range(&(90.0..160.0)) * thickness).max(4.0).round();
        let turns = rng.count(&(5..18)) as f32 + rng.f32();
        let tab = rng.range(&(0.8..3.0)) * inner;
        let drum = rng.chance(0.3);
        let finish = SpringFinish::sample_stainless(rng, 0.8, SpringFinish::Stainless);
        Self { width, thickness, inner, turns, tab, drum, finish }
    }

    pub fn outer_diameter(&self) -> f32 {
        2.0 * (0.5 * self.inner + self.thickness * (1.0 + 1.04 * self.turns)) * MM
    }

    pub fn inner_diameter(&self) -> f32 {
        self.inner * MM
    }

    pub fn tab_hole(&self) -> Vec3 {
        let (end, dir) = self.tab_start();
        let width = self.width * MM;
        end + dir * (self.tab * MM - 0.5 * width)
    }

    fn tab_start(&self) -> (Vec3, Vec3) {
        let (t, r0) = (self.thickness * MM, 0.5 * self.inner * MM);
        let pitch = 1.04 * t;
        let a = TAU * self.turns;
        let at = |a: f32| {
            let r = r0 + 0.5 * t + pitch * a / TAU;
            Vec3::new(r * a.cos(), 0.0, -r * a.sin())
        };
        let n = (self.turns * 64.0) as usize;
        (at(a), (at(a) - at(TAU * self.turns * (n - 1) as f32 / n as f32)).normalize())
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let width = self.width * MM;
        let t = self.thickness * MM;
        let r0 = 0.5 * self.inner * MM;
        let turns = self.turns;
        let tail = self.tab * MM;
        let drum = self.drum;
        let (finish_name, material) = (self.finish.name(), self.finish.material(rng, Grain::U));
        let mut part = Part::new(
            "constant_force_spring",
            format!(
                "Constant force spring {}×{} strip, ID {}{}, {finish_name}",
                metric::mm(width, 2),
                metric::mm(t, 2),
                metric::mm(2.0 * r0, 2),
                if drum { ", on drum" } else { "" }
            ),
        );
        let slot = part.material(material);

        let pitch = 1.04 * t;
        let per_turn = 64;
        let n = (turns * per_turn as f32) as usize;
        let path: Vec<Vec3> = (0..=n)
            .map(|k| {
                let a = TAU * turns * k as f32 / n as f32;
                let r = r0 + 0.5 * t + pitch * a / TAU;
                Vec3::new(r * a.cos(), 0.0, -r * a.sin())
            })
            .collect();
        part.add(slot, &sweep(&path, &strip_section(width, t), false, true, Vec3::Y));
        let end = path[n];
        let dir = (path[n] - path[n - 1]).normalize();
        let hole = (0.12 * width).max(1.5 * MM);
        let outline = rounded(
            &[Vec2::new(0.0, -0.5 * width), Vec2::new(tail, -0.5 * width), Vec2::new(tail, 0.5 * width), Vec2::new(0.0, 0.5 * width)],
            &[Corner::Sharp, Corner::Fillet(0.3 * width), Corner::Fillet(0.3 * width), Corner::Sharp],
            true,
        );
        let bore: Vec<Vec2> = circle_at(Vec2::new(tail - 0.5 * width, 0.0), hole, 24);
        part.add(slot, &flat_strip(&outline, &[bore], t, end, dir, Vec3::Y));
        let outer = r0 + t + pitch * turns;
        if !drum {
            part.hulls(coil_hulls((r0, outer), -0.5 * width, (r0, outer), 0.5 * width, 8));
        }
        let side = dir.cross(Vec3::Y);
        part.hull(
            [Vec3::ZERO, dir * tail]
                .into_iter()
                .flat_map(|s| {
                    [-1.0f32, 1.0]
                        .into_iter()
                        .flat_map(move |w| [-1.0f32, 1.0].map(|k| end + s + Vec3::Y * 0.5 * width * w + side * 0.5 * t * k))
                })
                .collect(),
        );
        if drum {
            let plastic = part.material(Material::plastic(*rng.choose(&[Vec3::splat(0.02), Vec3::new(0.8, 0.79, 0.75)]), 0.4));
            let (bore_r, hub) = (0.35 * r0, r0 - 0.1 * MM);
            let flange = outer + rng.range(&(1.0..3.0)) * MM;
            let ft = (0.08 * width).max(1.0 * MM);
            let (y0, y1) = (-0.5 * width - ft, 0.5 * width + ft);
            let pts = [
                Vec2::new(bore_r, y0),
                Vec2::new(flange, y0),
                Vec2::new(flange, y0 + ft),
                Vec2::new(hub, y0 + ft),
                Vec2::new(hub, y1 - ft),
                Vec2::new(flange, y1 - ft),
                Vec2::new(flange, y1),
                Vec2::new(bore_r, y1),
            ];
            let c = Corner::Chamfer(0.25 * ft);
            let section = rounded(&pts, &[c, c, c, Corner::Fillet(0.3 * ft), Corner::Fillet(0.3 * ft), c, c, c], true);
            part.add(plastic, &revolve_closed(&section, segments_for(flange) + 16));
            part.hulls(hull::ring(bore_r, flange, y0, y1, 8));
        }
        part
    }
}

enum Run {
    Straight { length: f32, holes: Vec<(f32, f32)>, round: bool },
    Bend { radius: f32, angle: f32 },
}

fn bent_strip(runs: &[Run], heading: f32, width: f32, t: f32) -> (Shape, Vec<Hull>) {
    let mut shape = Shape::new();
    let mut hulls = Vec::new();
    let (mut p, mut theta) = (Vec2::ZERO, heading);
    let section = strip_section(width, t);
    let first_straight = runs.iter().position(|r| matches!(r, Run::Straight { .. }));
    let last_straight = runs.iter().rposition(|r| matches!(r, Run::Straight { .. }));
    for (i, run) in runs.iter().enumerate() {
        let dir = Vec2::from_angle(theta);
        match run {
            Run::Straight { length, holes, round } => {
                let fillet = |end: bool| if *round && end { Corner::Fillet(0.49 * width) } else { Corner::Sharp };
                let start_free = Some(i) == first_straight && i == 0;
                let end_free = Some(i) == last_straight && i == runs.len() - 1;
                let outline = rounded(
                    &[
                        Vec2::new(0.0, -0.5 * width),
                        Vec2::new(*length, -0.5 * width),
                        Vec2::new(*length, 0.5 * width),
                        Vec2::new(0.0, 0.5 * width),
                    ],
                    &[fillet(start_free), fillet(end_free), fillet(end_free), fillet(start_free)],
                    true,
                );
                let cutouts: Vec<Vec<Vec2>> =
                    holes.iter().map(|&(at, r)| circle(r, 24).into_iter().map(|q| q + Vec2::new(at, 0.0)).collect()).collect();
                let at = p.extend(0.0);
                let d3 = dir.extend(0.0);
                shape.append(&flat_strip(&outline, &cutouts, t, at, d3, Vec3::Z));
                let side = d3.cross(Vec3::Z);
                hulls.push(
                    [at, at + d3 * *length]
                        .into_iter()
                        .flat_map(|q| {
                            [-1.0f32, 1.0]
                                .into_iter()
                                .flat_map(move |w| [-1.0f32, 1.0].map(|k| q + Vec3::Z * 0.5 * width * w + side * 0.5 * t * k))
                        })
                        .collect(),
                );
                p += dir * *length;
            }
            Run::Bend { radius, angle } => {
                let s = angle.signum();
                let left = Vec2::new(-theta.sin(), theta.cos());
                let center = p + left * s * *radius;
                let steps = ((angle.abs() / (PI / 24.0)).ceil() as usize).max(2);
                let path: Vec<Vec3> = (0..=steps)
                    .map(|k| {
                        let a = theta + angle * k as f32 / steps as f32;
                        (center - Vec2::new(-a.sin(), a.cos()) * s * *radius).extend(0.0)
                    })
                    .collect();
                shape.append(&sweep(&path, &section, false, true, Vec3::Z));
                let pieces = ((angle.abs() / (PI / 3.0)).ceil() as usize).max(1);
                let per = steps.div_ceil(pieces);
                for k in 0..pieces {
                    let (a, b) = (k * per, ((k + 1) * per).min(steps));
                    let mut h = Vec::new();
                    for q in &path[a..=b] {
                        let outward = (q.truncate() - center).normalize_or_zero().extend(0.0);
                        for w in [-1.0, 1.0] {
                            for o in [-1.0, 1.0] {
                                h.push(*q + Vec3::Z * 0.5 * width * w + outward * 0.5 * t * o);
                            }
                        }
                    }
                    hulls.push(h);
                }
                p = path[steps].truncate();
                theta += angle;
            }
        }
    }
    (shape, hulls)
}

pub(super) fn flat_spring(rng: &mut Rng) -> Part {
    FlatSpring::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum FlatStyle {
    Leaf,
    Z,
    Clip { gap: f32 },
}

#[derive(Clone, Debug)]
pub struct FlatSpring {
    pub width: f32,
    pub thickness: f32,
    pub style: FlatStyle,
    pub finish: SpringFinish,
}

impl FlatSpring {
    pub fn sample(rng: &mut Rng) -> Self {
        let width = rng.range(&(5.0..22.0)).round();
        let thickness = *rng.choose(&[0.3, 0.4, 0.5, 0.6, 0.8, 1.0, 1.2, 1.5]);
        let style = match rng.below(10) {
            0..=4 => FlatStyle::Leaf,
            5..=6 => FlatStyle::Z,
            _ => FlatStyle::Clip { gap: rng.range(&(0.8..3.0)) },
        };
        Self { width, thickness, style, finish: SpringFinish::sample(rng) }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let width = self.width * MM;
        let t = self.thickness * MM;
        let (finish_name, material) = (self.finish.name(), self.finish.material(rng, Grain::U));
        let hole = |rng: &mut Rng| (rng.range(&(0.18..0.3)) * width).max(1.2 * MM);
        let bend_r = |rng: &mut Rng| t * rng.range(&(1.5..4.0));
        let (what, runs, heading, symmetric_at) = match self.style {
            FlatStyle::Leaf => {
                let base = rng.range(&(10.0..20.0)) * MM;
                let blade = rng.range(&(20.0..90.0)) * MM;
                let r = hole(rng);
                let holes = if rng.chance(0.5) {
                    vec![(0.5 * base, r.min(0.25 * base))]
                } else {
                    let r = r.min(0.12 * base);
                    vec![(0.28 * base, r), (0.72 * base, r)]
                };
                let rise = rng.range(&(0.1..0.5));
                let mut runs = vec![
                    Run::Straight { length: base, holes, round: true },
                    Run::Bend { radius: bend_r(rng), angle: rise },
                    Run::Straight { length: blade, holes: vec![], round: false },
                ];
                if rng.chance(0.6) {
                    runs.push(Run::Bend { radius: bend_r(rng) * 2.0, angle: -rng.range(&(0.5..1.2)) });
                    runs.push(Run::Straight { length: rng.range(&(3.0..10.0)) * MM, holes: vec![], round: true });
                } else if let Some(Run::Straight { round, .. }) = runs.last_mut() {
                    *round = true;
                }
                ("Leaf spring", runs, 0.0, None)
            }
            FlatStyle::Z => {
                let (a, b) = (rng.range(&(8.0..25.0)) * MM, rng.range(&(8.0..25.0)) * MM);
                let web = rng.range(&(10.0..40.0)) * MM;
                let r = bend_r(rng);
                let runs = vec![
                    Run::Straight { length: a, holes: vec![(0.5 * a, hole(rng).min(0.3 * a))], round: true },
                    Run::Bend { radius: r, angle: FRAC_PI_2 * rng.range(&(0.7..1.0)) },
                    Run::Straight { length: web, holes: vec![], round: false },
                    Run::Bend { radius: r, angle: -FRAC_PI_2 * rng.range(&(0.7..1.0)) },
                    Run::Straight { length: b, holes: vec![(0.5 * b, hole(rng).min(0.3 * b))], round: true },
                ];
                ("Z spring", runs, 0.0, None)
            }
            FlatStyle::Clip { gap } => {
                let arm = rng.range(&(10.0..35.0)) * MM;
                let gap = gap * MM;
                let radius = 0.5 * (gap + t);
                let flare = rng.range(&(3.0..8.0)) * MM;
                let beta = rng.range(&(0.4..0.8));
                let rf = bend_r(rng);
                let holed = rng.chance(0.4);
                let holes = if holed { vec![(0.45 * arm, hole(rng).min(0.25 * arm))] } else { vec![] };
                let runs = vec![
                    Run::Straight { length: flare, holes: vec![], round: false },
                    Run::Bend { radius: rf, angle: -beta },
                    Run::Straight { length: arm, holes: holes.clone(), round: false },
                    Run::Bend { radius, angle: PI },
                    Run::Straight { length: arm, holes: holes.iter().map(|&(a, r)| (arm - a, r)).collect(), round: false },
                    Run::Bend { radius: rf, angle: -beta },
                    Run::Straight { length: flare, holes: vec![], round: false },
                ];
                ("Spring clip", runs, beta, Some(radius))
            }
        };
        let (shape, hulls) = bent_strip(&runs, heading, width, t);
        let mut part = Part::new("flat_spring", format!("{what} {}×{} strip, {finish_name}", metric::mm(width, 2), metric::mm(t, 2)));
        let slot = part.material(material);
        part.add(slot, &shape);
        part.hulls(hulls);
        if let Some(radius) = symmetric_at {
            let first_arm_y = shape_min_arm_y(&runs, heading);
            let mid = first_arm_y + radius;
            part.symmetry(Symmetry::cyclic(Vec3::X, 2).transformed(Affine3A::from_translation(Vec3::new(0.0, mid, 0.0))));
        }
        part
    }
}

fn shape_min_arm_y(runs: &[Run], heading: f32) -> f32 {
    let (mut p, mut theta) = (Vec2::ZERO, heading);
    for run in runs.iter().take(2) {
        match run {
            Run::Straight { length, .. } => p += Vec2::from_angle(theta) * *length,
            Run::Bend { radius, angle } => {
                let s = angle.signum();
                let center = p + Vec2::new(-theta.sin(), theta.cos()) * s * *radius;
                theta += angle;
                p = center - Vec2::new(-theta.sin(), theta.cos()) * s * *radius;
            }
        }
    }
    p.y
}
