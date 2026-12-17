use std::f32::consts::{FRAC_PI_2, PI};
use std::ops::Range;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::shapes::{ChamferedHole, Finish, dome, hex_prism, loft, plate, stud, thread_travel};
use crate::finish;
use crate::mesh::{Corner, LAY_FLAT, circle_at, convex_hull, revolve, rounded, rounded_rect};
use crate::metric::{self, MM, Metric};
use crate::{Joint, Part, hull};

fn side_plate(outline: &[Vec2], z0: f32, z1: f32, edge: f32) -> crate::mesh::Shape {
    plate(outline, &[], z0, z1, edge, edge)
}

fn rivet(at: Vec2, r: f32, half: f32) -> crate::mesh::Shape {
    let head = 0.6 * r;
    let profile: Vec<Vec2> = rounded(
        &[Vec2::new(0.0, -half - head), Vec2::new(1.6 * r, -half - head), Vec2::new(1.6 * r, half + head), Vec2::new(0.0, half + head)],
        &[Corner::Sharp, Corner::Fillet(0.9 * head), Corner::Fillet(0.9 * head)],
        false,
    )
    .into_iter()
    .map(|p| if p.y.abs() < half { Vec2::new(r, p.y) } else { p })
    .collect();
    revolve(&profile, 24).transformed(Affine3A::from_translation(at.extend(0.0)) * Affine3A::from_rotation_x(FRAC_PI_2))
}

#[derive(Clone, Copy, Debug)]
struct Linkage {
    a: Vec2,
    b: Vec2,
    c: Vec2,
    d: Option<Vec2>,
}

#[derive(Clone, Copy, Debug)]
struct Fit {
    follower: f32,
    coupler: f32,
    gap: f32,
}

impl Linkage {
    fn solve(&self, theta: f32) -> Option<(f32, f32)> {
        let len = self.b.distance(self.c);
        let steps = 48;
        let mut c = self.c;
        let mut b = self.b;
        for k in 1..=steps {
            b = self.a + Vec2::from_angle(theta * k as f32 / steps as f32).rotate(self.b - self.a);
            c = match self.d {
                Some(d) => {
                    let r = self.c.distance(d);
                    let gap = b - d;
                    let dist = gap.length();
                    if dist > r + len || dist < (r - len).abs() || dist < 1e-9 {
                        return None;
                    }
                    let along = (dist * dist + r * r - len * len) / (2.0 * dist);
                    let across = (r * r - along * along).max(0.0).sqrt();
                    let base = d + gap / dist * along;
                    let perp = gap.perp() / dist * across;
                    let (p, q) = (base + perp, base - perp);
                    if p.distance(c) < q.distance(c) { p } else { q }
                }
                None => {
                    let dy = self.c.y - b.y;
                    let dx = (len * len - dy * dy).max(-1.0);
                    if dx < 0.0 {
                        return None;
                    }
                    let (p, q) = (Vec2::new(b.x + dx.sqrt(), self.c.y), Vec2::new(b.x - dx.sqrt(), self.c.y));
                    if p.distance(c) < q.distance(c) { p } else { q }
                }
            };
        }
        let follower = match self.d {
            Some(d) => (self.c - d).angle_to(c - d),
            None => c.x - self.c.x,
        };
        Some((follower, (self.c - self.b).angle_to(c - b) - theta))
    }

    fn fit(&self, range: &Range<f32>) -> Option<Fit> {
        let n = 24;
        let samples: Vec<(f32, f32, f32)> = (0..=n)
            .map(|k| range.start + (range.end - range.start) * k as f32 / n as f32)
            .filter(|t| t.abs() > 1e-4)
            .map(|t| self.solve(t).map(|(f, c)| (t, f, c)))
            .collect::<Option<_>>()?;
        let tt: f32 = samples.iter().map(|s| s.0 * s.0).sum();
        let follower = samples.iter().map(|s| s.0 * s.1).sum::<f32>() / tt;
        let coupler = samples.iter().map(|s| s.0 * s.2).sum::<f32>() / tt;
        let gap = samples
            .iter()
            .map(|&(t, _, _)| {
                let by_follower = match self.d {
                    Some(d) => d + Vec2::from_angle(follower * t).rotate(self.c - d),
                    None => self.c + Vec2::X * (follower * t),
                };
                let b = self.a + Vec2::from_angle(t).rotate(self.b - self.a);
                let by_coupler = b + Vec2::from_angle(t + coupler * t).rotate(self.c - self.b);
                by_follower.distance(by_coupler)
            })
            .fold(0.0, f32::max);
        Some(Fit { follower, coupler, gap })
    }
}

#[allow(clippy::too_many_arguments)]
fn spindle(part: &mut Part, arm: usize, steel: &Material, pad: Material, size: &Metric, at: f32, top: f32, bottom: f32, tip: f32) {
    let d = size.d * MM;
    let pitch = size.pitch * MM;
    let s = size.hex * MM;
    let nut = 0.8 * size.nut * MM;
    let head = size.hex_head * MM;
    let screw_top = top + nut + 1.0 * MM;
    let pad_h = (1.1 * d).max(5.0 * MM);
    let length = screw_top - (tip + 0.6 * pad_h);
    let travel = (-0.8 * MM)..(bottom - nut - 1.0 * MM - (tip + pad_h));
    let link = part.joint("spindle", thread_travel("spindle", arm, Vec3::Y, Vec3::new(at, top, 0.0), pitch, travel));
    let screw = part.material_on(link, steel.clone());
    let nuts = part.material_on(arm, steel.clone());
    let pad = part.material_on(link, pad);
    let x = Affine3A::from_translation(Vec3::new(at, 0.0, 0.0));
    part.add(screw, &stud(d, pitch, length, 0.3 * head).transformed(x * Affine3A::from_translation(Vec3::new(0.0, screw_top, 0.0))));
    part.add(screw, &hex_prism(s, head, 0.0, false, true).transformed(x * Affine3A::from_translation(Vec3::new(0.0, screw_top, 0.0))));
    let minor = metric::external_minor(d, pitch);
    part.add(
        nuts,
        &hex_prism(s, nut, minor, true, true)
            .transformed(x * Affine3A::from_translation(Vec3::new(0.0, top, 0.0)) * Affine3A::from_rotation_y(0.3)),
    );
    part.add(
        nuts,
        &hex_prism(s, nut, minor, true, true)
            .transformed(x * Affine3A::from_translation(Vec3::new(0.0, bottom - nut, 0.0)) * Affine3A::from_rotation_y(0.7)),
    );
    let r = (1.4 * d).max(6.0 * MM);
    let profile = rounded(
        &[
            Vec2::new(0.0, tip),
            Vec2::new(r, tip + 0.05 * pad_h),
            Vec2::new(r, tip + 0.7 * pad_h),
            Vec2::new(0.6 * r, tip + pad_h),
            Vec2::new(0.0, tip + pad_h),
        ],
        &[Corner::Sharp, Corner::Fillet(0.2 * pad_h), Corner::Fillet(0.3 * pad_h), Corner::Fillet(0.1 * pad_h)],
        false,
    );
    part.add(pad, &revolve(&profile, 40).transformed(x));
    part.hull_on(link, hull::transformed(&hull::cylinder(r, tip, tip + pad_h), x));
    part.hull_on(link, hull::transformed(&hull::cylinder(0.5 * d, tip + pad_h, screw_top), x));
    part.hull_on(link, hull::transformed(&hull::cylinder(s / 3f32.sqrt(), screw_top, screw_top + head), x));
    for y in [top, bottom - nut] {
        part.hull_on(arm, hull::transformed(&hull::cylinder(s / 3f32.sqrt(), y, y + nut), x));
    }
}

#[allow(clippy::too_many_arguments)]
fn lever(part: &mut Part, link: usize, steel: usize, grip: usize, from: Vec2, dir: Vec2, length: f32, bar: f32, half_z: f32, grip_r: f32) {
    let at = |t: f32| (from + dir * (length * t)).extend(0.0);
    let n = 6;
    let path: Vec<Vec3> = (0..=n).map(|k| at(0.6 * k as f32 / n as f32)).collect();
    let half: Vec<Vec2> = (0..=n).map(|k| Vec2::new(half_z * (1.0 - 0.25 * k as f32 / n as f32), bar)).collect();
    part.add(steel, &loft(&path, &half, 6.0, Vec3::Z, 32));
    let mut path = Vec::new();
    let mut half = Vec::new();
    let m = 12;
    for k in 0..=m {
        let t = k as f32 / m as f32;
        path.push(at(0.45 + 0.55 * t));
        let r = grip_r * (0.85 + 0.15 * (PI * t).sin().sqrt());
        half.push(Vec2::splat(if k == 0 { 0.8 * grip_r } else { r }));
    }
    let end = at(1.0);
    for (back, f) in dome(5).into_iter().skip(1) {
        path.push(end + (dir * (grip_r * 0.9 * (1.0 - back))).extend(0.0));
        half.push(Vec2::splat(0.85 * grip_r * f.max(0.06)));
    }
    part.add(grip, &loft(&path, &half, 2.0, Vec3::Z, 32));
    let ends = [at(0.0), at(0.45)];
    part.hull_on(
        link,
        ends.iter()
            .flat_map(|&p| {
                [
                    p + Vec3::new(bar, bar, half_z),
                    p - Vec3::new(bar, bar, half_z),
                    p + Vec3::new(-bar, bar, -half_z),
                    p + Vec3::new(bar, -bar, -half_z),
                ]
            })
            .collect(),
    );
    let across = Vec2::new(-dir.y, dir.x).extend(0.0) * grip_r;
    let mut grip_hull: Vec<Vec3> = [at(0.45), end]
        .into_iter()
        .flat_map(|p| [p + across, p - across].into_iter().flat_map(|q| [q + Vec3::Z * grip_r, q - Vec3::Z * grip_r]))
        .collect();
    grip_hull.push(end + (dir * 0.9 * grip_r).extend(0.0));
    part.hull_on(link, grip_hull);
}

struct Layout {
    height: f32,
    lean: f32,
    linkage: Linkage,
    range: Range<f32>,
}

fn layout(kind: &str, la: f32) -> Layout {
    let height = match kind {
        "horizontal" => 0.42 * la,
        "push-pull" => 0.45 * la,
        _ => 0.62 * la,
    };
    let a = Vec2::new(-0.2 * la, height - if kind == "push-pull" { 0.22 } else { 0.12 } * la);
    let d = Vec2::new(0.06 * la, height - 0.1 * la);
    let lean = if kind == "horizontal" { PI - 0.15 } else { FRAC_PI_2 + 0.12 };
    let dir = Vec2::from_angle(lean);
    let (linkage, range) = match kind {
        "vertical" => {
            let v = dir * 0.1 * la;
            (Linkage { a, b: a + v, c: d + v, d: Some(d) }, 0.0..PI - lean - 0.05)
        }
        "horizontal" => (Linkage { a, b: a - Vec2::Y * 0.07 * la, c: d + Vec2::Y * 0.05 * la, d: Some(d) }, -(lean - FRAC_PI_2)..0.0),
        _ => {
            let b = a + dir * 0.12 * la;
            (Linkage { a, b, c: Vec2::new(-0.07 * la, b.y), d: None }, 0.0..1.1)
        }
    };
    Layout { height, lean, linkage, range }
}

fn followed(multiplier: f32, range: &Range<f32>) -> Range<f32> {
    let (a, b) = (multiplier * range.start, multiplier * range.end);
    a.min(b)..a.max(b)
}

pub fn toggle_clamp(rng: &mut Rng) -> Part {
    ToggleClamp::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ToggleKind {
    Vertical,
    Horizontal,
    PushPull,
}

#[derive(Clone, Debug)]
pub struct ToggleClamp {
    pub kind: ToggleKind,
    pub arm: f32,
    pub finish: Finish,
    pub grip: Material,
    pub pad: Material,
    spindle_at: f32,
    pad_tip: f32,
}

impl ToggleClamp {
    pub fn sample(rng: &mut Rng) -> Self {
        let kind = *rng.choose(&[
            ToggleKind::Vertical,
            ToggleKind::Vertical,
            ToggleKind::Horizontal,
            ToggleKind::Horizontal,
            ToggleKind::PushPull,
        ]);
        let arm = *rng.choose(&[45.0f32, 55.0, 65.0, 80.0, 100.0, 120.0]);
        let finish = if rng.chance(0.8) {
            ("zinc plated", finish::zinc_plated(rng))
        } else {
            ("stainless", finish::stainless(rng, finish::Grain::None))
        }
        .into();
        let grip_color = match rng.below(10) {
            0..=6 => Vec3::new(0.55, 0.02, 0.015),
            7 => Vec3::new(0.02, 0.07, 0.3),
            8 => Vec3::new(0.65, 0.25, 0.02),
            _ => Vec3::splat(0.02),
        };
        let grip = Material::plastic(grip_color, rng.range(&(0.3..0.5))).clearcoat(0.3, 0.15);
        let pad_color = if rng.chance(0.6) { Vec3::new(0.45, 0.03, 0.02) } else { Vec3::splat(0.02) };
        let pad = finish::rubber(rng, pad_color);
        Self { kind, arm, finish, grip, pad, spindle_at: rng.range(&(0.55..0.8)), pad_tip: rng.range(&(-0.15..0.25)) }
    }

    fn name(&self) -> &'static str {
        match self.kind {
            ToggleKind::Vertical => "vertical",
            ToggleKind::Horizontal => "horizontal",
            ToggleKind::PushPull => "push-pull",
        }
    }

    pub fn thread(&self) -> &'static Metric {
        let d = if self.arm <= 55.0 {
            6.0
        } else if self.arm <= 80.0 {
            8.0
        } else {
            10.0
        };
        Metric::of(d)
    }

    pub fn thickness(&self) -> f32 {
        (0.025 * self.arm + 1.0).clamp(1.5, 4.0) * MM
    }

    fn base(&self) -> (f32, f32, f32) {
        let la = self.arm * MM;
        let t = self.thickness();
        let frame_half = 0.5 * (self.thread().d * MM + 1.0 * MM) + 2.0 * t + 0.5 * MM;
        (-0.5 * la, 0.18 * la, 2.0 * frame_half + 2.6 * (0.2 * la).max(10.0 * MM))
    }

    pub fn hole_diameter(&self) -> f32 {
        (self.thread().d + 1.2) * MM
    }

    pub fn holes(&self) -> [Vec3; 4] {
        let (bx0, bx1, bw) = self.base();
        let hole_r = 0.5 * self.hole_diameter();
        let cx = 0.5 * (bx0 + bx1);
        [(-1.0f32, -1.0f32), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]
            .map(|(sx, sz)| Vec3::new(cx + sx * (0.5 * (bx1 - bx0) - 2.2 * hole_r), 0.0, sz * (0.5 * bw - 2.0 * hole_r)))
    }

    pub fn clamp_point(&self) -> Vec3 {
        let la = self.arm * MM;
        let Layout { height, linkage, .. } = layout(self.name(), la);
        match self.kind {
            ToggleKind::PushPull => Vec3::new(0.95 * la, linkage.c.y, 0.0),
            _ => Vec3::new(0.06 * la + self.spindle_at * la, self.pad_tip * height, 0.0),
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let kind = self.name();
        let arm_l = self.arm;
        let capacity = (arm_l * arm_l * 0.03).round() * 10.0;
        let (finish_name, material) = (self.finish.name, self.finish.material.clone());
        let mut part = Part::new("toggle_clamp", format!("Toggle clamp, {kind}, {capacity:.0} N, arm {arm_l:.0}, {finish_name}"));
        let steel = part.material(material.clone());
        let grip_material = self.grip.clone();
        let pad_material = self.pad.clone();

        let la = arm_l * MM;
        let t = self.thickness();
        let size = self.thread();
        let slot = size.d * MM + 1.0 * MM;
        let arm_half = 0.5 * slot + t;
        let frame_half = arm_half + t + 0.5 * MM;
        let edge = 0.15 * t;
        let push = self.kind == ToggleKind::PushPull;
        let Layout { height, lean, linkage, range } = layout(kind, la);
        let dir = Vec2::from_angle(lean);

        let (bx0, bx1, bw) = self.base();
        let hole_r = 0.5 * self.hole_diameter();
        let base_outline = rounded_rect(Vec2::new(bx1 - bx0, bw), 0.15 * bw);
        let center = 0.5 * (bx0 + bx1);
        let holes: Vec<ChamferedHole> =
            self.holes().into_iter().map(|c| ChamferedHole::round(Vec2::new(c.x - center, -c.z), hole_r, 0.2 * t)).collect();
        let flat = Affine3A::from_translation(Vec3::new(0.5 * (bx0 + bx1), 0.0, 0.0)) * LAY_FLAT;
        part.add(steel, &plate(&base_outline, &holes, 0.0, t, edge, edge).transformed(flat));
        part.hull(hull::cuboid(Vec3::new(bx0, 0.0, -0.5 * bw), Vec3::new(bx1, t, 0.5 * bw)));

        let arm_pivot = Vec2::new(0.06 * la, height - 0.1 * la);
        let handle_pivot = linkage.a;
        let frame = rounded(
            &[
                Vec2::new(-0.36 * la, 0.5 * t),
                Vec2::new(0.14 * la, 0.5 * t),
                Vec2::new(0.14 * la, height - 0.12 * la),
                Vec2::new(0.02 * la, height),
                Vec2::new(-0.3 * la, height),
                Vec2::new(-0.36 * la, height - 0.15 * la),
            ],
            &[
                Corner::Sharp,
                Corner::Sharp,
                Corner::Fillet(0.08 * la),
                Corner::Fillet(0.08 * la),
                Corner::Fillet(0.08 * la),
                Corner::Fillet(0.05 * la),
            ],
            true,
        );
        for side in [-1.0f32, 1.0] {
            let z = side * (frame_half - 0.5 * t);
            part.add(steel, &side_plate(&frame, z - 0.5 * t, z + 0.5 * t, edge));
        }
        part.hull(hull::cuboid(Vec3::new(-0.36 * la, 0.0, -frame_half), Vec3::new(0.14 * la, height, frame_half)));
        let pin_r = (0.03 * la).max(2.0 * MM);
        part.add(steel, &rivet(arm_pivot, pin_r, frame_half));
        part.add(steel, &rivet(handle_pivot, pin_r, frame_half));

        let rod_r = (0.5 * size.d * MM + 1.5 * MM).max(4.0 * MM);
        let x0 = -0.1 * la;
        let a = handle_pivot;
        let axis_y = linkage.c.y;
        let fit = linkage.fit(&range).expect("toggle linkage reaches over its range");
        debug_assert!(fit.gap < 0.03 * la, "toggle linkage drifts apart: {fit:?}");
        let handle = part.joint("handle", Joint::revolute("handle", 0, 0, Vec3::Z, a.extend(0.0), range.clone()).held());
        let follower = match linkage.d {
            Some(d) => part.joint(
                "arm",
                Joint::revolute("arm", 0, 0, Vec3::Z, d.extend(0.0), followed(fit.follower, &range)).mimic(0, fit.follower, 0.0),
            ),
            None => part.joint("rod", Joint::prismatic("rod", 0, 0, Vec3::X, followed(fit.follower, &range)).mimic(0, fit.follower, 0.0)),
        };
        let coupler = part.joint(
            "link",
            Joint::revolute("link", handle, 0, Vec3::Z, linkage.b.extend(0.0), followed(fit.coupler, &range)).mimic(0, fit.coupler, 0.0),
        );
        let handle_steel = part.material_on(handle, material.clone());
        let grip = part.material_on(handle, grip_material);
        let follower_steel = part.material_on(follower, material.clone());
        let coupler_steel = part.material_on(coupler, material.clone());

        if push {
            let block =
                crate::mesh::cuboid(Vec3::new(0.14 * la - 0.3 * MM, t, -frame_half), Vec3::new(0.3 * la, axis_y + 1.8 * rod_r, frame_half));
            part.add(steel, &block);
            part.hull(hull::cuboid(Vec3::new(0.14 * la, t, -frame_half), Vec3::new(0.3 * la, axis_y + 1.8 * rod_r, frame_half)));
            let x1 = 0.95 * la;
            let to_x = Affine3A::from_translation(Vec3::new(0.0, axis_y, 0.0)) * Affine3A::from_rotation_z(-FRAC_PI_2);
            part.add(
                follower_steel,
                &revolve(
                    &rounded(
                        &[Vec2::new(0.0, x0), Vec2::new(rod_r, x0), Vec2::new(rod_r, 0.55 * la), Vec2::new(0.0, 0.55 * la)],
                        &[Corner::Sharp, Corner::Chamfer(0.15 * rod_r)],
                        false,
                    ),
                    40,
                )
                .transformed(to_x),
            );
            let d = size.d * MM;
            part.add(
                follower_steel,
                &stud(d, size.pitch * MM, x1 - 0.55 * la, 0.2 * la)
                    .transformed(to_x * Affine3A::from_translation(Vec3::new(0.0, 0.55 * la, 0.0)) * Affine3A::from_rotation_x(PI)),
            );
            let s = size.hex * MM;
            let nut = 0.8 * size.nut * MM;
            part.add(
                follower_steel,
                &hex_prism(s, nut, metric::external_minor(d, size.pitch * MM), true, true)
                    .transformed(to_x * Affine3A::from_translation(Vec3::new(0.0, 0.6 * la, 0.0))),
            );
            part.hull_on(follower, hull::transformed(&hull::cylinder(rod_r.max(s / 3f32.sqrt()), x0, x1), to_x));
        } else {
            let front = arm_pivot.x + la;
            let (h0, h1) = (0.11 * la, 0.075 * la);
            let arm = rounded(
                &[
                    Vec2::new(arm_pivot.x - 0.1 * la, arm_pivot.y - h0),
                    Vec2::new(front, arm_pivot.y - h1),
                    Vec2::new(front, arm_pivot.y + h1),
                    Vec2::new(arm_pivot.x - 0.1 * la, arm_pivot.y + h0),
                ],
                &[Corner::Fillet(0.6 * h0), Corner::Fillet(0.5 * h1), Corner::Fillet(0.5 * h1), Corner::Fillet(0.6 * h0)],
                true,
            );
            for side in [-1.0f32, 1.0] {
                let z = side * (arm_half - 0.5 * t);
                part.add(follower_steel, &side_plate(&arm, z - 0.5 * t, z + 0.5 * t, edge));
            }
            let join = rounded(
                &[
                    Vec2::new(front - 0.12 * la, arm_pivot.y - 0.9 * h1),
                    Vec2::new(front - 0.3 * MM, arm_pivot.y - 0.9 * h1),
                    Vec2::new(front - 0.3 * MM, arm_pivot.y + 0.9 * h1),
                    Vec2::new(front - 0.12 * la, arm_pivot.y + 0.9 * h1),
                ],
                &[Corner::Sharp, Corner::Fillet(0.4 * h1), Corner::Fillet(0.4 * h1)],
                true,
            );
            part.add(follower_steel, &side_plate(&join, -arm_half + 0.5 * t, arm_half - 0.5 * t, 0.0));
            part.hull_on(
                follower,
                hull::cuboid(Vec3::new(arm_pivot.x - 0.1 * la, arm_pivot.y - h0, -arm_half), Vec3::new(front, arm_pivot.y + h0, arm_half)),
            );
            part.add(follower_steel, &rivet(linkage.c, 0.7 * pin_r, arm_half));
            let at = arm_pivot.x + self.spindle_at * la;
            let arm_h = h0 + (h1 - h0) * (at - arm_pivot.x) / la;
            let tip = self.pad_tip * height;
            spindle(&mut part, follower, &material, pad_material, size, at, arm_pivot.y + arm_h, arm_pivot.y - arm_h, tip);
        }

        let link_r = 0.035 * la;
        let link_half = 0.5 * slot - 0.3 * MM;
        let outline = convex_hull(&[circle_at(linkage.b, link_r, 16), circle_at(linkage.c, link_r, 16)].concat());
        part.add(coupler_steel, &side_plate(&outline, -link_half, link_half, 0.3 * edge));
        part.hull_on(coupler, hull::prism(&outline, -link_half, link_half));

        let handle_l = la * rng.range(&(1.0..1.25));
        let grip_r = (0.075 * la).clamp(6.0 * MM, 11.0 * MM);
        lever(&mut part, handle, handle_steel, grip, a, dir, handle_l, 0.03 * la, arm_half - 0.2 * MM, grip_r);
        part.add(handle_steel, &rivet(linkage.b, 0.7 * pin_r, arm_half - 0.2 * MM));
        part.symmetry(Symmetry::none());
        part
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn toggle_linkages_hold_together() {
        for kind in ["vertical", "horizontal", "push-pull"] {
            let Layout { linkage, range, .. } = layout(kind, 1.0);
            let fit = linkage.fit(&range).expect("reaches");
            assert!(fit.gap < 0.03, "{kind}: {fit:?}");
            let moved = (fit.follower * (range.end - range.start)).abs();
            assert!(moved > if kind == "push-pull" { 0.06 } else { 1.0 }, "{kind}: {fit:?}");
        }
    }
}
