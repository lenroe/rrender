use std::f32::consts::{FRAC_PI_2, PI};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::shapes::{Finish, grip_plastic, superellipse, tapped_hole};
use crate::finish::{self, Grain};
use crate::mesh::{Corner, circle, revolve, rounded, segments_for, sweep};
use crate::metric::{MM, Metric};
use crate::{Part, hull};

fn bow_path(c: f32, h: f32, bend: f32, e: f32) -> Vec<Vec3> {
    let (legs, arcs, grip) = (6, 12, 16);
    let mut path: Vec<Vec3> = (0..=legs).map(|k| Vec3::new(-0.5 * c, e + (h - bend - e) * k as f32 / legs as f32, 0.0)).collect();
    let arc = |center: Vec2, a0: f32, k: u32| (center + Vec2::from_angle(a0 - FRAC_PI_2 * k as f32 / arcs as f32) * bend).extend(0.0);
    path.extend((1..=arcs).map(|k| arc(Vec2::new(-0.5 * c + bend, h - bend), PI, k)));
    path.extend((1..grip).map(|k| Vec3::new(-0.5 * c + bend + (c - 2.0 * bend) * k as f32 / grip as f32, h, 0.0)));
    path.extend((0..=arcs).map(|k| arc(Vec2::new(0.5 * c - bend, h - bend), FRAC_PI_2, k)));
    path.extend((1..=legs).map(|k| Vec3::new(0.5 * c, h - bend - (h - bend - e) * k as f32 / legs as f32, 0.0)));
    path
}

fn handle_finish(rng: &mut Rng, aluminium: bool) -> (&'static str, Material) {
    if aluminium {
        return match rng.below(3) {
            0 => ("aluminium, natural anodized", finish::anodized(rng, None)),
            1 => ("aluminium, black anodized", {
                let c = Vec3::splat(rng.range(&(0.02..0.04)));
                finish::anodized(rng, Some(c))
            }),
            _ => ("aluminium, silver anodized", {
                let c = finish::anodize_color(rng);
                finish::anodized(rng, c)
            }),
        };
    }
    match rng.below(10) {
        0..=3 => ("stainless steel", finish::stainless(rng, Grain::U)),
        4..=5 => ("steel, chrome plated", finish::chrome(rng)),
        6..=7 => ("steel, black powder coated", finish::black_paint(rng)),
        8 => ("aluminium, natural anodized", finish::anodized(rng, None)),
        _ => ("steel, zinc plated", finish::zinc_plated(rng)),
    }
}

#[derive(Clone, Debug)]
pub enum PullHandleForm {
    Bar { diameter: f32 },
    Oval { width: f32, thickness: f32, boss: Option<Finish> },
    Tube { diameter: f32, posts: Finish },
}

#[derive(Clone, Debug)]
pub struct PullHandle {
    pub form: PullHandleForm,
    pub centers: f32,
    pub height: f32,
    pub finish: Finish,
}

impl PullHandle {
    pub fn sample(rng: &mut Rng) -> Self {
        let style = rng.below(10);
        if style < 5 {
            let d = *rng.choose(&[8.0f32, 10.0, 10.0, 12.0, 12.0, 14.0, 16.0, 20.0]);
            let centers: Vec<f32> = [64.0, 96.0, 112.0, 128.0, 160.0, 192.0, 200.0, 250.0, 300.0]
                .into_iter()
                .filter(|&c| c >= 6.0 * d && c <= 22.0 * d)
                .collect();
            let centers = *rng.choose(&centers);
            let height = (d * rng.range(&(2.6..4.2)) + 14.0).round();
            Self { form: PullHandleForm::Bar { diameter: d }, centers, height, finish: handle_finish(rng, false).into() }
        } else if style < 8 {
            let (width, thickness) = *rng.choose(&[(20.0f32, 10.0f32), (24.0, 12.0), (26.0, 10.0), (30.0, 14.0)]);
            let centers = *rng.choose(&[96.0f32, 128.0, 160.0, 192.0, 200.0, 250.0, 300.0]);
            let height = (width * rng.range(&(1.7..2.4)) + 10.0).round();
            let aluminium = rng.chance(0.7);
            let finish = handle_finish(rng, aluminium).into();
            let boss = rng.chance(0.4).then(|| grip_plastic(rng).into());
            Self { form: PullHandleForm::Oval { width, thickness, boss }, centers, height, finish }
        } else {
            let d = *rng.choose(&[20.0f32, 25.0, 28.0, 30.0, 32.0]);
            let centers = *rng.choose(&[160.0f32, 200.0, 250.0, 300.0, 350.0]);
            let height = (d * rng.range(&(1.6..2.2)) + 20.0).round();
            let finish = handle_finish(rng, true).into();
            let posts = if rng.chance(0.5) {
                grip_plastic(rng).into()
            } else if rng.chance(0.5) {
                Finish { name: "zinc die-cast", material: finish::black_paint(rng) }
            } else {
                Finish { name: "zinc die-cast", material: finish::chrome(rng) }
            };
            Self { form: PullHandleForm::Tube { diameter: d, posts }, centers, height, finish }
        }
    }

    pub fn thread(&self) -> &'static Metric {
        let d = match self.form {
            PullHandleForm::Bar { diameter: d } if d <= 8.0 => 4.0,
            PullHandleForm::Bar { diameter: d } if d <= 10.0 => 5.0,
            PullHandleForm::Bar { diameter: d } if d <= 14.0 => 6.0,
            PullHandleForm::Bar { .. } => 8.0,
            PullHandleForm::Oval { width, .. } => {
                if width <= 24.0 {
                    5.0
                } else {
                    6.0
                }
            }
            PullHandleForm::Tube { diameter, .. } => {
                if diameter <= 25.0 {
                    6.0
                } else {
                    8.0
                }
            }
        };
        Metric::of(d)
    }

    pub fn holes(&self) -> [Vec3; 2] {
        let x = 0.5 * self.centers * MM;
        [Vec3::new(-x, 0.0, 0.0), Vec3::new(x, 0.0, 0.0)]
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let mut part;
        let thread = self.thread().d;
        let height = self.height;
        let c = self.centers;
        let (finish_name, material) = (self.finish.name, self.finish.material.clone());
        match &self.form {
            PullHandleForm::Bar { diameter } => {
                let d = *diameter;
                part = Part::new("pull_handle", format!("Bow handle {d:.0}×{c:.0}, height {height:.0}, M{thread:.0}, {finish_name}"));
                let m = part.material(material);
                let (r, c, h) = (0.5 * d * MM, c * MM, height * MM);
                let bend = r * rng.range(&(2.2..4.5)).min((h - 4.0 * r) / r);
                let e = 0.8 * r;
                let path = bow_path(c, h - r, bend, e);
                part.add(m, &sweep(&path, &circle(r, 48), false, true, Vec3::Z));
                let size = Metric::of(thread);
                let mouth = 0.5 * size.d * MM * 1.1;
                let end = revolve(
                    &rounded(
                        &[Vec2::new(mouth, 0.0), Vec2::new(r, 0.0), Vec2::new(r, e), Vec2::new(0.0, e)],
                        &[Corner::Sharp, Corner::Chamfer(0.12 * r)],
                        false,
                    ),
                    48,
                );
                let hole = tapped_hole(size.d * MM, size.pitch * MM, (1.6 * size.d * MM).min(h - r - bend), mouth);
                for x in [-0.5 * c, 0.5 * c] {
                    let at = Affine3A::from_translation(Vec3::new(x, 0.0, 0.0));
                    part.add(m, &end.clone().transformed(at));
                    part.add(m, &hole.clone().transformed(at));
                    part.hull(hull::transformed(&hull::cylinder(r, 0.0, h - bend), at));
                }
                bow_hulls(&mut part, c, h, r, r, bend);
            }
            PullHandleForm::Oval { width, thickness, boss } => {
                let (w, t) = (*width, *thickness);
                part = Part::new(
                    "pull_handle",
                    format!("Oval bow handle {w:.0}×{t:.0}×{c:.0}, height {height:.0}, M{thread:.0}, {finish_name}"),
                );
                let m = part.material(material);
                let boss_slot = match boss {
                    Some(b) => part.material(b.material.clone()),
                    None => m,
                };
                let (hw, ht, c, h) = (0.5 * w * MM, 0.5 * t * MM, c * MM, height * MM);
                let boss_r = hw * rng.range(&(1.0..1.15));
                let boss_h = boss_r * rng.range(&(0.7..1.2));
                let bend = hw * rng.range(&(1.6..2.6));
                let path = bow_path(c, h - hw, bend, 0.5 * boss_h);
                part.add(m, &sweep(&path, &superellipse(Vec2::new(ht, hw), 2.6, 48), false, true, Vec3::Z));
                let size = Metric::of(thread);
                let mouth = 0.5 * size.d * MM * 1.1;
                let boss = revolve(
                    &rounded(
                        &[Vec2::new(mouth, 0.0), Vec2::new(boss_r, 0.0), Vec2::new(boss_r, boss_h), Vec2::new(0.0, boss_h)],
                        &[Corner::Sharp, Corner::Chamfer(0.06 * boss_r), Corner::Fillet(0.3 * boss_r)],
                        false,
                    ),
                    segments_for(boss_r).max(48),
                );
                let hole = tapped_hole(size.d * MM, size.pitch * MM, 1.5 * size.d * MM, mouth);
                for x in [-0.5 * c, 0.5 * c] {
                    let at = Affine3A::from_translation(Vec3::new(x, 0.0, 0.0));
                    part.add(boss_slot, &boss.clone().transformed(at));
                    part.add(boss_slot, &hole.clone().transformed(at));
                    part.hull(hull::transformed(&hull::cylinder(boss_r, 0.0, boss_h), at));
                    part.hull(hull::transformed(&hull::cuboid(Vec3::new(-hw, 0.0, -ht), Vec3::new(hw, h - bend, ht)), at));
                }
                bow_hulls(&mut part, c, h, hw, ht, bend);
            }
            PullHandleForm::Tube { diameter, posts } => {
                let dt = *diameter;
                part = Part::new(
                    "pull_handle",
                    format!("Tube handle {dt:.0}×{c:.0}, height {height:.0}, {finish_name}, posts {}", posts.name),
                );
                let tube = part.material(material);
                let posts = part.material(posts.material.clone());
                let (rt, c, h) = (0.5 * dt * MM, c * MM, height * MM);
                let overhang = rt * rng.range(&(1.2..3.0));
                let half = 0.5 * c + overhang;
                let to_x = Affine3A::from_rotation_z(-FRAC_PI_2);
                let edge = 0.08 * rt;
                let tube_shape = revolve(
                    &rounded(
                        &[Vec2::new(0.0, -half), Vec2::new(rt, -half), Vec2::new(rt, half), Vec2::new(0.0, half)],
                        &[Corner::Sharp, Corner::Fillet(edge), Corner::Fillet(edge)],
                        false,
                    ),
                    segments_for(rt).max(48),
                );
                let lift = Affine3A::from_translation(Vec3::new(0.0, h, 0.0));
                part.add(tube, &tube_shape.transformed(lift * to_x));
                part.hull(hull::transformed(&hull::cylinder(rt, -half, half), lift * to_x));
                let foot = rt * rng.range(&(0.85..1.1));
                let column = foot * rng.range(&(0.62..0.75));
                let eye_r = rt * 1.32;
                let eye_l = 0.5 * rt * rng.range(&(1.4..2.0));
                let thread = self.thread();
                let mouth = 0.5 * thread.d * MM * 1.1;
                let post = revolve(
                    &rounded(
                        &[
                            Vec2::new(mouth, 0.0),
                            Vec2::new(foot, 0.0),
                            Vec2::new(foot, 0.15 * h),
                            Vec2::new(column, 0.45 * h),
                            Vec2::new(column, h),
                            Vec2::new(0.0, h),
                        ],
                        &[Corner::Sharp, Corner::Chamfer(0.05 * foot), Corner::Fillet(0.3 * foot), Corner::Fillet(0.6 * h)],
                        false,
                    ),
                    48,
                );
                let eye = revolve(
                    &rounded(
                        &[Vec2::new(0.0, -eye_l), Vec2::new(eye_r, -eye_l), Vec2::new(eye_r, eye_l), Vec2::new(0.0, eye_l)],
                        &[Corner::Sharp, Corner::Fillet(0.15 * eye_r), Corner::Fillet(0.15 * eye_r)],
                        false,
                    ),
                    segments_for(eye_r).max(48),
                );
                let hole = tapped_hole(thread.d * MM, thread.pitch * MM, 1.5 * thread.d * MM, mouth);
                for x in [-0.5 * c, 0.5 * c] {
                    let at = Affine3A::from_translation(Vec3::new(x, 0.0, 0.0));
                    part.add(posts, &post.clone().transformed(at));
                    part.add(posts, &hole.clone().transformed(at));
                    part.add(posts, &eye.clone().transformed(at * lift * to_x));
                    part.hull(hull::transformed(&hull::frustum(foot, 0.0, column, 0.45 * h), at));
                    part.hull(hull::transformed(&hull::cylinder(eye_r, -eye_l, eye_l), at * lift * to_x));
                }
            }
        }
        part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
        part
    }
}

pub fn pull_handle(rng: &mut Rng) -> Part {
    PullHandle::sample(rng).build(rng)
}

fn bow_hulls(part: &mut Part, c: f32, h: f32, wx: f32, wz: f32, bend: f32) {
    part.hull(hull::cuboid(Vec3::new(-0.5 * c + bend, h - 2.0 * wx, -wz), Vec3::new(0.5 * c - bend, h, wz)));
    for side in [-1.0f32, 1.0] {
        let center = Vec2::new(side * (0.5 * c - bend), h - wx - bend);
        let mut pts = Vec::new();
        for k in 0..=6 {
            let a = FRAC_PI_2 * k as f32 / 6.0;
            let dir = Vec2::new(side * a.cos(), a.sin());
            for r in [bend - wx, bend + wx] {
                let p = center + dir * r;
                pts.extend([Vec3::new(p.x, p.y, -wz), Vec3::new(p.x, p.y, wz)]);
            }
        }
        part.hull(pts);
    }
}
