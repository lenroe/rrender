use std::f32::consts::{FRAC_PI_2, PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender::Result;
use rrender::scene::{Light, MaterialId, Scene};
use rrender_model::{Material, Mesh, Rng};

use super::images;
use super::materials::{Palette, fabric_color};
use super::mesh::{lathe, rounded_box, tube};
use super::noise::{fbm2, smooth};
use super::place::{Boxes, at, at_yaw, at_ypr};
use super::props;
use super::shapes::{At, cushion, disc, grid_surface, lumpy_sphere, shell, soft_box, spline};

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ChairStyle {
    Wooden,
    Cafe,
    Office,
    Upholstered,
    Stool,
}

#[derive(Clone, Copy, Debug)]
pub struct ChairLook {
    pub style: ChairStyle,
    pub width: f32,
    pub depth: f32,
    pub seat_height: f32,
    pub back_height: f32,
    pub frame: MaterialId,
    pub seat: MaterialId,
    pub variant: u32,
}

impl ChairLook {
    pub fn random(style: ChairStyle, pal: &Palette, rng: &mut Rng) -> Self {
        let variant = rng.below(3) as u32;
        let (width, depth, seat_height, back_height, frame, seat) = match style {
            ChairStyle::Wooden => {
                let m = if rng.chance(0.6) { pal.wood } else { pal.painted };
                (rng.range(&(0.42..0.48)), rng.range(&(0.42..0.47)), rng.range(&(0.44..0.47)), rng.range(&(0.82..0.95)), m, m)
            }
            ChairStyle::Cafe => {
                let seat = *rng.choose(&[pal.wood, pal.painted, pal.black_plastic, pal.wood2]);
                let frame = if rng.chance(0.6) { pal.black } else { pal.steel };
                (rng.range(&(0.42..0.46)), rng.range(&(0.42..0.46)), rng.range(&(0.44..0.47)), rng.range(&(0.78..0.86)), frame, seat)
            }
            ChairStyle::Office => {
                let seat = if rng.chance(0.6) { pal.black_plastic } else { pal.accent };
                (0.5, 0.48, rng.range(&(0.45..0.52)), rng.range(&(0.95..1.1)), if rng.chance(0.5) { pal.black } else { pal.steel }, seat)
            }
            ChairStyle::Upholstered => {
                let seat = if rng.chance(0.5) { pal.upholstery } else { pal.accent };
                (rng.range(&(0.44..0.5)), rng.range(&(0.48..0.54)), rng.range(&(0.46..0.49)), rng.range(&(0.85..0.95)), pal.wood2, seat)
            }
            ChairStyle::Stool => {
                let h = if rng.chance(0.7) { rng.range(&(0.44..0.48)) } else { rng.range(&(0.6..0.66)) };
                (0.34, 0.34, h, h, *rng.choose(&[pal.wood, pal.black, pal.wood2]), *rng.choose(&[pal.wood, pal.painted, pal.wood2]))
            }
        };
        Self { style, width, depth, seat_height, back_height, frame, seat, variant }
    }

    pub fn half(&self) -> Vec2 {
        match self.style {
            ChairStyle::Office => Vec2::splat(0.33),
            _ => Vec2::new(self.width, self.depth) * 0.5 + Vec2::splat(0.02),
        }
    }
}

pub fn random_chair_style(rng: &mut Rng) -> ChairStyle {
    match rng.f32() {
        u if u < 0.3 => ChairStyle::Wooden,
        u if u < 0.5 => ChairStyle::Cafe,
        u if u < 0.7 => ChairStyle::Office,
        u if u < 0.9 => ChairStyle::Upholstered,
        _ => ChairStyle::Stool,
    }
}

pub fn chair(a: &mut At, c: &ChairLook, pal: &Palette) -> Boxes {
    let (hw, hd, sh, bh) = (c.width * 0.5, c.depth * 0.5, c.seat_height, c.back_height);
    match c.style {
        ChairStyle::Wooden => {
            let leg = 0.035;
            let (lx, lz) = (hw - leg * 0.5, hd - leg * 0.5);
            for sx in [-1.0, 1.0] {
                a.block(
                    c.frame,
                    Vec3::new(sx * lx - leg * 0.5, 0.0, lz - leg * 0.5),
                    Vec3::new(sx * lx + leg * 0.5, sh - 0.03, lz + leg * 0.5),
                );
                let post = [Vec3::new(sx * lx, 0.0, -lz), Vec3::new(sx * lx, sh, -lz), Vec3::new(sx * lx, bh, -lz - 0.05)];
                a.mesh(c.frame, &square_tube(&post, leg), Affine3A::IDENTITY);
                a.block(c.frame, Vec3::new(sx * lx - 0.01, 0.16, -lz), Vec3::new(sx * lx + 0.01, 0.19, lz));
                a.block(c.frame, Vec3::new(sx * lx - 0.01, sh - 0.1, -lz), Vec3::new(sx * lx + 0.01, sh - 0.03, lz));
            }
            for sz in [-1.0, 1.0] {
                a.block(c.frame, Vec3::new(-lx, sh - 0.1, sz * lz - 0.01), Vec3::new(lx, sh - 0.03, sz * lz + 0.01));
            }
            a.rounded(c.seat, Vec3::new(0.0, sh - 0.015, 0.0), Vec3::new(c.width, 0.03, c.depth), 0.008);
            let rake = |y: f32| -lz - 0.05 * ((y - sh) / (bh - sh)).max(0.0);
            match c.variant {
                0 => {
                    for k in 0..3 {
                        let y = bh - 0.05 - k as f32 * 0.11;
                        a.rounded(c.frame, Vec3::new(0.0, y, rake(y)), Vec3::new(c.width - leg, 0.06, 0.018), 0.005);
                    }
                }
                1 => {
                    let y = bh - 0.05;
                    a.rounded(c.frame, Vec3::new(0.0, y, rake(y)), Vec3::new(c.width - leg, 0.08, 0.022), 0.006);
                    for k in 0..4 {
                        let x = (k as f32 + 0.5) / 4.0 * (c.width - 2.0 * leg) - hw + leg;
                        a.tube(c.frame, &[Vec3::new(x, sh, rake(sh)), Vec3::new(x, y, rake(y))], 0.008, 8);
                    }
                }
                _ => {
                    let y = (bh + sh) * 0.5 + 0.08;
                    a.mesh(
                        c.frame,
                        &rounded_box(Vec3::new(c.width - leg, bh - y + 0.1, 0.016), 0.006, 2),
                        at_ypr(Vec3::new(0.0, y + 0.02, rake(y)), 0.0, -0.12, 0.0),
                    );
                }
            }
            vec![(Vec3::new(-hw, 0.0, -hd), Vec3::new(hw, sh, hd)), (Vec3::new(-hw, sh, -hd - 0.07), Vec3::new(hw, bh, -hd + 0.04))]
        }
        ChairStyle::Cafe => {
            let r = 0.011;
            let mut ring = Vec::new();
            for (sx, sz) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
                let top = Vec3::new(sx * (hw - 0.04), sh - 0.03, sz * (hd - 0.04));
                let foot = Vec3::new(sx * (hw - 0.01), 0.0, sz * (hd - 0.01));
                a.tube(c.frame, &[foot + Vec3::Y * 0.005, top], r, 10);
                a.lathe(
                    pal.rubber,
                    &[Vec2::new(0.0, 0.0), Vec2::new(r + 0.002, 0.0), Vec2::new(r + 0.002, 0.012), Vec2::new(0.0, 0.012)],
                    10,
                    foot,
                );
                ring.push(top);
            }
            a.kit.add(c.frame, &tube(&ring, r * 0.9, 8, true), a.pose);
            a.rounded(c.seat, Vec3::new(0.0, sh - 0.012, 0.0), Vec3::new(c.width - 0.02, 0.014, c.depth - 0.02), 0.012);
            for sx in [-1.0, 1.0] {
                let x = sx * (hw - 0.04);
                a.tube(
                    c.frame,
                    &[Vec3::new(x, sh - 0.03, -hd + 0.04), Vec3::new(x, sh + 0.05, -hd + 0.03), Vec3::new(x, bh, -hd - 0.03)],
                    r,
                    10,
                );
            }
            let panel = grid_surface(12, 2, |u, v| {
                let x = (u - 0.5) * (c.width - 0.06);
                Vec3::new(x, (v - 0.5) * 0.14, 0.04 * (x / hw).powi(2))
            });
            let mut back = panel.clone();
            back.positions.iter_mut().for_each(|p| p.z -= 0.012);
            a.mesh(c.seat, &panel, at_ypr(Vec3::new(0.0, bh - 0.08, -hd - 0.02), 0.0, -0.1, 0.0));
            a.mesh(c.seat, &back, at_ypr(Vec3::new(0.0, bh - 0.08, -hd - 0.02), 0.0, -0.1, 0.0));
            vec![(Vec3::new(-hw, 0.0, -hd), Vec3::new(hw, sh, hd)), (Vec3::new(-hw, sh, -hd - 0.07), Vec3::new(hw, bh, -hd + 0.06))]
        }
        ChairStyle::Office => {
            let arm = 0.3;
            let hub = Vec3::new(0.0, 0.09, 0.0);
            let spin = c.variant as f32 * 0.4;
            for k in 0..5 {
                let d = Vec2::from_angle(spin + TAU * k as f32 / 5.0);
                let end = Vec3::new(d.x * arm, 0.065, d.y * arm);
                a.tube(c.frame, &[hub, end], 0.016, 8);
                a.mesh(pal.black_plastic, &Mesh::uv_sphere(0.024, 10, 6), at(Vec3::new(d.x * (arm - 0.02), 0.026, d.y * (arm - 0.02))));
                a.block(pal.black_plastic, end - Vec3::new(0.012, 0.035, 0.012), end + Vec3::new(0.012, 0.01, 0.012));
            }
            a.lathe(
                c.frame,
                &[Vec2::new(0.0, 0.0), Vec2::new(0.04, 0.0), Vec2::new(0.035, 0.05), Vec2::new(0.0, 0.05)],
                16,
                Vec3::new(0.0, 0.07, 0.0),
            );
            a.tube(pal.steel, &[Vec3::new(0.0, 0.1, 0.0), Vec3::new(0.0, sh - 0.08, 0.0)], 0.022, 14);
            a.block(pal.black_plastic, Vec3::new(-0.1, sh - 0.11, -0.12), Vec3::new(0.1, sh - 0.07, 0.1));
            a.mesh(c.seat, &cushion(Vec3::new(0.5, 0.075, 0.47), c.variant), at(Vec3::new(0.0, sh - 0.035, 0.0)));
            a.block(pal.black_plastic, Vec3::new(-0.03, sh - 0.1, -0.28), Vec3::new(0.03, sh - 0.06, -0.12));
            a.tube(pal.black_plastic, &[Vec3::new(0.0, sh - 0.08, -0.28), Vec3::new(0.0, sh + 0.2, -0.3)], 0.022, 8);
            let back =
                soft_box(Vec3::new(0.46, bh - sh - 0.12, 0.07), 0.03, 3, 6, &|p, _| p + Vec3::Z * 0.03 * (1.0 - (p.x / 0.23).powi(2)));
            a.mesh(c.seat, &back, at_ypr(Vec3::new(0.0, (bh + sh) * 0.5 + 0.05, -0.27), 0.0, -0.1, 0.0));
            if c.variant != 1 {
                for sx in [-1.0, 1.0] {
                    a.tube(pal.black_plastic, &[Vec3::new(sx * 0.22, sh - 0.08, -0.08), Vec3::new(sx * 0.25, sh + 0.18, -0.04)], 0.015, 8);
                    a.rounded(pal.black_plastic, Vec3::new(sx * 0.25, sh + 0.2, 0.0), Vec3::new(0.07, 0.03, 0.24), 0.012);
                }
            }
            vec![
                (Vec3::new(-0.33, 0.0, -0.33), Vec3::new(0.33, sh + 0.22, 0.33)),
                (Vec3::new(-0.25, sh, -0.34), Vec3::new(0.25, bh, -0.18)),
            ]
        }
        ChairStyle::Upholstered => {
            for (sx, sz) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
                let foot = Vec3::new(sx * (hw - 0.04), 0.0, sz * (hd - 0.04));
                a.mesh(c.frame, &tapered_leg(sh - 0.08, 0.016, 0.022), at(foot));
            }
            a.mesh(c.seat, &cushion(Vec3::new(c.width, 0.1, c.depth), c.variant + 3), at(Vec3::new(0.0, sh - 0.05, 0.0)));
            let back = soft_box(Vec3::new(c.width - 0.02, bh - sh, 0.08), 0.035, 3, 6, &|p, _| p);
            a.mesh(c.seat, &back, at_ypr(Vec3::new(0.0, (bh + sh) * 0.5, -hd + 0.03), 0.0, -0.1, 0.0));
            vec![(Vec3::new(-hw, 0.0, -hd), Vec3::new(hw, sh, hd)), (Vec3::new(-hw, sh, -hd - 0.06), Vec3::new(hw, bh, -hd + 0.08))]
        }
        ChairStyle::Stool => {
            let r = 0.17;
            a.lathe(
                c.seat,
                &[
                    Vec2::new(0.0, 0.0),
                    Vec2::new(r - 0.01, 0.0),
                    Vec2::new(r, 0.012),
                    Vec2::new(r, 0.028),
                    Vec2::new(r - 0.01, 0.035),
                    Vec2::new(0.0, 0.035),
                ],
                32,
                Vec3::new(0.0, sh - 0.035, 0.0),
            );
            let mut ring = Vec::new();
            for k in 0..4 {
                let d = Vec2::from_angle(FRAC_PI_2 * k as f32 + 0.785);
                let (top, foot) = (Vec3::new(d.x * 0.11, sh - 0.035, d.y * 0.11), Vec3::new(d.x * 0.16, 0.0, d.y * 0.16));
                a.tube(c.frame, &[foot, top], 0.014, 10);
                ring.push(foot.lerp(top, 0.35));
            }
            a.kit.add(c.frame, &tube(&ring, 0.009, 8, true), a.pose);
            vec![(Vec3::new(-0.17, 0.0, -0.17), Vec3::new(0.17, sh, 0.17))]
        }
    }
}

fn square_tube(path: &[Vec3], side: f32) -> Mesh {
    let mut m = tube(path, side * std::f32::consts::FRAC_1_SQRT_2, 4, false);
    m.compute_normals();
    m
}

pub fn tapered_leg(height: f32, foot: f32, top: f32) -> Mesh {
    lathe(&[Vec2::new(0.0, 0.0), Vec2::new(foot, 0.0), Vec2::new(top, height), Vec2::new(0.0, height)], 14)
}

pub fn sofa(a: &mut At, pal: &Palette, rng: &mut Rng, size: Vec3) -> Boxes {
    let (w, h, d) = (size.x, size.y, size.z);
    let (hw, hd) = (w * 0.5, d * 0.5);
    let fabric = pal.upholstery;
    let leg_h = if rng.chance(0.75) { rng.range(&(0.05..0.16)) } else { 0.0 };
    let leg_mat = if rng.chance(0.6) { pal.wood2 } else { pal.black };
    if leg_h > 0.0 {
        for (sx, sz) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
            a.mesh(leg_mat, &tapered_leg(leg_h, 0.014, 0.022), at(Vec3::new(sx * (hw - 0.07), 0.0, sz * (hd - 0.07))));
        }
    } else {
        a.block(pal.black_plastic, Vec3::new(-hw + 0.05, 0.0, -hd + 0.05), Vec3::new(hw - 0.05, 0.03, hd - 0.05));
    }
    let base_y = leg_h.max(0.03);
    let arm_w = rng.range(&(0.1..0.24));
    let arm_h = rng.range(&(0.55..0.66)).min(h - 0.1);
    let squared = rng.chance(0.5);
    let r = if squared { 0.03 } else { 0.07 };
    a.mesh(fabric, &soft_box(Vec3::new(w - 0.01, 0.2, d - 0.01), r * 0.6, 3, 4, &|p, _| p), at(Vec3::new(0.0, base_y + 0.1, 0.0)));
    for sx in [-1.0f32, 1.0] {
        let arm = soft_box(Vec3::new(arm_w, arm_h - base_y, d), r, 3, 4, &|p, _| p);
        a.mesh(fabric, &arm, at(Vec3::new(sx * (hw - arm_w * 0.5), (arm_h + base_y) * 0.5, 0.0)));
    }
    let back_d = 0.18;
    let inner = w - 2.0 * arm_w;
    a.mesh(
        fabric,
        &soft_box(Vec3::new(inner + 0.02, h - base_y - 0.2, back_d), r, 3, 4, &|p, _| p),
        at(Vec3::new(0.0, (h + base_y + 0.2) * 0.5, -hd + back_d * 0.5)),
    );
    let seats = if w < 1.1 {
        1
    } else if w < 1.7 {
        2
    } else {
        2 + rng.below(2)
    };
    let cw = inner / seats as f32;
    let seat_top = base_y + 0.2 + 0.14;
    for k in 0..seats {
        let x = -inner * 0.5 + (k as f32 + 0.5) * cw;
        let sag = rng.range(&(0.0..0.02));
        let seat = cushion(Vec3::new(cw - 0.012, 0.14 - sag, d - back_d - 0.02), rng.below(100) as u32);
        a.mesh(fabric, &seat, at(Vec3::new(x, base_y + 0.2 + (0.14 - sag) * 0.5, -hd + back_d + (d - back_d) * 0.5 - 0.005)));
        let bh = (h - seat_top + 0.06).min(0.5);
        let back = cushion(Vec3::new(cw - 0.02, 0.15, bh), rng.below(100) as u32 + 7);
        a.mesh(
            fabric,
            &back,
            at_ypr(Vec3::new(x, seat_top + bh * 0.5 - 0.02, -hd + back_d + 0.06), rng.range(&(-0.03..0.03)), FRAC_PI_2 - 0.18, 0.0),
        );
    }
    for (k, sx) in [-1.0f32, 1.0].into_iter().enumerate() {
        if rng.chance(0.45) {
            let m = if k == 0 || rng.chance(0.5) { pal.accent } else { pal.cloth };
            let s = rng.range(&(0.38..0.48));
            let x = sx * (inner * 0.5 - s * 0.5 - 0.02);
            let pose = at_ypr(
                Vec3::new(x, seat_top + s * 0.45, -hd + back_d + 0.18),
                rng.range(&(-0.3..0.3)),
                FRAC_PI_2 - 0.35,
                sx * rng.range(&(0.0..0.25)),
            );
            a.mesh(m, &cushion(Vec3::new(s, 0.12, s), rng.below(100) as u32 + 20), pose);
        }
    }
    if rng.chance(0.3) {
        let x = rng.range(&(-0.3..0.3)) * inner;
        a.mesh(
            pal.cloth,
            &soft_box(Vec3::new(0.45, 0.05, 0.32), 0.02, 2, 4, &|p, _| p),
            at_yaw(Vec3::new(x, seat_top + 0.02, 0.05), rng.range(&(-0.4..0.4))),
        );
    }
    vec![(Vec3::new(-hw, 0.0, -hd), Vec3::new(hw, h, hd))]
}

pub fn cabinet(a: &mut At, pal: &Palette, rng: &mut Rng, size: Vec3, drawers: bool) -> Boxes {
    let (w, h, d) = (size.x, size.y, size.z);
    let (hw, hd) = (w * 0.5, d * 0.5);
    let body = if rng.chance(0.6) { pal.wood } else { pal.painted };
    let front = if rng.chance(0.7) { body } else { *rng.choose(&[pal.wood, pal.painted, pal.wood2]) };
    let legs = rng.chance(0.6);
    let lh = if legs { rng.range(&(0.1..0.22)) } else { 0.07 };
    if legs {
        let m = if rng.chance(0.5) { pal.wood2 } else { pal.black };
        for (sx, sz) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
            a.mesh(m, &tapered_leg(lh, 0.012, 0.02), at(Vec3::new(sx * (hw - 0.06), 0.0, sz * (hd - 0.06))));
        }
    } else {
        a.block(pal.black_plastic, Vec3::new(-hw + 0.03, 0.0, -hd + 0.02), Vec3::new(hw - 0.03, lh, hd - 0.04));
    }
    let top_t = 0.022;
    a.rounded(body, Vec3::new(0.0, h - top_t * 0.5, 0.0), Vec3::new(w, top_t, d), 0.004);
    a.block(body, Vec3::new(-hw, lh, -hd), Vec3::new(hw, h - top_t, hd - 0.02));
    let (y0, y1) = (lh + 0.01, h - top_t - 0.004);
    let rows: Vec<(f32, f32, u32)> = if drawers {
        let n = 3 + rng.below(3);
        let split_top = rng.chance(0.4);
        (0..n)
            .map(|k| {
                (
                    y0 + (y1 - y0) * k as f32 / n as f32,
                    y0 + (y1 - y0) * (k + 1) as f32 / n as f32,
                    if k == n - 1 && split_top { 2 } else { 1 },
                )
            })
            .collect()
    } else {
        let cols = ((w / 0.45).round() as u32).clamp(2, 4);
        if rng.chance(0.5) {
            let dh = rng.range(&(0.12..0.18));
            vec![(y0, y1 - dh, cols), (y1 - dh, y1, cols)]
        } else {
            vec![(y0, y1, cols)]
        }
    };
    let handle = rng.below(3);
    let handle_mat = *rng.choose(&[pal.steel, pal.brass, pal.black]);
    let gap = 0.003;
    for &(ya, yb, cols) in &rows {
        let drawer_row = yb - ya < 0.3 || drawers;
        for c in 0..cols {
            let (xa, xb) = (-hw + 0.01 + (w - 0.02) * c as f32 / cols as f32, -hw + 0.01 + (w - 0.02) * (c + 1) as f32 / cols as f32);
            let (min, max) = (Vec3::new(xa + gap, ya + gap, hd - 0.02), Vec3::new(xb - gap, yb - gap, hd - 0.002));
            a.rounded(front, (min + max) * 0.5, max - min, 0.002);
            let (cx, cy) = if drawer_row {
                ((xa + xb) * 0.5, (ya + yb) * 0.5 + (yb - ya) * 0.15)
            } else {
                let toward = if c % 2 == 0 { xb - 0.05 } else { xa + 0.05 };
                (toward, (ya + yb) * 0.5 + (yb - ya) * 0.3)
            };
            let z = hd - 0.002;
            match handle {
                0 if drawer_row => {
                    let l = ((xb - xa) * 0.3).clamp(0.08, 0.2) * 0.5;
                    a.tube(
                        handle_mat,
                        &[
                            Vec3::new(cx - l, cy, z),
                            Vec3::new(cx - l, cy, z + 0.03),
                            Vec3::new(cx + l, cy, z + 0.03),
                            Vec3::new(cx + l, cy, z),
                        ],
                        0.005,
                        8,
                    );
                }
                0 => a.tube(
                    handle_mat,
                    &[
                        Vec3::new(cx, cy - 0.06, z),
                        Vec3::new(cx, cy - 0.06, z + 0.03),
                        Vec3::new(cx, cy + 0.06, z + 0.03),
                        Vec3::new(cx, cy + 0.06, z),
                    ],
                    0.005,
                    8,
                ),
                1 => a.mesh(handle_mat, &Mesh::uv_sphere(0.012, 10, 6), at(Vec3::new(cx, cy, z + 0.018))),
                _ => a.block(
                    handle_mat,
                    Vec3::new(cx - 0.05, cy + (yb - ya) * 0.3 - 0.006, z),
                    Vec3::new(cx + 0.05, cy + (yb - ya) * 0.3, z + 0.012),
                ),
            }
        }
    }
    vec![(Vec3::new(-hw, 0.0, -hd), Vec3::new(hw, h, hd + 0.035))]
}

pub fn radiator(a: &mut At, pal: &Palette, rng: &mut Rng, size: Vec3, lift: f32) -> Boxes {
    let (w, h, d) = (size.x, size.y, size.z);
    let pitch = rng.range(&(0.045..0.065));
    let n = ((w / pitch) as u32).max(3);
    let flat = rng.chance(0.4);
    if flat {
        let face = grid_surface(n * 4, 2, |u, v| {
            let x = (u - 0.5) * w;
            let groove = ((u * n as f32) * PI).sin().abs().powf(0.4);
            Vec3::new(x, lift + v * h, d - 0.004 * (1.0 - groove))
        });
        a.mesh(pal.enamel, &face, Affine3A::IDENTITY);
        a.block(pal.enamel, Vec3::new(-w * 0.5, lift, d * 0.3), Vec3::new(w * 0.5, lift + h, d - 0.004));
    } else {
        for k in 0..n {
            let x = -w * 0.5 + (k as f32 + 0.5) * w / n as f32;
            a.rounded(pal.enamel, Vec3::new(x, lift + h * 0.5, d * 0.55), Vec3::new(w / n as f32 * 0.7, h, d * 0.85), 0.012);
        }
        for y in [lift + 0.03, lift + h - 0.03] {
            a.tube(pal.enamel, &[Vec3::new(-w * 0.5, y, d * 0.55), Vec3::new(w * 0.5, y, d * 0.55)], 0.02, 10);
        }
    }
    let side = if rng.chance(0.5) { 1.0 } else { -1.0 };
    let vx = side * (w * 0.5 + 0.04);
    a.tube(
        pal.steel,
        &[Vec3::new(side * w * 0.5, lift + 0.04, d * 0.55), Vec3::new(vx, lift + 0.04, d * 0.55), Vec3::new(vx, 0.0, d * 0.55)],
        0.009,
        10,
    );
    a.lathe(
        pal.white_plastic,
        &[Vec2::new(0.0, 0.0), Vec2::new(0.022, 0.0), Vec2::new(0.024, 0.07), Vec2::new(0.0, 0.075)],
        16,
        Vec3::new(vx, lift + 0.04, d * 0.55),
    );
    a.tube(pal.steel, &[Vec3::new(-vx, lift + 0.04, d * 0.55), Vec3::new(-vx, 0.0, d * 0.55)], 0.009, 10);
    vec![(Vec3::new(-w * 0.5 - 0.07, 0.0, 0.0), Vec3::new(w * 0.5 + 0.07, lift + h + 0.04, d))]
}

pub fn low_table(a: &mut At, scene: &mut Scene, pal: &Palette, rng: &mut Rng, size: Vec3, round: bool) -> Boxes {
    let (hx, h, hz) = (size.x * 0.5, size.y, size.z * 0.5);
    let top = *rng.choose(&[pal.wood, pal.painted, pal.wood2, pal.wood]);
    let t = rng.range(&(0.02..0.04));
    if round {
        a.mesh(top, &crate::parts::mesh::extrude(&crate::parts::mesh::circle(hx, 48), t), at(Vec3::Y * (h - t)));
        let m = *rng.choose(&[pal.black, pal.brass, pal.wood2]);
        a.tube(m, &[Vec3::ZERO, Vec3::Y * (h - t)], 0.025, 12);
        a.lathe(m, &[Vec2::new(0.0, 0.0), Vec2::new(hx * 0.6, 0.0), Vec2::new(hx * 0.55, 0.02), Vec2::new(0.0, 0.025)], 32, Vec3::ZERO);
    } else {
        a.rounded(top, Vec3::Y * (h - t * 0.5), Vec3::new(size.x, t, size.z), 0.005);
        let leg_mat = if rng.chance(0.5) { top } else { *rng.choose(&[pal.black, pal.wood2]) };
        let inset = rng.range(&(0.03..0.08));
        for (sx, sz) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
            a.mesh(leg_mat, &tapered_leg(h - t, 0.014, 0.022), at(Vec3::new(sx * (hx - inset), 0.0, sz * (hz - inset))));
        }
        if rng.chance(0.4) {
            let y = rng.range(&(0.1..0.18));
            a.block(top, Vec3::new(-hx + inset, y - 0.015, -hz + inset), Vec3::new(hx - inset, y, hz - inset));
            for k in 0..rng.below(4) {
                let c = fabric_color(rng) * 1.3;
                let mag = scene.add_material(Material::plastic(c.min(Vec3::splat(0.85)), 0.3));
                let pose = at_yaw(
                    Vec3::new(rng.range(&(-0.3..0.3)) * hx, y + 0.003 + k as f32 * 0.006, rng.range(&(-0.2..0.2)) * hz),
                    rng.range(&(-0.3..0.3)),
                );
                a.mesh(mag, &Mesh::cuboid(Vec3::new(0.21, 0.005, 0.28).min(Vec3::new(size.x - 0.2, 1.0, size.z - 0.2))), pose);
            }
        }
    }
    vec![(Vec3::new(-hx, 0.0, -hz), Vec3::new(hx, h, hz))]
}

pub fn bookcase(a: &mut At, pal: &Palette, rng: &mut Rng, size: Vec3) -> Boxes {
    let (w, h, d) = (size.x, size.y, size.z);
    let m = *rng.choose(&[pal.wood, pal.painted, pal.wood2, pal.white_plastic]);
    let t = 0.018;
    let hw = w * 0.5;
    for sx in [-1.0f32, 1.0] {
        a.block(m, Vec3::new(sx * hw - t * 0.5 - sx * t * 0.5, 0.0, 0.0), Vec3::new(sx * hw + t * 0.5 - sx * t * 0.5, h, d));
    }
    a.block(m, Vec3::new(-hw, h - t, 0.0), Vec3::new(hw, h, d));
    a.block(m, Vec3::new(-hw + t, 0.0, 0.01), Vec3::new(hw - t, 0.06, d - 0.01));
    a.block(m, Vec3::new(-hw + t, 0.06, 0.0), Vec3::new(hw - t, h - t, 0.006));
    let shelves = ((h - 0.1) / rng.range(&(0.3..0.38))).round().max(2.0) as usize;
    let pitch = (h - 0.06 - t) / shelves as f32;
    for k in 0..shelves {
        let y = 0.06 + k as f32 * pitch;
        if k > 0 {
            a.block(m, Vec3::new(-hw + t, y - t, 0.006), Vec3::new(hw - t, y, d));
        }
        let (x0, x1) = (-hw + t + 0.005, hw - t - 0.005);
        if rng.chance(0.2) {
            let split = rng.range(&(x0 + 0.25..x1.max(x0 + 0.26)));
            props::book_row(&mut a.then(at(Vec3::Y * y)), pal, rng, x0, split - 0.02, 0.01, d - 0.01, pitch - t);
            let c = Vec3::new((split + x1) * 0.5, y, d * 0.5);
            if rng.chance(0.5) && x1 - split > 0.2 {
                let s = Vec3::new((x1 - split - 0.03).min(0.3), (pitch - t - 0.04).min(0.2), d - 0.05);
                props::carton(&mut a.then(at(c)), pal, rng, s);
            } else if x1 - split > 0.16 && pitch - t > 0.32 {
                let mut b = a.then(at(c));
                super::decor::vessel(&mut b, pal, rng);
            }
        } else {
            props::book_row(&mut a.then(at(Vec3::Y * y)), pal, rng, x0, x1, 0.01, d - 0.01, pitch - t);
        }
    }
    vec![(Vec3::new(-hw - 0.01, 0.0, 0.0), Vec3::new(hw + 0.01, h, d))]
}

pub fn wall_shelf(a: &mut At, pal: &Palette, rng: &mut Rng, width: f32, y: f32) -> Boxes {
    let m = *rng.choose(&[pal.wood, pal.painted, pal.wood2]);
    let d = rng.range(&(0.15..0.25));
    a.rounded(m, Vec3::new(0.0, y - 0.0125, d * 0.5), Vec3::new(width, 0.025, d), 0.003);
    let split = rng.range(&(-0.2..0.2)) * width;
    props::book_row(&mut a.then(at(Vec3::Y * y)), pal, rng, -width * 0.5 + 0.02, split, 0.01, d - 0.01, 0.3);
    let mut top = y + 0.3;
    if width * 0.5 - split > 0.22 {
        let mut b = a.then(at(Vec3::new((split + width * 0.5) * 0.5, y, d * 0.5)));
        let boxes = if rng.chance(0.5) {
            let h = rng.range(&(0.2..0.35));
            plant(&mut b, pal, rng, h)
        } else {
            super::decor::vessel(&mut b, pal, rng)
        };
        top = top.max(y + boxes[0].1.y);
    }
    vec![(Vec3::new(-width * 0.5 - 0.15, y - 0.03, 0.0), Vec3::new(width * 0.5 + 0.15, top, d + 0.15))]
}

pub fn plant(a: &mut At, pal: &Palette, rng: &mut Rng, height: f32) -> Boxes {
    let pot_h = (height * rng.range(&(0.22..0.35))).clamp(0.08, 0.4);
    let r = pot_h * rng.range(&(0.45..0.65));
    let pot_mat = if rng.chance(0.5) { pal.ceramic } else { pal.terracotta };
    let profile =
        [Vec2::new(0.0, 0.0), Vec2::new(r * 0.78, 0.0), Vec2::new(r * 0.8, 0.01), Vec2::new(r, pot_h * 0.92), Vec2::new(r * 1.04, pot_h)];
    a.lathe(pot_mat, &shell(&profile, 0.008), 28, Vec3::ZERO);
    let soil_y = pot_h * 0.88;
    a.lathe(pal.soil, &[Vec2::new(0.0, soil_y + 0.005), Vec2::new(r * 0.96, soil_y)], 20, Vec3::ZERO);
    let kind = if height < 0.3 && rng.chance(0.5) { 3 } else { rng.below(3) };
    let top = height - pot_h;
    let mut spread = r * 1.05;
    let leaf_mat = |rng: &mut Rng| if rng.chance(0.75) { pal.leaf } else { pal.leaf_pale };
    match kind {
        0 => {
            let stems = 1 + rng.below(3);
            for s in 0..stems {
                let lean = Vec2::from_angle(rng.f32() * TAU) * rng.range(&(0.0..0.08)) * s as f32;
                let tip = Vec3::new(lean.x, soil_y + top * rng.range(&(0.75..1.0)), lean.y);
                let base = Vec3::new(lean.x * 0.2, soil_y, lean.y * 0.2);
                a.tube(pal.wood2, &[base, base.lerp(tip, 0.5) + Vec3::new(0.01, 0.0, 0.0), tip], 0.008, 6);
                let n = ((tip.y - soil_y) / 0.07) as u32 + 2;
                for k in 0..n {
                    let t = 0.25 + 0.75 * k as f32 / n as f32;
                    let p = base.lerp(tip, t);
                    let len = (0.12 + 0.14 * (1.0 - t)) * (height / 1.0).clamp(0.4, 1.3);
                    let yaw = k as f32 * 2.4 + rng.range(&(-0.3..0.3));
                    let leaf = leaf_mesh(len, len * 0.5, 0.25, 0.25 * (1.0 - t * 0.5), false, 0.004);
                    let m = leaf_mat(rng);
                    a.mesh(m, &leaf, at_ypr(p, yaw, -0.6 + 0.5 * t, 0.0));
                    spread = spread.max(Vec2::new(p.x, p.z).length() + len * 0.9);
                }
            }
        }
        1 => {
            let n = 7 + rng.below(8);
            for _ in 0..n {
                let off = Vec2::from_angle(rng.f32() * TAU) * rng.range(&(0.0..r * 0.7));
                let len = top * rng.range(&(0.55..1.0));
                let w = rng.range(&(0.04..0.07)) * (height / 0.9).clamp(0.5, 1.2);
                let twist = rng.range(&(-0.8..0.8));
                let lean = rng.range(&(-0.2..0.2));
                let blade = grid_surface(4, 12, |u, v| {
                    let half = w * 0.5 * (1.0 - v.powf(2.5)) * (0.7 + 0.3 * (v * PI).sin());
                    let a = twist * v;
                    let x = (u - 0.5) * 2.0 * half;
                    Vec3::new(x * a.cos(), v * len, x * a.sin() + lean * v * v * len * 0.3 + 0.01 * (u - 0.5).abs())
                });
                let m = leaf_mat(rng);
                a.mesh(m, &blade, at_yaw(Vec3::new(off.x, soil_y - 0.01, off.y), rng.f32() * TAU));
            }
            spread = spread.max(r + 0.08);
        }
        3 => {
            let room = top.max(0.03);
            if rng.chance(0.5) {
                let leaves = rng.count(&(7..14));
                let size = (r * 0.9).min(room / 0.6);
                for k in 0..leaves {
                    let turn = k as f32 * 2.4;
                    let tilt = 0.5 + 0.6 * (k as f32 / leaves as f32);
                    let pose = at(Vec3::Y * soil_y)
                        * Affine3A::from_rotation_y(turn)
                        * Affine3A::from_rotation_x(-tilt)
                        * at(Vec3::Y * size * 0.5)
                        * Affine3A::from_scale(Vec3::new(size * 0.28, size * 0.5, size * 0.12));
                    let m = leaf_mat(rng);
                    a.mesh(m, &Mesh::uv_sphere(1.0, 10, 6), pose);
                }
                spread = spread.max(size * 0.8);
            } else {
                let (cr, ch) = (r * rng.range(&(0.35..0.6)), rng.range(&(0.05..0.15)).min(room));
                let body = [
                    Vec2::new(0.0, 0.0),
                    Vec2::new(cr, 0.0),
                    Vec2::new(cr, ch - cr * 0.6),
                    Vec2::new(cr * 0.7, ch - cr * 0.15),
                    Vec2::new(0.0, ch),
                ];
                a.lathe(pal.leaf_pale, &body, 16, Vec3::Y * (soil_y - 0.002));
            }
        }
        _ => {
            let n = 5 + rng.below(5);
            for _ in 0..n {
                let dir = Vec2::from_angle(rng.f32() * TAU);
                let reach = rng.range(&(0.15..0.35)) * (height / 0.5).clamp(0.6, 1.5);
                let drop = rng.range(&(0.05..pot_h.max(0.06)));
                let pts: Vec<Vec3> = (0..=8)
                    .map(|k| {
                        let t = k as f32 / 8.0;
                        let out = r * 0.3 + reach * t;
                        let y = soil_y + 0.05 + 0.08 * (t * PI).sin() - drop * smooth(0.4, 1.0, t);
                        Vec3::new(dir.x * out, y, dir.y * out)
                    })
                    .collect();
                a.tube(pal.leaf_pale, &spline(&pts, 3), 0.002, 4);
                for &p in &pts[1..8] {
                    let len = rng.range(&(0.04..0.07));
                    let leaf = leaf_mesh(len, len * 0.8, 0.1, 0.1, true, 0.002);
                    let m = leaf_mat(rng);
                    a.mesh(m, &leaf, at_ypr(p, dir.x.atan2(dir.y) + rng.range(&(-1.2..1.2)), rng.range(&(-0.5..0.3)), 0.0));
                }
                spread = spread.max(r * 0.3 + reach + 0.04);
            }
        }
    }
    let top_y = height.max(pot_h + 0.05);
    vec![(Vec3::new(-spread, 0.0, -spread), Vec3::new(spread, top_y, spread))]
}

pub fn leaf_mesh(len: f32, width: f32, fold: f32, droop: f32, heart: bool, wave: f32) -> Mesh {
    let shape = |t: f32| -> f32 {
        if heart { (t.powf(0.5) * (1.0 - t).powf(0.9) * 2.2).min(1.0) } else { (t.powf(0.9) * (1.0 - t).powf(0.3) * 1.9).min(1.0) }
    };
    let phase = len * 37.0;
    grid_surface(6, 10, |u, v| {
        let s = u * 2.0 - 1.0;
        let w = shape(v) * width * 0.5;
        let edge = wave * s * s * s.abs() * (v * 17.0 + phase + s * 2.0).sin() * v.sqrt();
        let y = s.abs() * w * fold - droop * v * v * len + edge;
        Vec3::new(s * w, y, v * len)
    })
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum LampKind {
    Floor,
    Table,
    Desk,
}

#[derive(Clone, Debug)]
pub struct Lamp {
    pub kind: LampKind,
    pub position: Vec3,
    pub radius: f32,
    pub spot: Option<(Vec3, f32)>,
    pub glow: Vec<(MaterialId, f32)>,
    pub intensity: std::ops::Range<f32>,
}

impl Lamp {
    pub fn moved(mut self, pose: Affine3A) -> Self {
        self.position = pose.transform_point3(self.position);
        if let Some((d, outer)) = self.spot {
            self.spot = Some((pose.transform_vector3(d).normalize(), outer));
        }
        self
    }

    pub fn switch(&self, scene: &mut Scene, intensity: f32, color: Vec3) -> Option<Light> {
        for &(m, k) in &self.glow {
            let mat = scene.material_mut(m);
            (mat.emission, mat.emission_strength) = (color, intensity * k);
        }
        let light = match self.spot {
            Some((direction, outer)) => Light::Spot {
                position: self.position,
                direction,
                color,
                intensity,
                inner_angle: outer * 0.5,
                outer_angle: outer,
                radius: self.radius,
            },
            None => Light::Point { position: self.position, color, intensity, radius: self.radius },
        };
        (intensity > 0.0).then_some(light)
    }
}

fn glow_materials(scene: &mut Scene, shade_color: Vec3) -> (MaterialId, MaterialId) {
    let shade = scene.add_material(Material { emission: shade_color, emission_strength: 0.0, ..Material::plastic(shade_color, 0.9) });
    let bulb = scene.add_material(Material { emission: Vec3::ONE, emission_strength: 0.0, ..Material::plastic(Vec3::splat(0.9), 0.2) });
    (shade, bulb)
}

#[allow(clippy::too_many_arguments)]
fn shade(a: &mut At, pal: &Palette, m: MaterialId, bulb: MaterialId, y: f32, bottom: f32, top: f32, height: f32) -> (Vec3, f32) {
    let profile = [Vec2::new(bottom, y), Vec2::new(top, y + height)];
    a.lathe(m, &shell(&profile, 0.004), 32, Vec3::ZERO);
    let p = Vec3::new(0.0, y + height * 0.45, 0.0);
    a.mesh(bulb, &Mesh::uv_sphere(0.028, 12, 8), at(p));
    a.lathe(pal.steel, &[Vec2::new(0.012, p.y + 0.02), Vec2::new(0.014, p.y + 0.06), Vec2::new(0.0, p.y + 0.06)], 10, Vec3::ZERO);
    let r = (bottom + top) * 0.5;
    (p, 0.06 / (PI * r * r))
}

pub fn floor_lamp(a: &mut At, scene: &mut Scene, pal: &Palette, rng: &mut Rng) -> (Lamp, Boxes) {
    let h = rng.range(&(1.4..1.75));
    let (rb, rt, sh) = (rng.range(&(0.18..0.24)), rng.range(&(0.13..0.2)), rng.range(&(0.22..0.3)));
    let colors = [Vec3::new(0.8, 0.76, 0.66), Vec3::splat(0.85), Vec3::new(0.6, 0.5, 0.35), Vec3::new(0.25, 0.3, 0.32)];
    let (shade_mat, bulb) = glow_materials(scene, *rng.choose(&colors));
    let tripod = rng.chance(0.35);
    let pole = if rng.chance(0.5) { pal.black } else { pal.brass };
    let foot = if tripod {
        let apex = Vec3::new(0.0, h - sh - 0.15, 0.0);
        for k in 0..3 {
            let d = Vec2::from_angle(TAU * k as f32 / 3.0 + 0.5) * 0.3;
            a.tube(pal.wood, &[Vec3::new(d.x, 0.0, d.y), apex], 0.014, 8);
        }
        a.tube(pole, &[apex, Vec3::new(0.0, h - sh * 0.5, 0.0)], 0.01, 8);
        0.31
    } else {
        a.lathe(
            pole,
            &[Vec2::new(0.0, 0.0), Vec2::new(0.15, 0.0), Vec2::new(0.15, 0.015), Vec2::new(0.12, 0.03), Vec2::new(0.0, 0.03)],
            28,
            Vec3::ZERO,
        );
        a.tube(pole, &[Vec3::new(0.0, 0.03, 0.0), Vec3::new(0.0, h - sh * 0.5, 0.0)], 0.011, 10);
        0.16
    };
    let (p, k) = shade(a, pal, shade_mat, bulb, h - sh, rb, rt, sh);
    let lamp = Lamp {
        kind: LampKind::Floor,
        position: a.pose.transform_point3(p),
        radius: 0.035,
        spot: None,
        glow: vec![(shade_mat, k), (bulb, 0.02 / (PI * 0.028 * 0.028))],
        intensity: 0.3..3.0,
    };
    let s = rb.max(foot);
    (lamp, vec![(Vec3::new(-s, 0.0, -s), Vec3::new(s, h + 0.01, s))])
}

pub fn table_lamp(a: &mut At, scene: &mut Scene, pal: &Palette, rng: &mut Rng) -> (Lamp, Boxes) {
    let base_h = rng.range(&(0.2..0.32));
    let br = rng.range(&(0.06..0.1));
    let profile = [
        Vec2::new(0.0, 0.0),
        Vec2::new(br * 0.7, 0.0),
        Vec2::new(br, base_h * 0.35),
        Vec2::new(br * 0.8, base_h * 0.8),
        Vec2::new(0.015, base_h),
        Vec2::new(0.0, base_h),
    ];
    a.lathe(pal.ceramic, &profile, 28, Vec3::ZERO);
    a.tube(pal.brass, &[Vec3::new(0.0, base_h, 0.0), Vec3::new(0.0, base_h + 0.1, 0.0)], 0.006, 8);
    let (rb, rt, sh) = (rng.range(&(0.12..0.17)), rng.range(&(0.08..0.12)), rng.range(&(0.15..0.2)));
    let colors = [Vec3::new(0.82, 0.78, 0.68), Vec3::splat(0.85), Vec3::new(0.5, 0.45, 0.35)];
    let (shade_mat, bulb) = glow_materials(scene, *rng.choose(&colors));
    let (p, k) = shade(a, pal, shade_mat, bulb, base_h + 0.03, rb, rt, sh);
    let lamp = Lamp {
        kind: LampKind::Table,
        position: a.pose.transform_point3(p),
        radius: 0.03,
        spot: None,
        glow: vec![(shade_mat, k), (bulb, 0.02 / (PI * 0.028 * 0.028))],
        intensity: 0.15..1.5,
    };
    (lamp, vec![(Vec3::new(-rb, 0.0, -rb), Vec3::new(rb, base_h + 0.03 + sh, rb))])
}

pub fn desk_lamp(a: &mut At, scene: &mut Scene, pal: &Palette, rng: &mut Rng, aim: Vec3) -> (Lamp, Boxes) {
    let m = *rng.choose(&[pal.black, pal.white_plastic, pal.steel, pal.painted]);
    a.lathe(
        m,
        &[Vec2::new(0.0, 0.0), Vec2::new(0.075, 0.0), Vec2::new(0.075, 0.015), Vec2::new(0.06, 0.03), Vec2::new(0.0, 0.03)],
        24,
        Vec3::ZERO,
    );
    let dir = Vec2::new(aim.x, aim.z).normalize_or(Vec2::Y);
    let reach = rng.range(&(0.18..0.3));
    let elbow = Vec3::new(-dir.x * 0.05, rng.range(&(0.3..0.4)), -dir.y * 0.05);
    let head = Vec3::new(dir.x * reach, elbow.y + rng.range(&(-0.02..0.08)), dir.y * reach);
    a.tube(m, &[Vec3::new(0.0, 0.03, 0.0), elbow], 0.007, 8);
    a.tube(m, &[elbow, head], 0.007, 8);
    a.mesh(m, &Mesh::uv_sphere(0.012, 10, 6), at(elbow));
    let axis = (aim - head).normalize_or(Vec3::NEG_Y);
    let rot = glam::Quat::from_rotation_arc(Vec3::NEG_Y, axis);
    let cone = lathe(&shell(&[Vec2::new(0.065, -0.11), Vec2::new(0.03, -0.01), Vec2::new(0.02, 0.02)], 0.003), 24);
    a.mesh(m, &cone, Affine3A::from_rotation_translation(rot, head));
    let (_, bulb) = glow_materials(scene, Vec3::ONE);
    let p = head + axis * 0.045;
    a.mesh(bulb, &Mesh::uv_sphere(0.02, 10, 6), at(p));
    let lamp = Lamp {
        kind: LampKind::Desk,
        position: a.pose.transform_point3(p),
        radius: 0.018,
        spot: Some((a.pose.transform_vector3(axis).normalize(), rng.range(&(0.6..0.85)))),
        glow: vec![(bulb, 0.02 / (PI * 0.02 * 0.02))],
        intensity: 0.15..1.2,
    };
    let lo = Vec3::new(-0.08, 0.0, -0.08).min(head - Vec3::splat(0.08)).min(elbow - Vec3::splat(0.02));
    let hi = Vec3::new(0.08, 0.03, 0.08).max(head + Vec3::splat(0.08)).max(elbow + Vec3::splat(0.02));
    (lamp, vec![(lo, hi)])
}

pub fn rug(a: &mut At, scene: &mut Scene, pal: &Palette, rng: &mut Rng, size: Vec2) -> Result<Boxes> {
    let t = rng.range(&(0.008..0.014));
    let tex = scene.add_texture(images::rug(rng.below(10_000) as u32))?;
    let m = scene.add_material(
        Material { base_color_texture: Some(tex), normal_texture: Some(pal.weave), normal_scale: 0.8, ..Material::plastic(Vec3::ONE, 1.0) }
            .sheen(Vec3::splat(0.5), 0.35),
    );
    let seed = rng.below(1000) as u32;
    let ripple = rng.range(&(0.0..0.006));
    let mut mesh = soft_box(Vec3::new(size.x, t, size.y), t * 0.45, 1, 24, &|p, _| {
        let edge = smooth(0.0, 0.25, (size.x * 0.5 - p.x.abs()).min(size.y * 0.5 - p.z.abs()));
        p + Vec3::Y * (ripple * edge * fbm2(Vec2::new(p.x, p.z) * 1.5, 2, seed))
    });
    for (uv, p) in mesh.uvs.iter_mut().zip(&mesh.positions) {
        *uv = Vec2::new(p.x / size.x + 0.5, p.z / size.y + 0.5);
    }
    a.mesh(m, &mesh, at(Vec3::Y * t * 0.5));
    scene.material_mut(m).normal_scale = 0.5;
    Ok(vec![(Vec3::new(-size.x * 0.5, 0.0, -size.y * 0.5), Vec3::new(size.x * 0.5, t + ripple, size.y * 0.5))])
}

pub fn waste_bin(a: &mut At, pal: &Palette, rng: &mut Rng) -> Boxes {
    let h = rng.range(&(0.26..0.36));
    let r = rng.range(&(0.1..0.15));
    let m = *rng.choose(&[pal.black_plastic, pal.white_plastic, pal.steel, pal.painted, pal.black]);
    if rng.chance(0.65) {
        a.lathe(m, &shell(&[Vec2::new(0.0, 0.0), Vec2::new(r * 0.85, 0.0), Vec2::new(r, h)], 0.004), 32, Vec3::ZERO);
    } else {
        let w = 0.004;
        a.block(m, Vec3::new(-r, 0.0, -r), Vec3::new(r, w, r));
        for (min, max) in [
            (Vec3::new(-r, 0.0, -r), Vec3::new(r, h, -r + w)),
            (Vec3::new(-r, 0.0, r - w), Vec3::new(r, h, r)),
            (Vec3::new(-r, 0.0, -r), Vec3::new(-r + w, h, r)),
            (Vec3::new(r - w, 0.0, -r), Vec3::new(r, h, r)),
        ] {
            a.block(m, min, max);
        }
    }
    let n = rng.below(5);
    for k in 0..n {
        let s = rng.range(&(0.03..0.045));
        let p = Vec3::new(rng.range(&(-0.4..0.4)) * r, h * rng.range(&(0.3..0.85)), rng.range(&(-0.4..0.4)) * r);
        a.mesh(pal.paper, &lumpy_sphere(s, 0.35, k as u32 + rng.below(100) as u32), at(p));
    }
    let mut boxes = vec![(Vec3::new(-r, 0.0, -r), Vec3::new(r, h, r))];
    if rng.chance(0.25) {
        let s = 0.035;
        let p = Vec3::new(r + 0.08, s * 0.75, rng.range(&(-0.05..0.1)));
        a.mesh(pal.paper, &lumpy_sphere(s, 0.35, rng.below(100) as u32), at(p) * Affine3A::from_scale(Vec3::new(1.0, 0.85, 1.0)));
        boxes.push((Vec3::new(p.x - s * 1.4, 0.0, p.z - s * 1.4), p + Vec3::splat(s * 1.4)));
    }
    boxes
}

pub fn cardboard_boxes(a: &mut At, pal: &Palette, rng: &mut Rng, footprint: Vec2) -> Boxes {
    let n = 1 + rng.below(3);
    let mut y = 0.0;
    let mut size = Vec3::new(footprint.x, rng.range(&(0.25..0.45)), footprint.y);
    let mut boxes = Vec::new();
    for k in 0..n {
        let yaw = if k == 0 { 0.0 } else { rng.range(&(-0.12..0.12)) };
        let off = if k == 0 { Vec3::ZERO } else { Vec3::new(rng.range(&(-0.03..0.03)), 0.0, rng.range(&(-0.03..0.03))) };
        props::carton(&mut a.then(at_yaw(off + Vec3::Y * y, yaw)), pal, rng, size);
        let reach = (size.x + size.z) * 0.5 * yaw.abs() + off.abs().max_element();
        boxes.push((
            Vec3::new(-size.x * 0.5 - reach, y, -size.z * 0.5 - reach),
            Vec3::new(size.x * 0.5 + reach, y + size.y, size.z * 0.5 + reach),
        ));
        y += size.y;
        size = Vec3::new(size.x * rng.range(&(0.6..0.95)), rng.range(&(0.15..0.35)), size.z * rng.range(&(0.6..0.95)));
    }
    boxes
}

pub fn bag(a: &mut At, pal: &Palette, rng: &mut Rng) -> Boxes {
    let m = if rng.chance(0.5) { pal.accent } else { pal.cloth };
    if rng.chance(0.5) {
        let (w, h, d) = (rng.range(&(0.34..0.42)), rng.range(&(0.32..0.4)), 0.12);
        let body = soft_box(Vec3::new(w, h, d), 0.03, 3, 6, &|p, _| {
            let t = (p.y / h + 0.5).clamp(0.0, 1.0);
            Vec3::new(p.x * (1.0 - 0.08 * t), p.y - 0.03 * t * t, p.z * (1.0 - 0.6 * t))
        });
        let pose = at_ypr(Vec3::new(0.0, h * 0.5, d * 0.5 + 0.04), 0.0, -0.12, 0.0);
        a.mesh(m, &body, pose);
        for sx in [-0.25f32, 0.25] {
            let pts: Vec<Vec3> = (0..=10)
                .map(|k| {
                    let t = k as f32 / 10.0 * PI;
                    Vec3::new(sx * w + 0.05 * t.cos() * sx.signum(), h * 0.45 + 0.12 * t.sin(), 0.0)
                })
                .collect();
            a.kit.add(m, &tube(&pts, 0.008, 6, false), a.pose * pose);
        }
        vec![(Vec3::new(-w * 0.5 - 0.04, 0.0, 0.0), Vec3::new(w * 0.5 + 0.04, h + 0.15, d + 0.12))]
    } else {
        let (w, h, d) = (rng.range(&(0.28..0.33)), rng.range(&(0.4..0.46)), 0.17);
        let body = soft_box(Vec3::new(w, h, d), 0.06, 3, 6, &|p, _| p + Vec3::Z * 0.02 * (1.0 - (p.x / (w * 0.5)).powi(2)));
        let pose = at_ypr(Vec3::new(0.0, h * 0.5, d * 0.5 + 0.06), 0.0, -0.18, 0.0);
        a.mesh(m, &body, pose);
        a.mesh(m, &soft_box(Vec3::new(w * 0.75, h * 0.4, 0.05), 0.02, 2, 4, &|p, _| p), pose * at(Vec3::new(0.0, -h * 0.18, d * 0.5)));
        for sx in [-1.0f32, 1.0] {
            let pts = [
                Vec3::new(sx * w * 0.25, h * 0.45, -d * 0.5),
                Vec3::new(sx * w * 0.3, 0.0, -d * 0.5 - 0.02),
                Vec3::new(sx * w * 0.32, -h * 0.4, -d * 0.5 - 0.01),
            ];
            a.kit.add(pal.black_plastic, &tube(&spline(&pts, 4), 0.012, 6, false), a.pose * pose);
        }
        vec![(Vec3::new(-w * 0.5 - 0.02, 0.0, 0.0), Vec3::new(w * 0.5 + 0.02, h + 0.05, d + 0.13))]
    }
}

pub fn coat_rail(a: &mut At, pal: &Palette, rng: &mut Rng, width: f32, y: f32) -> Boxes {
    let board = *rng.choose(&[pal.wood, pal.painted, pal.wood2]);
    a.rounded(board, Vec3::new(0.0, y, 0.01), Vec3::new(width, 0.09, 0.02), 0.004);
    let n = ((width / 0.15) as u32).max(2);
    let hooks: Vec<f32> = (0..n).map(|k| -width * 0.5 + (k as f32 + 0.5) * width / n as f32).collect();
    let hook_mat = *rng.choose(&[pal.black, pal.steel, pal.brass]);
    for &x in &hooks {
        a.tube(hook_mat, &[Vec3::new(x, y, 0.02), Vec3::new(x, y - 0.005, 0.06), Vec3::new(x, y + 0.02, 0.075)], 0.005, 6);
    }
    let mut low = y;
    let mut deep = 0.08f32;
    let coat_hook = hooks[rng.below(hooks.len())];
    if rng.chance(0.85) {
        let len = rng.range(&(0.75..1.0)).min(y - 0.25);
        let seed = rng.below(1000) as u32;
        let coat = coat_mesh(len, rng.range(&(0.42..0.5)), seed);
        let m = if rng.chance(0.5) { pal.cloth } else { pal.accent };
        a.mesh(m, &coat, at(Vec3::new(coat_hook, y + 0.01, 0.015)));
        low = low.min(y - len);
        deep = 0.2;
    }
    let other: Vec<f32> = hooks.iter().copied().filter(|&x| (x - coat_hook).abs() > 0.2).collect();
    if !other.is_empty() && rng.chance(0.5) {
        let x = other[rng.below(other.len())];
        let m = if rng.chance(0.5) { pal.accent } else { pal.upholstery };
        for (dx, l) in [(-0.04, rng.range(&(0.4..0.6))), (0.04, rng.range(&(0.35..0.55)))] {
            let s = grid_surface(3, 10, |u, v| {
                Vec3::new(x + dx + (u - 0.5) * 0.12 * (1.0 - 0.3 * v), y + 0.02 - v * l, 0.075 - 0.04 * v + 0.01 * (v * 9.0 + u).sin())
            });
            a.mesh(m, &s, Affine3A::IDENTITY);
            low = low.min(y - l);
        }
    }
    vec![(Vec3::new(-width * 0.5 - 0.2, low, 0.0), Vec3::new(width * 0.5 + 0.2, y + 0.08, deep))]
}

fn coat_mesh(len: f32, width: f32, seed: u32) -> Mesh {
    grid_surface(28, 16, |u, v| {
        let a = u * TAU;
        let shoulders = smooth(0.0, 0.12, v);
        let half_w = 0.05 + (width * 0.5 - 0.05) * shoulders + 0.03 * v;
        let half_d = 0.02 + 0.07 * shoulders;
        let fold = 0.012 * (a * 6.0 + v * 3.0 + seed as f32).sin() * v + 0.01 * (fbm2(Vec2::new(u * 6.0, v * 3.0), 2, seed) - 0.5);
        Vec3::new((half_w + fold) * a.cos(), -v * len - 0.015 * (a.sin() * 2.0).abs() * v, half_d * (1.0 + a.sin()) + 0.01)
    })
}

pub fn outlet(a: &mut At, pal: &Palette, switch: bool, double: bool) {
    let w = if double { 0.15 } else { 0.085 };
    a.rounded(pal.enamel, Vec3::new(0.0, 0.0, 0.005), Vec3::new(w, 0.085, 0.01), 0.004);
    if switch {
        a.rounded(pal.white_plastic, Vec3::new(0.0, 0.0, 0.012), Vec3::new(0.05, 0.05, 0.008), 0.004);
        return;
    }
    for k in 0..if double { 2 } else { 1 } {
        let x = if double { (k as f32 - 0.5) * 0.072 } else { 0.0 };
        a.mesh(pal.white_plastic, &disc(0.021, 20), at(Vec3::new(x, 0.0, 0.0102)));
        for dx in [-0.0095, 0.0095] {
            a.mesh(pal.rubber, &disc(0.0024, 8), at(Vec3::new(x + dx, 0.0, 0.0104)));
        }
    }
}

pub fn cable(a: &mut At, m: MaterialId, path: &[Vec3], radius: f32) {
    a.tube(m, &spline(path, 6), radius, 6);
}
