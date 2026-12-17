use std::collections::HashMap;
use std::f32::consts::{FRAC_PI_2, PI, TAU};
use std::path::Path;
use std::sync::Arc;

use glam::{Affine3A, Quat, Vec2, Vec3};

use crate::parts::images::{self, bilinear};
use crate::parts::materials::linear;
use crate::parts::mesh::{self, MeshBuilder, rounded_box};
use crate::parts::noise::{self, hash, pfbm, pnoise, smooth};
use crate::parts::pbr::{ambientcg_mask, polyhaven_map};
use crate::parts::place::at;
use crate::parts::print::{barcode_of, marker_hit, text_hit, text_width};
use crate::parts::shapes::put;
use rrender::demo::sky;
use rrender::scene::{Camera, Environment, Light, MaterialId, MeshId, Scene};
use rrender_model::{AlphaMode, FinishLayer, Mask, Material, Mesh, Rng, Texture, TextureId};

const SEED: u64 = 0x5745_4152_4548_5553;

const DEPTH: f32 = 1.1;
const UPRIGHT_W: f32 = 0.09;
const UPRIGHT_D: f32 = 0.075;
const BAY: f32 = 2.7;
const PITCH: f32 = BAY + UPRIGHT_W;
const BAYS: usize = 12;
const RACK_H: f32 = 8.0;
const LEVELS: [f32; 4] = [1.75, 3.45, 5.15, 6.85];
const BEAM_H: f32 = 0.11;
const PALLET_H: f32 = 0.144;
const WALL_X: f32 = 11.6;
const WALL_NEAR: f32 = 7.0;
const WALL_FAR: f32 = -39.5;
const CHORD_Y: f32 = 9.7;
const DECK_Y: f32 = 11.04;
const TRUSS_Z: [f32; 8] = [4.0, -2.0, -8.0, -14.0, -20.0, -26.0, -32.0, -38.0];
const AISLES: [f32; 3] = [-5.4, 0.0, 5.4];
const LIGHT_LINES: [f32; 5] = [-10.45, -5.4, 0.0, 5.4, 10.45];
const FORKLIFT: Vec2 = Vec2::new(0.93, -10.3);
const FORKLIFT_YAW: f32 = 0.15;

const SEM_BUILDING: u32 = 1;
const SEM_RACK: u32 = 2;
const SEM_PALLET: u32 = 3;
const SEM_CARTON: u32 = 4;
const SEM_WRAP: u32 = 5;
const SEM_DRUM: u32 = 6;
const SEM_CRATE: u32 = 7;
const SEM_VEHICLE: u32 = 8;
const SEM_LIGHT: u32 = 9;
const SEM_SERVICES: u32 = 10;
const SEM_SIGN: u32 = 11;
const SEM_CLUTTER: u32 = 12;

fn rot_y(a: f32) -> Affine3A {
    Affine3A::from_rotation_y(a)
}

fn small_print(x: f32, y: f32, w: f32, rows: u32, row_h: f32, seed: u32) -> bool {
    if x < 0.0 || x > w || y < 0.0 {
        return false;
    }
    let row = (y / row_h) as u32;
    if row >= rows || (y / row_h).fract() > 0.62 {
        return false;
    }
    let word = (x / (row_h * 0.6)) as i32;
    let len = w * (0.55 + 0.45 * hash(row as i32, 99, seed));
    x < len && hash(word, row as i32, seed) > 0.18
}

fn shipping_label(x: f32, y: f32, w: f32, h: f32, seed: u32) -> Option<(Vec3, f32)> {
    if x < 0.0 || x > w || y < 0.0 || y > h {
        return None;
    }
    let ink = Vec3::splat(0.08);
    let paper = Vec3::new(0.93, 0.93, 0.9);
    let m = 0.004;
    if y < 0.003 + h * 0.06 && x > m {
        return Some((if x < w * 0.45 { ink } else { paper }, 0.55));
    }
    if small_print(x - m, y - h * 0.12, w * 0.75, 4, h * 0.085, seed) {
        return Some((ink, 0.6));
    }
    if barcode_of(x - m, y - h * 0.55, w - 2.0 * m, h * 0.3, 60, seed) {
        return Some((ink, 0.6));
    }
    if text_hit("0042", x - w * 0.62, y - h * 0.12, h * 0.25) {
        return Some((ink, 0.6));
    }
    Some((paper, 0.5))
}

struct PbrSet {
    diff: Texture,
    arm: Texture,
    nor: Texture,
}

fn load_set(assets: &Path, name: &str) -> Option<PbrSet> {
    let load = |stem: &str| polyhaven_map(assets, name, stem, 1024);
    Some(PbrSet { diff: load("diff")?, arm: load("arm")?, nor: load("nor_gl")? })
}

fn floor_textures(set: Option<&PbrSet>) -> (Texture, Texture, Texture) {
    let slab = 5.0;
    let joint = |u: f32, v: f32| u.min(1.0 - u).min(v).min(1.0 - v) * slab;
    let color = images::texture(2048, 2048, |u, v| {
        let mut c = match set {
            Some(s) => {
                let t = bilinear(&s.diff, u * 2.0, v * 2.0).truncate();
                let l = t.dot(Vec3::new(0.3, 0.59, 0.11));
                Vec3::splat(l).lerp(t, 0.45) * 1.32 + Vec3::splat(0.05)
            }
            None => {
                let n = pfbm(Vec2::new(u, v), [16, 16], 5, 3);
                Vec3::new(0.5, 0.49, 0.47) * (0.85 + 0.3 * n)
            }
        };
        let mottle = pfbm(Vec2::new(u, v), [3, 3], 4, 31);
        c *= 0.88 + 0.22 * mottle;
        let speck = pnoise(Vec2::new(u, v) * 700.0, [700, 700], 33);
        if speck > 0.86 {
            c *= 0.82;
        } else if speck < 0.08 {
            c *= 1.08;
        }
        let d = joint(u, v);
        let chip = pnoise(Vec2::new(u, v) * 300.0, [300, 300], 34);
        if d < 0.0025 + 0.0015 * chip {
            c = Vec3::splat(0.1);
        } else if d < 0.02 {
            c *= 0.86 + 0.14 * d / 0.02;
        }
        c.extend(1.0).to_array()
    });
    let rough = images::texture(1024, 1024, |u, v| {
        let base = match set {
            Some(s) => bilinear(&s.arm, u * 2.0, v * 2.0).y,
            None => 0.5 + 0.2 * pfbm(Vec2::new(u, v), [20, 20], 3, 7),
        };
        let mottle = pfbm(Vec2::new(u, v), [4, 4], 4, 32);
        let mut r = 0.26 + 0.3 * (base - 0.45) + 0.2 * mottle;
        if joint(u, v) < 0.004 {
            r = 0.95;
        }
        [1.0, r.clamp(0.12, 1.0), 0.0, 1.0]
    });
    let normal = images::texture(1024, 1024, |u, v| {
        let mut n = match set {
            Some(s) => {
                let t = bilinear(&s.nor, u * 2.0, v * 2.0).truncate() * 2.0 - Vec3::ONE;
                Vec3::new(t.x * 0.5, t.y * 0.5, t.z).normalize()
            }
            None => Vec3::Z,
        };
        let (du, dv) = (u.min(1.0 - u) * slab, v.min(1.0 - v) * slab);
        if du < 0.004 {
            n = Vec3::new(if u < 0.5 { 0.6 } else { -0.6 }, 0.0, 0.8);
        } else if dv < 0.004 {
            n = Vec3::new(0.0, if v < 0.5 { -0.6 } else { 0.6 }, 0.8);
        }
        let n = n.normalize() * 0.5 + Vec3::splat(0.5);
        [n.x, n.y, n.z, 1.0]
    });
    (color, rough, normal)
}

struct CartonPx {
    color: Vec3,
    rough: f32,
}

fn carton_px(u: f32, v: f32, white: bool) -> CartonPx {
    let (gu, gv) = (u * 4.0, v * 4.0);
    let (col, row) = (gu.floor().min(3.0), gv.floor().min(3.0));
    let (lu, lv) = ((gu - col) * 0.8, (gv - row) * 0.8);
    let (col, row) = (col as u32, row as u32);
    let seed = col + row * 4;
    let p = Vec2::new(u, v) * 3.2;
    let n = noise::fbm2(p * 5.0, 4, 11 + seed);
    let fiber = noise::noise2(p * Vec2::new(300.0, 40.0), 12);
    let board = if white { Vec3::new(0.9, 0.89, 0.86) * (0.96 + 0.06 * n) } else { Vec3::new(0.70, 0.54, 0.37) * (0.9 + 0.17 * n) };
    let mut c = board + Vec3::splat(fiber * 0.035 - 0.017);
    if white && row >= 2 {
        return brand_px(c, lu, lv, col, row, n);
    }
    let mut rough = 0.9;
    if row >= 1 {
        let flute = ((lu * TAU / 0.008).sin() * 0.5 + 0.5).powf(6.0);
        c *= 1.0 - 0.025 * flute;
    }
    let cx = lu - 0.4;
    let ink = Vec3::new(0.12, 0.10, 0.09);
    let tape = Vec3::new(0.80, 0.64, 0.40) * (0.96 + 0.06 * fiber);
    if row >= 1 && lv < 0.01 {
        c *= 0.8 + 0.2 * lv / 0.01;
    }
    let stain = noise::fbm2(p * 2.0 + Vec2::splat(seed as f32), 3, 77);
    if stain > 0.68 {
        c *= 0.86;
    }
    let mut paint = |col: Vec3, r: f32| {
        c = col;
        rough = r;
    };
    match row {
        0 => {
            let edge = 0.024 + 0.0012 * noise::noise2(Vec2::new(lu * 120.0, 0.0), 5);
            if col != 2 && (lv - 0.4).abs() < edge {
                paint(tape, 0.28);
            }
            if col == 1
                && let Some((lc, lr)) = shipping_label(lu - 0.43, lv - 0.445, 0.1, 0.065, 3)
            {
                paint(lc, lr);
            }
            if col == 3 && (lu - 0.4).abs() < 0.024 {
                paint(Vec3::new(0.72, 0.1, 0.07), 0.3);
                let x = (lv - 0.2).rem_euclid(0.17);
                if text_hit("FRAGILE", x, (lu - 0.4) + 0.009, 0.018) {
                    paint(Vec3::splat(0.92), 0.3);
                }
            }
            if col == 0 && marker_hit("12", lu - 0.34, lv - 0.46, 0.035, 4) {
                paint(Vec3::splat(0.05), 0.5);
            }
        }
        1 => {
            let edge = 0.024 + 0.001 * noise::noise2(Vec2::new(0.0, lv * 150.0), 6);
            let cut = 0.055 + 0.006 * ((lu * 900.0).sin() * 0.5 + 0.5);
            if cx.abs() < edge && lv < cut {
                paint(tape, 0.28);
            }
            match col {
                0 => {
                    for ax in [-0.07, -0.04] {
                        let (dx, dy) = (cx - ax, lv - 0.09);
                        let head = dy > 0.0 && dy < 0.012 && dx.abs() < dy * 0.6;
                        let shaft = dx.abs() < 0.0025 && (0.01..0.035).contains(&dy);
                        if head || shaft || ((cx + 0.055).abs() < 0.024 && (lv - 0.129).abs() < 0.0018) {
                            paint(ink, 0.75);
                        }
                    }
                }
                1 => {
                    if let Some((lc, lr)) = shipping_label(cx + 0.045, lv - 0.072, 0.09, 0.06, 7) {
                        paint(lc, lr);
                    }
                }
                2 => {
                    let (bx, by) = (cx + 0.085, lv - 0.075);
                    let frame = (0.0..0.17).contains(&bx) && (0.0..0.09).contains(&by);
                    let inner = (0.003..0.167).contains(&bx) && (0.003..0.087).contains(&by);
                    if frame && !inner {
                        paint(ink, 0.75);
                    }
                    if text_hit("SKU 40312", bx - 0.01, by - 0.012, 0.016) || small_print(bx - 0.01, by - 0.045, 0.12, 3, 0.012, 21) {
                        paint(ink, 0.75);
                    }
                }
                _ => {
                    let (gx, gy) = (cx + 0.06, lv - 0.1);
                    let umbrella = (gx * gx + gy * gy).sqrt() < 0.016 && gy < 0.0;
                    let handle = gx.abs() < 0.0018 && (0.0..0.018).contains(&gy);
                    let (hx, hy) = (cx + 0.005, lv - 0.088);
                    let bowl = (hx * hx / 0.0001 + (hy - 0.004) * (hy - 0.004) / 0.00012) < 1.0 && hy > -0.005;
                    let stem = hx.abs() < 0.0015 && (0.012..0.026).contains(&hy);
                    let foot = hx.abs() < 0.007 && (0.025..0.028).contains(&hy);
                    if umbrella || handle || bowl || stem || foot {
                        paint(ink, 0.75);
                    }
                    if text_hit("FRAGILE", cx - 0.025, lv - 0.08, 0.012) {
                        paint(Vec3::new(0.6, 0.06, 0.04), 0.7);
                    }
                }
            }
        }
        2 => match col {
            0 => {
                if marker_hit("24x", cx + 0.04, lv - 0.07, 0.05, 2) {
                    paint(Vec3::splat(0.04), 0.5);
                }
            }
            1 => {
                if small_print(cx + 0.08, lv - 0.05, 0.12, 5, 0.011, 31) {
                    paint(ink * 1.3, 0.75);
                }
                let r = Vec2::new(cx - 0.065, lv - 0.075).length();
                if (0.011..0.015).contains(&r) {
                    paint(ink, 0.75);
                }
            }
            2 => {
                if let Some((lc, lr)) = shipping_label(cx + 0.02, lv - 0.05, 0.1, 0.07, 13) {
                    paint(lc, lr);
                }
                if marker_hit("7", cx + 0.07, lv - 0.05, 0.05, 5) {
                    paint(Vec3::new(0.5, 0.04, 0.04), 0.5);
                }
            }
            _ => {
                let blue = Vec3::new(0.08, 0.2, 0.45);
                let w = text_width("QUIBBOX", 0.03);
                if text_hit("QUIBBOX", cx + w * 0.5, lv - 0.06, 0.03) {
                    paint(blue, 0.7);
                }
                if (lv - 0.1).abs() < 0.003 && cx.abs() < w * 0.5 {
                    paint(blue, 0.7);
                }
                if small_print(cx + w * 0.5, lv - 0.11, w, 2, 0.01, 41) {
                    paint(blue, 0.7);
                }
            }
        },
        _ => {
            if col == 1 && marker_hit("B-07", cx + 0.05, lv - 0.06, 0.035, 8) {
                paint(Vec3::splat(0.05), 0.5);
            }
            if col >= 2 {
                let edge = 0.024 + 0.001 * noise::noise2(Vec2::new(0.0, lv * 150.0), 16);
                if cx.abs() < edge && lv < 0.05 + 0.008 * ((lu * 700.0).sin() * 0.5 + 0.5) {
                    paint(tape, 0.28);
                }
            }
            if col == 2 && marker_hit("A3", cx - 0.035, lv - 0.08, 0.04, 9) {
                paint(Vec3::new(0.05, 0.08, 0.25), 0.6);
            }
            if col == 3 {
                if let Some((lc, lr)) = shipping_label(cx + 0.1, lv - 0.07, 0.08, 0.055, 17) {
                    paint(lc, lr);
                }
                let (sx, sy) = (cx + 0.1, lv - 0.07);
                if (0.0..0.08).contains(&sx) && ((sy - sx * 0.6).abs() < 0.0025 || (sy - 0.05 + sx * 0.6).abs() < 0.0025) {
                    paint(Vec3::splat(0.04), 0.5);
                }
                if marker_hit("x36", cx + 0.0, lv - 0.075, 0.035, 12) {
                    paint(Vec3::splat(0.04), 0.5);
                }
            }
        }
    }
    CartonPx { color: c, rough }
}

fn brand_px(mut c: Vec3, lu: f32, lv: f32, col: u32, row: u32, n: f32) -> CartonPx {
    let cx = lu - 0.4;
    let mut rough = 0.6;
    let brands = [("ZORVIK", Vec3::new(0.75, 0.1, 0.08)), ("PLONDRA", Vec3::new(0.08, 0.25, 0.62)), ("KWEEBO", Vec3::new(0.1, 0.5, 0.22))];
    let tape_down = row == 3;
    let y0 = if tape_down { 0.065 } else { 0.03 };
    if col < 3 {
        let (name, color) = brands[col as usize];
        let streak = 0.9 + 0.12 * noise::noise2(Vec2::new(lu * 9.0, lv * 160.0), 59 + col);
        let shade = color * (0.95 + 0.08 * n) * streak;
        let reg = 0.0015;
        if (y0 + reg..y0 + 0.075 + reg).contains(&lv) {
            c = shade;
            rough = 0.45;
        } else if (y0 + 0.075 + reg..y0 + 0.077 + reg).contains(&lv) {
            c = shade.lerp(c, 0.5);
        }
        let h = 0.042;
        let w = text_width(name, h);
        if text_hit(name, cx + w * 0.5, lv - y0 - 0.017, h) {
            c = if (y0 + reg..y0 + 0.075 + reg).contains(&lv) { Vec3::splat(0.93) } else { Vec3::splat(0.9).lerp(color, 0.25) };
        }
        let (px, py) = (cx + 0.07, lv - y0 - 0.09);
        if (0.0..0.14).contains(&px) && (0.0..0.07).contains(&py) {
            let edge = px < 0.003 || px > 0.137 || py < 0.003 || py > 0.067;
            if edge {
                c = shade;
            } else if Vec2::new(px - 0.035, py - 0.035).length() < 0.026 {
                c = color.lerp(Vec3::splat(0.9), 0.45);
            } else if small_print(px - 0.07, py - 0.012, 0.06, 4, 0.011, 51 + col) {
                c = Vec3::splat(0.15);
            }
        }
        if (lv - y0 - 0.175).abs() < 0.004 && cx.abs() < 0.12 {
            c = shade;
        }
    } else if small_print(cx + 0.08, lv - 0.08, 0.16, 6, 0.012, 57) {
        c = Vec3::splat(0.2);
    }
    if tape_down && cx.abs() < 0.024 && lv < 0.055 {
        c = Vec3::new(0.80, 0.64, 0.40);
        rough = 0.28;
    }
    CartonPx { color: c, rough }
}

fn carton_textures(white: bool) -> (Texture, Texture) {
    let color = images::texture(2048, 2048, |u, v| carton_px(u, v, white).color.extend(1.0).to_array());
    let rough = images::texture(1024, 1024, |u, v| [1.0, carton_px(u, v, white).rough, 0.0, 1.0]);
    (color, rough)
}

fn wood_texture(weathered: bool) -> Texture {
    images::texture(1024, 1024, move |u, v| {
        let warp = pfbm(Vec2::new(u, v), [3, 8], 3, 21) - 0.5;
        let across = v + warp * 0.04;
        let ring = ((across * TAU / 0.0105) + 5.0 * (pfbm(Vec2::new(u, v), [5, 24], 2, 22) - 0.5)).sin() * 0.5 + 0.5;
        let late = ring.powf(5.0);
        let fine = pnoise(Vec2::new(u * 40.0, v * 600.0), [40, 600], 23);
        let tone = pfbm(Vec2::new(u, v), [4, 6], 3, 24);
        let (light, dark) = if weathered {
            (Vec3::new(0.64, 0.62, 0.58), Vec3::new(0.44, 0.42, 0.39))
        } else {
            (Vec3::new(0.80, 0.68, 0.50), Vec3::new(0.62, 0.47, 0.31))
        };
        let mut c = light.lerp(dark, late * 0.65 + fine * 0.15);
        c *= 0.86 + 0.2 * tone;
        if weathered {
            let speck = pnoise(Vec2::new(u * 180.0, v * 360.0), [180, 360], 28);
            if speck > 0.84 {
                c *= 0.6;
            }
            let check = pnoise(Vec2::new(u * 12.0, v * 400.0), [12, 400], 29);
            if check > 0.9 {
                c *= 0.55;
            }
        }
        let (cu, cv) = ((u * 5.0).floor() as i32, (v * 8.0).floor() as i32);
        if hash(cu, cv, 25) > 0.7 {
            let center = Vec2::new((cu as f32 + 0.2 + 0.6 * hash(cu, cv, 26)) / 5.0, (cv as f32 + 0.2 + 0.6 * hash(cu, cv, 27)) / 8.0);
            let d = Vec2::new(u, v) - center;
            let r = (d / Vec2::new(0.018, 0.009)).length();
            if r < 1.0 {
                c = Vec3::new(0.36, 0.24, 0.14) * (0.8 + 0.3 * (r * 9.0).sin().abs());
            } else if r < 2.2 {
                c *= 0.86 + 0.14 * (r - 1.0) / 1.2;
            }
        }
        if v > 0.5 {
            let blot = pfbm(Vec2::new(u, v), [6, 12], 4, 30);
            let g = smooth(0.3, 0.75, blot);
            c = c.lerp(Vec3::new(0.2, 0.18, 0.16), 0.35 + 0.45 * g);
        }
        c.extend(1.0).to_array()
    })
}

fn upright_outline() -> Vec<Vec2> {
    let (d, w, lip, t) = (UPRIGHT_D, UPRIGHT_W * 0.5, 0.02, 0.0022);
    let pts: Vec<Vec2> = [
        (0.0, -w),
        (0.0, w),
        (d, w),
        (d, w - lip),
        (d - t, w - lip),
        (d - t, w - t),
        (t, w - t),
        (t, -w + t),
        (d - t, -w + t),
        (d - t, -w + lip),
        (d, -w + lip),
        (d, -w),
    ]
    .map(|(x, z)| Vec2::new(x, z))
    .to_vec();
    ccw(pts)
}

fn ccw(mut pts: Vec<Vec2>) -> Vec<Vec2> {
    let area: f32 = pts.iter().zip(pts.iter().cycle().skip(1)).map(|(a, b)| a.x * -b.y - b.x * -a.y).sum();
    if area < 0.0 {
        pts.reverse();
    }
    pts
}

fn beam_profile() -> Vec<Vec2> {
    [(0.0, 0.0), (0.05, 0.0), (0.05, 0.093), (0.02, 0.093), (0.02, BEAM_H), (0.0, BEAM_H)].map(|(a, b)| Vec2::new(a, b)).to_vec()
}

const BEAM_VARIANTS: usize = 4;

const SLOT_PERIOD: f32 = 0.05;

fn upright_alpha() -> (Texture, f32, f32) {
    let pts = upright_outline();
    let mut cum = vec![0.0];
    for (a, b) in pts.iter().zip(pts.iter().cycle().skip(1)) {
        cum.push(cum.last().unwrap() + a.distance(*b));
    }
    let perimeter = *cum.last().unwrap();
    let solid_u = {
        let i =
            pts.iter().zip(pts.iter().cycle().skip(1)).position(|(a, b)| (a.y - b.y).abs() < 1e-6 && (a.x - b.x).abs() > 0.05).unwrap_or(0);
        (cum[i] + cum[i + 1]) * 0.5 / perimeter
    };
    let tex = images::texture(512, 64, |u, v| {
        let s = u * perimeter;
        let i = cum.windows(2).position(|w| s >= w[0] && s < w[1]).unwrap_or(0);
        let (a, b) = (pts[i], pts[(i + 1) % pts.len()]);
        let on_web = (a.x - b.x).abs() < 1e-6 && a.x < 0.003;
        let mut alpha = 1.0;
        if on_web {
            let z = a.y + (b.y - a.y) * (s - cum[i]) / (cum[i + 1] - cum[i]);
            let y = v * SLOT_PERIOD - 0.008;
            for zc in [-0.026, 0.026] {
                let dz = z - zc;
                let circle = Vec2::new(dz, y - 0.007).length() < 0.0075;
                let t = (y - 0.007) / 0.024;
                let taper = (0.0..1.0).contains(&t) && dz.abs() < 0.0075 * (1.0 - t) + 0.0025 * t;
                if circle || taper {
                    alpha = 0.0;
                }
            }
        }
        [1.0, 1.0, 1.0, alpha]
    });
    (tex, perimeter, solid_u)
}

fn wire_alpha() -> Texture {
    images::texture(128, 64, |u, v| {
        let (du, dv) = ((u - 0.5).abs() * 0.1, (v - 0.5).abs() * 0.05);
        let a = if du > 0.05 - 0.002 || dv > 0.025 - 0.002 { 1.0 } else { 0.0 };
        [1.0, 1.0, 1.0, a]
    })
}

fn wrap_normal() -> Texture {
    images::normal_map(512, 512, 1.0, |u, v| {
        0.0006 * pfbm(Vec2::new(u, v), [3, 40], 3, 51)
            + 0.0003 * pfbm(Vec2::new(u, v), [12, 160], 2, 52)
            + 0.0004 * pfbm(Vec2::new(u, v), [8, 8], 3, 53)
    })
}

fn wall_normal() -> Texture {
    images::normal_map(512, 64, 1.0, |u, _| {
        let x = (u * 4.0).fract();
        let seam = 1.0 - smooth(0.0, 0.006, u.min(1.0 - u));
        0.004 * smooth(0.0, 0.08, x) * (1.0 - smooth(0.42, 0.5, x)) + 0.0015 * smooth(0.6, 0.65, x) * (1.0 - smooth(0.85, 0.9, x))
            - 0.006 * seam
    })
}

fn beam_label() -> Texture {
    images::texture(256, 128, |u, v| {
        let (x, y) = (u * 0.1, v * 0.05);
        let ink = Vec3::splat(0.06);
        let mut c = Vec3::new(0.95, 0.94, 0.9);
        if text_hit("A1-07-3", x - 0.006, y - 0.005, 0.011) || barcode_of(x - 0.006, y - 0.022, 0.088, 0.02, 60, 5) {
            c = ink;
        }
        if y > 0.046 {
            c = Vec3::new(0.95, 0.75, 0.1);
        }
        c.extend(1.0).to_array()
    })
}

fn pallet_sheet() -> Texture {
    images::texture(256, 362, |u, v| {
        let (x, y) = (u * 0.21, v * 0.297);
        let ink = Vec3::splat(0.07);
        let mut c = Vec3::new(0.95, 0.95, 0.93);
        if text_hit("QUIBBOX", x - 0.015, y - 0.015, 0.016) || small_print(x - 0.015, y - 0.045, 0.17, 6, 0.008, 61) {
            c = ink;
        }
        if barcode_of(x - 0.015, y - 0.11, 0.18, 0.05, 60, 62) {
            c = ink;
        }
        if text_hit("SSCC 3401", x - 0.015, y - 0.165, 0.01) {
            c = ink;
        }
        if marker_hit("48", x - 0.04, y - 0.2, 0.06, 3) {
            c = Vec3::new(0.05, 0.08, 0.3);
        }
        c.extend(1.0).to_array()
    })
}

fn aisle_sign(number: u32) -> Texture {
    let text = format!("AISLE {number:02}");
    images::texture(384, 128, move |u, v| {
        let (x, y) = (u * 1.5, v * 0.5);
        let mut c = Vec3::new(0.05, 0.2, 0.5);
        let h = 0.2;
        let w = text_width(&text, h);
        let border = !(0.025..1.475).contains(&x) || !(0.025..0.475).contains(&y);
        if border || text_hit(&text, x - (1.5 - w) * 0.5, y - 0.09, h) {
            c = Vec3::splat(0.95);
        }
        if (0.035..1.465).contains(&x) && (0.035..0.465).contains(&y) && border {
            c = Vec3::new(0.05, 0.2, 0.5);
        }
        c.extend(1.0).to_array()
    })
}

fn row_sign(name: char) -> Texture {
    let big = name.to_string();
    images::texture(384, 128, move |u, v| {
        let (x, y) = (u * 1.08, v * 0.36);
        let mut c = Vec3::new(0.95, 0.75, 0.05);
        if text_hit(&big, x - 0.06, y - 0.05, 0.26) || text_hit("01-12", x - 0.36, y - 0.13, 0.1) {
            c = Vec3::splat(0.05);
        }
        if (x - 0.27).abs() < 0.004 && (0.04..0.32).contains(&y) {
            c = Vec3::splat(0.05);
        }
        c.extend(1.0).to_array()
    })
}

fn drum_label() -> Texture {
    images::texture(256, 256, |u, v| {
        let (x, y) = (u * 0.25, v * 0.25);
        let ink = Vec3::splat(0.08);
        let mut c = Vec3::new(0.94, 0.93, 0.9);
        let d = (x - 0.19).abs() + (y - 0.075).abs();
        if d < 0.045 {
            c = if d > 0.038 { Vec3::new(0.75, 0.08, 0.05) } else { Vec3::splat(0.95) };
            if d < 0.02 && (x - 0.19).abs() < 0.004 {
                c = ink;
            }
        }
        if text_hit("CLEANER", x - 0.015, y - 0.02, 0.022) || text_hit("200 L", x - 0.015, y - 0.055, 0.018) {
            c = ink;
        }
        if small_print(x - 0.015, y - 0.13, 0.22, 7, 0.013, 231) || barcode_of(x - 0.015, y - 0.225, 0.12, 0.015, 60, 232) {
            c = ink;
        }
        if y < 0.008 || y > 0.242 {
            c = Vec3::new(0.08, 0.25, 0.6);
        }
        c.extend(1.0).to_array()
    })
}

fn load_sign() -> Texture {
    images::texture(192, 128, |u, v| {
        let (x, y) = (u * 0.3, v * 0.2);
        let ink = Vec3::splat(0.06);
        let mut c = Vec3::new(0.93, 0.93, 0.9);
        let border = !(0.008..0.292).contains(&x) || !(0.008..0.192).contains(&y);
        if border
            || text_hit("MAX", x - 0.02, y - 0.02, 0.025)
            || text_hit("1000kg", x - 0.02, y - 0.06, 0.035)
            || small_print(x - 0.02, y - 0.12, 0.26, 4, 0.016, 77)
        {
            c = ink;
        }
        if text_hit("/LEVEL", x - 0.115, y - 0.02, 0.025) {
            c = Vec3::new(0.7, 0.08, 0.05);
        }
        c.extend(1.0).to_array()
    })
}

fn exit_sign() -> Texture {
    images::texture(256, 128, |u, v| {
        let (x, y) = (u * 0.4, v * 0.2);
        let mut c = Vec3::new(0.05, 0.75, 0.25);
        let h = 0.09;
        if text_hit("EXIT", x - (0.4 - text_width("EXIT", h)) * 0.5, y - 0.055, h) {
            c = Vec3::splat(1.0);
        }
        c.extend(1.0).to_array()
    })
}

fn tire_alpha() -> Texture {
    images::texture(512, 64, |u, v| {
        let streak = pfbm(Vec2::new(u, v), [24, 2], 4, 71);
        let lane = 1.0 - ((v - 0.5).abs() * 2.0).powf(3.0);
        let tread = 0.85 + 0.15 * ((v * 9.0 * TAU).sin() * 0.5 + 0.5);
        let a = smooth(0.35, 0.75, streak) * lane * tread * 0.55;
        [1.0, 1.0, 1.0, a]
    })
}

fn stain_alpha() -> Texture {
    images::texture(768, 768, |u, v| {
        let cell = ((u * 3.0).floor() as u32).min(2) + 3 * ((v * 3.0).floor() as u32).min(2);
        let p = Vec2::new((u * 3.0).fract(), (v * 3.0).fract()) - Vec2::splat(0.5);
        let n = noise::fbm2(Vec2::new(u, v) * 21.0, 4, 81 + cell);
        let edge = |d: f32| 1.0 - smooth(0.0, 0.06, d);
        let kind = [0u32, 1, 2, 3, 1, 0, 2, 1, 2][cell as usize];
        let s = 82 + cell * 7;
        let a = match kind {
            0 => {
                let mut a = 0.0f32;
                let (len, wave) = (0.6 + 0.2 * hash(1, 1, s), 0.04 + 0.08 * hash(2, 1, s));
                for k in 0..12 {
                    let t = k as f32 / 11.0;
                    let c = Vec2::new(-len * 0.5 + len * t, wave * (t * 6.0 + cell as f32).sin());
                    let r = 0.06 * (1.0 - 0.7 * t) * (0.5 + 0.8 * hash(k, 3, s));
                    a = a.max(edge((p - c).length() - r + (n - 0.5) * 0.05));
                }
                a
            }
            1 => {
                let mut a = 0.0f32;
                let count = 8 + (hash(0, 9, s) * 14.0) as i32;
                for k in 0..count {
                    let c = Vec2::new(hash(k, 1, s) - 0.5, (hash(k, 2, s) - 0.5) * 0.6) * 0.75;
                    let r = 0.01 + 0.055 * hash(k, 4, s).powi(3);
                    a = a.max(edge((p - c).length() - r) * (0.5 + 0.5 * hash(k, 5, s)));
                }
                a
            }
            2 => {
                let q = Vec2::new(p.x, (p.y + 0.06 * (p.x * 5.0).sin()) * (2.5 + 2.0 * hash(3, 3, s)));
                let core = 1.0 - smooth(0.22, 0.45, q.length() + (n - 0.5) * 0.3);
                core * (0.4 + 0.6 * smooth(0.4, -0.3, p.x)) * (0.5 + 0.5 * noise::noise2(Vec2::new(u * 180.0, v * 12.0), s))
            }
            _ => {
                let d = (p * Vec2::new(1.0, 1.3)).length() + (n - 0.5) * 0.14;
                (smooth(0.24, 0.31, d) * (1.0 - smooth(0.34, 0.42, d)) * 0.6 + (1.0 - smooth(0.0, 0.32, d)) * 0.18) * (0.6 + 0.4 * n)
            }
        };
        [1.0, 1.0, 1.0, (a * 0.45).min(0.45)]
    })
}

fn normal_tile(w: u32, h: u32, span: Vec2, height: impl Fn(f32, f32) -> f32 + Sync) -> Texture {
    let (du, dv) = (1.0 / w as f32, 1.0 / h as f32);
    images::texture(w, h, |u, v| {
        let dx = (height(u + du, v) - height(u - du, v)) / (2.0 * du * span.x);
        let dy = (height(u, v + dv) - height(u, v - dv)) / (2.0 * dv * span.y);
        let n = Vec3::new(-dx, dy, 1.0).normalize() * 0.5 + Vec3::splat(0.5);
        [n.x, n.y, n.z, 1.0]
    })
}

const PEEL_TILE: f32 = 0.12;
const STIPPLE_TILE: f32 = 0.06;
const WEAVE_TILE: f32 = 0.04;
const GALV_TILE: f32 = 0.4;

fn peel_normal() -> Texture {
    normal_tile(512, 512, Vec2::splat(PEEL_TILE), |u, v| {
        0.00006 * pfbm(Vec2::new(u, v), [28, 28], 3, 201) + 0.00002 * pfbm(Vec2::new(u, v), [90, 90], 2, 202)
    })
}

fn stipple_normal() -> Texture {
    normal_tile(512, 512, Vec2::splat(STIPPLE_TILE), |u, v| {
        0.00003 * pnoise(Vec2::new(u, v) * 110.0, [110, 110], 203) + 0.00002 * pfbm(Vec2::new(u, v), [12, 12], 3, 204)
    })
}

fn weave_textures() -> (Texture, Texture) {
    let tapes = 16.0;
    let height = move |u: f32, v: f32| {
        let (a, b) = (u * tapes, v * tapes);
        let over = ((a.floor() + b.floor()) as i32).rem_euclid(2) == 0;
        let (pw, pf) = ((a.fract() * PI).sin(), (b.fract() * PI).sin());
        0.00018 * if over { pw.powf(0.4) } else { pf.powf(0.4) }
    };
    let color = images::texture(256, 256, move |u, v| {
        let (a, b) = (u * tapes, v * tapes);
        let tone = 0.9 + 0.1 * hash(a.floor() as i32, b.floor() as i32 / 3, 205);
        let shade = 0.82 + 0.18 * (height(u, v) / 0.00018);
        let c = Vec3::splat(tone * shade);
        [c.x, c.y, c.z, 1.0]
    });
    (color, normal_tile(256, 256, Vec2::splat(WEAVE_TILE), height))
}

fn galv_textures() -> (Texture, Texture, Texture) {
    let cells = 16;
    let spangle = move |u: f32, v: f32| -> (i32, i32, f32) {
        let p = Vec2::new(u, v) * cells as f32;
        let (cx, cy) = (p.x.floor() as i32, p.y.floor() as i32);
        let (mut best, mut second, mut id) = (9.0f32, 9.0f32, (0, 0));
        for dy in -1..=1 {
            for dx in -1..=1 {
                let (gx, gy) = ((cx + dx).rem_euclid(cells), (cy + dy).rem_euclid(cells));
                let q = Vec2::new((cx + dx) as f32 + hash(gx, gy, 206), (cy + dy) as f32 + hash(gx, gy, 207));
                let d = p.distance(q);
                if d < best {
                    (second, best, id) = (best, d, (gx, gy));
                } else if d < second {
                    second = d;
                }
            }
        }
        (id.0, id.1, second - best)
    };
    let color = images::texture(512, 512, move |u, v| {
        let (x, y, edge) = spangle(u, v);
        let t = hash(x, y, 208);
        let mut c = Vec3::splat(0.8 + 0.12 * t);
        if edge < 0.04 {
            c *= 0.9;
        }
        [c.x, c.y, c.z, 1.0]
    });
    let mr = images::texture(256, 256, move |u, v| {
        let (x, y, _) = spangle(u, v);
        [1.0, 0.22 + 0.3 * hash(x, y, 209), 1.0, 1.0]
    });
    let normal = images::texture(256, 256, move |u, v| {
        let (x, y, _) = spangle(u, v);
        let n = Vec3::new((hash(x, y, 210) - 0.5) * 0.12, (hash(x, y, 211) - 0.5) * 0.12, 1.0).normalize() * 0.5 + Vec3::splat(0.5);
        [n.x, n.y, n.z, 1.0]
    });
    (color, mr, normal)
}

fn carton_height(u: f32, v: f32) -> f32 {
    let (gu, gv) = (u * 4.0, v * 4.0);
    let (col, row) = (gu.floor().min(3.0) as u32, gv.floor().min(3.0) as u32);
    let (lu, lv) = (gu.fract() * 0.8, gv.fract() * 0.8);
    let p = Vec2::new(u, v) * 3.2;
    let mut h = 0.00025 * noise::fbm2(p * 6.0, 3, 11) + 0.0005 * noise::fbm2(p * 1.2, 2, 19);
    let across = if row == 0 { lv } else { lu };
    let flute = ((across * TAU / 0.008).sin() * 0.5 + 0.5).powi(2);
    let cx = lu - 0.4;
    let tape = match row {
        0 => col != 2 && (lv - 0.4).abs() < 0.024,
        1 => cx.abs() < 0.024 && lv < 0.058,
        3 => col >= 2 && cx.abs() < 0.024 && lv < 0.055,
        _ => false,
    };
    if tape {
        h += 0.00012 + 0.00002 * flute;
    } else {
        h += 0.00011 * flute;
    }
    h
}

fn wrap_roughness() -> Texture {
    images::texture(512, 512, |u, v| {
        let streak = smooth(0.5, 0.85, pfbm(Vec2::new(u, v), [2, 36], 3, 212));
        let haze = pfbm(Vec2::new(u, v), [6, 6], 3, 213);
        [1.0, 0.05 + 0.22 * streak + 0.08 * haze, 0.0, 1.0]
    })
}

fn streak_mask() -> Texture {
    images::texture(512, 512, |u, v| {
        let col = pnoise(Vec2::new(u * 64.0, 0.5), [64, 1], 101);
        let run = pfbm(Vec2::new(u, v), [64, 2], 3, 102);
        let s = smooth(0.55, 0.8, col) * smooth(0.3, 0.7, run) + 0.35 * smooth(0.6, 0.9, pfbm(Vec2::new(u, v), [4, 4], 4, 103));
        let s = s.min(1.0);
        [s, s, s, 1.0]
    })
}

fn scuff_alpha() -> Texture {
    images::texture(128, 256, |u, v| {
        let streak = pfbm(Vec2::new(u, v), [2, 24], 4, 111);
        let low = smooth(0.2, 1.0, v);
        [1.0, 1.0, 1.0, smooth(0.45, 0.75, streak) * (0.25 + 0.6 * low)]
    })
}

fn scrape_alpha() -> Texture {
    images::texture(128, 256, |u, v| {
        let gouge = pfbm(Vec2::new(u, v), [1, 40], 3, 221);
        let patch = pfbm(Vec2::new(u, v), [2, 3], 3, 222);
        let a = smooth(0.62, 0.7, gouge) * smooth(0.45, 0.6, patch + 0.25 * v);
        [1.0, 1.0, 1.0, a]
    })
}

fn residue_alpha() -> Texture {
    images::texture(128, 128, |u, v| {
        let n = pfbm(Vec2::new(u, v), [8, 8], 3, 223);
        let strip = |c: f32| (v - c).abs() < 0.12 && (0.08..0.92).contains(&u);
        let a = if strip(0.3) || strip(0.72) { smooth(0.35, 0.5, n) * 0.75 } else { 0.0 };
        [1.0, 1.0, 1.0, a]
    })
}

fn drift_alpha() -> Texture {
    images::texture(512, 64, |u, v| {
        let n = pfbm(Vec2::new(u, v), [24, 2], 4, 121);
        let grit = pnoise(Vec2::new(u * 300.0, v * 40.0), [300, 40], 122);
        let fall = 1.0 - smooth(0.0, 0.9 + 0.1 * n, v);
        [1.0, 1.0, 1.0, ((0.45 * n + 0.25 * grit) * fall).min(0.42)]
    })
}

fn note_texture() -> Texture {
    images::texture(512, 362, |u, v| {
        let k = (u * 2.0).floor() as u32;
        let (x, y) = ((u * 2.0).fract() * 0.21, v * 0.297);
        let mut c = Vec3::new(0.95, 0.95, 0.92);
        let (word, sub) = if k == 0 { ("RESERVED", "B-07") } else { ("HOLD", "QC") };
        let red = Vec3::new(0.7, 0.06, 0.05);
        if text_hit(word, x - (0.21 - text_width(word, 0.024)) * 0.5, y - 0.04, 0.024) {
            c = red;
        }
        if marker_hit(sub, x - 0.05, y - 0.11, 0.06, 4 + k) || marker_hit("12/10", x - 0.04, y - 0.21, 0.03, 9 + k) {
            c = Vec3::splat(0.05);
        }
        if y < 0.025 && !(0.04..0.17).contains(&x) {
            c *= 0.9;
        }
        c.extend(1.0).to_array()
    })
}

fn damage_tag() -> Texture {
    images::texture(192, 128, |u, v| {
        let (x, y) = (u * 0.15, v * 0.1);
        let mut c = Vec3::new(0.78, 0.06, 0.04);
        if text_hit("DAMAGED", x - 0.012, y - 0.012, 0.02)
            || text_hit("DO NOT", x - 0.012, y - 0.043, 0.014)
            || text_hit("LOAD", x - 0.012, y - 0.065, 0.014)
        {
            c = Vec3::splat(0.95);
        }
        if Vec2::new(x - 0.135, y - 0.05).length() < 0.006 {
            c = Vec3::splat(0.2);
        }
        c.extend(1.0).to_array()
    })
}

fn net_alpha() -> Texture {
    images::texture(64, 64, |u, v| {
        let d = (u - 0.5).abs().max((v - 0.5).abs());
        [1.0, 1.0, 1.0, if d > 0.46 { 1.0 } else { 0.0 }]
    })
}

fn dock_sign(number: u32) -> Texture {
    let text = format!("DOCK {number}");
    images::texture(512, 154, move |u, v| {
        let (x, y) = (u * 2.0, v * 0.6);
        let mut c = Vec3::new(0.93, 0.72, 0.06);
        let h = 0.36;
        if text_hit(&text, x - (2.0 - text_width(&text, h)) * 0.5, y - 0.12, h) || !(0.04..1.96).contains(&x) || !(0.04..0.56).contains(&y)
        {
            c = Vec3::splat(0.05);
        }
        c.extend(1.0).to_array()
    })
}

fn notice_board() -> Texture {
    images::texture(384, 256, |u, v| {
        let (x, y) = (u * 1.2, v * 0.8);
        let mut c = Vec3::new(0.95, 0.95, 0.93);
        if y < 0.13 {
            c = Vec3::new(0.05, 0.45, 0.2);
            if text_hit("SAFETY FIRST", x - 0.15, y - 0.03, 0.07) {
                c = Vec3::splat(0.95);
            }
        } else {
            for k in 0..4 {
                let cx = 0.15 + k as f32 * 0.3;
                let d = Vec2::new(x - cx, y - 0.25).length();
                if d < 0.08 {
                    c = [Vec3::new(0.05, 0.25, 0.6), Vec3::new(0.95, 0.7, 0.05), Vec3::new(0.75, 0.08, 0.05), Vec3::new(0.05, 0.25, 0.6)]
                        [k];
                    if d < 0.05 && hash((x * 200.0) as i32, (y * 200.0) as i32, k as i32 as u32) > 0.4 {
                        c = Vec3::splat(0.95);
                    }
                }
            }
            if small_print(x - 0.06, y - 0.4, 0.5, 9, 0.035, 131) || small_print(x - 0.64, y - 0.4, 0.5, 9, 0.035, 132) {
                c = Vec3::splat(0.2);
            }
        }
        if !(0.02..1.18).contains(&x) || !(0.02..0.78).contains(&y) {
            c = Vec3::new(0.6, 0.6, 0.62);
        }
        c.extend(1.0).to_array()
    })
}

fn beam_textures() -> (Texture, Texture, f32, f32) {
    let pts = ccw(beam_profile());
    let mut cum = vec![0.0];
    for (a, b) in pts.iter().zip(pts.iter().cycle().skip(1)) {
        cum.push(cum.last().unwrap() + a.distance(*b));
    }
    let perimeter = *cum.last().unwrap();
    let length = BAY * BEAM_VARIANTS as f32;
    let at_s = move |s: f32| -> Vec2 {
        let i = cum.windows(2).position(|w| s >= w[0] && s < w[1]).unwrap_or(0);
        let (a, b) = (pts[i], pts[(i + 1) % pts.len()]);
        a.lerp(b, (s - cum[i]) / (cum[i + 1] - cum[i]).max(1e-6))
    };
    let px = move |u: f32, v: f32| -> (Vec3, f32, f32) {
        let q = at_s(u * perimeter);
        let along = v * length;
        let paint = Vec3::new(0.93, 0.38, 0.06) * (0.95 + 0.08 * pnoise(Vec2::new(u * 4.0, v * 80.0), [4, 80], 141));
        let front = q.x < 0.004;
        let near_top = (BEAM_H - q.y).abs() < 0.004 && q.x < 0.02 || front && q.y > BEAM_H - 0.012;
        let near_bottom = q.y < 0.004 && q.x < 0.025 || front && q.y < 0.014;
        let run = pnoise(Vec2::new(along * 3.0, 0.5), [(length * 3.0) as i32, 1], 142);
        let fine = pnoise(Vec2::new(along * 60.0, q.x * 300.0 + q.y * 300.0), [(length * 60.0) as i32, 90], 143);
        if (near_top && run > 0.55 || near_bottom && run < 0.35) && fine > 0.25 {
            let rust = pnoise(Vec2::new(along * 25.0, q.y * 200.0), [(length * 25.0) as i32, 22], 144) > 0.7;
            return if rust { (Vec3::new(0.45, 0.25, 0.12), 0.8, 0.0) } else { (Vec3::splat(0.62), 0.42, 1.0) };
        }
        if front {
            let rub = pfbm(Vec2::new(v, q.y / BEAM_H), [64, 2], 3, 145);
            if rub > 0.72 && q.y < BEAM_H * 0.6 {
                return (paint * 0.5, 0.45, 0.0);
            }
        }
        (paint, 0.36, 0.0)
    };
    let px2 = px.clone();
    let color = images::texture(256, 1024, move |u, v| px(u, v).0.extend(1.0).to_array());
    let mr = images::texture(128, 512, move |u, v| {
        let (_, r, m) = px2(u, v);
        [1.0, r, m, 1.0]
    });
    let pts = ccw(beam_profile());
    let mut s = 0.0;
    let mut paint_u = 0.5;
    for (a, b) in pts.iter().zip(pts.iter().cycle().skip(1)) {
        if (a.x - 0.05).abs() < 1e-4 && (b.x - 0.05).abs() < 1e-4 {
            paint_u = (s + a.distance(*b) * 0.5) / perimeter;
        }
        s += a.distance(*b);
    }
    (color, mr, perimeter, paint_u)
}

fn line_paint() -> Texture {
    images::texture(1024, 64, |u, v| {
        let wear = pfbm(Vec2::new(u, v), [40, 3], 4, 91);
        let chips = pnoise(Vec2::new(u * 400.0, v * 25.0), [400, 25], 92);
        let dirt = pfbm(Vec2::new(u, v), [10, 1], 3, 93);
        let c = Vec3::new(0.95, 0.75, 0.08) * (0.75 + 0.3 * dirt);
        let a = if wear > 0.68 || chips > 0.9 { 0.0 } else { 1.0 };
        [c.x, c.y, c.z, a]
    })
}

fn hazard_texture() -> Texture {
    images::texture(256, 64, |u, v| {
        let s = (u * 4.0 + v).fract();
        let wear = noise::fbm2(Vec2::new(u * 30.0, v * 8.0), 3, 95);
        let mut c = if s < 0.5 { Vec3::new(0.95, 0.72, 0.05) } else { Vec3::splat(0.06) };
        if wear > 0.72 {
            c = Vec3::splat(0.4);
        }
        c.extend(1.0).to_array()
    })
}

struct Mats {
    floor: [MaterialId; 3],
    cartons_dusty: [MaterialId; 2],
    cartons_white: [MaterialId; 3],
    wrap_black: MaterialId,
    wrap_blue: MaterialId,
    wrap_bunched: MaterialId,
    bag: MaterialId,
    sack: MaterialId,
    sack_white: MaterialId,
    beam_uv: (f32, f32),
    scuff: MaterialId,
    note: MaterialId,
    tag: MaterialId,
    backing: MaterialId,
    zip: MaterialId,
    clip: MaterialId,
    dust_drift: MaterialId,
    net: MaterialId,
    dock_signs: Vec<MaterialId>,
    lamp_red: MaterialId,
    lamp_off: MaterialId,
    notice: MaterialId,
    glazing: MaterialId,
    scrape: MaterialId,
    residue: MaterialId,
    drum_label: MaterialId,
    wall_end: MaterialId,
    clipboard: MaterialId,
    gun_metal: MaterialId,
    broom_handle: MaterialId,
    wall: MaterialId,
    plinth: MaterialId,
    roof_deck: MaterialId,
    roof_top: MaterialId,
    steel: MaterialId,
    galv: MaterialId,
    rack_blue: MaterialId,
    beam_orange: MaterialId,
    wire: MaterialId,
    guard: MaterialId,
    hazard: MaterialId,
    woods: Vec<MaterialId>,
    cartons: [MaterialId; 6],
    wrap: MaterialId,
    drums: [MaterialId; 4],
    crates: [MaterialId; 3],
    product: MaterialId,
    strap: MaterialId,
    strap_white: MaterialId,
    sprinkler: MaterialId,
    brass: MaterialId,
    cable: MaterialId,
    housing: MaterialId,
    lens: Vec<MaterialId>,
    door: MaterialId,
    rubber_seal: MaterialId,
    label: MaterialId,
    sheet: MaterialId,
    aisle_signs: Vec<MaterialId>,
    row_signs: Vec<MaterialId>,
    exit: MaterialId,
    load_plate: MaterialId,
    tire: MaterialId,
    stain: MaterialId,
    line: MaterialId,
    fork_yellow: MaterialId,
    fork_black: MaterialId,
    fork_dark: MaterialId,
    counterweight: MaterialId,
    tire_rubber: MaterialId,
    seat: MaterialId,
    beacon: MaterialId,
    jack_red: MaterialId,
    grip: MaterialId,
    cart_blue: MaterialId,
    broom_head: MaterialId,
    bristle: MaterialId,
    extinguisher: MaterialId,
    upright_uv: (f32, f32),
}

fn chips(amount: f32) -> FinishLayer {
    FinishLayer {
        threshold: 0.8,
        softness: 0.03,
        strength: amount,
        color: Some(Vec3::splat(0.25)),
        roughness: Some(0.5),
        metallic: Some(1.0),
        ..FinishLayer::new(Mask::Noise, 0.012)
    }
}

fn grime_noise(amount: f32, scale: f32) -> FinishLayer {
    FinishLayer {
        threshold: 0.55,
        softness: 0.3,
        strength: amount,
        color: Some(Vec3::new(0.06, 0.055, 0.05)),
        roughness: Some(0.7),
        ..FinishLayer::new(Mask::Noise, scale)
    }
}

fn textured(scene: &mut Scene, t: Texture) -> rrender::Result<TextureId> {
    scene.add_texture(t)
}

fn make_materials(scene: &mut Scene, assets: &Path) -> rrender::Result<Mats> {
    let concrete = load_set(assets, "brushed_concrete");
    let imperfections = ambientcg_mask(assets, "SurfaceImperfections003");
    let smear = ambientcg_mask(assets, "Smear002");

    let (fc, fr, fnm) = floor_textures(concrete.as_ref());
    let (fc, fr, fnm) = (textured(scene, fc)?, textured(scene, fr)?, textured(scene, fnm)?);
    let imperfections = imperfections.map(|m| textured(scene, m)).transpose()?;
    let smear = smear.map(|m| textured(scene, m)).transpose()?;
    let floor_mat = |rough: f32, dust: f32| {
        let mut floor = Material {
            base_color_texture: Some(fc),
            metallic_roughness_texture: Some(fr),
            normal_texture: Some(fnm),
            roughness: rough,
            uv_scale: Vec2::splat(1.0 / 5.0),
            ..Material::plastic(Vec3::ONE, 1.0)
        }
        .clearcoat(0.7, 0.03 + 0.04 * rough);
        if let Some(m) = imperfections {
            floor = floor.with_finish(FinishLayer::grime(m, 0.5).scale(3.5));
        }
        if let Some(m) = smear {
            floor = floor.with_finish(FinishLayer { roughness: Some(0.5), ..FinishLayer::prints(m, 0.7).scale(2.0) });
        }
        floor = floor.with_finish(FinishLayer {
            threshold: 0.66,
            softness: 0.12,
            strength: 0.4,
            color: Some(Vec3::new(0.05, 0.045, 0.04)),
            roughness: Some(0.35),
            ..FinishLayer::new(Mask::Noise, 0.6)
        });
        if dust > 0.0 {
            floor = floor.with_finish(FinishLayer {
                color: Some(Vec3::new(0.3, 0.29, 0.27)),
                clearcoat: Some(0.1),
                ..FinishLayer::dust(dust).scale(0.3)
            });
        }
        floor
    };
    let floor =
        [scene.add_material(floor_mat(0.55, 0.0)), scene.add_material(floor_mat(0.8, 0.25)), scene.add_material(floor_mat(1.0, 0.6))];

    let wall_nm = textured(scene, wall_normal())?;
    let streaks = textured(scene, streak_mask())?;
    let wall_mat = |albedo: f32, streak: f32, grime: f32| Material {
        normal_texture: Some(wall_nm),
        uv_scale: Vec2::new(1.0, 1.0),
        ..Material::plastic(Vec3::new(albedo, albedo * 1.02, albedo * 1.02), 0.55).with_finish(grime_noise(grime, 1.5)).with_finish(
            FinishLayer {
                threshold: 0.35,
                softness: 0.4,
                strength: streak,
                color: Some(Vec3::new(0.12, 0.11, 0.1)),
                roughness: Some(0.7),
                ..FinishLayer::new(Mask::Texture(streaks), 4.0)
            },
        )
    };
    let wall = scene.add_material(wall_mat(0.45, 0.55, 0.3));
    let wall_end = scene.add_material(wall_mat(0.27, 0.95, 0.6).with_finish(FinishLayer {
        threshold: 0.6,
        softness: 0.2,
        strength: 0.6,
        color: Some(Vec3::new(0.08, 0.07, 0.06)),
        roughness: Some(0.8),
        upward: 0.0,
        ..FinishLayer::new(Mask::Noise, 0.25)
    }));
    let peel = textured(scene, peel_normal())?;
    let stipple = textured(scene, stipple_normal())?;
    let (wc, wn_) = weave_textures();
    let (weave_c, weave_n) = (textured(scene, wc)?, textured(scene, wn_)?);
    let (gc, gmr, gn) = galv_textures();
    let (galv_c, galv_mr, galv_n) = (textured(scene, gc)?, textured(scene, gmr)?, textured(scene, gn)?);
    let painted = |m: Material| Material { normal_texture: Some(peel), uv_scale: Vec2::splat(1.0 / PEEL_TILE), ..m };
    let molded = |m: Material| Material { normal_texture: Some(stipple), uv_scale: Vec2::splat(1.0 / STIPPLE_TILE), ..m };
    let woven = |m: Material| Material {
        base_color_texture: Some(weave_c),
        normal_texture: Some(weave_n),
        uv_scale: Vec2::splat(1.0 / WEAVE_TILE),
        ..m
    };
    let galvanized = |m: Material| Material {
        base_color_texture: Some(galv_c),
        metallic_roughness_texture: Some(galv_mr),
        normal_texture: Some(galv_n),
        roughness: 1.0,
        uv_scale: Vec2::splat(1.0 / GALV_TILE),
        ..m
    };

    let concrete_mat = |scene: &mut Scene, tint: Vec3| -> rrender::Result<Material> {
        Ok(match load_set(assets, "concrete") {
            Some(s) => Material {
                base_color_texture: Some(textured(scene, s.diff)?),
                metallic_roughness_texture: Some(textured(scene, s.arm)?),
                normal_texture: Some(textured(scene, s.nor)?),
                roughness: 1.0,
                uv_scale: Vec2::splat(1.0 / 4.0),
                ..Material::plastic(tint, 1.0)
            },
            None => molded(Material::plastic(tint * 0.4, 0.85)),
        })
    };
    let plinth = concrete_mat(scene, Vec3::new(0.85, 0.85, 0.83))?.with_finish(grime_noise(0.5, 0.4));
    let plinth = scene.add_material(plinth);
    let roof_deck = scene.add_material(galvanized(Material::metal(Vec3::new(0.82, 0.83, 0.84), 0.45)).with_finish(grime_noise(0.2, 2.0)));
    let roof_top = scene.add_material(Material::diffuse(Vec3::splat(0.2)));
    let steel = scene.add_material(painted(Material::plastic(Vec3::new(0.36, 0.37, 0.39), 0.45)).with_finish(FinishLayer::dust(0.6)));
    let galv = scene.add_material(galvanized(Material::metal(Vec3::new(0.88, 0.89, 0.9), 1.0)).worn(0.2, 0.3, 0.4));

    let (ua, perimeter, solid_u) = upright_alpha();
    let ua = textured(scene, ua)?;
    let cells_u = (perimeter / 0.004) as i32;
    let up_peel = textured(
        scene,
        normal_tile(512, 64, Vec2::new(perimeter, SLOT_PERIOD), move |u, v| 0.00006 * pfbm(Vec2::new(u, v), [cells_u, 12], 3, 214)),
    )?;
    let rack_blue = scene.add_material(Material {
        alpha_mode: AlphaMode::Mask(0.5),
        base_color_texture: Some(ua),
        normal_texture: Some(up_peel),
        uv_scale: Vec2::new(1.0 / perimeter, 1.0 / SLOT_PERIOD),
        ..Material::plastic(linear([0.07, 0.3, 0.55]), 0.38).worn(0.5, 0.0, 0.3).with_finish(chips(0.7)).with_finish(grime_noise(0.35, 0.3))
    });
    let (bc, bmr, beam_perimeter, beam_paint_u) = beam_textures();
    let (bc, bmr) = (textured(scene, bc)?, textured(scene, bmr)?);
    let beam_orange = scene.add_material(
        Material {
            base_color_texture: Some(bc),
            metallic_roughness_texture: Some(bmr),
            uv_scale: Vec2::new(1.0 / beam_perimeter, 1.0 / (BAY * BEAM_VARIANTS as f32)),
            ..Material::plastic(Vec3::ONE, 1.0)
        }
        .worn(0.5, 0.0, 0.95)
        .with_finish(chips(0.6))
        .with_finish(grime_noise(0.3, 0.4)),
    );
    let wa = textured(scene, wire_alpha())?;
    let wire = scene.add_material(Material {
        alpha_mode: AlphaMode::Mask(0.5),
        base_color_texture: Some(wa),
        uv_scale: Vec2::new(10.0, 20.0),
        ..Material::metal(Vec3::new(0.7, 0.71, 0.72), 0.35).worn(0.0, 0.0, 0.5)
    });
    let guard = scene.add_material(
        painted(Material::plastic(linear([0.95, 0.75, 0.05]), 0.4)).worn(0.8, 0.0, 0.3).with_finish(chips(1.0)).with_finish(FinishLayer {
            threshold: 0.6,
            softness: 0.25,
            strength: 0.6,
            color: Some(Vec3::splat(0.03)),
            roughness: Some(0.5),
            ..FinishLayer::new(Mask::Noise, 0.03)
        }),
    );
    let hz = textured(scene, hazard_texture())?;
    let hazard = scene.add_material(
        Material { base_color_texture: Some(hz), uv_scale: Vec2::new(1.0, 4.0), ..Material::plastic(Vec3::ONE, 0.45) }.worn(0.6, 0.0, 0.2),
    );

    let wood_set = |scene: &mut Scene, weathered: bool| -> rrender::Result<(TextureId, TextureId)> {
        let t = wood_texture(weathered);
        let depth = if weathered { 0.0008 } else { 0.0004 };
        let n = normal_tile(512, 512, Vec2::ONE, |u, v| depth * (1.0 - bilinear(&t, u, v).truncate().dot(Vec3::new(0.3, 0.59, 0.11))));
        Ok((textured(scene, t)?, textured(scene, n)?))
    };
    let (fresh, grey) = (wood_set(scene, false)?, wood_set(scene, true)?);
    let wood_mat = |tex: (TextureId, TextureId), tint: Vec3, dirt: f32, rough: f32| {
        Material { base_color_texture: Some(tex.0), normal_texture: Some(tex.1), ..Material::plastic(tint, rough) }
            .with_finish(grime_noise(dirt, 0.15))
            .with_finish(FinishLayer::dust(0.5))
    };
    let woods = vec![
        scene.add_material(wood_mat(fresh, Vec3::new(1.0, 0.98, 0.94), 0.15, 0.85)),
        scene.add_material(wood_mat(fresh, Vec3::new(0.78, 0.74, 0.68), 0.35, 0.85)),
        scene.add_material(wood_mat(fresh, Vec3::new(0.58, 0.54, 0.5), 0.55, 0.85)),
        scene.add_material(wood_mat(grey, Vec3::ONE, 0.4, 0.9)),
        scene.add_material(wood_mat(grey, Vec3::new(0.8, 0.79, 0.77), 0.6, 0.9)),
        scene.add_material(wood_mat(grey, linear([0.1, 0.3, 0.6]) * 1.7, 0.35, 0.6).worn(0.6, 0.0, 0.3).with_finish(chips(0.9))),
        scene.add_material(wood_mat(grey, linear([0.62, 0.12, 0.08]) * 1.6, 0.35, 0.6).worn(0.6, 0.0, 0.3).with_finish(chips(0.9))),
    ];

    let carton_normal = textured(scene, normal_tile(2048, 2048, Vec2::splat(3.2), carton_height))?;
    let carton_set = |scene: &mut Scene, white: bool| -> rrender::Result<(TextureId, TextureId, TextureId)> {
        let (cc, cr) = carton_textures(white);
        Ok((textured(scene, cc)?, textured(scene, cr)?, carton_normal))
    };
    let kraft = carton_set(scene, false)?;
    let white_board = carton_set(scene, true)?;
    let carton = |set: (TextureId, TextureId, TextureId), tint: Vec3, dust: f32| {
        let m = Material {
            base_color_texture: Some(set.0),
            metallic_roughness_texture: Some(set.1),
            normal_texture: Some(set.2),
            roughness: 1.0,
            ..Material::plastic(tint, 1.0)
        }
        .with_finish(FinishLayer {
            threshold: 0.6,
            softness: 0.3,
            strength: 0.35,
            color: Some(Vec3::new(0.2, 0.17, 0.14)),
            roughness: Some(0.9),
            ..FinishLayer::new(Mask::Noise, 0.06)
        });
        if dust > 0.0 { m.with_finish(FinishLayer::dust(dust)) } else { m }
    };
    let cartons = [
        scene.add_material(carton(kraft, Vec3::ONE, 0.0)),
        scene.add_material(carton(kraft, Vec3::new(0.93, 0.9, 0.85), 0.0)),
        scene.add_material(carton(kraft, Vec3::new(1.0, 0.96, 0.88), 0.3)),
        scene.add_material(carton(kraft, Vec3::new(0.84, 0.79, 0.72), 0.0)),
        scene.add_material(carton(kraft, Vec3::new(0.97, 0.95, 0.96), 0.5)),
        scene.add_material(carton(kraft, Vec3::new(0.9, 0.84, 0.76), 0.6)),
    ];
    let cartons_dusty = [
        scene.add_material(carton(kraft, Vec3::new(0.95, 0.92, 0.88), 0.95)),
        scene.add_material(carton(kraft, Vec3::new(0.86, 0.82, 0.76), 1.0)),
    ];
    let cartons_white = [
        scene.add_material(carton(white_board, Vec3::ONE, 0.0)),
        scene.add_material(carton(white_board, Vec3::new(0.95, 0.94, 0.92), 0.4)),
        scene.add_material(carton(white_board, Vec3::new(0.96, 0.95, 0.93), 0.95)),
    ];
    let wn = textured(scene, wrap_normal())?;
    let wr = textured(scene, wrap_roughness())?;
    let film = |color: Vec3, alpha: f32| Material {
        alpha,
        alpha_mode: AlphaMode::Blend,
        normal_texture: Some(wn),
        metallic_roughness_texture: Some(wr),
        ..Material::plastic(color, 1.0)
    };
    let wrap = scene.add_material(film(Vec3::new(0.8, 0.84, 0.86), 0.2));
    let wrap_black = scene.add_material(film(Vec3::splat(0.04), 0.65));
    let wrap_blue = scene.add_material(film(Vec3::new(0.12, 0.28, 0.6), 0.5));
    let wrap_bunched = scene.add_material(film(Vec3::new(0.85, 0.87, 0.88), 0.45));
    let bag = scene.add_material(
        woven(Material::plastic(Vec3::new(0.8, 0.79, 0.74), 0.8)).with_finish(FinishLayer::dust(0.7)).with_finish(grime_noise(0.3, 0.2)),
    );
    let sack = scene.add_material(
        Material { normal_texture: Some(stipple), uv_scale: Vec2::splat(1.0 / 0.25), ..Material::plastic(linear([0.78, 0.68, 0.5]), 0.85) }
            .with_finish(FinishLayer::dust(0.6))
            .with_finish(grime_noise(0.2, 0.1)),
    );
    let sack_white = scene.add_material(woven(Material::plastic(Vec3::splat(0.78), 0.6)).with_finish(FinishLayer::dust(0.6)));
    let around = |m: Material, tile: f32| Material { uv_scale: Vec2::new(1.84 / tile, 1.0 / tile), ..m };
    let drums = [
        scene.add_material(
            around(molded(Material::plastic(linear([0.08, 0.25, 0.6]), 0.62)), STIPPLE_TILE)
                .worn(0.3, 0.4, 0.95)
                .with_finish(grime_noise(0.35, 0.1)),
        ),
        scene.add_material(
            around(painted(Material::plastic(linear([0.12, 0.25, 0.55]), 0.45)), PEEL_TILE).worn(0.5, 0.3, 0.95).with_finish(chips(0.6)),
        ),
        scene.add_material(
            around(painted(Material::plastic(linear([0.6, 0.1, 0.07]), 0.45)), PEEL_TILE).worn(0.5, 0.3, 0.95).with_finish(chips(0.7)),
        ),
        scene.add_material(
            around(painted(Material::plastic(Vec3::splat(0.03), 0.45)), PEEL_TILE).worn(0.5, 0.3, 0.95).with_finish(chips(0.6)),
        ),
    ];
    let crates = [
        scene.add_material(molded(Material::plastic(linear([0.45, 0.47, 0.5]), 0.5)).worn(0.4, 0.3, 0.4)),
        scene.add_material(molded(Material::plastic(linear([0.1, 0.3, 0.6]), 0.45)).worn(0.4, 0.3, 0.4)),
        scene.add_material(molded(Material::plastic(linear([0.25, 0.45, 0.2]), 0.45)).worn(0.4, 0.3, 0.4)),
    ];
    let product = scene.add_material(molded(Material::plastic(Vec3::new(0.75, 0.74, 0.72), 0.4)));
    let strap = scene.add_material(molded(Material::plastic(linear([0.15, 0.35, 0.75]), 0.35)));
    let strap_white = scene.add_material(molded(Material::plastic(Vec3::splat(0.7), 0.35)));
    let sprinkler = scene.add_material(painted(Material::plastic(linear([0.7, 0.08, 0.06]), 0.4)).with_finish(FinishLayer::dust(0.8)));
    let brass = scene.add_material(Material::metal(Vec3::new(0.9, 0.7, 0.4), 0.3));
    let cable = scene.add_material(molded(Material::plastic(Vec3::splat(0.03), 0.5)).with_finish(FinishLayer::dust(0.6)));
    let housing = scene.add_material(painted(Material::metal(Vec3::new(0.25, 0.26, 0.27), 0.4)).with_finish(FinishLayer::dust(0.7)));
    let mut lens: Vec<MaterialId> = [0.92, 1.0, 1.06, 0.97, 1.1, 0.22]
        .iter()
        .map(|s| scene.add_material(Material::emissive(Vec3::new(1.0, 0.93, 0.84), 450.0 * s)))
        .collect();
    lens.push(scene.add_material(Material::emissive(Vec3::new(1.0, 0.8, 0.6), 380.0)));
    let scr = textured(scene, scrape_alpha())?;
    let scrape = scene.add_material(Material {
        alpha_mode: AlphaMode::Mask(0.5),
        base_color_texture: Some(scr),
        ..Material::metal(Vec3::splat(0.6), 0.4)
    });
    let rs = textured(scene, residue_alpha())?;
    let residue = scene.add_material(
        Material { alpha_mode: AlphaMode::Blend, base_color_texture: Some(rs), ..Material::plastic(linear([0.62, 0.52, 0.34]), 0.5) }
            .with_finish(FinishLayer::dust(0.8)),
    );
    let dl = textured(scene, drum_label())?;
    let drum_label =
        scene.add_material(Material { base_color_texture: Some(dl), ..Material::plastic(Vec3::ONE, 0.55) }.worn(0.3, 0.4, 0.6));
    let door = scene.add_material(painted(Material::plastic(Vec3::new(0.55, 0.57, 0.58), 0.45)).with_finish(grime_noise(0.3, 0.5)));
    let rubber_seal = scene.add_material(molded(Material::plastic(Vec3::splat(0.025), 0.7)).with_finish(FinishLayer::dust(0.5)));
    let lt = textured(scene, beam_label())?;
    let label = scene.add_material(Material { base_color_texture: Some(lt), ..Material::plastic(Vec3::ONE, 0.4) });
    let st = textured(scene, pallet_sheet())?;
    let sheet = scene.add_material(Material { base_color_texture: Some(st), ..Material::plastic(Vec3::ONE, 0.5) });
    let mut aisle_signs = Vec::new();
    for n in 1..=AISLES.len() as u32 {
        let t = textured(scene, aisle_sign(n))?;
        aisle_signs.push(scene.add_material(Material { base_color_texture: Some(t), ..Material::plastic(Vec3::ONE, 0.4) }));
    }
    let mut row_signs = Vec::new();
    for c in "ABCDEFGH".chars() {
        let t = textured(scene, row_sign(c))?;
        row_signs
            .push(scene.add_material(Material { base_color_texture: Some(t), ..Material::plastic(Vec3::ONE, 0.4) }.worn(0.3, 0.0, 0.3)));
    }
    let et = textured(scene, exit_sign())?;
    let exit = scene.add_material(Material { emission_texture: Some(et), ..Material::emissive(Vec3::ONE, 6.0) });
    let lt = textured(scene, load_sign())?;
    let load_plate = scene.add_material(Material { base_color_texture: Some(lt), ..Material::plastic(Vec3::ONE, 0.4) }.worn(0.3, 0.3, 0.3));
    let tt = textured(scene, tire_alpha())?;
    let tire = scene.add_material(Material {
        alpha_mode: AlphaMode::Blend,
        base_color_texture: Some(tt),
        uv_scale: Vec2::new(0.25, 1.0),
        ..Material::plastic(Vec3::splat(0.025), 0.6)
    });
    let sa = textured(scene, stain_alpha())?;
    let stain = scene.add_material(Material {
        alpha_mode: AlphaMode::Blend,
        base_color_texture: Some(sa),
        ..Material::plastic(Vec3::splat(0.03), 0.15)
    });
    let lp = textured(scene, line_paint())?;
    let line = scene.add_material(Material {
        alpha_mode: AlphaMode::Mask(0.5),
        base_color_texture: Some(lp),
        uv_scale: Vec2::new(0.25, 4.0),
        ..Material::plastic(Vec3::ONE, 0.45)
    });
    let fork_yellow = scene.add_material(
        painted(Material::plastic(linear([0.95, 0.68, 0.05]), 0.3))
            .clearcoat(0.5, 0.1)
            .worn(0.6, 0.4, 0.5)
            .with_finish(chips(0.7))
            .with_finish(grime_noise(0.3, 0.2)),
    );
    let fork_black = scene.add_material(painted(Material::plastic(Vec3::splat(0.03), 0.45)).worn(0.5, 0.2, 0.6).with_finish(chips(0.5)));
    let fork_dark = scene.add_material(
        painted(Material::plastic(Vec3::splat(0.035), 0.4)).worn(0.8, 0.3, 0.4).with_finish(chips(0.8)).with_finish(grime_noise(0.5, 0.15)),
    );
    let counterweight = scene.add_material(
        painted(Material::plastic(Vec3::splat(0.05), 0.4))
            .worn(1.0, 0.4, 0.6)
            .with_finish(FinishLayer {
                threshold: 0.7,
                softness: 0.05,
                color: Some(Vec3::splat(0.3)),
                metallic: Some(1.0),
                roughness: Some(0.4),
                ..FinishLayer::new(Mask::Noise, 0.04)
            })
            .with_finish(grime_noise(0.5, 0.1)),
    );
    let tire_rubber = scene.add_material(
        Material { uv_scale: Vec2::new(2.0 / STIPPLE_TILE, 1.0 / STIPPLE_TILE), ..molded(Material::plastic(Vec3::splat(0.035), 0.75)) }
            .with_finish(FinishLayer::dust(0.6))
            .with_finish(grime_noise(0.4, 0.05)),
    );
    let seat = scene.add_material(molded(Material::plastic(Vec3::splat(0.02), 0.55)).worn(0.0, 0.5, 0.3));
    let beacon = scene.add_material(Material { transmission: 0.0, ..Material::plastic(Vec3::new(0.9, 0.35, 0.02), 0.2) });
    let jack_red = scene.add_material(
        painted(Material::plastic(linear([0.75, 0.1, 0.06]), 0.35))
            .worn(0.7, 0.2, 0.4)
            .with_finish(chips(0.9))
            .with_finish(grime_noise(0.4, 0.2)),
    );
    let grip = scene.add_material(molded(Material::plastic(Vec3::splat(0.03), 0.7)).worn(0.0, 0.6, 0.0));
    let cart_blue = scene.add_material(molded(Material::plastic(linear([0.1, 0.3, 0.6]), 0.5)).worn(0.6, 0.3, 0.4));
    let broom_head = scene.add_material(molded(Material::plastic(linear([0.15, 0.45, 0.2]), 0.5)).worn(0.4, 0.2, 0.5));
    let bristle = scene.add_material(molded(Material::plastic(Vec3::splat(0.06), 0.9)).with_finish(FinishLayer::dust(1.0)));
    let extinguisher =
        scene.add_material(painted(Material::plastic(linear([0.75, 0.05, 0.04]), 0.25)).clearcoat(0.6, 0.05).worn(0.3, 0.3, 0.3));

    let decal = |scene: &mut Scene, tex: Texture, color: Vec3, rough: f32| -> rrender::Result<MaterialId> {
        let t = textured(scene, tex)?;
        Ok(scene.add_material(Material { alpha_mode: AlphaMode::Blend, base_color_texture: Some(t), ..Material::plastic(color, rough) }))
    };
    let scuff = decal(scene, scuff_alpha(), Vec3::splat(0.02), 0.5)?;
    let dust_drift = decal(scene, drift_alpha(), Vec3::new(0.3, 0.29, 0.27), 0.95)?;
    let nt = textured(scene, note_texture())?;
    let note = scene.add_material(Material { base_color_texture: Some(nt), ..Material::plastic(Vec3::ONE, 0.6) });
    let tg = textured(scene, damage_tag())?;
    let tag = scene.add_material(Material { base_color_texture: Some(tg), ..Material::plastic(Vec3::ONE, 0.4) });
    let backing = scene.add_material(Material::plastic(linear([0.93, 0.9, 0.75]), 0.3));
    let zip = scene.add_material(Material::plastic(Vec3::splat(0.03), 0.4));
    let clip = scene.add_material(Material::metal(Vec3::splat(0.6), 0.4));
    let net_alpha = textured(scene, net_alpha())?;
    let net = scene.add_material(Material {
        alpha_mode: AlphaMode::Mask(0.5),
        base_color_texture: Some(net_alpha),
        uv_scale: Vec2::splat(1.0 / 0.05),
        ..Material::plastic(linear([0.1, 0.25, 0.12]), 0.6)
    });
    let mut dock_signs = Vec::new();
    for n in 1..=AISLES.len() as u32 {
        let t = textured(scene, dock_sign(n))?;
        dock_signs.push(scene.add_material(
            Material { base_color_texture: Some(t), ..Material::plastic(Vec3::ONE, 0.5) }.with_finish(grime_noise(0.3, 0.3)),
        ));
    }
    let lamp_red = scene.add_material(Material::emissive(Vec3::new(1.0, 0.08, 0.03), 40.0));
    let lamp_off = scene.add_material(Material::plastic(Vec3::new(0.02, 0.12, 0.04), 0.1));
    let nb = textured(scene, notice_board())?;
    let notice = scene.add_material(Material { base_color_texture: Some(nb), ..Material::plastic(Vec3::ONE, 0.5) });
    let glazing =
        scene.add_material(Material { alpha: 0.3, alpha_mode: AlphaMode::Blend, ..Material::plastic(Vec3::new(0.85, 0.87, 0.85), 0.3) });
    let clipboard = scene.add_material(molded(Material::plastic(linear([0.45, 0.3, 0.16]), 0.5)).worn(0.5, 0.4, 0.0));
    let gun_metal = scene.add_material(Material::metal(Vec3::splat(0.55), 0.3));
    let broom_handle = scene.add_material(painted(Material::plastic(linear([0.7, 0.1, 0.06]), 0.35)).worn(0.6, 0.5, 0.3));

    Ok(Mats {
        cartons_dusty,
        cartons_white,
        wrap_black,
        wrap_blue,
        wrap_bunched,
        bag,
        sack,
        sack_white,
        beam_uv: (beam_perimeter, beam_paint_u),
        scuff,
        note,
        tag,
        backing,
        zip,
        clip,
        dust_drift,
        net,
        dock_signs,
        lamp_red,
        lamp_off,
        notice,
        glazing,
        scrape,
        residue,
        drum_label,
        wall_end,
        clipboard,
        gun_metal,
        broom_handle,
        floor,
        wall,
        plinth,
        roof_deck,
        roof_top,
        steel,
        galv,
        rack_blue,
        beam_orange,
        wire,
        guard,
        hazard,
        woods,
        cartons,
        wrap,
        drums,
        crates,
        product,
        strap,
        strap_white,
        sprinkler,
        brass,
        cable,
        housing,
        lens,
        door,
        rubber_seal,
        label,
        sheet,
        aisle_signs,
        row_signs,
        exit,
        load_plate,
        tire,
        stain,
        line,
        fork_yellow,
        fork_black,
        fork_dark,
        counterweight,
        tire_rubber,
        seat,
        beacon,
        jack_red,
        grip,
        cart_blue,
        broom_head,
        bristle,
        extinguisher,
        upright_uv: (perimeter, solid_u),
    })
}

fn box_m(min: Vec3, max: Vec3) -> Mesh {
    let mut m = Mesh::cuboid(max - min);
    let c = (min + max) * 0.5;
    for i in 0..m.positions.len() {
        let p = m.positions[i] + c;
        let n = m.normals[i];
        m.uvs[i] = if n.x.abs() > 0.5 {
            Vec2::new(p.z, -p.y)
        } else if n.y.abs() > 0.5 {
            Vec2::new(p.x, p.z)
        } else {
            Vec2::new(p.x, -p.y)
        };
        m.positions[i] = p;
    }
    m
}

fn strut(b: &mut MeshBuilder, a: Vec3, c: Vec3, size: Vec2, radius: f32) {
    let d = c - a;
    let len = d.length();
    let q = Quat::from_rotation_arc(Vec3::Y, d / len);
    b.rounded_box(Vec3::new(size.x, len, size.y), radius, 1, Affine3A::from_rotation_translation(q, (a + c) * 0.5));
}

fn ribbon(path: &[Vec3], width: f32, up: Vec3) -> Mesh {
    let n = path.len();
    let (mut pos, mut uvs, mut idx) = (Vec::new(), Vec::new(), Vec::new());
    let mut along = 0.0;
    for i in 0..n {
        let t = (path[(i + 1).min(n - 1)] - path[i.saturating_sub(1)]).normalize_or(Vec3::X);
        let side = t.cross(up).normalize_or(Vec3::Z) * (width * 0.5);
        if i > 0 {
            along += path[i].distance(path[i - 1]);
        }
        pos.extend([path[i] - side, path[i] + side]);
        uvs.extend([Vec2::new(along, 0.0), Vec2::new(along, 1.0)]);
        if i + 1 < n {
            let k = 2 * i as u32;
            idx.extend([k, k + 2, k + 3, k, k + 3, k + 1]);
        }
    }
    let mut m = Mesh::new(pos, idx).with_uvs(uvs);
    if m.normals.iter().map(|n| n.dot(up)).sum::<f32>() < 0.0 {
        for t in m.indices.as_chunks_mut::<3>().0 {
            t.swap(1, 2);
        }
        m.compute_normals();
    }
    m
}

fn quad_uv(o: Vec3, du: Vec3, dv: Vec3, uv0: Vec2, uv1: Vec2) -> Mesh {
    let n = du.cross(dv).normalize_or(Vec3::Y);
    Mesh {
        positions: vec![o, o + du, o + du + dv, o + dv],
        normals: vec![n; 4],
        uvs: vec![uv0, Vec2::new(uv1.x, uv0.y), uv1, Vec2::new(uv0.x, uv1.y)],
        indices: vec![0, 1, 2, 0, 2, 3],
        ..Default::default()
    }
}

fn scuff_mesh() -> Mesh {
    let mut b = MeshBuilder::new();
    let (top, h) = (0.41, 0.39);
    let parts = [
        quad_uv(Vec3::new(-0.0313, top, 0.07), Vec3::new(0.0, 0.0, -0.14), Vec3::new(0.0, -h, 0.0), Vec2::ZERO, Vec2::new(1.0, 1.0)),
        quad_uv(
            Vec3::new(0.06, top, 0.0713),
            Vec3::new(-0.09, 0.0, 0.0),
            Vec3::new(0.0, -h, 0.0),
            Vec2::new(0.3, 0.0),
            Vec2::new(0.9, 1.0),
        ),
        quad_uv(
            Vec3::new(-0.03, top, -0.0713),
            Vec3::new(0.09, 0.0, 0.0),
            Vec3::new(0.0, -h, 0.0),
            Vec2::new(0.1, 0.0),
            Vec2::new(0.7, 1.0),
        ),
        quad_uv(
            Vec3::new(-0.0009, 0.66, 0.045),
            Vec3::new(0.0, 0.0, -0.09),
            Vec3::new(0.0, -0.24, 0.0),
            Vec2::new(0.2, 0.0),
            Vec2::new(0.8, 0.6),
        ),
    ];
    for p in &parts {
        b.add(p, Affine3A::IDENTITY);
    }
    b.build()
}

fn scrape_mesh() -> Mesh {
    let mut b = MeshBuilder::new();
    b.add(
        &quad_uv(Vec3::new(-0.0316, 0.4, 0.068), Vec3::new(0.0, 0.0, -0.136), Vec3::new(0.0, -0.33, 0.0), Vec2::new(0.0, 0.3), Vec2::ONE),
        Affine3A::IDENTITY,
    );
    b.add(
        &quad_uv(
            Vec3::new(-0.0013, 0.68, 0.045),
            Vec3::new(0.0, 0.0, -0.09),
            Vec3::new(0.0, -0.26, 0.0),
            Vec2::new(0.3, 0.0),
            Vec2::new(0.9, 0.8),
        ),
        Affine3A::IDENTITY,
    );
    b.build()
}

fn residue_mesh() -> Mesh {
    quad_uv(Vec3::new(-0.0012, 1.42, 0.04), Vec3::new(0.0, 0.0, -0.08), Vec3::new(0.0, -0.12, 0.0), Vec2::ZERO, Vec2::ONE)
}

fn disc(radius: f32, segments: u32, down: bool) -> Mesh {
    let mut pos = vec![Vec3::ZERO];
    let mut uvs = vec![Vec2::splat(0.5)];
    for k in 0..segments {
        let a = TAU * k as f32 / segments as f32;
        pos.push(Vec3::new(a.cos(), 0.0, a.sin()) * radius);
        uvs.push(Vec2::new(0.5 + 0.5 * a.cos(), 0.5 + 0.5 * a.sin()));
    }
    let mut idx = Vec::new();
    for k in 0..segments {
        let (a, b) = (1 + k, 1 + (k + 1) % segments);
        idx.extend(if down { [0, a, b] } else { [0, b, a] });
    }
    let n = if down { Vec3::NEG_Y } else { Vec3::Y };
    Mesh { normals: vec![n; pos.len()], positions: pos, uvs, indices: idx, ..Default::default() }
}

fn subtract_rects(x0: f32, x1: f32, z0: f32, z1: f32, holes: &[(Vec2, Vec2)]) -> Vec<(Vec2, Vec2)> {
    let mut zs = vec![z0, z1];
    for (a, b) in holes {
        zs.extend([a.y, b.y]);
    }
    zs.retain(|z| (z0..=z1).contains(z));
    zs.sort_by(f32::total_cmp);
    zs.dedup();
    let mut out = Vec::new();
    for w in zs.windows(2) {
        let (za, zb) = (w[0], w[1]);
        if zb - za < 1e-5 {
            continue;
        }
        let mid = (za + zb) * 0.5;
        let mut cuts: Vec<(f32, f32)> = holes.iter().filter(|(a, b)| a.y < mid && b.y > mid).map(|(a, b)| (a.x, b.x)).collect();
        cuts.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut x = x0;
        for (ca, cb) in cuts {
            if ca > x {
                out.push((Vec2::new(x, za), Vec2::new(ca, zb)));
            }
            x = x.max(cb);
        }
        if x < x1 {
            out.push((Vec2::new(x, za), Vec2::new(x1, zb)));
        }
    }
    out
}

struct Builder {
    scene: Scene,
    m: Mats,
    rng: Rng,
    cartons: HashMap<(usize, usize, u8), MeshId>,
    wraps: HashMap<(usize, usize, usize, bool), MeshId>,
    pallets: Vec<MeshId>,
    cache: HashMap<&'static str, MeshId>,
    level: usize,
    force_torn: bool,
    family: Option<usize>,
    messy: bool,
    old_pallets: bool,
}

const WOOD_GREY: usize = 3;
const WOOD_BLUE: usize = 5;
const WOOD_RED: usize = 6;

const CARTONS: [Vec3; 9] = [
    Vec3::new(0.6, 0.40, 0.4),
    Vec3::new(0.4, 0.30, 0.4),
    Vec3::new(0.6, 0.26, 0.4),
    Vec3::new(0.3, 0.22, 0.2667),
    Vec3::new(0.4, 0.36, 0.2667),
    Vec3::new(0.6, 0.48, 0.8),
    Vec3::new(0.4, 0.25, 0.2),
    Vec3::new(0.3, 0.30, 0.4),
    Vec3::new(0.6, 0.14, 0.8),
];
const CARTON_GAP: f32 = 0.012;

type Cell = (u32, u32);

const OPEN_CELL: Cell = (2, 0);

#[derive(Clone, Copy)]
struct Print {
    top: Cell,
    x: Cell,
    z: Cell,
    z_back: Cell,
    shift: (f32, f32),
}

const fn pr(top: Cell, x: Cell, z: Cell, z_back: Cell, shift: (f32, f32)) -> Print {
    Print { top, x, z, z_back, shift }
}

const PRINTS: [Print; 22] = [
    pr((0, 0), (0, 1), (1, 2), (0, 3), (0.0, 0.0)),
    pr((1, 0), (1, 1), (2, 2), (1, 2), (0.0, 0.0)),
    pr((3, 0), (3, 1), (3, 2), (0, 3), (0.0, 0.0)),
    pr((0, 0), (2, 1), (0, 3), (1, 2), (0.0, 0.0)),
    pr((0, 0), (2, 3), (0, 2), (0, 3), (0.0, 0.0)),
    pr((1, 0), (2, 1), (1, 3), (2, 2), (0.0, 0.0)),
    pr((1, 0), (3, 3), (0, 3), (3, 2), (0.0, 0.0)),
    pr((0, 0), (1, 1), (0, 3), (1, 2), (0.0, 0.0)),
    pr((0, 0), (0, 1), (0, 3), (0, 3), (0.0, 0.0)),
    pr((3, 0), (0, 1), (2, 2), (0, 3), (0.09, 0.03)),
    pr((0, 0), (1, 1), (1, 2), (2, 2), (-0.08, 0.05)),
    pr((1, 0), (3, 1), (3, 2), (1, 2), (0.07, -0.02)),
    pr((0, 0), (2, 1), (2, 2), (0, 3), (-0.06, 0.08)),
    pr((1, 0), (1, 1), (3, 2), (3, 2), (0.0, 0.0)),
    pr((0, 0), (0, 1), (3, 2), (3, 2), (0.06, 0.03)),
    pr((0, 0), (3, 1), (3, 2), (3, 2), (-0.05, 0.05)),
    pr((0, 0), (0, 3), (0, 2), (0, 2), (0.0, 0.0)),
    pr((0, 0), (1, 3), (1, 2), (1, 2), (0.0, 0.0)),
    pr((0, 0), (2, 3), (2, 2), (2, 2), (0.0, 0.0)),
    pr((1, 0), (0, 3), (0, 2), (3, 2), (0.0, 0.06)),
    pr((1, 0), (1, 3), (1, 2), (3, 2), (0.0, 0.06)),
    pr((1, 0), (2, 3), (2, 2), (3, 2), (0.0, 0.06)),
];
const KRAFT_PRINTS: std::ops::Range<usize> = 0..13;
const WHITE_PRINTS: std::ops::Range<usize> = 13..16;
const BRAND_PRINTS: usize = 16;

fn subdivide(m: &Mesh) -> Mesh {
    let mut out = m.clone();
    let mut mid: HashMap<(u32, u32), u32> = HashMap::new();
    let mut idx = Vec::with_capacity(m.indices.len() * 4);
    for t in m.indices.as_chunks::<3>().0 {
        let mut e = [0u32; 3];
        for k in 0..3 {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            let key = (a.min(b), a.max(b));
            e[k] = *mid.entry(key).or_insert_with(|| {
                let (a, b) = (a as usize, b as usize);
                out.positions.push((m.positions[a] + m.positions[b]) * 0.5);
                out.normals.push((m.normals[a] + m.normals[b]).normalize_or(m.normals[a]));
                out.uvs.push((m.uvs[a] + m.uvs[b]) * 0.5);
                out.positions.len() as u32 - 1
            });
        }
        idx.extend([t[0], e[0], e[2], e[0], t[1], e[1], e[2], e[1], t[2], e[0], e[1], e[2]]);
    }
    out.indices = idx;
    out
}

fn carton_mesh(size: Vec3, print: usize, crush: f32, seed: u32) -> Mesh {
    let Print { top, x: side_x, z: side_z, z_back, shift } = PRINTS[print % PRINTS.len()];
    let mut m = rounded_box(size, 0.007, 2);
    let per = m.positions.len() / 6;
    let h = size * 0.5;
    let faces = [Vec3::X, Vec3::NEG_X, Vec3::Y, Vec3::NEG_Y, Vec3::Z, Vec3::NEG_Z];
    let block_face: Vec<usize> = (0..6)
        .map(|k| {
            let n: Vec3 = m.normals[k * per..(k + 1) * per].iter().sum();
            (0..6).max_by(|&a, &b| faces[a].dot(n).total_cmp(&faces[b].dot(n))).unwrap_or(0)
        })
        .collect();
    for i in 0..m.positions.len() {
        let f = block_face[(i / per).min(5)];
        let p = m.positions[i];
        let n = faces[f];
        let (region, lu, lv) = match f {
            2 => (top, p.x + 0.4, p.z + 0.4),
            3 => ((2, 0), p.x + 0.4, p.z + 0.4),
            0 | 1 => (side_x, p.dot(Vec3::Y.cross(n)) + 0.4, h.y - p.y),
            _ => (if f == 4 { side_z } else { z_back }, p.dot(Vec3::Y.cross(n)) + 0.4 - shift.0, h.y - p.y - shift.1),
        };
        let (lu, lv) = (lu.clamp(0.004, 0.796), lv.clamp(0.004, 0.796));
        m.uvs[i] = Vec2::new((region.0 as f32 + lu / 0.8) / 4.0, (region.1 as f32 + lv / 0.8) / 4.0);
    }
    if crush > 0.0 {
        m = if crush > 0.01 { subdivide(&subdivide(&m)) } else { subdivide(&m) };
        for p in &mut m.positions {
            let (fx, fz) = (1.0 - (p.x / h.x).powi(2), 1.0 - (p.z / h.z).powi(2));
            let fy = (p.y / h.y + 1.0) * 0.5;
            let dent = noise::noise2(Vec2::new(p.x, p.z) * 9.0 + Vec2::splat(seed as f32), seed);
            p.y -= crush * fx * fz * fy * fy * (0.6 + 0.8 * dent);
            let (gx, gz) = (1.0 - (p.z / h.z).powi(2), 1.0 - (p.x / h.x).powi(2));
            let belly = (1.0 - (p.y / h.y).powi(2)).max(0.0);
            let amount = (crush * 0.25).clamp(0.0045, CARTON_GAP * 0.4);
            p.x *= 1.0 + amount / h.x * belly * gx.max(0.0);
            p.z *= 1.0 + amount / h.z * belly * gz.max(0.0);
            if p.x > h.x * 0.6 && p.z > h.z * 0.4 && fy > 0.85 {
                p.y -= crush * 0.8 * (p.x / h.x - 0.6) * 2.5;
            }
        }
        m.compute_normals();
    }
    m
}

fn open_carton_mesh(size: Vec3, rng: &mut Rng) -> Mesh {
    let mut b = MeshBuilder::new();
    let h = size * 0.5;
    let t = 0.004;
    b.cuboid(Vec3::new(-h.x, -h.y, -h.z), Vec3::new(h.x, -h.y + t, h.z));
    b.cuboid(Vec3::new(-h.x, -h.y, -h.z), Vec3::new(-h.x + t, h.y, h.z));
    b.cuboid(Vec3::new(h.x - t, -h.y, -h.z), Vec3::new(h.x, h.y, h.z));
    b.cuboid(Vec3::new(-h.x + t, -h.y, -h.z), Vec3::new(h.x - t, h.y, -h.z + t));
    b.cuboid(Vec3::new(-h.x + t, -h.y, h.z - t), Vec3::new(h.x - t, h.y, h.z));
    for (axis, sign) in [(0usize, 1.0f32), (0, -1.0), (2, 1.0), (2, -1.0)] {
        let open = rng.range(&(1.6..2.6));
        let (len, flap) = if axis == 0 { (size.z, h.z) } else { (size.x, h.x.min(h.z)) };
        let flap = flap.min(0.25) * 0.95;
        let part = if axis == 0 { Mesh::cuboid(Vec3::new(t, flap, len)) } else { Mesh::cuboid(Vec3::new(len, flap, t)) };
        let hinge = if axis == 0 { Vec3::new(sign * h.x, h.y, 0.0) } else { Vec3::new(0.0, h.y, sign * h.z) };
        let rot = if axis == 0 { Quat::from_rotation_z(-sign * open) } else { Quat::from_rotation_x(sign * open) };
        let tr = Affine3A::from_translation(hinge) * Affine3A::from_quat(rot) * Affine3A::from_translation(Vec3::new(0.0, flap * 0.5, 0.0));
        b.add(&part, tr);
    }
    let mut m = b.build();
    for i in 0..m.positions.len() {
        let p = m.positions[i];
        let (lu, lv) = (((p.x + p.z) * 0.5 + 0.4).clamp(0.01, 0.79), (h.y - p.y).clamp(0.01, 0.79));
        m.uvs[i] = Vec2::new((OPEN_CELL.0 as f32 + lu / 0.8) / 4.0, (OPEN_CELL.1 as f32 + lv / 0.8) / 4.0);
    }
    m
}

fn pallet_mesh(rng: &mut Rng, broken: bool) -> Mesh {
    let mut b = MeshBuilder::new();
    let board = |b: &mut MeshBuilder, rng: &mut Rng, center: Vec3, size: Vec3, along: usize| {
        let size = size + Vec3::new(rng.range(&(-0.004..0.0)), rng.range(&(-0.0015..0.0)), rng.range(&(-0.003..0.0)));
        let mut m = rounded_box(size, 0.004, 1);
        let dirty = if center.y < 0.1 { 0.5 } else { 0.0 };
        let off = Vec2::new(rng.f32(), 0.15 + dirty + rng.f32() * 0.2);
        let (o1, o2) = ((along + 1) % 3, (along + 2) % 3);
        for i in 0..m.positions.len() {
            let p = m.positions[i];
            m.uvs[i] = Vec2::new(p[along], p[o1] + p[o2]) + off;
        }
        let yaw = rng.range(&(-0.005..0.005));
        let shift = Vec3::new(rng.range(&(-0.003..0.003)), -size.y * 0.0, rng.range(&(-0.002..0.002)));
        b.add(&m, Affine3A::from_rotation_translation(Quat::from_rotation_y(yaw), center + shift));
    };
    for z in [-0.35, 0.0, 0.35] {
        board(&mut b, rng, Vec3::new(0.0, 0.011, z), Vec3::new(1.2, 0.022, if z == 0.0 { 0.145 } else { 0.1 }), 0);
    }
    for x in [-0.5275, 0.0, 0.5275] {
        for z in [-0.35, 0.0, 0.35] {
            board(&mut b, rng, Vec3::new(x, 0.061, z), Vec3::new(0.145, 0.078, if z == 0.0 { 0.145 } else { 0.1 }), 1);
        }
        board(&mut b, rng, Vec3::new(x, 0.111, 0.0), Vec3::new(0.145, 0.022, 0.8), 2);
    }
    let tops = [(-0.3275, 0.145), (-0.16375, 0.1), (0.0, 0.145), (0.16375, 0.1), (0.3275, 0.145)];
    let broken_board = if broken { rng.below(5) } else { 9 };
    for (k, (z, w)) in tops.into_iter().enumerate() {
        if k == broken_board {
            let cut = rng.range(&(0.25..0.5));
            board(&mut b, rng, Vec3::new(-cut * 0.5, 0.133, z), Vec3::new(1.2 - cut, 0.022, w), 0);
        } else {
            board(&mut b, rng, Vec3::new(0.0, 0.133, z), Vec3::new(1.2, 0.022, w), 0);
        }
    }
    b.build()
}

fn drum_mesh(plastic: bool) -> Mesh {
    let r = 0.2925;
    let profile: Vec<Vec2> = if plastic {
        [
            (0.0, 0.0),
            (0.25, 0.0),
            (0.28, 0.012),
            (0.29, 0.05),
            (0.29, 0.27),
            (0.283, 0.29),
            (0.29, 0.31),
            (0.29, 0.57),
            (0.283, 0.59),
            (0.29, 0.61),
            (0.29, 0.82),
            (0.28, 0.865),
            (0.25, 0.88),
            (0.0, 0.88),
        ]
        .map(|(a, b)| Vec2::new(a, b))
        .to_vec()
    } else {
        [
            (0.0, 0.004),
            (0.27, 0.004),
            (0.275, 0.0),
            (r, 0.004),
            (r, 0.02),
            (0.286, 0.03),
            (0.286, 0.285),
            (0.294, 0.293),
            (0.294, 0.307),
            (0.286, 0.315),
            (0.286, 0.565),
            (0.294, 0.573),
            (0.294, 0.587),
            (0.286, 0.595),
            (0.286, 0.85),
            (r, 0.862),
            (r, 0.88),
            (0.28, 0.88),
            (0.278, 0.868),
            (0.0, 0.868),
        ]
        .map(|(a, b)| Vec2::new(a, b))
        .to_vec()
    };
    let mut b = MeshBuilder::new();
    b.lathe(&profile, 48, Affine3A::IDENTITY);
    let top = if plastic { 0.88 } else { 0.868 };
    for (x, rad) in [(0.19, 0.03), (-0.19, 0.022)] {
        b.add(&Mesh::cylinder(rad, 0.014, 16), at(Vec3::new(x, top + 0.007, 0.03)));
    }
    b.build()
}

fn crate_mesh() -> Mesh {
    let mut b = MeshBuilder::new();
    let (hx, hz, h, t) = (0.29, 0.19, 0.28, 0.008);
    b.rounded_box(Vec3::new(2.0 * hx - 0.02, 0.012, 2.0 * hz - 0.02), 0.004, 1, at(Vec3::new(0.0, 0.012, 0.0)));
    for s in [-1.0f32, 1.0] {
        b.rounded_box(
            Vec3::new(t, h - 0.03, 2.0 * hz - 0.01),
            0.003,
            1,
            at(Vec3::new(s * (hx - 0.005 - t * 0.5), 0.015 + (h - 0.03) * 0.5, 0.0)),
        );
        b.rounded_box(
            Vec3::new(2.0 * hx - 0.01, h - 0.03, t),
            0.003,
            1,
            at(Vec3::new(0.0, 0.015 + (h - 0.03) * 0.5, s * (hz - 0.005 - t * 0.5))),
        );
        for part in [-1.0f32, 1.0] {
            b.rounded_box(Vec3::new(0.02, 0.03, hz * 0.62), 0.006, 1, at(Vec3::new(s * (hx - 0.01), h - 0.015, part * hz * 0.66)));
        }
        b.rounded_box(Vec3::new(0.012, 0.012, 0.15), 0.004, 1, at(Vec3::new(s * (hx - 0.012), h - 0.06, 0.0)));
        b.rounded_box(Vec3::new(2.0 * hx, 0.03, 0.02), 0.006, 1, at(Vec3::new(0.0, h - 0.015, s * (hz - 0.01))));
        b.rounded_box(Vec3::new(2.0 * hx - 0.012, 0.02, 0.014), 0.005, 1, at(Vec3::new(0.0, 0.02, s * (hz - 0.012))));
        b.rounded_box(Vec3::new(0.014, 0.02, 2.0 * hz - 0.012), 0.005, 1, at(Vec3::new(s * (hx - 0.012), 0.02, 0.0)));
        for k in -2..=2 {
            b.rounded_box(
                Vec3::new(0.012, h - 0.06, 0.008),
                0.003,
                1,
                at(Vec3::new(k as f32 * 0.11, 0.03 + (h - 0.06) * 0.5, s * (hz - 0.003))),
            );
        }
        for k in [-1.0f32, 1.0] {
            b.rounded_box(Vec3::new(0.008, h - 0.1, 0.012), 0.003, 1, at(Vec3::new(s * (hx - 0.003), 0.03 + (h - 0.1) * 0.5, k * 0.1)));
        }
    }
    b.build()
}

fn wrap_mesh(size: Vec3, seed: u32, torn: bool) -> Mesh {
    let outline = mesh::rounded_rect(Vec2::new(size.x + 0.024, size.z + 0.024), 0.03, 3);
    let mut pts = Vec::new();
    for (a, b) in outline.iter().zip(outline.iter().cycle().skip(1)) {
        let n = (a.distance(*b) / 0.06).ceil().max(1.0) as usize;
        for k in 0..n {
            pts.push(a.lerp(*b, k as f32 / n as f32));
        }
    }
    let m = pts.len();
    let mut arc = vec![0.0];
    for i in 1..=m {
        arc.push(arc[i - 1] + pts[i - 1].distance(pts[i % m]));
    }
    let (y0, y1) = (-0.03, size.y + 0.008);
    let rows = ((y1 - y0) / 0.05).ceil() as usize;
    let lip = [0.0, 0.05, 0.1];
    let (mut pos, mut uvs) = (Vec::new(), Vec::new());
    let normal_of = |i: usize| {
        let d = pts[(i + 1) % m] - pts[(i + m - 1) % m];
        Vec2::new(d.y, -d.x).normalize_or(Vec2::X)
    };
    let outward = |i: usize| {
        let n = normal_of(i);
        if n.dot(pts[i]) < 0.0 { -n } else { n }
    };
    for j in 0..=rows + lip.len() - 1 {
        for (i, &s) in arc.iter().enumerate() {
            let k = i % m;
            let n = outward(k);
            let (p, y) = if j <= rows {
                let y = y0 + (y1 - y0) * j as f32 / rows as f32;
                let squeeze = if j == 0 { -0.012 } else { 0.0 };
                let bump = 0.006 * noise::noise2(Vec2::new(s * 6.0, y * 9.0), seed) + squeeze;
                (pts[k] + n * bump, y)
            } else {
                let l = lip[j - rows];
                (pts[k] - n * l, y1 + 0.002 * l)
            };
            pos.push(Vec3::new(p.x, y, p.y));
            uvs.push(Vec2::new(s, y + if j > rows { lip[j - rows] } else { 0.0 }));
        }
    }
    let w = (m + 1) as u32;
    let mut idx = Vec::new();
    let (tear_z, tear_y) = tear_spot(size, seed);
    let tear_i = (0..m).min_by(|&a, &b| {
        let target = Vec2::new(-size.x * 0.5 - 0.012, tear_z);
        pts[a].distance(target).total_cmp(&pts[b].distance(target))
    });
    let tear_center = Vec2::new(arc[tear_i.unwrap_or(0)], tear_y);
    for j in 0..(rows + lip.len() - 1) as u32 {
        for i in 0..m as u32 {
            if torn && j < rows as u32 {
                let c = Vec2::new(arc[i as usize], y0 + (y1 - y0) * (j as f32 + 0.5) / rows as f32);
                let d = (c - tear_center) * Vec2::new(1.0, 1.6);
                if d.length() < 0.22 + 0.1 * noise::noise2(c * 12.0, seed + 5) {
                    continue;
                }
            }
            let (a, b, c, d) = (j * w + i, j * w + i + 1, (j + 1) * w + i, (j + 1) * w + i + 1);
            idx.extend([a, c, d, a, d, b]);
        }
    }
    let mut mesh = Mesh::new(pos, idx).with_uvs(uvs);
    let mut score = 0.0;
    for t in mesh.indices.as_chunks::<3>().0.iter().take(50) {
        let [a, b, c] = t.map(|i| mesh.positions[i as usize]);
        let center = (a + b + c) / 3.0;
        score += (b - a).cross(c - a).dot(Vec3::new(center.x, 0.0, center.z));
    }
    if score < 0.0 {
        for t in mesh.indices.as_chunks_mut::<3>().0 {
            t.swap(1, 2);
        }
        mesh.compute_normals();
    }
    mesh
}

fn tear_spot(size: Vec3, seed: u32) -> (f32, f32) {
    ((hash(seed as i32, 7, 61) - 0.5) * 0.3, size.y * (0.3 + 0.35 * hash(seed as i32, 8, 61)))
}

fn tear_mesh(size: Vec3, seed: u32) -> Mesh {
    let (tz, ty) = tear_spot(size, seed);
    let x0 = -size.x * 0.5 - 0.016;
    let rope: Vec<Vec3> = (0..40)
        .map(|k| {
            let a = TAU * k as f32 / 40.0;
            let r = 1.0 + 0.25 * (noise::noise2(Vec2::new(a * 2.0, 0.5), seed + 5) - 0.5);
            Vec3::new(x0 - 0.004 * (a * 3.0).sin(), ty + 0.16 * r * a.sin(), tz + 0.25 * r * a.cos())
        })
        .collect();
    let path: Vec<Vec3> = (0..=14)
        .map(|k| {
            let t = k as f32 / 14.0;
            Vec3::new(x0 - 0.07 * (t * PI * 0.85).sin(), ty + 0.16 - 0.42 * t, tz + 0.05 * (t * 4.0).sin())
        })
        .collect();
    let mut b = MeshBuilder::new();
    b.add(&mesh::tube(&rope, 0.007, 6, true), Affine3A::IDENTITY);
    b.add(&ribbon(&path, 0.22, Vec3::NEG_X), Affine3A::IDENTITY);
    b.build()
}

fn wrap_tail(rng: &mut Rng) -> Mesh {
    let (len, width, sway, ph) = (rng.range(&(0.2..0.6)), rng.range(&(0.05..0.14)), rng.range(&(0.03..0.1)), rng.f32() * TAU);
    let path: Vec<Vec3> = (0..=16)
        .map(|k| {
            let t = k as f32 / 16.0;
            Vec3::new(-0.012 * (t * PI).sin() - 0.03 * t * t, -len * t, sway * (t * 5.0 + ph).sin() * t)
        })
        .collect();
    let mut m = ribbon(&path, width, Vec3::new(-1.0, 0.0, 0.3).normalize());
    for (i, p) in m.positions.iter_mut().enumerate() {
        p.x -= 0.004 * (i as f32 * 0.7).sin();
    }
    m.compute_normals();
    m
}

fn tire_mesh(r: f32, w: f32, rim: f32) -> Mesh {
    let h = w * 0.5;
    let p: Vec<Vec2> = [
        (rim, -h * 0.85),
        (r * 0.9, -h),
        (r - 0.02, -h * 0.92),
        (r, -h * 0.6),
        (r, h * 0.6),
        (r - 0.02, h * 0.92),
        (r * 0.9, h),
        (rim, h * 0.85),
        (rim, -h * 0.85),
    ]
    .map(|(a, b)| Vec2::new(a, b))
    .to_vec();
    let mut b = MeshBuilder::new();
    b.lathe(&p, 40, Affine3A::from_rotation_z(FRAC_PI_2));
    b.build()
}

fn rim_mesh(rim: f32, w: f32) -> Mesh {
    let h = w * 0.42;
    let p: Vec<Vec2> =
        [(0.0, h * 0.4), (rim * 0.35, h * 0.4), (rim * 0.45, h * 0.8), (rim, h), (rim, -h), (rim * 0.45, -h * 0.6), (0.0, -h * 0.6)]
            .map(|(a, b)| Vec2::new(a, b))
            .to_vec();
    let mut b = MeshBuilder::new();
    b.lathe(&p, 32, Affine3A::from_rotation_z(FRAC_PI_2));
    b.build()
}

fn bin_mesh() -> Mesh {
    let mut b = MeshBuilder::new();
    b.rounded_box(Vec3::new(0.58, 1.0, 0.7), 0.03, 2, at(Vec3::new(0.0, 0.54, 0.0)));
    b.rounded_box(Vec3::new(0.62, 0.05, 0.76), 0.02, 2, at(Vec3::new(0.0, 1.06, 0.01)));
    b.rounded_box(Vec3::new(0.5, 0.04, 0.05), 0.015, 2, at(Vec3::new(0.0, 1.0, -0.38)));
    for s in [-1.0f32, 1.0] {
        b.add(&tire_mesh(0.1, 0.05, 0.04), at(Vec3::new(s * 0.25, 0.1, -0.3)));
    }
    b.build()
}

impl Builder {
    fn put(&mut self, mesh: MeshId, mat: MaterialId, t: Affine3A, name: impl Into<String>, semantic: u32) {
        put(&mut self.scene, mesh, mat, t, name, semantic);
    }

    fn mesh(&mut self, mesh: Mesh) -> rrender::Result<MeshId> {
        self.scene.add_mesh(mesh)
    }

    fn cached(&mut self, key: &'static str, f: impl FnOnce(&mut Rng) -> Mesh) -> rrender::Result<MeshId> {
        if let Some(&id) = self.cache.get(key) {
            return Ok(id);
        }
        let mesh = f(&mut self.rng);
        let id = self.scene.add_mesh(mesh)?;
        self.cache.insert(key, id);
        Ok(id)
    }

    fn single(&mut self, mesh: Mesh, mat: MaterialId, t: Affine3A, name: &str, semantic: u32) -> rrender::Result<()> {
        if mesh.indices.is_empty() {
            return Ok(());
        }
        let id = self.mesh(mesh)?;
        self.put(id, mat, t, name, semantic);
        Ok(())
    }

    fn skylights(&self) -> Vec<(Vec2, Vec2)> {
        let mut out = Vec::new();
        for &z in &TRUSS_Z[1..] {
            let zc = z + 3.0;
            for &x in &AISLES {
                out.push((Vec2::new(x - 0.75, zc - 1.4), Vec2::new(x + 0.75, zc + 1.4)));
            }
        }
        out
    }

    fn building(&mut self) -> rrender::Result<()> {
        let m = &self.m;
        let (floor, wall, plinth, roof_deck, roof_top, steel, galv, door) =
            (m.floor, m.wall, m.plinth, m.roof_deck, m.roof_top, m.steel, m.galv, m.door);
        let (x0, x1, z0, z1) = (-WALL_X - 0.3, WALL_X + 0.3, WALL_FAR - 0.3, WALL_NEAR + 0.3);
        let mut cuts = vec![(x0, 2usize)];
        for &c in &AISLES {
            cuts.extend([(c - 1.1, 1), (c - 0.6, 0), (c + 0.6, 1), (c + 1.1, 2)]);
        }
        cuts.push((x1, 2));
        for (k, w) in cuts.windows(2).enumerate() {
            let ((xa, mat), (xb, _)) = (w[0], w[1]);
            let f = Mesh::new(
                vec![Vec3::new(xa, 0.0, z0), Vec3::new(xa, 0.0, z1), Vec3::new(xb, 0.0, z1), Vec3::new(xb, 0.0, z0)],
                vec![0, 1, 2, 0, 2, 3],
            )
            .with_uvs(vec![Vec2::new(xa, z0), Vec2::new(xa, z1), Vec2::new(xb, z1), Vec2::new(xb, z0)]);
            self.single(f, floor[mat], Affine3A::IDENTITY, &format!("floor {k}"), SEM_BUILDING)?;
        }
        self.single(
            box_m(Vec3::new(x0, -0.05, WALL_FAR - 25.0), Vec3::new(x1, 0.0, z0)),
            plinth,
            Affine3A::IDENTITY,
            "yard",
            SEM_BUILDING,
        )?;

        let top = DECK_Y + 0.3;
        let mut walls = MeshBuilder::new();
        let mut plinths = MeshBuilder::new();
        for s in [-1.0f32, 1.0] {
            let (a, b) = (s * WALL_X, s * (WALL_X + 0.3));
            walls.add(&box_m(Vec3::new(a.min(b), 0.0, z0), Vec3::new(a.max(b), top, z1)), Affine3A::IDENTITY);
            let (a, b) = (s * (WALL_X - 0.06), s * WALL_X);
            plinths.add(&box_m(Vec3::new(a.min(b), 0.0, WALL_FAR), Vec3::new(a.max(b), 1.0, WALL_NEAR)), Affine3A::IDENTITY);
        }
        walls.add(&box_m(Vec3::new(x0, 0.0, WALL_NEAR), Vec3::new(x1, top, z1)), Affine3A::IDENTITY);
        plinths.add(&box_m(Vec3::new(-WALL_X, 0.0, WALL_NEAR - 0.06), Vec3::new(WALL_X, 1.0, WALL_NEAR)), Affine3A::IDENTITY);

        let docks: Vec<f32> = AISLES.iter().map(|x| x + 0.2).collect();
        let mut holes: Vec<(Vec2, Vec2)> = docks.iter().map(|&x| (Vec2::new(x - 1.5, 0.0), Vec2::new(x + 1.5, 3.6))).collect();
        let mut x = -WALL_X + 0.5;
        while x + 1.3 <= WALL_X - 0.4 {
            holes.push((Vec2::new(x, 7.6), Vec2::new(x + 1.3, 8.9)));
            x += 1.45;
        }
        let mut end_wall = MeshBuilder::new();
        for (a, b) in subtract_rects(x0, x1, 0.0, top, &holes) {
            end_wall.add(&box_m(Vec3::new(a.x, a.y, z0), Vec3::new(b.x, b.y, WALL_FAR)), Affine3A::IDENTITY);
        }
        let mut end_plinth = MeshBuilder::new();
        let plinth_holes: Vec<(Vec2, Vec2)> = holes.iter().filter(|h| h.0.y < 1.0).cloned().collect();
        for (a, b) in subtract_rects(-WALL_X, WALL_X, 0.0, 1.0, &plinth_holes) {
            end_plinth.add(&box_m(Vec3::new(a.x, a.y, WALL_FAR), Vec3::new(b.x, b.y, WALL_FAR + 0.06)), Affine3A::IDENTITY);
        }
        self.single(walls.build(), wall, Affine3A::IDENTITY, "walls", SEM_BUILDING)?;
        self.single(end_wall.build(), self.m.wall_end, Affine3A::IDENTITY, "end wall", SEM_BUILDING)?;
        self.single(plinths.build(), plinth, Affine3A::IDENTITY, "wall plinth", SEM_BUILDING)?;
        let dark_plinth = {
            let m = self.scene.material(plinth).clone();
            let m = Material { base_color: m.base_color * 0.6, ..m }.with_finish(grime_noise(0.6, 0.2));
            self.scene.add_material(m)
        };
        self.single(end_plinth.build(), dark_plinth, Affine3A::IDENTITY, "end wall plinth", SEM_BUILDING)?;
        let mut marks = MeshBuilder::new();
        let mut rng = Rng::new(SEED ^ 0x1A7);
        for _ in 0..26 {
            let x = rng.range(&(-WALL_X + 0.5..WALL_X - 0.5));
            if holes.iter().any(|h| h.0.y < 1.0 && x > h.0.x - 0.4 && x < h.1.x + 0.4) {
                continue;
            }
            let (w, h, y) = (rng.range(&(0.3..1.2)), rng.range(&(0.15..0.5)), rng.range(&(0.05..1.3)));
            let (z, h) = if y < 1.0 { (WALL_FAR + 0.062, h.min(1.0 - y)) } else { (WALL_FAR + 0.002, h) };
            marks.add(
                &quad_uv(Vec3::new(x + w * 0.5, y + h, z), Vec3::new(-w, 0.0, 0.0), Vec3::new(0.0, -h, 0.0), Vec2::ZERO, Vec2::ONE),
                Affine3A::IDENTITY,
            );
        }
        self.single(marks.build(), self.m.scuff, Affine3A::IDENTITY, "end wall scuffs", SEM_BUILDING)?;

        let mut frames = MeshBuilder::new();
        for h in holes.iter().filter(|h| h.0.y > 5.0) {
            let (a, b) = (h.0, h.1);
            let zf = WALL_FAR - 0.15;
            for (p, q) in [
                (Vec3::new(a.x, a.y, zf - 0.04), Vec3::new(b.x, a.y + 0.05, zf)),
                (Vec3::new(a.x, b.y - 0.05, zf - 0.04), Vec3::new(b.x, b.y, zf)),
                (Vec3::new(a.x, a.y, zf - 0.04), Vec3::new(a.x + 0.05, b.y, zf)),
                (Vec3::new(b.x - 0.05, a.y, zf - 0.04), Vec3::new(b.x, b.y, zf)),
                (Vec3::new((a.x + b.x) * 0.5 - 0.02, a.y, zf - 0.04), Vec3::new((a.x + b.x) * 0.5 + 0.02, b.y, zf)),
            ] {
                frames.add(&box_m(p, q), Affine3A::IDENTITY);
            }
        }
        self.single(frames.build(), galv, Affine3A::IDENTITY, "window frames", SEM_BUILDING)?;
        for (k, &x) in docks.iter().enumerate() {
            self.dock_door(x, k)?;
        }
        let pd = -2.6;
        self.single(
            box_m(Vec3::new(pd - 0.5, 0.0, WALL_FAR), Vec3::new(pd + 0.5, 2.1, WALL_FAR + 0.04)),
            door,
            Affine3A::IDENTITY,
            "door",
            SEM_BUILDING,
        )?;
        self.single(
            box_m(Vec3::new(pd + 0.3, 1.0, WALL_FAR + 0.04), Vec3::new(pd + 0.42, 1.04, WALL_FAR + 0.09)),
            galv,
            Affine3A::IDENTITY,
            "door handle",
            SEM_BUILDING,
        )?;
        let exit = self.mesh(Mesh::cuboid(Vec3::new(0.4, 0.2, 0.03)))?;
        self.put(exit, self.m.exit, at(Vec3::new(pd, 2.4, WALL_FAR + 0.02)), "exit sign", SEM_SIGN);

        let col = {
            let (w, d, tf, tw) = (0.3, 0.3, 0.02, 0.012);
            let outline: Vec<Vec2> = [
                (-w / 2.0, -d / 2.0),
                (w / 2.0, -d / 2.0),
                (w / 2.0, -d / 2.0 + tf),
                (tw / 2.0, -d / 2.0 + tf),
                (tw / 2.0, d / 2.0 - tf),
                (w / 2.0, d / 2.0 - tf),
                (w / 2.0, d / 2.0),
                (-w / 2.0, d / 2.0),
                (-w / 2.0, d / 2.0 - tf),
                (-tw / 2.0, d / 2.0 - tf),
                (-tw / 2.0, -d / 2.0 + tf),
                (-w / 2.0, -d / 2.0 + tf),
            ]
            .map(|(a, b)| Vec2::new(b, a))
            .to_vec();
            self.mesh(mesh::extrude(&outline, CHORD_Y + 1.2))?
        };
        for &z in &TRUSS_Z {
            for s in [-1.0, 1.0] {
                self.put(col, steel, at(Vec3::new(s * (WALL_X - 0.16), 0.0, z)), "column", SEM_BUILDING);
            }
        }

        let truss = self.mesh(truss_mesh())?;
        for (k, &z) in TRUSS_Z.iter().enumerate() {
            self.put(truss, steel, at(Vec3::new(0.0, 0.0, z)), format!("truss {k}"), SEM_BUILDING);
        }
        let holes = self.skylights();
        let mut purlins = MeshBuilder::new();
        let mut x = -WALL_X + 0.35;
        while x < WALL_X {
            let cut: Vec<(Vec2, Vec2)> = holes.iter().filter(|h| x > h.0.x - 0.05 && x < h.1.x + 0.05).cloned().collect();
            for (a, b) in subtract_rects(
                x - 0.03,
                x + 0.03,
                z0,
                z1,
                &cut.iter().map(|h| (Vec2::new(x - 1.0, h.0.y), Vec2::new(x + 1.0, h.1.y))).collect::<Vec<_>>(),
            ) {
                purlins.add(&box_m(Vec3::new(a.x, CHORD_Y + 1.16, a.y), Vec3::new(b.x, DECK_Y, b.y)), Affine3A::IDENTITY);
            }
            x += 1.5;
        }
        self.single(purlins.build(), galv, Affine3A::IDENTITY, "purlins", SEM_BUILDING)?;
        let rects = subtract_rects(x0, x1, z0, z1, &holes);
        self.single(corrugated_deck(&rects), roof_deck, Affine3A::IDENTITY, "roof deck", SEM_BUILDING)?;
        let mut cover = MeshBuilder::new();
        for (a, b) in &rects {
            cover.add(&box_m(Vec3::new(a.x, DECK_Y + 0.05, a.y), Vec3::new(b.x, DECK_Y + 0.25, b.y)), Affine3A::IDENTITY);
        }
        self.single(cover.build(), roof_top, Affine3A::IDENTITY, "roof", SEM_BUILDING)?;
        let mut curbs = MeshBuilder::new();
        for (a, b) in &holes {
            let (y0, y1) = (DECK_Y - 0.02, DECK_Y + 0.6);
            curbs.add(&box_m(Vec3::new(a.x - 0.04, y0, a.y - 0.04), Vec3::new(b.x + 0.04, y1, a.y)), Affine3A::IDENTITY);
            curbs.add(&box_m(Vec3::new(a.x - 0.04, y0, b.y), Vec3::new(b.x + 0.04, y1, b.y + 0.04)), Affine3A::IDENTITY);
            curbs.add(&box_m(Vec3::new(a.x - 0.04, y0, a.y), Vec3::new(a.x, y1, b.y)), Affine3A::IDENTITY);
            curbs.add(&box_m(Vec3::new(b.x, y0, a.y), Vec3::new(b.x + 0.04, y1, b.y)), Affine3A::IDENTITY);
            for t in [0.33, 0.66] {
                let z = a.y + (b.y - a.y) * t;
                curbs.add(&box_m(Vec3::new(a.x, y1 - 0.06, z - 0.02), Vec3::new(b.x, y1, z + 0.02)), Affine3A::IDENTITY);
            }
        }
        let curb_mat = self.scene.add_material(Material::plastic(Vec3::splat(0.75), 0.6).with_finish(grime_noise(0.3, 0.5)));
        self.single(curbs.build(), curb_mat, Affine3A::IDENTITY, "skylight curbs", SEM_BUILDING)?;
        let mut glazing = MeshBuilder::new();
        for (a, b) in &holes {
            let y = DECK_Y + 0.55;
            glazing.add(
                &quad_uv(Vec3::new(a.x, y, a.y), Vec3::new(0.0, 0.0, b.y - a.y), Vec3::new(b.x - a.x, 0.0, 0.0), Vec2::ZERO, Vec2::ONE),
                Affine3A::IDENTITY,
            );
        }
        self.single(glazing.build(), self.m.glazing, Affine3A::IDENTITY, "skylight glazing", SEM_BUILDING)?;
        Ok(())
    }

    fn dock_door(&mut self, x: f32, k: usize) -> rrender::Result<()> {
        let (door, seal, galv, hazard) = (self.m.door, self.m.rubber_seal, self.m.galv, self.m.hazard);
        let zf = WALL_FAR - 0.15;
        let open = k == 1;
        let mut panels = MeshBuilder::new();
        if open {
            for p in 0..2 {
                let z = WALL_FAR + 0.15 + p as f32 * 0.72;
                panels.add(&box_m(Vec3::new(x - 1.5, 3.78, z), Vec3::new(x + 1.5, 3.82, z + 0.71)), Affine3A::IDENTITY);
            }
        }
        for p in (if open { 2 } else { 0 })..5 {
            let (y0, y1) = (p as f32 * 0.72 + 0.005, (p + 1) as f32 * 0.72 - 0.005);
            if p == 3 {
                let wins: Vec<(Vec2, Vec2)> = (0..4)
                    .map(|i| (Vec2::new(x - 1.2 + i as f32 * 0.65, y0 + 0.2), Vec2::new(x - 0.75 + i as f32 * 0.65, y1 - 0.2)))
                    .collect();
                for (a, b) in subtract_rects(x - 1.5, x + 1.5, y0, y1, &wins) {
                    panels.add(&box_m(Vec3::new(a.x, a.y, zf - 0.04), Vec3::new(b.x, b.y, zf)), Affine3A::IDENTITY);
                }
            } else {
                panels.add(&box_m(Vec3::new(x - 1.5, y0, zf - 0.04), Vec3::new(x + 1.5, y1, zf)), Affine3A::IDENTITY);
            }
            panels.add(&box_m(Vec3::new(x - 1.5, y0 + 0.3, zf - 0.005), Vec3::new(x + 1.5, y0 + 0.32, zf + 0.008)), Affine3A::IDENTITY);
        }
        self.single(panels.build(), door, Affine3A::IDENTITY, &format!("dock door {k}"), SEM_BUILDING)?;
        let mut seals = MeshBuilder::new();
        seals.add(&box_m(Vec3::new(x - 1.6, 0.0, WALL_FAR), Vec3::new(x - 1.5, 3.7, WALL_FAR + 0.12)), Affine3A::IDENTITY);
        seals.add(&box_m(Vec3::new(x + 1.5, 0.0, WALL_FAR), Vec3::new(x + 1.6, 3.7, WALL_FAR + 0.12)), Affine3A::IDENTITY);
        seals.add(&box_m(Vec3::new(x - 1.6, 3.6, WALL_FAR), Vec3::new(x + 1.6, 3.75, WALL_FAR + 0.12)), Affine3A::IDENTITY);
        self.single(seals.build(), seal, Affine3A::IDENTITY, "door seals", SEM_BUILDING)?;
        let mut rails = MeshBuilder::new();
        for s in [-1.0, 1.0] {
            rails.add(
                &box_m(Vec3::new(x + s * 1.52 - 0.04, 0.0, zf - 0.12), Vec3::new(x + s * 1.52 + 0.04, 3.8, zf - 0.04)),
                Affine3A::IDENTITY,
            );
        }
        self.single(rails.build(), galv, Affine3A::IDENTITY, "door rails", SEM_BUILDING)?;
        let bollard = self.cached("bollard", |_| {
            let mut b = MeshBuilder::new();
            b.lathe(
                &[Vec2::new(0.0, 0.0), Vec2::new(0.085, 0.0), Vec2::new(0.085, 1.1), Vec2::new(0.07, 1.17), Vec2::new(0.0, 1.19)],
                24,
                Affine3A::IDENTITY,
            );
            let mut m = b.build();
            for (i, p) in m.positions.clone().iter().enumerate() {
                m.uvs[i] = Vec2::new(p.y * 0.8, p.x.atan2(p.z) / TAU);
            }
            m
        })?;
        for s in [-1.0, 1.0] {
            self.put(bollard, hazard, at(Vec3::new(x + s * 1.85, 0.0, WALL_FAR + 0.45)), "bollard", SEM_BUILDING);
        }
        if open {
            let mut track = MeshBuilder::new();
            for s in [-1.0, 1.0] {
                track.add(
                    &box_m(Vec3::new(x + s * 1.53 - 0.03, 3.74, WALL_FAR), Vec3::new(x + s * 1.53 + 0.03, 3.8, WALL_FAR + 1.7)),
                    Affine3A::IDENTITY,
                );
                track.add(&Mesh::cylinder(0.006, CHORD_Y - 3.8, 6), at(Vec3::new(x + s * 1.53, (CHORD_Y + 3.8) * 0.5, WALL_FAR + 1.6)));
            }
            self.single(track.build(), galv, Affine3A::IDENTITY, "door track", SEM_BUILDING)?;
        }
        let board = self.cached("dock board", |_| Mesh::cuboid(Vec3::new(2.0, 0.6, 0.02)))?;
        self.put(board, self.m.dock_signs[k], at(Vec3::new(x, 4.45, WALL_FAR + 0.011)), format!("dock {} sign", k + 1), SEM_SIGN);
        let lx = x - 1.85;
        let housing = self.cached("traffic light", |_| {
            let mut b = MeshBuilder::new();
            b.rounded_box(Vec3::new(0.2, 0.42, 0.1), 0.02, 2, at(Vec3::new(0.0, 0.0, 0.05)));
            for y in [0.095, -0.095] {
                b.rounded_box(Vec3::new(0.16, 0.012, 0.07), 0.004, 1, at(Vec3::new(0.0, y + 0.07, 0.135)));
            }
            b.build()
        })?;
        self.put(housing, self.m.fork_black, at(Vec3::new(lx, 2.3, WALL_FAR)), "dock traffic light", SEM_SIGN);
        let lamp = self.cached("lamp", |_| {
            let mut m = Mesh::uv_sphere(0.06, 16, 8);
            for p in &mut m.positions {
                p.z = p.z.max(0.0) * 0.4;
            }
            m.compute_normals();
            m
        })?;
        self.put(lamp, self.m.lamp_red, at(Vec3::new(lx, 2.395, WALL_FAR + 0.1)), "dock light red", SEM_SIGN);
        self.put(lamp, self.m.lamp_off, at(Vec3::new(lx, 2.205, WALL_FAR + 0.1)), "dock light green", SEM_SIGN);
        let jbox = self.cached("junction box", |_| rounded_box(Vec3::new(0.16, 0.16, 0.08), 0.008, 1))?;
        self.put(jbox, self.m.door, at(Vec3::new(lx, 3.3, WALL_FAR + 0.04)), "junction box", SEM_SERVICES);
        let mut conduit = MeshBuilder::new();
        conduit.tube(&[Vec3::new(lx, 3.38, WALL_FAR + 0.03), Vec3::new(lx, 3.95, WALL_FAR + 0.03)], 0.012, 8, false);
        conduit.tube(&[Vec3::new(lx, 3.22, WALL_FAR + 0.03), Vec3::new(lx, 2.52, WALL_FAR + 0.03)], 0.012, 8, false);
        self.single(conduit.build(), galv, Affine3A::IDENTITY, "conduit", SEM_SERVICES)?;
        Ok(())
    }

    fn far_wall(&mut self) -> rrender::Result<()> {
        let galv = self.m.galv;
        let mut conduit = MeshBuilder::new();
        conduit.tube(&[Vec3::new(-WALL_X + 0.2, 3.95, WALL_FAR + 0.03), Vec3::new(WALL_X - 0.2, 3.95, WALL_FAR + 0.03)], 0.014, 8, false);
        conduit.tube(&[Vec3::new(1.2, 3.95, WALL_FAR + 0.03), Vec3::new(1.2, 5.25, WALL_FAR + 0.03)], 0.012, 8, false);
        let mut x = -WALL_X + 1.0;
        while x < WALL_X {
            conduit.add(&box_m(Vec3::new(x - 0.015, 3.92, WALL_FAR), Vec3::new(x + 0.015, 3.98, WALL_FAR + 0.05)), Affine3A::IDENTITY);
            x += 1.5;
        }
        self.single(conduit.build(), galv, Affine3A::IDENTITY, "conduit run", SEM_SERVICES)?;
        let mut heater = MeshBuilder::new();
        heater.rounded_box(Vec3::new(0.9, 0.7, 0.45), 0.03, 2, at(Vec3::new(0.0, 0.0, 0.0)));
        let mut louvres = MeshBuilder::new();
        for k in 0..8 {
            let y = -0.28 + k as f32 * 0.08;
            louvres.rounded_box(
                Vec3::new(0.82, 0.006, 0.06),
                0.002,
                1,
                Affine3A::from_rotation_translation(Quat::from_rotation_x(0.5), Vec3::new(0.0, y, 0.24)),
            );
        }
        for s in [-0.35f32, 0.35] {
            heater.add(&box_m(Vec3::new(s - 0.02, 0.33, -0.25), Vec3::new(s + 0.02, 0.37, 0.0)), Affine3A::IDENTITY);
            heater.add(&box_m(Vec3::new(s - 0.02, -0.1, -0.3), Vec3::new(s + 0.02, 0.37, -0.25)), Affine3A::IDENTITY);
        }
        let ht = at(Vec3::new(1.2, 5.6, WALL_FAR + 0.55));
        let heater_mat = self.scene.add_material(
            Material::plastic(Vec3::new(0.55, 0.56, 0.55), 0.45).with_finish(FinishLayer::dust(0.9)).with_finish(grime_noise(0.3, 0.2)),
        );
        self.single(heater.build(), heater_mat, ht, "heater unit", SEM_SERVICES)?;
        self.single(louvres.build(), galv, ht, "heater louvres", SEM_SERVICES)?;
        let board = self.cached("notice board", |_| Mesh::cuboid(Vec3::new(1.2, 0.8, 0.02)))?;
        self.put(board, self.m.notice, at(Vec3::new(2.85, 1.65, WALL_FAR + 0.011)), "safety notice board", SEM_SIGN);
        Ok(())
    }

    fn racks(&mut self) -> rrender::Result<()> {
        let (perimeter, solid_u) = self.m.upright_uv;
        let frame = self.mesh(frame_mesh(solid_u * perimeter, 0.0, None))?;
        let dented = self.mesh(frame_mesh(solid_u * perimeter, 0.04, None))?;
        let repaired = self.mesh(frame_mesh(solid_u * perimeter, 0.0, Some(1)))?;
        let scrape = self.mesh(scrape_mesh())?;
        let residue = self.mesh(residue_mesh())?;
        let beam_uv = self.m.beam_uv;
        let mut beams = Vec::new();
        for k in 0..BEAM_VARIANTS {
            beams.push(self.mesh(beam_mesh(k, beam_uv))?);
        }
        let deck = self.mesh(deck_mesh())?;
        let guard = self.mesh(guard_mesh())?;
        let scuff = self.mesh(scuff_mesh())?;
        let label = self.mesh(Mesh::cuboid(Vec3::new(0.001, 0.05, 0.1)))?;
        let tag = self.mesh(Mesh::cuboid(Vec3::new(0.002, 0.1, 0.15)))?;
        let placard = self.mesh(Mesh::cuboid(Vec3::new(0.0015, 0.1, 0.085)))?;
        let notes = [
            self.mesh(quad_uv(
                Vec3::new(-0.0015, 0.0, 0.105),
                Vec3::new(0.0, 0.0, -0.21),
                Vec3::new(0.0, -0.297, 0.0),
                Vec2::ZERO,
                Vec2::new(0.5, 1.0),
            ))?,
            self.mesh(quad_uv(
                Vec3::new(-0.0015, 0.0, 0.105),
                Vec3::new(0.0, 0.0, -0.21),
                Vec3::new(0.0, -0.297, 0.0),
                Vec2::new(0.5, 0.0),
                Vec2::ONE,
            ))?,
        ];
        let end_sign = self.mesh(Mesh::cuboid(Vec3::new(1.08, 0.36, 0.004)))?;
        let barrier = self.mesh(end_barrier_mesh())?;
        for k in 0..4 {
            let mut rng = Rng::new(SEED ^ (k as u64 * 977));
            let broken = k >= 2;
            let p = pallet_mesh(&mut rng, broken);
            let id = self.mesh(p)?;
            self.pallets.push(id);
        }

        let mut rows = Vec::new();
        for side in [-1.0f32, 1.0] {
            rows.push((side * 1.5, side));
            rows.push((side * 3.9, -side));
            rows.push((side * 6.9, side));
            rows.push((side * 9.3, -side));
        }
        rows.sort_by(|a, b| a.0.total_cmp(&b.0));
        let (blue, wire, guard_mat, label_mat, hazard, scuff_mat) =
            (self.m.rack_blue, self.m.wire, self.m.guard, self.m.label, self.m.hazard, self.m.scuff);
        let orange = self.m.beam_orange;
        for (ri, &(front, dir)) in rows.iter().enumerate() {
            let row_name = (b'A' + ri as u8) as char;
            let r = if dir > 0.0 { Affine3A::IDENTITY } else { rot_y(PI) };
            let near = front.abs() < 2.0;
            for k in 0..=BAYS {
                let z = -(k as f32) * PITCH;
                let base = at(Vec3::new(front, 0.0, z)) * r;
                let hit = near && ((front > 0.0 && k == 1) || (front < 0.0 && k == 2));
                let fixed = near && ((front > 0.0 && k == 3) || (front < 0.0 && k == 4));
                if fixed {
                    self.put(repaired, blue, base, format!("rack {row_name} frame {k} (repaired)"), SEM_RACK);
                    let (p, q) = brace_ends(1);
                    let mut b = MeshBuilder::new();
                    strut(&mut b, p, q, Vec2::new(0.028, 0.034), 0.003);
                    self.single(b.build(), self.m.galv, base, &format!("rack {row_name} replaced brace {k}"), SEM_RACK)?;
                } else if hit {
                    self.put(dented, blue, base, format!("rack {row_name} frame {k} (damaged)"), SEM_RACK);
                    self.put(
                        tag,
                        self.m.tag,
                        base * at(Vec3::new(-0.002, 1.3, 0.0)) * Affine3A::from_rotation_x(0.05),
                        format!("rack {row_name} damage tag"),
                        SEM_SIGN,
                    );
                } else {
                    let lean = Affine3A::from_rotation_z(self.rng.range(&(-0.002..0.002)))
                        * Affine3A::from_rotation_x(self.rng.range(&(-0.0012..0.0012)));
                    self.put(frame, blue, base * lean, format!("rack {row_name} frame {k}"), SEM_RACK);
                }
                self.put(guard, guard_mat, base, format!("rack {row_name} column guard {k}"), SEM_RACK);
                if self.rng.chance(0.75) {
                    self.put(scuff, scuff_mat, base, format!("rack {row_name} scuffs {k}"), SEM_RACK);
                }
                if hit || self.rng.chance(if near { 0.6 } else { 0.25 }) {
                    self.put(scrape, self.m.scrape, base, format!("rack {row_name} scrapes {k}"), SEM_RACK);
                }
                if near && self.rng.chance(0.3) {
                    let dy = self.rng.range(&(-0.2..0.3));
                    self.put(
                        residue,
                        self.m.residue,
                        base * at(Vec3::new(0.0, dy, 0.0)),
                        format!("rack {row_name} tape residue {k}"),
                        SEM_RACK,
                    );
                }
                if near && self.rng.chance(0.15) {
                    self.put(
                        placard,
                        self.m.load_plate,
                        base * at(Vec3::new(-0.001, 1.55, 0.0)),
                        format!("rack {row_name} placard {k}"),
                        SEM_SIGN,
                    );
                }
            }
            let sign_mat = self.m.row_signs[ri];
            let xc = front + dir * DEPTH * 0.5;
            self.put(end_sign, sign_mat, at(Vec3::new(xc, 2.6, UPRIGHT_W * 0.5 + 0.004)), format!("row {row_name} sign"), SEM_SIGN);
            self.put(
                end_sign,
                sign_mat,
                at(Vec3::new(xc, 2.6, -(BAYS as f32) * PITCH - UPRIGHT_W * 0.5 - 0.004)) * rot_y(PI),
                format!("row {row_name} sign"),
                SEM_SIGN,
            );
            let plate = self.cached("load plate", |_| Mesh::cuboid(Vec3::new(0.3, 0.2, 0.003)))?;
            let tilt = Affine3A::from_rotation_z(self.rng.range(&(-0.04..0.04)));
            self.put(
                plate,
                self.m.load_plate,
                at(Vec3::new(xc + dir * 0.25, 2.42 - 0.1, UPRIGHT_W * 0.5 + 0.004)) * tilt,
                format!("row {row_name} load plate"),
                SEM_SIGN,
            );
            self.put(barrier, hazard, at(Vec3::new(xc, 0.0, 0.32)), format!("row {row_name} end barrier"), SEM_RACK);
            self.put(
                barrier,
                hazard,
                at(Vec3::new(xc, 0.0, -(BAYS as f32) * PITCH - 0.32)) * rot_y(PI),
                format!("row {row_name} end barrier"),
                SEM_RACK,
            );
            if near && front > 0.0 {
                let (len, h) = (BAYS as f32 * PITCH + UPRIGHT_W, RACK_H - LEVELS[3] + 0.1);
                let net = quad_uv(
                    Vec3::new(0.0, RACK_H, UPRIGHT_W * 0.5),
                    Vec3::new(0.0, 0.0, -len),
                    Vec3::new(0.0, -h, 0.0),
                    Vec2::ZERO,
                    Vec2::new(len, h),
                );
                self.single(net, self.m.net, at(Vec3::new(front + DEPTH + 0.1, 0.0, 0.0)), "anti-collapse mesh", SEM_RACK)?;
            }

            for b in 0..BAYS {
                let zc = -(b as f32 + 0.5) * PITCH;
                let decked = hash(ri as i32, b as i32, 3) < 0.3;
                for (l, &top) in LEVELS.iter().enumerate() {
                    let y = top - BEAM_H;
                    let (bf, bb) = (
                        beams[(hash(ri as i32, (b * 8 + l) as i32, 5) * 4.0) as usize % 4],
                        beams[(hash(ri as i32, (b * 8 + l) as i32, 6) * 4.0) as usize % 4],
                    );
                    self.put(bf, orange, at(Vec3::new(front, y, zc)) * r, format!("rack {row_name} bay {b} beam {l} front"), SEM_RACK);
                    self.put(
                        bb,
                        orange,
                        at(Vec3::new(front + dir * DEPTH, y, zc)) * r * rot_y(PI),
                        format!("rack {row_name} bay {b} beam {l} back"),
                        SEM_RACK,
                    );
                    if decked && l < 2 {
                        for s in [-0.5, 0.5] {
                            self.put(
                                deck,
                                wire,
                                at(Vec3::new(front, top, zc + s * (BAY * 0.5))) * r,
                                format!("rack {row_name} bay {b} deck {l}"),
                                SEM_RACK,
                            );
                        }
                    }
                    if near && l == 0 && self.rng.chance(0.3) {
                        let k = self.rng.below(2);
                        let dz = self.rng.range(&(-0.9..0.9));
                        let t = at(Vec3::new(front, top - 0.004, zc + dz)) * r * Affine3A::from_rotation_x(self.rng.range(&(-0.06..0.06)));
                        self.put(notes[k], self.m.note, t, format!("note {row_name}{:02}", b + 1), SEM_SIGN);
                    }
                }
                for level in 0..=LEVELS.len() {
                    let (y, max_h) = match level {
                        0 => (0.0, LEVELS[0] - BEAM_H - PALLET_H - 0.12),
                        l if l == LEVELS.len() => (LEVELS[l - 1], 1.15),
                        l => (LEVELS[l - 1], LEVELS[l] - BEAM_H - LEVELS[l - 1] - PALLET_H - 0.12),
                    };
                    let y = y + if decked && (1..=2).contains(&level) { 0.006 } else { 0.0 };
                    for s in 0..3 {
                        let zs = zc + (s as f32 - 1.0) * 0.875;
                        let name = format!("{row_name}{:02}-{level}-{s}", b + 1);
                        if level > 0 {
                            let lt = at(Vec3::new(front, LEVELS[level - 1] - 0.055, zs)) * r * at(Vec3::new(-0.0006, 0.0, 0.0));
                            self.put(label, label_mat, lt, format!("label {name}"), SEM_SIGN);
                        }
                        let jitter = Vec3::new(self.rng.range(&(-0.03..0.03)), 0.0, self.rng.range(&(-0.025..0.025)));
                        let yaw = self.rng.range(&(-0.025..0.025));
                        let base = at(Vec3::new(front + dir * 0.55 + jitter.x, y, zs + jitter.z)) * r * rot_y(yaw);
                        self.level = level;
                        self.force_torn = near && front > 0.0 && b == 0 && level == 1 && s == 0;
                        let nearby = near && b < 3 && level <= 1;
                        self.family = nearby.then_some((if front > 0.0 { 2 } else { 0 } + b + s + level) % 3);
                        self.messy = nearby;
                        self.old_pallets = near && b < 3 && level == 0;
                        self.slot(base, max_h, level == 0, near, &name)?;
                        self.force_torn = false;
                        (self.family, self.messy, self.old_pallets) = (None, false, false);
                    }
                }
            }
        }
        self.level = 0;
        Ok(())
    }

    fn slot(&mut self, base: Affine3A, max_h: f32, floor: bool, near: bool, name: &str) -> rrender::Result<()> {
        if self.force_torn {
            self.pallet(base, name)?;
            return self.cartons(base * at(Vec3::new(0.0, PALLET_H, 0.0)), max_h, false, true, name);
        }
        let roll = self.rng.f32();
        let (empty, bare) = if floor { (0.07, 0.11) } else { (0.08, 0.11) };
        if roll < empty {
            return Ok(());
        }
        self.pallet(base, name)?;
        if roll < bare {
            if floor && self.rng.chance(0.6) {
                let n = self.rng.count(&(2..7));
                for i in 1..n {
                    let t = base
                        * at(Vec3::new(self.rng.range(&(-0.02..0.02)), i as f32 * PALLET_H, self.rng.range(&(-0.015..0.015))))
                        * rot_y(self.rng.range(&(-0.03..0.03)));
                    self.pallet(t, &format!("{name} empty {i}"))?;
                }
            }
            return Ok(());
        }
        let top = base * at(Vec3::new(0.0, PALLET_H, 0.0));
        let kind = self.rng.f32();
        if kind < 0.48 {
            let pick = floor && self.rng.chance(0.6) || near && self.rng.chance(0.25);
            self.cartons(top, max_h, pick, false, name)?;
        } else if kind < 0.72 {
            self.cartons(top, max_h, false, true, name)?;
        } else if kind < 0.79 {
            self.drums(top, name)?;
        } else if kind < 0.86 {
            self.crates(top, max_h, name)?;
        } else if kind < 0.93 && max_h > 1.0 {
            self.big_bag(top, name)?;
        } else {
            self.sacks(top, max_h, name)?;
        }
        Ok(())
    }

    fn pallet(&mut self, t: Affine3A, name: &str) -> rrender::Result<()> {
        let broken = if self.old_pallets { 0.45 } else { 0.08 };
        let k = if self.rng.chance(broken) { 2 + self.rng.below(2) } else { self.rng.below(2) };
        let roll = self.rng.f32();
        let wood = if self.old_pallets {
            [WOOD_GREY, WOOD_GREY + 1, WOOD_GREY + 1, WOOD_BLUE, 2][self.rng.below(5)]
        } else if roll < 0.15 {
            WOOD_BLUE
        } else if roll < 0.18 {
            WOOD_RED
        } else if roll < 0.48 {
            WOOD_GREY + self.rng.below(2)
        } else {
            self.rng.below(3)
        };
        let mat = self.m.woods[wood];
        self.put(self.pallets[k], mat, t, format!("pallet {name}"), SEM_PALLET);
        Ok(())
    }

    fn carton_id(&mut self, variant: usize, print: usize, kind: u8) -> rrender::Result<MeshId> {
        if let Some(&id) = self.cartons.get(&(variant, print, kind)) {
            return Ok(id);
        }
        let mut size = CARTONS[variant] - Vec3::splat(CARTON_GAP) * Vec3::new(1.0, 0.0, 1.0);
        let seed = variant as u32 * 7 + print as u32;
        let mesh = match kind {
            0 => carton_mesh(size, print, 0.0, 0),
            1 => carton_mesh(size, print, 0.02 + 0.03 * self.rng.f32(), seed),
            2 => open_carton_mesh(size, &mut self.rng),
            3 => {
                size.y = size.y * 0.5 - 0.002;
                carton_mesh(size, print, 0.004, seed)
            }
            _ => carton_mesh(size, print, 0.006, seed),
        };
        let id = self.mesh(mesh)?;
        self.cartons.insert((variant, print, kind), id);
        Ok(id)
    }

    fn sibling_print(&mut self, print: usize) -> usize {
        if KRAFT_PRINTS.contains(&print) {
            if (4..=6).contains(&print) && self.rng.chance(0.6) { 8 } else { KRAFT_PRINTS.start + self.rng.below(KRAFT_PRINTS.len()) }
        } else if WHITE_PRINTS.contains(&print) {
            WHITE_PRINTS.start + self.rng.below(WHITE_PRINTS.len())
        } else {
            let brand = (print - BRAND_PRINTS) % 3;
            BRAND_PRINTS + brand + 3 * self.rng.below(2)
        }
    }

    fn cartons(&mut self, top: Affine3A, max_h: f32, pick: bool, wrap: bool, name: &str) -> rrender::Result<()> {
        let mut variant = self.rng.below(CARTONS.len());
        if CARTONS[variant].y > max_h {
            variant = 2;
        }
        let slot = CARTONS[variant];
        let (nx, nz) = ((1.2 / slot.x + 0.01) as usize, (0.8 / slot.z + 0.01) as usize);
        let max_layers = ((max_h / slot.y) as usize).max(1);
        let layers = if self.rng.chance(0.7) { max_layers } else { self.rng.below(max_layers) + 1 };
        let dusty = self.level >= 3;
        let family = match self.family {
            Some(2) => 0.0,
            Some(1) => 0.25,
            Some(_) => 0.5,
            None => self.rng.f32(),
        };
        let (print, mats): (usize, Vec<MaterialId>) = if family < 0.22 {
            let w = self.m.cartons_white;
            (BRAND_PRINTS + self.rng.below(6), if dusty { vec![w[2]] } else { vec![w[0], w[1]] })
        } else if family < 0.32 {
            let w = self.m.cartons_white;
            (WHITE_PRINTS.start + self.rng.below(WHITE_PRINTS.len()), if dusty { vec![w[2]] } else { vec![w[0], w[1]] })
        } else {
            (self.rng.below(KRAFT_PRINTS.len()), if dusty { self.m.cartons_dusty.to_vec() } else { self.m.cartons.to_vec() })
        };
        let mat = mats[self.rng.below(mats.len())];
        let total = nx * nz;
        let mut keep = vec![total; layers];
        if pick {
            let take = self.rng.below(total * 3 / 2 + 1) + 1;
            let mut left = take;
            for l in (0..layers).rev() {
                let t = left.min(total);
                keep[l] = total - t;
                left -= t;
                if left == 0 || l == 0 {
                    break;
                }
            }
            if keep[0] == 0 {
                keep[0] = 1;
            }
        }
        let mixed_top = !pick && self.rng.chance(0.2) && layers >= 2;
        let lean = if !wrap && layers >= 3 && self.rng.chance(0.13) { self.rng.range(&(0.01..0.025)) } else { 0.0 };
        let overhang = if !wrap && self.rng.chance(0.15) { self.rng.range(&(0.02..0.06)) } else { 0.0 };
        let pulled = if self.messy && !wrap && layers >= 2 && nx >= 2 {
            Some((self.rng.below(layers - 1), nx * nz - 1 - self.rng.below(nz)))
        } else {
            None
        };
        let half_column =
            if layers >= 2 && self.rng.chance(0.12) { Some((self.rng.below(layers - 1), self.rng.below(total))) } else { None };
        let (layer_yaw, box_yaw) = if wrap { (0.006, 0.005) } else { (0.03, 0.012) };
        let mut height = 0.0f32;
        for l in 0..layers {
            let y = l as f32 * slot.y;
            if mixed_top && l == layers - 1 {
                let v2 = [1usize, 3, 6, 7][self.rng.below(4)];
                let s2 = CARTONS[v2];
                if y + s2.y <= max_h {
                    let (mx, mz) = ((1.2 / s2.x + 0.01) as usize, (0.8 / s2.z + 0.01) as usize);
                    let p2 = self.sibling_print(print);
                    let id = self.carton_id(v2, p2, 0)?;
                    let mat2 = mats[self.rng.below(mats.len())];
                    for ix in 0..mx {
                        for iz in 0..mz {
                            if self.rng.chance(0.3) {
                                continue;
                            }
                            let c = Vec3::new(-0.6 + (ix as f32 + 0.5) * s2.x, y + s2.y * 0.5, -0.4 + (iz as f32 + 0.5) * s2.z);
                            let flip = if self.rng.chance(0.5) { PI } else { 0.0 };
                            let t = top
                                * at(Vec3::new(c.x + self.rng.range(&(-0.003..0.003)), c.y, c.z))
                                * rot_y(flip + self.rng.range(&(-0.01..0.01)));
                            self.put(id, mat2, t, format!("carton {name}"), SEM_CARTON);
                        }
                    }
                    height = height.max(y + s2.y);
                }
                continue;
            }
            let mut cells: Vec<(usize, usize)> = (0..nx).rev().flat_map(|ix| (0..nz).map(move |iz| (ix, iz))).collect();
            if pick && l == layers - 1 {
                self.rng.shuffle(&mut cells[..total.min(2)]);
            }
            let top_layer = keep[l] < total || l == layers - 1 || keep.get(l + 1).is_some_and(|&k| k == 0);
            let layer = at(Vec3::new(self.rng.range(&(-0.008..0.008)) - lean * l as f32, 0.0, self.rng.range(&(-0.008..0.008))))
                * rot_y(self.rng.range(&(-layer_yaw..layer_yaw)));
            for (n, &(ix, iz)) in cells.iter().enumerate() {
                if n >= keep[l] {
                    break;
                }
                let mut c = Vec3::new(-0.6 + (ix as f32 + 0.5) * slot.x, y + slot.y * 0.5, -0.4 + (iz as f32 + 0.5) * slot.z);
                if ix == 0 {
                    c.x -= overhang;
                }
                let exposed = top_layer && keep[l] < total;
                let (mut dx, dz, yaw) = if exposed {
                    (self.rng.range(&(-0.004..0.004)), self.rng.range(&(-0.004..0.004)), self.rng.range(&(-0.06..0.06)))
                } else if self.messy && !wrap {
                    let out = if ix == 0 { self.rng.range(&(0.008..0.015)) } else { 0.0 };
                    (-out, self.rng.range(&(-0.004..0.004)), self.rng.range(&(-0.03..0.03)))
                } else {
                    (self.rng.range(&(-0.003..0.003)), self.rng.range(&(-0.003..0.003)), self.rng.range(&(-box_yaw..box_yaw)))
                };
                if pulled == Some((l, n)) {
                    dx -= self.rng.range(&(0.06..0.14));
                }
                let flip = if self.rng.chance(0.5) { PI } else { 0.0 };
                let p = if self.rng.chance(0.5) { self.sibling_print(print) } else { print };
                let m = if self.rng.chance(0.1) { mats[self.rng.below(mats.len())] } else { mat };
                if half_column == Some((l, n)) {
                    let id = self.carton_id(variant, p, 3)?;
                    let hh = slot.y * 0.5;
                    for k in 0..2 {
                        let t = top
                            * layer
                            * at(Vec3::new(c.x + dx, y + hh * (k as f32 + 0.5) - 0.001, c.z + dz))
                            * rot_y(flip + yaw * (1.0 - 2.0 * k as f32));
                        self.put(id, m, t, format!("carton {name}"), SEM_CARTON);
                    }
                    continue;
                }
                let kind = if l + 1 < layers && self.rng.chance(0.1) {
                    1
                } else if exposed && self.rng.chance(0.25) {
                    2
                } else if l + 1 == layers && self.rng.chance(0.06) {
                    1
                } else if self.rng.chance(0.2) {
                    4
                } else {
                    0
                };
                let id = self.carton_id(variant, p, kind)?;
                let t = top * layer * at(Vec3::new(c.x + dx, c.y, c.z + dz)) * rot_y(if kind == 2 { 0.0 } else { flip } + yaw);
                self.put(id, m, t, format!("carton {name}"), SEM_CARTON);
                if kind == 2 {
                    let pm = self.cached("product", |_| rounded_box(Vec3::new(0.12, 0.08, 0.09), 0.01, 2))?;
                    for p in 0..self.rng.below(3) {
                        let pt = top
                            * layer
                            * at(Vec3::new(c.x + dx - 0.065 + p as f32 * 0.13, y + 0.044, c.z + dz))
                            * rot_y(self.rng.range(&(-0.12..0.12)));
                        self.put(pm, self.m.product, pt, format!("product {name}"), SEM_CARTON);
                    }
                }
            }
            height = height.max(y + slot.y);
        }
        if pick
            && self.rng.chance(0.4)
            && let Some(lt) = (0..layers).rev().find(|&l| keep[l] > 0).filter(|&l| keep[l] >= nz)
        {
            let v = [3usize, 6][self.rng.below(2)];
            let s = CARTONS[v];
            let y = (lt + 1) as f32 * slot.y;
            if y + s.y < max_h && s.x <= slot.x + 0.01 {
                let (print, kind) = (self.sibling_print(print), if self.rng.chance(0.3) { 1 } else { 0 });
                let id = self.carton_id(v, print, kind)?;
                let z = self.rng.range(&(-0.2..0.2));
                let t = top * at(Vec3::new(0.6 - slot.x * 0.5 - lean * lt as f32, y + s.y * 0.5, z)) * rot_y(self.rng.range(&(-0.6..0.6)));
                self.put(id, mat, t, format!("loose carton {name}"), SEM_CARTON);
            }
        }
        let footprint = Vec3::new(nx as f32 * slot.x, height, nz as f32 * slot.z);
        if wrap {
            let torn = self.force_torn || self.rng.chance(0.22);
            let key = (variant, layers, mixed_top as usize, torn);
            let id = if let Some(&id) = self.wraps.get(&key) {
                id
            } else {
                let id = self.mesh(wrap_mesh(footprint, variant as u32 * 31 + layers as u32, torn))?;
                self.wraps.insert(key, id);
                id
            };
            let tint = self.rng.f32();
            let film = if tint < 0.06 {
                self.m.wrap_black
            } else if tint < 0.12 {
                self.m.wrap_blue
            } else {
                self.m.wrap
            };
            self.put(id, film, top, format!("stretch wrap {name}"), SEM_WRAP);
            if torn {
                let key = (variant, layers, mixed_top as usize + 2, true);
                let tear = if let Some(&t) = self.wraps.get(&key) {
                    t
                } else {
                    let t = self.mesh(tear_mesh(footprint, variant as u32 * 31 + layers as u32))?;
                    self.wraps.insert(key, t);
                    t
                };
                self.put(tear, self.m.wrap_bunched, top, format!("torn film {name}"), SEM_WRAP);
            }
            if self.rng.chance(0.5) {
                let sheet = self.cached("sheet", |_| Mesh::cuboid(Vec3::new(0.001, 0.297, 0.21)))?;
                let t = top
                    * at(Vec3::new(-0.6 - 0.022, height * 0.55, self.rng.range(&(-0.2..0.2))))
                    * Affine3A::from_rotation_x(self.rng.range(&(-0.08..0.08)));
                self.put(sheet, self.m.sheet, t, format!("pallet sheet {name}"), SEM_SIGN);
            }
            if self.level >= 2 && self.rng.chance(0.45) || self.force_torn {
                let k = self.rng.below(4);
                let key: &'static str = ["wrap tail 0", "wrap tail 1", "wrap tail 2", "wrap tail 3"][k];
                let tail = self.cached(key, wrap_tail)?;
                let t =
                    top * at(Vec3::new(-footprint.x * 0.5 - 0.014, height * self.rng.range(&(0.4..0.95)), self.rng.range(&(-0.3..0.3))));
                self.put(tail, film, t, format!("film tail {name}"), SEM_WRAP);
            }
        }
        if !pick && lean == 0.0 && self.rng.chance(0.3) {
            let strap = self.strap_loop(footprint)?;
            let sm = if self.rng.chance(0.5) { self.m.strap } else { self.m.strap_white };
            for z in [-0.22, 0.22] {
                let dz = self.rng.range(&(-0.02..0.02));
                self.put(strap, sm, top * at(Vec3::new(0.0, 0.0, z + dz)), format!("strap {name}"), SEM_CLUTTER);
            }
        }
        if pick && self.rng.chance(0.3) {
            let loose = self.cached("loose strap", |rng| {
                let mut path = Vec::new();
                for i in 0..=24 {
                    let t = i as f32 / 24.0;
                    path.push(Vec3::new(
                        -0.62 - 0.03 * (t * PI).sin() - 0.02 * rng.f32(),
                        0.0 - t * 0.14,
                        -0.1 + 0.25 * t + 0.03 * (t * 9.0).sin(),
                    ));
                }
                ribbon(&path, 0.012, Vec3::X)
            })?;
            let dz = self.rng.range(&(-0.2..0.1));
            self.put(loose, self.m.strap, top * at(Vec3::new(0.0, 0.0, dz)), format!("cut strap {name}"), SEM_CLUTTER);
        }
        Ok(())
    }

    fn big_bag(&mut self, top: Affine3A, name: &str) -> rrender::Result<()> {
        let id = self.cached("big bag", |_| {
            let (hx, h, hz) = (0.5, 0.95, 0.4);
            let mut m = subdivide(&subdivide(&rounded_box(Vec3::new(2.0 * hx, h, 2.0 * hz), 0.12, 4)));
            for p in &mut m.positions {
                let fy = (p.y / (h * 0.5) + 1.0) * 0.5;
                let belly = (1.0 - (2.0 * fy - 0.8).powi(2)).max(0.0);
                p.x *= 1.0 + 0.06 * belly;
                p.z *= 1.0 + 0.015 * belly;
                let (fx, fz) = (1.0 - (p.x / hx).powi(2), 1.0 - (p.z / hz).powi(2));
                if fy > 0.8 {
                    p.y -= 0.06 * fx.max(0.0) * fz.max(0.0) * (fy - 0.8) * 5.0;
                }
                p.y += h * 0.5;
            }
            m.compute_normals();
            let mut b = MeshBuilder::new();
            b.add(&m, Affine3A::IDENTITY);
            for (sx, sz) in [(-1.0f32, -1.0f32), (1.0, -1.0), (-1.0, 1.0), (1.0, 1.0)] {
                let c = Vec3::new(sx * (hx - 0.08), h - 0.01, sz * (hz - 0.08));
                let loop_pts: Vec<Vec3> = (0..=10)
                    .map(|k| {
                        let a = PI * k as f32 / 10.0;
                        c + Vec3::new(sx * 0.03 * a.sin(), 0.16 * a.sin(), 0.06 * a.cos()) * Vec3::new(1.0, 1.0, sz)
                    })
                    .collect();
                b.tube(&loop_pts, 0.012, 6, false);
            }
            b.build()
        })?;
        let t = top * rot_y(self.rng.range(&(-0.05..0.05)) + if self.rng.chance(0.5) { PI } else { 0.0 });
        self.put(id, self.m.bag, t, format!("big bag {name}"), SEM_CRATE);
        Ok(())
    }

    fn sacks(&mut self, top: Affine3A, max_h: f32, name: &str) -> rrender::Result<()> {
        let id = self.cached("sack", |_| {
            let mut m = subdivide(&rounded_box(Vec3::new(0.58, 0.13, 0.39), 0.05, 3));
            for p in &mut m.positions {
                let e = (p.x / 0.29).abs().max((p.z / 0.195).abs()).min(1.0).powi(4);
                p.y *= 1.0 - 0.4 * e;
                p.y += 0.065 * (1.0 - 0.4 * e);
            }
            m.compute_normals();
            m
        })?;
        let mat = if self.rng.chance(0.6) { self.m.sack } else { self.m.sack_white };
        let layers = (((max_h - 0.13) / 0.115) as usize + 1).clamp(2, 10);
        let layers = layers - self.rng.below(3);
        for l in 0..layers {
            let flip = if l % 2 == 1 { PI } else { 0.0 };
            for (ix, iz) in [(0, 0), (1, 0), (0, 1), (1, 1)] {
                if l + 1 == layers && self.rng.chance(0.3) {
                    continue;
                }
                let t =
                    top * at(Vec3::new(
                        -0.3 + ix as f32 * 0.6 + self.rng.range(&(-0.015..0.015)),
                        l as f32 * 0.115,
                        -0.2 + iz as f32 * 0.4 + self.rng.range(&(-0.01..0.01)),
                    )) * rot_y(flip + self.rng.range(&(-0.04..0.04)));
                self.put(id, mat, t, format!("sack {name}"), SEM_CRATE);
            }
        }
        Ok(())
    }

    fn strap_loop(&mut self, footprint: Vec3) -> rrender::Result<MeshId> {
        let key: &'static str = Box::leak(format!("strap {:.2} {:.2}", footprint.x, footprint.y).into_boxed_str());
        self.cached(key, |_| {
            let (hx, top) = (footprint.x * 0.5 + 0.004, footprint.y + 0.003);
            let path = [
                Vec3::new(-hx, -0.03, 0.0),
                Vec3::new(-hx, top - 0.01, 0.0),
                Vec3::new(-hx + 0.01, top, 0.0),
                Vec3::new(hx - 0.01, top, 0.0),
                Vec3::new(hx, top - 0.01, 0.0),
                Vec3::new(hx, -0.03, 0.0),
            ];
            let mut b = MeshBuilder::new();
            for w in path.windows(2) {
                let d = w[1] - w[0];
                let len = d.length();
                let q = Quat::from_rotation_arc(Vec3::Y, d / len);
                b.add(&Mesh::cuboid(Vec3::new(0.0012, len, 0.013)), Affine3A::from_rotation_translation(q, (w[0] + w[1]) * 0.5));
            }
            b.build()
        })
    }

    fn drums(&mut self, top: Affine3A, name: &str) -> rrender::Result<()> {
        let plastic = self.rng.chance(0.5);
        let id = if plastic { self.cached("drum plastic", |_| drum_mesh(true))? } else { self.cached("drum steel", |_| drum_mesh(false))? };
        let mat = if plastic { self.m.drums[0] } else { self.m.drums[1 + self.rng.below(3)] };
        let n = if self.rng.chance(0.25) { 1 } else { 2 };
        for i in 0..n {
            let x = if n == 1 { self.rng.range(&(-0.3..0.3)) } else { (i as f32 - 0.5) * 0.6 };
            let t = top * at(Vec3::new(x, 0.0, self.rng.range(&(-0.08..0.08)))) * rot_y(self.rng.f32() * TAU);
            self.put(id, mat, t, format!("drum {name}"), SEM_DRUM);
            if self.rng.chance(0.8) {
                let label = self.cached("drum label", |_| {
                    let (r, y0, y1, seg) = (0.2928, 0.33, 0.55, 10);
                    let span = 0.25 / r;
                    let (mut pos, mut uvs, mut idx) = (Vec::new(), Vec::new(), Vec::new());
                    for k in 0..=seg {
                        let t = k as f32 / seg as f32;
                        let a = -span * 0.5 + span * t;
                        for (y, v) in [(y1, 0.0), (y0, 1.0)] {
                            pos.push(Vec3::new(r * a.sin(), y, r * a.cos()));
                            uvs.push(Vec2::new(t, v));
                        }
                        if k < seg {
                            let b = 2 * k as u32;
                            idx.extend([b, b + 1, b + 3, b, b + 3, b + 2]);
                        }
                    }
                    let mut m = Mesh::new(pos, idx).with_uvs(uvs);
                    if m.normals[0].z < 0.0 {
                        for t in m.indices.as_chunks_mut::<3>().0 {
                            t.swap(1, 2);
                        }
                        m.compute_normals();
                    }
                    m
                })?;
                self.put(label, self.m.drum_label, t, format!("drum label {name}"), SEM_SIGN);
            }
        }
        Ok(())
    }

    fn crates(&mut self, top: Affine3A, max_h: f32, name: &str) -> rrender::Result<()> {
        let id = self.cached("crate", |_| crate_mesh())?;
        let mat = self.m.crates[self.rng.below(3)];
        let layers = ((max_h / 0.28) as usize).clamp(1, 4);
        let layers = self.rng.below(layers) + 1;
        for l in 0..layers {
            for (ix, iz) in [(0, 0), (1, 0), (0, 1), (1, 1)] {
                if l == layers - 1 && self.rng.chance(0.25) {
                    continue;
                }
                let m = if self.rng.chance(0.1) { self.m.crates[self.rng.below(3)] } else { mat };
                let t = top
                    * at(Vec3::new(-0.3 + ix as f32 * 0.6, l as f32 * 0.28, -0.2 + iz as f32 * 0.4))
                    * rot_y(self.rng.range(&(-0.01..0.01)));
                self.put(id, m, t, format!("crate {name}"), SEM_CRATE);
            }
        }
        Ok(())
    }

    fn services(&mut self) -> rrender::Result<()> {
        let (sprinkler, galv, cable, housing, lens, brass) =
            (self.m.sprinkler, self.m.galv, self.m.cable, self.m.housing, self.m.lens.clone(), self.m.brass);
        let (zn, zf) = (WALL_NEAR - 0.2, WALL_FAR + 0.2);
        let chord_bottom = CHORD_Y - 0.06;
        let mut pipes = MeshBuilder::new();
        let main_y = chord_bottom - 0.12;
        for x in [-8.1, -2.7, 2.7, 8.1] {
            pipes.tube(&[Vec3::new(x, main_y, zn), Vec3::new(x, main_y, zf)], 0.055, 16, false);
            for &z in &TRUSS_Z {
                pipes.add(&Mesh::cylinder(0.008, 0.07, 8), at(Vec3::new(x, chord_bottom - 0.035, z + 0.1)));
            }
        }
        let mut heads = MeshBuilder::new();
        for &z in &TRUSS_Z[1..] {
            let zb = z + 3.0;
            pipes.tube(&[Vec3::new(-WALL_X + 0.3, main_y, zb), Vec3::new(WALL_X - 0.3, main_y, zb)], 0.026, 10, false);
            let mut x = -WALL_X + 0.9;
            while x < WALL_X - 0.5 {
                heads.add(&Mesh::cylinder(0.008, 0.06, 8), at(Vec3::new(x, main_y - 0.05, zb)));
                heads.add(&Mesh::cylinder(0.018, 0.003, 12), at(Vec3::new(x, main_y - 0.08, zb)));
                x += 2.7;
            }
        }
        self.single(pipes.build(), sprinkler, Affine3A::IDENTITY, "sprinkler pipes", SEM_SERVICES)?;
        self.single(heads.build(), brass, Affine3A::IDENTITY, "sprinkler heads", SEM_SERVICES)?;

        let tray_y = 9.15;
        let mut tray = MeshBuilder::new();
        let mut cables = MeshBuilder::new();
        for x in [-6.2, 0.8, 6.2] {
            for s in [-0.15, 0.15] {
                tray.add(&box_m(Vec3::new(x + s - 0.004, tray_y, zf), Vec3::new(x + s + 0.004, tray_y + 0.08, zn)), Affine3A::IDENTITY);
                tray.add(&box_m(Vec3::new(x + s - 0.02, tray_y, zf), Vec3::new(x + s + 0.02, tray_y + 0.004, zn)), Affine3A::IDENTITY);
            }
            let mut z = zn - 0.1;
            while z > zf {
                tray.add(
                    &box_m(Vec3::new(x - 0.15, tray_y + 0.004, z - 0.012), Vec3::new(x + 0.15, tray_y + 0.016, z + 0.012)),
                    Affine3A::IDENTITY,
                );
                z -= 0.3;
            }
            for &zt in &TRUSS_Z {
                for s in [-0.17, 0.17] {
                    tray.add(
                        &Mesh::cylinder(0.005, chord_bottom - tray_y, 6),
                        at(Vec3::new(x + s, (chord_bottom + tray_y) * 0.5, zt + 0.08)),
                    );
                }
                tray.add(&box_m(Vec3::new(x - 0.2, tray_y - 0.04, zt + 0.06), Vec3::new(x + 0.2, tray_y, zt + 0.1)), Affine3A::IDENTITY);
            }
            for (k, (dx, r)) in
                [(-0.1, 0.012), (-0.07, 0.009), (-0.04, 0.015), (0.0, 0.011), (0.04, 0.008), (0.09, 0.013)].into_iter().enumerate()
            {
                let mut path = Vec::new();
                let mut z = zn;
                while z > zf {
                    let wob = 0.008 * ((z * 0.7 + k as f32).sin());
                    path.push(Vec3::new(x + dx + wob, tray_y + 0.016 + r, z));
                    z -= 1.0;
                }
                cables.tube(&path, r, 8, false);
            }
        }
        self.single(tray.build(), galv, Affine3A::IDENTITY, "cable trays", SEM_SERVICES)?;

        let fixture = self.mesh(fixture_mesh())?;
        let lens_mesh = self.mesh(disc(0.148, 32, true))?;
        let lens_y = 8.95;
        let mut strut = MeshBuilder::new();
        for (li, &x) in LIGHT_LINES.iter().enumerate() {
            strut.add(&box_m(Vec3::new(x - 0.02, chord_bottom - 0.042, zf), Vec3::new(x + 0.02, chord_bottom, zn)), Affine3A::IDENTITY);
            let walkway = li == 0 || li == LIGHT_LINES.len() - 1;
            for (k, &zt) in TRUSS_Z.iter().enumerate() {
                for dz in [-1.5, -4.5] {
                    let z = zt + dz;
                    if z < WALL_FAR + 1.0 || (walkway && dz < -2.0) {
                        continue;
                    }
                    let key = (k * 2) as i32 + (dz < -2.0) as i32;
                    let hang = at(Vec3::new(x, lens_y + (hash(li as i32, key, 18) - 0.5) * 0.08, z))
                        * Affine3A::from_rotation_x((hash(li as i32, key, 19) - 0.5) * 0.07)
                        * Affine3A::from_rotation_z((hash(li as i32, key, 20) - 0.5) * 0.07);
                    self.put(fixture, housing, hang, format!("high bay {li}-{k}"), SEM_LIGHT);
                    let lm = if li == 2 && k == 3 && dz < -2.0 {
                        lens[5]
                    } else if li == 2 && k == 1 && dz > -2.0 {
                        lens[6]
                    } else {
                        lens[(hash(li as i32, key, 17) * 5.0) as usize % 5]
                    };
                    self.put(lens_mesh, lm, hang * at(Vec3::new(0.0, -0.002, 0.0)), format!("high bay lens {li}-{k}"), SEM_LIGHT);
                    cables.tube(&[Vec3::new(x, lens_y + 0.2, z), Vec3::new(x, chord_bottom - 0.04, z)], 0.004, 6, false);
                    let tray_x =
                        [-6.2, 0.8, 6.2].iter().copied().min_by(|a: &f32, b: &f32| (a - x).abs().total_cmp(&(b - x).abs())).unwrap();
                    let (a, c) = (Vec3::new(x, lens_y + 0.17, z + 0.05), Vec3::new(tray_x, tray_y + 0.03, z + 0.05));
                    let path: Vec<Vec3> = (0..=12)
                        .map(|i| {
                            let t = i as f32 / 12.0;
                            a.lerp(c, t) - Vec3::Y * (0.25 * (t * PI).sin()) * ((a.x - c.x).abs() / 5.0).min(1.0)
                        })
                        .collect();
                    if (a.x - c.x).abs() > 0.2 {
                        cables.tube(&path, 0.006, 6, false);
                    }
                }
            }
        }
        self.single(strut.build(), galv, Affine3A::IDENTITY, "strut rails", SEM_SERVICES)?;
        self.single(cables.build(), cable, Affine3A::IDENTITY, "cables", SEM_SERVICES)?;

        let sign = self.mesh(sign_board_mesh())?;
        for (k, &x) in AISLES.iter().enumerate() {
            let mat = self.m.aisle_signs[k];
            let far = -(BAYS as f32) * PITCH - 1.0;
            let mut rods = MeshBuilder::new();
            for z in [1.0, far] {
                self.put(sign, mat, at(Vec3::new(x, 7.2, z)), format!("aisle {} sign", k + 1), SEM_SIGN);
                for s in [-0.6, 0.6] {
                    rods.add(&Mesh::cylinder(0.005, chord_bottom - 7.45, 6), at(Vec3::new(x + s, (chord_bottom + 7.45) * 0.5, z)));
                }
            }
            self.single(rods.build(), galv, Affine3A::IDENTITY, "sign rods", SEM_SERVICES)?;
        }
        Ok(())
    }

    fn floor_marks(&mut self) -> rrender::Result<()> {
        let (line, tire, stain) = (self.m.line, self.m.tire, self.m.stain);
        let mut lines = MeshBuilder::new();
        let zr0 = UPRIGHT_W;
        let zr1 = -(BAYS as f32) * PITCH - UPRIGHT_W;
        for &x in &AISLES {
            for s in [-1.0, 1.0] {
                let xl = x + s * (1.5 - 0.09);
                lines.add(&box_m(Vec3::new(xl - 0.05, 0.0, zr1), Vec3::new(xl + 0.05, 0.0015, zr0)), Affine3A::IDENTITY);
            }
        }
        for (za, zb) in [(2.2, 3.6), (zr1 - 2.6, zr1 - 1.2)] {
            for z in [za, zb] {
                lines.add(&box_m(Vec3::new(-WALL_X + 0.3, 0.0, z - 0.05), Vec3::new(WALL_X - 0.3, 0.0015, z + 0.05)), Affine3A::IDENTITY);
            }
            for &x in &AISLES {
                let mut xx = x - 1.3;
                while xx < x + 1.3 {
                    lines.add(&box_m(Vec3::new(xx, 0.0, za + 0.15), Vec3::new(xx + 0.25, 0.0015, zb - 0.15)), Affine3A::IDENTITY);
                    xx += 0.5;
                }
            }
        }
        self.single(lines.build(), line, Affine3A::IDENTITY, "floor markings", SEM_BUILDING)?;

        let mut marks = MeshBuilder::new();
        let mut rng = Rng::new(SEED ^ 0x7111);
        for &x in &AISLES {
            for _ in 0..4 {
                let (x0, ph, amp) = (x + rng.range(&(-0.7..0.7)), rng.f32() * TAU, rng.range(&(0.05..0.3)));
                let (za, zb) = (rng.range(&(-6.0..3.0)), rng.range(&(-34.0..-12.0)));
                for wheel in [-0.47, 0.47] {
                    let path: Vec<Vec3> = (0..=60)
                        .map(|i| {
                            let z = za + (zb - za) * i as f32 / 60.0;
                            Vec3::new(x0 + wheel + amp * (z * 0.13 + ph).sin(), 0.0022, z)
                        })
                        .collect();
                    marks.add(&ribbon(&path, 0.16, Vec3::Y), Affine3A::IDENTITY);
                }
            }
            for side in [-1.0, 1.0] {
                let (cx, cz, r) = (x + side * rng.range(&(2.5..4.0)), rng.range(&(1.5..3.0)), rng.range(&(2.5..3.5)));
                let path: Vec<Vec3> = (0..=30)
                    .map(|i| {
                        let a = PI * 0.5 * i as f32 / 30.0;
                        Vec3::new(cx - side * r * a.sin(), 0.0024, cz - r * (1.0 - a.cos()) + r * 0.0)
                    })
                    .collect();
                marks.add(&ribbon(&path, 0.15, Vec3::Y), Affine3A::IDENTITY);
            }
        }
        self.single(marks.build(), tire, Affine3A::IDENTITY, "tire marks", SEM_BUILDING)?;

        let mut shapes = Vec::new();
        for k in 0..9 {
            let uv0 = Vec2::new((k % 3) as f32, (k / 3) as f32) / 3.0;
            shapes.push(self.mesh(quad_uv(
                Vec3::new(-0.5, 0.0, -0.5),
                Vec3::new(0.0, 0.0, 1.0),
                Vec3::new(1.0, 0.0, 0.0),
                uv0,
                uv0 + Vec2::splat(1.0 / 3.0),
            ))?);
        }
        let mut spots: Vec<(f32, f32, f32)> = [(-0.9, 0.5), (-0.4, 0.35), (0.3, 0.3), (-1.3, 0.45), (0.1, 0.25)]
            .iter()
            .map(|&(dz, s)| {
                let p = Vec2::new(FORKLIFT.x, FORKLIFT.y) + Vec2::new(FORKLIFT_YAW.sin(), FORKLIFT_YAW.cos()) * dz;
                (p.x + rng.range(&(-0.15..0.15)), p.y, s)
            })
            .collect();
        for i in 0..44 {
            let c = AISLES[if i < 26 { 1 } else { i % 3 }];
            let x = if rng.chance(0.75) {
                c + if rng.chance(0.5) { -1.2 } else { 1.2 } + rng.range(&(-0.15..0.15))
            } else {
                c + rng.range(&(-0.6..0.6))
            };
            spots.push((x, rng.range(&(-34.0..2.0)), rng.range(&(0.2..1.0))));
        }
        for (i, &(x, z, s)) in spots.iter().enumerate() {
            let t = Affine3A::from_scale_rotation_translation(
                Vec3::new(s * rng.range(&(0.7..1.4)), 1.0, s * rng.range(&(0.5..1.1))),
                Quat::from_rotation_y(rng.f32() * TAU),
                Vec3::new(x, 0.0018 + i as f32 * 0.00001, z),
            );
            self.put(shapes[rng.below(9)], stain, t, "oil stain", SEM_BUILDING);
        }
        let mut grit = MeshBuilder::new();
        for &c in &AISLES {
            for side in [-1.0f32, 1.0] {
                let (za, zb) = if side > 0.0 { (0.5, zr1 - 1.0) } else { (zr1 - 1.0, 0.5) };
                let path: Vec<Vec3> = (0..=40).map(|k| Vec3::new(c + side * 0.6, 0.0029, za + (zb - za) * k as f32 / 40.0)).collect();
                grit.add(&ribbon(&path, 1.2, Vec3::Y), Affine3A::IDENTITY);
            }
        }
        let mut g = grit.build();
        for uv in &mut g.uvs {
            uv.x /= 3.0;
        }
        let grit_mat = {
            let m = Material { alpha: 0.55, ..self.scene.material(self.m.dust_drift).clone() };
            self.scene.add_material(m)
        };
        self.single(g, grit_mat, Affine3A::IDENTITY, "aisle grit", SEM_BUILDING)?;
        let mut drift = MeshBuilder::new();
        let zr0 = UPRIGHT_W * 0.5;
        for &c in &AISLES {
            for side in [-1.0f32, 1.0] {
                let (za, zb) = if side > 0.0 { (zr1, zr0) } else { (zr0, zr1) };
                let path: Vec<Vec3> = (0..=40)
                    .map(|k| {
                        let z = za + (zb - za) * k as f32 / 40.0;
                        Vec3::new(c + side * (1.5 - 0.17), 0.0027, z)
                    })
                    .collect();
                drift.add(&ribbon(&path, 0.34, Vec3::Y), Affine3A::IDENTITY);
            }
        }
        let mut d = drift.build();
        for uv in &mut d.uvs {
            uv.x /= 4.0;
        }
        self.single(d, self.m.dust_drift, Affine3A::IDENTITY, "dust drifts", SEM_BUILDING)?;
        Ok(())
    }

    fn debris(&mut self) -> rrender::Result<()> {
        let mut rng = Rng::new(SEED ^ 0xDEB815);
        let mut kinds: Vec<(MeshId, MaterialId, f32)> = Vec::new();
        let woods = [self.m.woods[1], self.m.woods[2], self.m.woods[WOOD_GREY]];
        for k in 0..4 {
            let len = 0.03 + 0.03 * k as f32;
            let mut m = rounded_box(Vec3::new(len, 0.004 + 0.002 * (k % 2) as f32, 0.006 + 0.004 * k as f32), 0.0015, 1);
            for p in &mut m.positions {
                let t = p.x / len + 0.5;
                p.z *= 1.0 - 0.6 * t;
                p.y += 0.002 * (t * 5.0).sin();
            }
            m.compute_normals();
            let id = self.mesh(m)?;
            kinds.push((id, woods[k % 3], 0.003));
        }
        let chip = self.mesh(rounded_box(Vec3::new(0.025, 0.008, 0.018), 0.003, 1))?;
        kinds.push((chip, woods[0], 0.004));
        let paper = self.mesh(Mesh::cuboid(Vec3::new(0.1, 0.0006, 0.05)))?;
        kinds.push((paper, self.m.backing, 0.0003));
        let zip = {
            let pts: Vec<Vec3> = (0..=16)
                .map(|k| {
                    let a = 1.6 * PI * k as f32 / 16.0;
                    Vec3::new(0.035 * a.cos(), 0.0012, 0.03 * a.sin())
                })
                .collect();
            self.mesh(mesh::tube(&pts, 0.0012, 5, false))?
        };
        kinds.push((zip, self.m.zip, 0.0));
        let clip = self.mesh(rounded_box(Vec3::new(0.03, 0.006, 0.016), 0.001, 1))?;
        kinds.push((clip, self.m.clip, 0.003));
        let shred = self.cached("film shred", |_| {
            let mut m = Mesh::uv_sphere(0.04, 12, 6);
            for p in &mut m.positions {
                let n = noise::noise2(Vec2::new(p.x * 60.0 + p.y * 30.0, p.z * 60.0), 9);
                *p *= Vec3::new(1.2 + 0.6 * n, 0.25 + 0.2 * n, 0.8 + 0.4 * n);
                p.y = p.y.max(-0.004) + 0.004;
            }
            m.compute_normals();
            m
        })?;
        kinds.push((shred, self.m.wrap, 0.0));
        let corner = {
            let mut b = MeshBuilder::new();
            b.add(&carton_mesh(Vec3::new(0.12, 0.004, 0.06), 8, 0.0, 0), at(Vec3::new(0.0, 0.002, 0.0)));
            b.add(&carton_mesh(Vec3::new(0.06, 0.004, 0.1), 8, 0.0, 0), at(Vec3::new(-0.03, 0.002, 0.08)) * rot_y(0.3));
            self.mesh(b.build())?
        };
        kinds.push((corner, self.m.cartons[3], 0.0));
        for &c in &AISLES {
            let count = if c == 0.0 { 220 } else { 45 };
            for i in 0..count {
                let side = if rng.chance(0.5) { -1.0 } else { 1.0 };
                let z = if c == 0.0 { -34.0 * rng.f32().powf(1.6) + 0.5 } else { rng.range(&(-34.0..0.5)) };
                let at_guard = rng.chance(0.3);
                let z = if at_guard { -((-z / PITCH).round() * PITCH) + rng.range(&(-0.14..0.14)) } else { z };
                let d = if at_guard { rng.range(&(0.1..0.18)) } else { 0.13 + 0.3 * rng.f32().powi(2) };
                let x = c + side * (1.5 - d);
                let (mesh, mat, lift) = kinds[rng.below(kinds.len())];
                let s = rng.range(&(0.7..1.3));
                let t = Affine3A::from_scale_rotation_translation(
                    Vec3::splat(s),
                    Quat::from_rotation_y(rng.f32() * TAU),
                    Vec3::new(x, 0.0016 + lift * s, z),
                );
                self.put(mesh, mat, t, format!("debris {i}"), SEM_CLUTTER);
            }
        }
        Ok(())
    }

    fn forklift(&mut self, base: Affine3A) -> rrender::Result<()> {
        let m = (
            self.m.fork_yellow,
            self.m.fork_black,
            self.m.fork_dark,
            self.m.counterweight,
            self.m.tire_rubber,
            self.m.seat,
            self.m.beacon,
            self.m.galv,
        );
        let (yellow_m, black_m, dark_m, cw_m, tire_m, seat_m, beacon_m, galv_m) = m;
        let mut yellow = MeshBuilder::new();
        let mut black = MeshBuilder::new();
        let mut dark = MeshBuilder::new();
        let mut rubber = MeshBuilder::new();
        let mut cw = MeshBuilder::new();
        let mut seat = MeshBuilder::new();
        let mut rims = MeshBuilder::new();
        let (tf, tr) = (tire_mesh(0.33, 0.23, 0.2), tire_mesh(0.255, 0.18, 0.15));
        let (rf, rr) = (rim_mesh(0.2, 0.23), rim_mesh(0.15, 0.18));
        for s in [-1.0f32, 1.0] {
            rubber.add(&tf, at(Vec3::new(s * 0.46, 0.33, 0.0)));
            rims.add(&rf, at(Vec3::new(s * 0.46, 0.33, 0.0)));
            rubber.add(&tr, at(Vec3::new(s * 0.44, 0.255, -1.5)) * rot_y(0.25));
            rims.add(&rr, at(Vec3::new(s * 0.44, 0.255, -1.5)) * rot_y(0.25));
        }
        let mut low = MeshBuilder::new();
        low.rounded_box(Vec3::new(0.66, 0.5, 1.9), 0.04, 2, at(Vec3::new(0.0, 0.5, -0.72)));
        low.rounded_box(Vec3::new(1.12, 0.12, 1.25), 0.04, 2, at(Vec3::new(0.0, 0.76, -0.62)));
        yellow.rounded_box(Vec3::new(1.0, 0.48, 0.32), 0.07, 3, at(Vec3::new(0.0, 1.05, 0.04)));
        yellow.rounded_box(Vec3::new(0.98, 0.3, 0.95), 0.09, 3, at(Vec3::new(0.0, 0.97, -1.06)));
        for s in [-1.0f32, 1.0] {
            low.rounded_box(Vec3::new(0.26, 0.05, 0.72), 0.02, 2, at(Vec3::new(s * 0.46, 0.715, 0.0)));
            low.rounded_box(Vec3::new(0.22, 0.05, 0.5), 0.02, 2, at(Vec3::new(s * 0.44, 0.58, -1.5)));
            black.rounded_box(Vec3::new(0.08, 0.08, 0.25), 0.02, 2, at(Vec3::new(s * 0.57, 0.83, -0.3)));
        }
        cw.rounded_box(Vec3::new(1.12, 0.98, 0.62), 0.17, 4, at(Vec3::new(0.0, 0.7, -1.93)));
        cw.rounded_box(Vec3::new(0.3, 0.12, 0.08), 0.03, 2, at(Vec3::new(0.0, 0.32, -2.25)));
        black.rounded_box(Vec3::new(0.62, 0.025, 0.42), 0.008, 1, at(Vec3::new(0.0, 0.835, -0.32)));
        seat.rounded_box(Vec3::new(0.5, 0.1, 0.46), 0.045, 3, at(Vec3::new(0.0, 1.17, -1.02)));
        seat.rounded_box(
            Vec3::new(0.48, 0.48, 0.1),
            0.045,
            3,
            Affine3A::from_rotation_translation(Quat::from_rotation_x(-0.22), Vec3::new(0.0, 1.47, -1.27)),
        );
        black.tube(&[Vec3::new(0.0, 1.2, -0.06), Vec3::new(0.0, 1.4, -0.27)], 0.03, 12, false);
        let wheel_c = Vec3::new(0.0, 1.43, -0.3);
        let q = Quat::from_rotation_x(-0.75);
        let ring: Vec<Vec3> =
            (0..32).map(|k| wheel_c + q * (Vec3::new((TAU * k as f32 / 32.0).cos(), 0.0, (TAU * k as f32 / 32.0).sin()) * 0.17)).collect();
        black.tube(&ring, 0.016, 10, true);
        black.tube(&[wheel_c, wheel_c + q * Vec3::new(0.17, 0.0, 0.0)], 0.01, 6, false);
        black.add(&Mesh::cylinder(0.025, 0.06, 12), Affine3A::from_rotation_translation(q, wheel_c + q * Vec3::new(0.12, 0.04, 0.0)));
        for (k, lever) in [-0.12f32, -0.07, -0.02].iter().enumerate() {
            black.tube(&[Vec3::new(0.32 + lever, 1.26, 0.08), Vec3::new(0.32 + lever, 1.42 - k as f32 * 0.01, 0.02)], 0.007, 6, false);
            black.add(&Mesh::uv_sphere(0.018, 10, 6), at(Vec3::new(0.32 + lever, 1.42 - k as f32 * 0.01, 0.02)));
        }
        for s in [-1.0f32, 1.0] {
            strut(&mut black, Vec3::new(s * 0.45, 1.2, 0.17), Vec3::new(s * 0.45, 2.15, 0.02), Vec2::new(0.06, 0.05), 0.01);
            strut(&mut black, Vec3::new(s * 0.45, 1.0, -1.62), Vec3::new(s * 0.45, 2.15, -1.48), Vec2::new(0.06, 0.05), 0.01);
            strut(&mut black, Vec3::new(s * 0.45, 2.15, 0.06), Vec3::new(s * 0.45, 2.15, -1.52), Vec2::new(0.07, 0.06), 0.01);
        }
        for k in 0..6 {
            let x = -0.375 + k as f32 * 0.15;
            black.rounded_box(Vec3::new(0.035, 0.03, 1.5), 0.005, 1, at(Vec3::new(x, 2.17, -0.73)));
        }
        black.rounded_box(Vec3::new(0.96, 0.06, 0.06), 0.01, 1, at(Vec3::new(0.0, 2.15, 0.04)));
        black.rounded_box(Vec3::new(0.96, 0.06, 0.06), 0.01, 1, at(Vec3::new(0.0, 2.15, -1.5)));
        let lift = 0.05;
        let mut chrome = MeshBuilder::new();
        for s in [-1.0f32, 1.0] {
            dark.rounded_box(Vec3::new(0.1, 2.12, 0.13), 0.01, 1, at(Vec3::new(s * 0.37, 1.16, 0.42)));
            dark.rounded_box(Vec3::new(0.08, 2.0, 0.1), 0.008, 1, at(Vec3::new(s * 0.28, 1.12, 0.45)));
            black.tube(&[Vec3::new(s * 0.33, 0.95, 0.12), Vec3::new(s * 0.33, 0.99, 0.28)], 0.04, 12, false);
            chrome.tube(&[Vec3::new(s * 0.33, 0.99, 0.27), Vec3::new(s * 0.33, 1.02, 0.38)], 0.018, 10, false);
            dark.tube(&[Vec3::new(s * 0.2, 0.12, 0.5), Vec3::new(s * 0.2, 1.1, 0.5)], 0.035, 12, false);
            chrome.tube(&[Vec3::new(s * 0.2, 1.1, 0.5), Vec3::new(s * 0.2, 1.9, 0.5)], 0.02, 10, false);
            for dx in [-0.012f32, 0.012] {
                let (x, z) = (s * 0.12 + dx, 0.505);
                black.tube(&[Vec3::new(x, 0.62 + lift, z), Vec3::new(x, 2.02, z)], 0.006, 6, false);
                let mut y = 0.64 + lift;
                while y < 2.0 {
                    black.rounded_box(Vec3::new(0.006, 0.03, 0.022), 0.002, 1, at(Vec3::new(x, y, z)));
                    y += 0.032;
                }
            }
            black.add(&Mesh::cylinder(0.04, 0.05, 14), at(Vec3::new(s * 0.12, 2.04, 0.5)) * Affine3A::from_rotation_z(FRAC_PI_2));
            let hose: Vec<Vec3> = (0..=16)
                .map(|k| {
                    let t = k as f32 / 16.0;
                    Vec3::new(s * (0.1 + 0.04 * t), 0.9 + 0.9 * t - 0.25 * (t * PI).sin(), 0.2 + 0.32 * t)
                })
                .collect();
            black.tube(&hose, 0.011, 8, false);
        }
        dark.rounded_box(Vec3::new(0.84, 0.1, 0.12), 0.01, 1, at(Vec3::new(0.0, 2.17, 0.42)));
        dark.rounded_box(Vec3::new(0.84, 0.08, 0.1), 0.01, 1, at(Vec3::new(0.0, 1.35, 0.42)));
        for y in [0.32, 0.66] {
            dark.rounded_box(Vec3::new(1.02, 0.09, 0.05), 0.008, 1, at(Vec3::new(0.0, y + lift, 0.54)));
        }
        for k in 0..7 {
            let x = -0.45 + k as f32 * 0.15;
            dark.rounded_box(Vec3::new(0.03, 0.95, 0.025), 0.004, 1, at(Vec3::new(x, 0.84 + lift, 0.54)));
        }
        dark.rounded_box(Vec3::new(1.0, 0.04, 0.04), 0.006, 1, at(Vec3::new(0.0, 1.32 + lift, 0.54)));
        let mut tines = MeshBuilder::new();
        let tine_y = lift + 0.0225;
        for s in [-1.0f32, 1.0] {
            tines.rounded_box(Vec3::new(0.12, 0.55, 0.045), 0.006, 1, at(Vec3::new(s * 0.19, tine_y + 0.27, 0.59)));
            tines.rounded_box(Vec3::new(0.12, 0.045, 0.92), 0.006, 1, at(Vec3::new(s * 0.19, tine_y, 0.59 + 0.46)));
            let wedge = mesh::extrude(&[Vec2::new(0.0, 0.0), Vec2::new(0.2, 0.004), Vec2::new(0.2, 0.013), Vec2::new(0.0, 0.045)], 0.12);
            let axes = Affine3A::from_cols(Vec3::Z.into(), Vec3::X.into(), Vec3::Y.into(), Vec3::ZERO.into());
            tines.add(&wedge, at(Vec3::new(s * 0.19 - 0.06, tine_y - 0.0225, 1.5)) * axes);
        }
        black.rounded_box(Vec3::new(0.16, 0.025, 0.26), 0.006, 1, at(Vec3::new(-0.5, 0.42, -0.25)));
        black.tube(
            &[Vec3::new(-0.4, 1.15, 0.14), Vec3::new(-0.44, 1.2, 0.12), Vec3::new(-0.44, 1.72, 0.07), Vec3::new(-0.4, 1.77, 0.06)],
            0.016,
            8,
            false,
        );
        for s in [-1.0f32, 1.0] {
            black.rounded_box(Vec3::new(0.1, 0.08, 0.06), 0.015, 2, at(Vec3::new(s * 0.45, 1.95, 0.12)));
        }
        let mut bea = MeshBuilder::new();
        bea.lathe(
            &[Vec2::new(0.0, 0.0), Vec2::new(0.06, 0.0), Vec2::new(0.06, 0.06), Vec2::new(0.045, 0.11), Vec2::new(0.0, 0.12)],
            20,
            at(Vec3::new(0.0, 2.19, -1.35)),
        );
        let mut stickers = MeshBuilder::new();
        for s in [-1.0f32, 1.0] {
            let x = s * 0.4915;
            stickers.add(
                &quad_uv(
                    Vec3::new(x, 1.04, -0.98 - s * 0.06),
                    Vec3::new(0.0, 0.0, s * 0.12),
                    Vec3::new(0.0, -0.12, 0.0),
                    Vec2::ZERO,
                    Vec2::ONE,
                ),
                Affine3A::IDENTITY,
            );
            stickers.add(
                &quad_uv(
                    Vec3::new(s * 0.37 + 0.045, 1.5, 0.4865),
                    Vec3::new(-0.09, 0.0, 0.0),
                    Vec3::new(0.0, -0.09, 0.0),
                    Vec2::ZERO,
                    Vec2::ONE,
                ),
                Affine3A::IDENTITY,
            );
        }

        let name = "forklift";
        let low_mat = {
            let m = self.scene.material(yellow_m).clone().worn(1.0, 0.0, 0.0).with_finish(FinishLayer {
                threshold: 0.55,
                softness: 0.2,
                strength: 0.8,
                color: Some(Vec3::splat(0.04)),
                roughness: Some(0.6),
                ..FinishLayer::new(Mask::Noise, 0.05)
            });
            self.scene.add_material(m)
        };
        let tine_mat = self.scene.add_material(Material::plastic(Vec3::splat(0.035), 0.45).worn(0.8, 0.2, 0.2).with_finish(FinishLayer {
            threshold: 0.1,
            softness: 0.5,
            strength: 0.95,
            upward: 1.0,
            color: Some(Vec3::splat(0.55)),
            metallic: Some(1.0),
            roughness: Some(0.32),
            ..FinishLayer::new(Mask::Noise, 0.25)
        }));
        let sticker_tex = self.scene.add_texture(images::texture(128, 128, |u, v| {
            let p = Vec2::new(u - 0.5, 0.62 - v);
            let tri = |q: Vec2, s: f32| q.y > -0.38 * s && q.y < 0.42 * s && q.x.abs() < (0.42 * s - q.y) * 0.62;
            let mut c = Vec3::new(0.95, 0.75, 0.05);
            if tri(p, 1.0) && !tri(p + Vec2::new(0.0, 0.035), 0.78) {
                c = Vec3::splat(0.05);
            }
            if p.x.abs() < 0.035 && (-0.12..0.2).contains(&p.y) || Vec2::new(p.x, p.y + 0.2).length() < 0.04 {
                c = Vec3::splat(0.05);
            }
            if !tri(p, 1.06) {
                c = Vec3::splat(0.92);
            }
            [c.x, c.y, c.z, 1.0]
        }))?;
        let sticker_mat = self
            .scene
            .add_material(Material { base_color_texture: Some(sticker_tex), ..Material::plastic(Vec3::ONE, 0.4) }.worn(0.4, 0.3, 0.3));
        self.single(yellow.build(), yellow_m, base, name, SEM_VEHICLE)?;
        self.single(black.build(), black_m, base, name, SEM_VEHICLE)?;
        self.single(dark.build(), dark_m, base, name, SEM_VEHICLE)?;
        self.single(chrome.build(), self.m.gun_metal, base, name, SEM_VEHICLE)?;
        self.single(tines.build(), tine_mat, base, name, SEM_VEHICLE)?;
        self.single(rubber.build(), tire_m, base, name, SEM_VEHICLE)?;
        self.single(rims.build(), galv_m, base, name, SEM_VEHICLE)?;
        self.single(cw.build(), cw_m, base, name, SEM_VEHICLE)?;
        self.single(seat.build(), seat_m, base, name, SEM_VEHICLE)?;
        self.single(bea.build(), beacon_m, base, name, SEM_VEHICLE)?;
        self.single(low.build(), low_mat, base, name, SEM_VEHICLE)?;
        self.single(stickers.build(), sticker_mat, base, "forklift stickers", SEM_SIGN)?;
        let board =
            Affine3A::from_rotation_translation(Quat::from_rotation_y(0.35) * Quat::from_rotation_x(-0.12), Vec3::new(-0.28, 1.306, 0.05));
        self.single(rounded_box(Vec3::new(0.23, 0.006, 0.31), 0.003, 1), self.m.clipboard, base * board, "clipboard", SEM_CLUTTER)?;
        self.single(
            Mesh::cuboid(Vec3::new(0.21, 0.001, 0.297)),
            self.m.sheet,
            base * board * at(Vec3::new(0.0, 0.0035, 0.004)),
            "clipboard sheet",
            SEM_CLUTTER,
        )?;
        self.single(
            rounded_box(Vec3::new(0.08, 0.012, 0.025), 0.004, 1),
            self.m.gun_metal,
            base * board * at(Vec3::new(0.0, 0.007, -0.14)),
            "clipboard clip",
            SEM_CLUTTER,
        )?;
        Ok(())
    }

    fn pallet_jack(&mut self, base: Affine3A, loaded: bool) -> rrender::Result<()> {
        let (red, black, rubber, galv) = (self.m.jack_red, self.m.grip, self.m.tire_rubber, self.m.galv);
        let mut frame = MeshBuilder::new();
        let mut dark = MeshBuilder::new();
        let lift = if loaded { 0.03 } else { 0.0 };
        for s in [-1.0f32, 1.0] {
            frame.rounded_box(Vec3::new(0.16, 0.055, 1.15), 0.012, 2, at(Vec3::new(s * 0.186, 0.07 + lift + 0.0275, 0.575)));
            dark.add(&Mesh::cylinder(0.035, 0.07, 14), at(Vec3::new(s * 0.186, 0.035, 1.05)) * Affine3A::from_rotation_z(FRAC_PI_2));
        }
        frame.rounded_box(Vec3::new(0.54, 0.09, 0.14), 0.02, 2, at(Vec3::new(0.0, 0.1 + lift, -0.05)));
        frame.rounded_box(Vec3::new(0.24, 0.2, 0.18), 0.03, 2, at(Vec3::new(0.0, 0.22 + lift, -0.13)));
        dark.add(&Mesh::cylinder(0.055, 0.25, 18), at(Vec3::new(0.0, 0.45 + lift, -0.14)));
        dark.add(&Mesh::cylinder(0.035, 0.12, 14), at(Vec3::new(0.0, 0.6 + lift, -0.14)));
        let wheel = tire_mesh(0.09, 0.05, 0.05);
        for s in [-1.0f32, 1.0] {
            dark.add(&wheel, at(Vec3::new(s * 0.06, 0.09, -0.18)));
        }
        let (a, c) = (Vec3::new(0.0, 0.62 + lift, -0.16), Vec3::new(0.0, 1.22, -0.5));
        frame.tube(&[a, c], 0.02, 10, false);
        let loop_pts: Vec<Vec3> = (0..24)
            .map(|k| {
                let t = TAU * k as f32 / 24.0;
                c + Vec3::new(0.12 * t.cos(), 0.08 + 0.08 * t.sin(), -0.05 * (0.08 + 0.08 * t.sin()))
            })
            .collect();
        frame.tube(&loop_pts, 0.014, 8, true);
        let mut grip = MeshBuilder::new();
        grip.tube(&[c + Vec3::new(-0.08, 0.16, -0.008), c + Vec3::new(0.08, 0.16, -0.008)], 0.02, 10, false);
        grip.tube(&[c + Vec3::new(-0.02, 0.04, 0.0), c + Vec3::new(0.0, 0.11, -0.005)], 0.006, 6, false);
        self.single(frame.build(), red, base, "pallet jack", SEM_VEHICLE)?;
        self.single(dark.build(), rubber, base, "pallet jack", SEM_VEHICLE)?;
        self.single(grip.build(), black, base, "pallet jack", SEM_VEHICLE)?;
        let _ = galv;
        if loaded {
            let pt = base * at(Vec3::new(0.0, lift, 0.6)) * rot_y(FRAC_PI_2);
            self.pallet(pt, "on pallet jack")?;
            self.cartons(pt * at(Vec3::new(0.0, PALLET_H, 0.0)), 0.9, true, false, "on pallet jack")?;
        }
        Ok(())
    }

    fn near_wall(&mut self) -> rrender::Result<()> {
        let zw = WALL_NEAR;
        let face = rot_y(PI);
        let (door, galv) = (self.m.door, self.m.galv);
        self.single(
            box_m(Vec3::new(-2.6, 0.0, zw - 0.04), Vec3::new(-1.6, 2.1, zw)),
            door,
            Affine3A::IDENTITY,
            "personnel door",
            SEM_BUILDING,
        )?;
        self.single(
            box_m(Vec3::new(-1.85, 1.0, zw - 0.09), Vec3::new(-1.73, 1.04, zw - 0.04)),
            galv,
            Affine3A::IDENTITY,
            "door handle",
            SEM_BUILDING,
        )?;
        let exit = self.cached("exit box", |_| Mesh::cuboid(Vec3::new(0.4, 0.2, 0.03)))?;
        self.put(exit, self.m.exit, at(Vec3::new(-2.1, 2.4, zw - 0.02)) * face, "exit sign", SEM_SIGN);
        let board = self.cached("notice board", |_| Mesh::cuboid(Vec3::new(1.2, 0.8, 0.02)))?;
        self.put(board, self.m.notice, at(Vec3::new(-0.3, 1.65, zw - 0.011)) * face, "notice board", SEM_SIGN);
        self.extinguisher(at(Vec3::new(0.9, 0.75, zw - 0.1)) * face)?;
        let charger = self.cached("charger", |_| {
            let mut b = MeshBuilder::new();
            b.rounded_box(Vec3::new(0.5, 0.7, 0.25), 0.015, 2, at(Vec3::new(0.0, 0.0, 0.0)));
            for k in 0..6 {
                b.rounded_box(Vec3::new(0.36, 0.008, 0.01), 0.002, 1, at(Vec3::new(0.0, 0.25 - k as f32 * 0.03, 0.128)));
            }
            b.rounded_box(Vec3::new(0.12, 0.06, 0.01), 0.004, 1, at(Vec3::new(0.12, -0.2, 0.128)));
            b.build()
        })?;
        let mut cables = MeshBuilder::new();
        for (k, x) in [2.6f32, 3.3, 4.0].into_iter().enumerate() {
            self.put(charger, self.m.housing, at(Vec3::new(x, 1.35, zw - 0.13)) * face, format!("battery charger {k}"), SEM_SERVICES);
            let end = if k == 1 { Vec3::new(3.35, 0.35, 5.55) } else { Vec3::new(x + 0.1, 0.02, zw - 0.5 - 0.2 * k as f32) };
            let a = Vec3::new(x, 0.98, zw - 0.15);
            let path: Vec<Vec3> = (0..=14)
                .map(|i| {
                    let t = i as f32 / 14.0;
                    let p = a.lerp(end, t);
                    Vec3::new(p.x, (p.y - 0.5 * (t * PI).sin()).max(0.012), p.z)
                })
                .collect();
            cables.tube(&path, 0.012, 8, false);
        }
        self.single(cables.build(), self.m.cable, Affine3A::IDENTITY, "charger cables", SEM_SERVICES)?;
        self.pallet_jack(at(Vec3::new(3.35, 0.0, 5.3)) * rot_y(PI * 0.97), false)?;
        self.old_pallets = true;
        for (x, n) in [(-4.6f32, 8), (-6.0, 5), (-7.4, 11)] {
            for i in 0..n {
                let t = at(Vec3::new(x + self.rng.range(&(-0.03..0.03)), i as f32 * PALLET_H, zw - 0.75 + self.rng.range(&(-0.03..0.03))))
                    * rot_y(FRAC_PI_2 + self.rng.range(&(-0.04..0.04)));
                self.pallet(t, &format!("empty stack {x}"))?;
            }
        }
        self.old_pallets = false;
        let roll = self.cached("film roll upright", |_| {
            let mut b = MeshBuilder::new();
            b.lathe(&[Vec2::new(0.025, 0.0), Vec2::new(0.065, 0.0), Vec2::new(0.065, 0.5), Vec2::new(0.025, 0.5)], 20, Affine3A::IDENTITY);
            b.build()
        })?;
        let mut stand = MeshBuilder::new();
        stand.add(&box_m(Vec3::new(5.0, 0.0, zw - 0.45), Vec3::new(6.2, 0.04, zw - 0.1)), Affine3A::IDENTITY);
        stand.add(&box_m(Vec3::new(5.0, 0.6, zw - 0.45), Vec3::new(6.2, 0.63, zw - 0.1)), Affine3A::IDENTITY);
        for x in [5.02, 6.16] {
            stand.add(&box_m(Vec3::new(x, 0.0, zw - 0.45), Vec3::new(x + 0.03, 1.2, zw - 0.42)), Affine3A::IDENTITY);
        }
        self.single(stand.build(), galv, Affine3A::IDENTITY, "film roll stand", SEM_CLUTTER)?;
        for (k, (x, y)) in [(5.2, 0.04), (5.4, 0.04), (5.6, 0.04), (5.95, 0.04), (5.3, 0.63), (5.75, 0.63)].into_iter().enumerate() {
            self.put(roll, self.m.wrap_bunched, at(Vec3::new(x, y, zw - 0.27)), format!("film roll {k}"), SEM_CLUTTER);
        }
        let bin = self.cached("bin", |_| bin_mesh())?;
        for (x, yaw) in [(-3.85f32, 0.1), (-3.2, -0.2)] {
            self.put(bin, self.m.cart_blue, at(Vec3::new(x, 0.0, zw - 0.5)) * rot_y(PI + yaw), "wheelie bin", SEM_CLUTTER);
        }
        let flat = self.mesh(carton_mesh(Vec3::new(0.7, 0.005, 0.55), 2, 0.0, 0))?;
        let mut rng = Rng::new(SEED ^ 0xBACC);
        for (k, (x, z)) in [(-1.2f32, 5.4f32), (1.8, 4.8), (-3.8, 4.9), (4.8, 5.2), (0.4, 6.1)].into_iter().enumerate() {
            let t = at(Vec3::new(x, 0.003, z)) * rot_y(rng.f32() * TAU);
            self.put(flat, self.m.cartons[rng.below(4)], t, format!("flattened carton near {k}"), SEM_CLUTTER);
        }
        Ok(())
    }

    fn wrapper(&mut self, base: Affine3A) -> rrender::Result<()> {
        let mut table = MeshBuilder::new();
        table.lathe(&[Vec2::new(0.0, 0.08), Vec2::new(0.78, 0.08), Vec2::new(0.8, 0.06), Vec2::new(0.8, 0.0)], 48, Affine3A::IDENTITY);
        table.rounded_box(Vec3::new(0.5, 0.06, 0.4), 0.01, 1, at(Vec3::new(-0.85, 0.03, -0.5)));
        let mut frame = MeshBuilder::new();
        let mast = Vec3::new(-1.0, 0.0, -0.6);
        frame.rounded_box(Vec3::new(0.2, 2.6, 0.2), 0.01, 1, at(Vec3::new(mast.x, 1.36, mast.z)));
        frame.rounded_box(Vec3::new(0.5, 0.12, 0.5), 0.01, 1, at(Vec3::new(mast.x, 0.06, mast.z)));
        frame.rounded_box(
            Vec3::new(0.42, 0.5, 0.32),
            0.02,
            2,
            Affine3A::from_rotation_translation(Quat::from_rotation_y(0.6), Vec3::new(mast.x + 0.22, 1.1, mast.z + 0.16)),
        );
        let mut panel = MeshBuilder::new();
        panel.rounded_box(Vec3::new(0.38, 0.55, 0.22), 0.015, 2, at(Vec3::new(mast.x - 0.05, 1.25, mast.z - 0.22)));
        let mut roll = MeshBuilder::new();
        roll.lathe(
            &[Vec2::new(0.03, 0.0), Vec2::new(0.065, 0.0), Vec2::new(0.065, 0.5), Vec2::new(0.03, 0.5)],
            20,
            at(Vec3::new(mast.x + 0.42, 0.85, mast.z + 0.38)),
        );
        self.single(table.build(), self.m.fork_black, base, "stretch wrapper turntable", SEM_VEHICLE)?;
        self.single(frame.build(), self.m.cart_blue, base, "stretch wrapper", SEM_VEHICLE)?;
        self.single(panel.build(), self.m.door, base, "stretch wrapper controls", SEM_VEHICLE)?;
        self.single(roll.build(), self.m.wrap_bunched, base, "stretch wrapper film", SEM_VEHICLE)?;
        let top = base * at(Vec3::new(0.0, 0.08, 0.0)) * rot_y(0.3);
        self.pallet(top, "on wrapper")?;
        self.cartons(top * at(Vec3::new(0.0, PALLET_H, 0.0)), 1.3, false, true, "on wrapper")?;
        let film = ribbon(&[Vec3::new(mast.x + 0.4, 1.1, mast.z + 0.42), Vec3::new(-0.35, 1.0, -0.25)], 0.45, Vec3::new(0.3, 0.0, -0.4));
        self.single(film, self.m.wrap, base, "stretch wrapper film web", SEM_WRAP)?;
        Ok(())
    }

    fn staging(&mut self) -> rrender::Result<()> {
        self.wrapper(at(Vec3::new(-0.95, 0.0, WALL_FAR + 3.75)) * rot_y(0.4))?;
        let mut rng = Rng::new(SEED ^ 0x57A6);
        for (d, &x) in AISLES.iter().enumerate() {
            let xd = x + 0.2;
            for row in 0..2 {
                for col in 0..2 {
                    if rng.chance(0.2) || (d == 1 && !(row == 1 && col == 0)) {
                        continue;
                    }
                    let z = WALL_FAR + 1.25 + row as f32 * 1.0 + rng.range(&(-0.08..0.08));
                    let px = xd + (col as f32 - 0.5) * 1.3 + rng.range(&(-0.06..0.06));
                    let base = at(Vec3::new(px, 0.0, z)) * rot_y(rng.range(&(-0.08..0.08)));
                    let name = format!("staging {d}-{row}-{col}");
                    self.pallet(base, &name)?;
                    let top = base * at(Vec3::new(0.0, PALLET_H, 0.0));
                    let h = rng.range(&(0.6..1.5));
                    self.cartons(top, h, false, rng.chance(0.6), &name)?;
                }
            }
        }
        let bin = self.cached("bin", |_| bin_mesh())?;
        let bin_mat = self.m.cart_blue;
        self.put(bin, bin_mat, at(Vec3::new(-10.6, 0.0, WALL_FAR + 0.55)) * rot_y(0.2), "wheelie bin", SEM_CLUTTER);
        self.put(bin, bin_mat, at(Vec3::new(9.9, 0.0, WALL_FAR + 0.5)) * rot_y(-0.1), "wheelie bin", SEM_CLUTTER);
        let cabinet = self.cached("cabinet", |_| rounded_box(Vec3::new(0.8, 1.2, 0.3), 0.01, 2))?;
        let door = self.m.door;
        self.put(cabinet, door, at(Vec3::new(-8.4, 1.6, WALL_FAR + 0.15)), "electrical cabinet", SEM_BUILDING);
        let hose = self.cached("hose reel", |_| {
            let mut b = MeshBuilder::new();
            b.rounded_box(Vec3::new(0.7, 0.7, 0.25), 0.01, 2, at(Vec3::new(0.0, 0.0, 0.0)));
            b.build()
        })?;
        let ext = self.m.extinguisher;
        self.put(hose, ext, at(Vec3::new(-9.6, 1.5, WALL_FAR + 0.13)), "fire hose cabinet", SEM_BUILDING);
        Ok(())
    }

    fn clutter(&mut self) -> rrender::Result<()> {
        let mut rng = Rng::new(SEED ^ 0xC1u64);
        {
            let (head, bristle, handle_mat, grip) = (self.m.broom_head, self.m.bristle, self.m.broom_handle, self.m.grip);
            let tilt = 0.245;
            let mut handle = MeshBuilder::new();
            handle.tube(&[Vec3::new(0.0, 0.1, 0.0), Vec3::new(0.0, 1.42, 0.0)], 0.013, 12, false);
            let mut cap = MeshBuilder::new();
            cap.add(&Mesh::cylinder(0.016, 0.06, 12), at(Vec3::new(0.0, 1.41, 0.0)));
            cap.rounded_box(Vec3::new(0.05, 0.03, 0.06), 0.01, 2, at(Vec3::new(0.0, 0.11, 0.0)));
            let mut h = MeshBuilder::new();
            h.rounded_box(Vec3::new(0.065, 0.045, 0.45), 0.012, 2, at(Vec3::new(0.0, 0.1, 0.0)));
            let mut br = MeshBuilder::new();
            for row in 0..3 {
                for k in 0..14 {
                    let z = -0.2 + k as f32 * 0.0308;
                    let x = -0.018 + row as f32 * 0.018;
                    let splay = (z * 3.0 + row as f32).sin() * 0.06;
                    let q = Quat::from_rotation_z(splay) * Quat::from_rotation_x((k as f32 * 1.7).sin() * 0.05);
                    br.rounded_box(
                        Vec3::new(0.014, 0.085, 0.022),
                        0.005,
                        1,
                        Affine3A::from_rotation_translation(q, Vec3::new(x, 0.0425 + 0.003, z)),
                    );
                }
            }
            let t = at(Vec3::new(-1.5 + 0.36, 0.0, -5.47)) * Affine3A::from_rotation_z(tilt) * rot_y(0.08);
            self.single(handle.build(), handle_mat, t, "broom", SEM_CLUTTER)?;
            self.single(cap.build(), grip, t, "broom", SEM_CLUTTER)?;
            self.single(h.build(), head, t, "broom", SEM_CLUTTER)?;
            self.single(br.build(), bristle, t, "broom", SEM_CLUTTER)?;
        }
        {
            let base = at(Vec3::new(1.0, 0.0, -14.0)) * rot_y(0.12);
            let mut deck = MeshBuilder::new();
            deck.rounded_box(Vec3::new(0.6, 0.035, 0.95), 0.01, 2, at(Vec3::new(0.0, 0.2, 0.0)));
            let mut metal = MeshBuilder::new();
            let handle =
                [Vec3::new(-0.27, 0.2, -0.45), Vec3::new(-0.27, 0.95, -0.47), Vec3::new(0.27, 0.95, -0.47), Vec3::new(0.27, 0.2, -0.45)];
            metal.tube(&handle, 0.014, 10, false);
            let mut wheels = MeshBuilder::new();
            for (x, z) in [(-0.24, -0.38), (0.24, -0.38), (-0.24, 0.38), (0.24, 0.38)] {
                metal.rounded_box(Vec3::new(0.04, 0.07, 0.06), 0.005, 1, at(Vec3::new(x, 0.145, z)));
                wheels.add(&tire_mesh(0.05, 0.035, 0.02), at(Vec3::new(x, 0.05, z)));
            }
            self.single(deck.build(), self.m.cart_blue, base, "platform cart", SEM_CLUTTER)?;
            self.single(metal.build(), self.m.galv, base, "platform cart", SEM_CLUTTER)?;
            self.single(wheels.build(), self.m.tire_rubber, base, "platform cart", SEM_CLUTTER)?;
            let c1 = self.carton_id(1, 1, 0)?;
            let c2 = self.carton_id(6, 2, 1)?;
            let c3 = self.carton_id(3, 0, 2)?;
            let y = 0.2175;
            self.put(c1, self.m.cartons[0], base * at(Vec3::new(0.0, y + 0.15, 0.2)) * rot_y(1.57), "carton on cart", SEM_CARTON);
            self.put(c2, self.m.cartons[3], base * at(Vec3::new(0.05, y + 0.125, -0.22)) * rot_y(0.1), "carton on cart", SEM_CARTON);
            self.put(c3, self.m.cartons[1], base * at(Vec3::new(-0.02, y + 0.3 + 0.11, 0.18)) * rot_y(1.4), "carton on cart", SEM_CARTON);
        }
        let flat = self.mesh(carton_mesh(Vec3::new(0.78, 0.005, 0.62), 3, 0.0, 0))?;
        let spots = [(-0.9, 1.2), (1.1, -4.0), (-1.0, -6.6), (0.6, -21.0), (-1.2, -25.5), (4.6, -3.0), (-6.0, -10.0), (0.9, 3.0)];
        for (k, &(x, z)) in spots.iter().enumerate() {
            let n = 1 + rng.below(3);
            for i in 0..n {
                let t = at(Vec3::new(x + rng.range(&(-0.2..0.2)), 0.003 + i as f32 * 0.0052, z + rng.range(&(-0.2..0.2))))
                    * rot_y(rng.f32() * TAU);
                self.put(flat, self.m.cartons[rng.below(4)], t, format!("flattened carton {k}"), SEM_CLUTTER);
            }
        }
        let fallen = self.carton_id(4, 1, 1)?;
        self.put(
            fallen,
            self.m.cartons[2],
            at(Vec3::new(-0.95, (0.2667 - CARTON_GAP) * 0.5, -9.4)) * rot_y(0.7) * Affine3A::from_rotation_x(FRAC_PI_2),
            "fallen carton",
            SEM_CARTON,
        );
        let board = self.cached("loose board", |rng| {
            let mut m = rounded_box(Vec3::new(0.62, 0.022, 0.1), 0.004, 1);
            let off = rng.f32();
            for i in 0..m.positions.len() {
                let p = m.positions[i];
                m.uvs[i] = Vec2::new(p.x + off, p.y + p.z);
            }
            m
        })?;
        for (x, z, yaw) in [(-0.7, -1.8, 0.4), (-0.55, -1.7, 2.0), (1.15, -17.0, 1.2), (-5.9, -6.0, 0.3), (0.4, 1.9, 2.6)] {
            self.put(board, self.m.woods[2], at(Vec3::new(x, 0.011, z)) * rot_y(yaw), "broken pallet board", SEM_CLUTTER);
        }
        let film = self.cached("film scrap", |rng| {
            let mut m = Mesh::uv_sphere(0.16, 24, 12);
            for p in &mut m.positions {
                let n = noise::noise2(Vec2::new(p.x * 20.0 + p.y * 7.0, p.z * 20.0), 3);
                *p *= Vec3::new(1.0 + 0.5 * n, 0.35 + 0.3 * n, 0.8 + 0.4 * n);
                p.y = p.y.max(-0.02) + 0.02;
                let _ = rng;
            }
            m.compute_normals();
            m
        })?;
        for (x, z) in [(-1.15, -0.8), (0.9, -12.5), (-5.0, -1.0)] {
            self.put(film, self.m.wrap, at(Vec3::new(x, 0.0, z)) * rot_y(rng.f32() * TAU), "stretch film scrap", SEM_CLUTTER);
        }
        let offcut = self.cached("strap offcut", |rng| {
            let path: Vec<Vec3> = (0..=30)
                .map(|i| {
                    let t = i as f32 / 30.0;
                    Vec3::new(t * 1.1, 0.0026, 0.15 * (t * 7.0 + rng.f32() * 0.3).sin() + 0.08 * (t * 13.0).sin())
                })
                .collect();
            ribbon(&path, 0.012, Vec3::Y)
        })?;
        for (x, z, yaw) in [(-0.3, -3.2, 0.3), (0.7, -7.5, 2.0), (-0.9, -18.0, 1.0)] {
            self.put(offcut, self.m.strap, at(Vec3::new(x, 0.0, z)) * rot_y(yaw), "strap offcut", SEM_CLUTTER);
        }
        {
            let roll = self.cached("film roll", |_| {
                let mut b = MeshBuilder::new();
                b.lathe(
                    &[
                        Vec2::new(0.025, -0.25),
                        Vec2::new(0.06, -0.25),
                        Vec2::new(0.065, -0.24),
                        Vec2::new(0.065, 0.24),
                        Vec2::new(0.06, 0.25),
                        Vec2::new(0.025, 0.25),
                    ],
                    24,
                    Affine3A::IDENTITY,
                );
                b.build()
            })?;
            self.put(
                roll,
                self.m.wrap,
                at(Vec3::new(1.08, 0.065, -4.3)) * rot_y(0.5) * Affine3A::from_rotation_z(FRAC_PI_2),
                "stretch film roll",
                SEM_CLUTTER,
            );
            let core = self.cached("film core", |_| {
                let mut b = MeshBuilder::new();
                b.lathe(
                    &[
                        Vec2::new(0.022, -0.26),
                        Vec2::new(0.027, -0.26),
                        Vec2::new(0.027, 0.26),
                        Vec2::new(0.022, 0.26),
                        Vec2::new(0.022, -0.26),
                    ],
                    16,
                    Affine3A::IDENTITY,
                );
                b.build()
            })?;
            self.put(
                core,
                self.m.cartons[3],
                at(Vec3::new(1.08, 0.065, -4.3)) * rot_y(0.5) * Affine3A::from_rotation_z(FRAC_PI_2),
                "film roll core",
                SEM_CLUTTER,
            );
            let gun = self.cached("tape gun", |_| {
                let mut b = MeshBuilder::new();
                b.rounded_box(Vec3::new(0.19, 0.01, 0.07), 0.004, 2, at(Vec3::new(0.0, 0.005, 0.0)));
                b.rounded_box(Vec3::new(0.04, 0.026, 0.05), 0.006, 2, at(Vec3::new(0.095, 0.018, 0.02)));
                b.add(&Mesh::cylinder(0.02, 0.06, 16), at(Vec3::new(0.02, 0.04, 0.0)));
                b.build()
            })?;
            let grip = self.cached("tape gun grip", |_| {
                let mut b = MeshBuilder::new();
                b.rounded_box(
                    Vec3::new(0.034, 0.03, 0.12),
                    0.012,
                    3,
                    Affine3A::from_rotation_translation(Quat::from_rotation_y(0.35), Vec3::new(-0.07, 0.016, -0.085)),
                );
                b.build()
            })?;
            let blade = self.cached("tape gun blade", |_| {
                let mut b = MeshBuilder::new();
                b.cuboid(Vec3::new(0.113, 0.01, 0.0), Vec3::new(0.116, 0.062, 0.06));
                for k in 0..10 {
                    let z = 0.003 + k as f32 * 0.0058;
                    b.add(
                        &Mesh::cuboid(Vec3::new(0.003, 0.004, 0.004)),
                        at(Vec3::new(0.1145, 0.064, z)) * Affine3A::from_rotation_x(PI / 4.0),
                    );
                }
                b.build()
            })?;
            let tape_roll = self.cached("tape roll", |_| {
                let mut b = MeshBuilder::new();
                b.lathe(
                    &[Vec2::new(0.038, 0.0), Vec2::new(0.055, 0.0), Vec2::new(0.055, 0.05), Vec2::new(0.038, 0.05), Vec2::new(0.038, 0.0)],
                    24,
                    Affine3A::IDENTITY,
                );
                b.build()
            })?;
            let tail = self.cached("tape tail", |_| {
                let path = [
                    Vec3::new(0.11, 0.0012, 0.03),
                    Vec3::new(0.15, 0.0012, 0.05),
                    Vec3::new(0.19, 0.0012, 0.06),
                    Vec3::new(0.23, 0.0012, 0.085),
                ];
                let mut b = MeshBuilder::new();
                b.add(&ribbon(&path, 0.048, Vec3::Y), Affine3A::IDENTITY);
                b.add(
                    &quad_uv(
                        Vec3::new(0.075, 0.012, 0.03),
                        Vec3::new(0.035, -0.011, 0.0),
                        Vec3::new(0.0, 0.05, 0.0),
                        Vec2::ZERO,
                        Vec2::ONE,
                    ),
                    Affine3A::IDENTITY,
                );
                b.build()
            })?;
            let tape_mat = self.scene.add_material(Material::plastic(linear([0.78, 0.62, 0.38]), 0.3));
            let gt = at(Vec3::new(-0.62, 0.0, -5.3)) * rot_y(2.2);
            self.put(gun, self.m.jack_red, gt, "tape gun", SEM_CLUTTER);
            self.put(grip, self.m.grip, gt, "tape gun grip", SEM_CLUTTER);
            self.put(blade, self.m.gun_metal, gt, "tape gun blade", SEM_CLUTTER);
            self.put(tape_roll, tape_mat, gt * at(Vec3::new(0.02, 0.012, 0.0)), "tape roll", SEM_CLUTTER);
            self.put(tail, tape_mat, gt, "tape tail", SEM_CLUTTER);
            let glove = self.cached("glove", |_| {
                let mut b = MeshBuilder::new();
                b.rounded_box(Vec3::new(0.11, 0.025, 0.12), 0.012, 2, at(Vec3::new(0.0, 0.0125, 0.0)));
                for k in 0..4 {
                    b.rounded_box(
                        Vec3::new(0.022, 0.02, 0.08),
                        0.01,
                        2,
                        Affine3A::from_rotation_translation(
                            Quat::from_rotation_y(0.15 * (k as f32 - 1.5)),
                            Vec3::new(-0.04 + k as f32 * 0.026, 0.01, 0.09),
                        ),
                    );
                }
                b.rounded_box(
                    Vec3::new(0.025, 0.02, 0.07),
                    0.01,
                    2,
                    Affine3A::from_rotation_translation(Quat::from_rotation_y(-0.9), Vec3::new(0.07, 0.01, 0.02)),
                );
                b.build()
            })?;
            let glove_mat = self.scene.add_material(Material::plastic(linear([0.55, 0.55, 0.5]), 0.9).with_finish(grime_noise(0.6, 0.05)));
            self.put(glove, glove_mat, at(Vec3::new(0.35, 0.0, -6.4)) * rot_y(0.7), "work glove", SEM_CLUTTER);
            self.put(glove, glove_mat, at(Vec3::new(0.5, 0.0, -6.55)) * rot_y(2.9), "work glove", SEM_CLUTTER);
            let paper = self.cached("paper", |_| Mesh::cuboid(Vec3::new(0.21, 0.0008, 0.297)))?;
            self.put(paper, self.m.sheet, at(Vec3::new(-0.15, 0.003, -4.9)) * rot_y(0.4), "dropped pallet sheet", SEM_CLUTTER);
            let scrap = self.mesh(carton_mesh(Vec3::new(0.24, 0.004, 0.17), 0, 0.0, 0))?;
            for (x, z, yaw) in [(0.75, -4.6, 0.3), (-0.95, -7.4, 1.9), (0.2, -9.8, 0.8), (-0.4, -15.0, 2.4)] {
                self.put(scrap, self.m.cartons[rng.below(4)], at(Vec3::new(x, 0.0025, z)) * rot_y(yaw), "cardboard scrap", SEM_CLUTTER);
            }
        }
        self.extinguisher(at(Vec3::new(-2.05, 0.75, UPRIGHT_W * 0.5 + 0.1)))?;
        Ok(())
    }

    fn extinguisher(&mut self, t: Affine3A) -> rrender::Result<()> {
        let body = self.cached("extinguisher", |_| {
            let mut b = MeshBuilder::new();
            b.lathe(
                &[
                    Vec2::new(0.0, 0.0),
                    Vec2::new(0.075, 0.0),
                    Vec2::new(0.08, 0.02),
                    Vec2::new(0.08, 0.5),
                    Vec2::new(0.06, 0.56),
                    Vec2::new(0.02, 0.58),
                    Vec2::new(0.0, 0.58),
                ],
                24,
                Affine3A::IDENTITY,
            );
            b.build()
        })?;
        let parts = self.cached("extinguisher parts", |_| {
            let mut d = MeshBuilder::new();
            d.rounded_box(Vec3::new(0.04, 0.05, 0.1), 0.01, 1, at(Vec3::new(0.0, 0.62, 0.0)));
            d.tube(
                &[Vec3::new(0.0, 0.6, 0.04), Vec3::new(0.05, 0.55, 0.09), Vec3::new(0.09, 0.3, 0.09), Vec3::new(0.085, 0.18, 0.08)],
                0.008,
                6,
                false,
            );
            d.rounded_box(Vec3::new(0.12, 0.04, 0.02), 0.005, 1, at(Vec3::new(0.0, 0.48, -0.09)));
            d.build()
        })?;
        self.put(body, self.m.extinguisher, t, "fire extinguisher", SEM_CLUTTER);
        self.put(parts, self.m.grip, t, "fire extinguisher", SEM_CLUTTER);
        Ok(())
    }
}

const BRACES: usize = 7;

fn brace_ends(k: usize) -> (Vec3, Vec3) {
    let (xa, xb) = (UPRIGHT_D - 0.03, DEPTH - UPRIGHT_D + 0.03);
    let (y0, y1) = (0.15, RACK_H - 0.12);
    let n = BRACES as f32;
    let (ya, yb) = (y0 + (y1 - y0) * k as f32 / n, y0 + (y1 - y0) * (k + 1) as f32 / n);
    if k.is_multiple_of(2) { (Vec3::new(xa, ya, 0.0), Vec3::new(xb, yb, 0.0)) } else { (Vec3::new(xb, ya, 0.0), Vec3::new(xa, yb, 0.0)) }
}

fn frame_mesh(solid: f32, dent: f32, replaced: Option<usize>) -> Mesh {
    let outline = upright_outline();
    let up = mesh::extrude(&outline, RACK_H - 0.01);
    let mut b = MeshBuilder::new();
    if dent > 0.0 {
        let offset = |y: f32| {
            let t = ((y - 0.5) / 0.17).clamp(-1.0, 1.0);
            let k = 0.5 * (1.0 + (PI * t).cos());
            Vec3::new(dent, 0.0, dent * 0.35) * k
        };
        let mut ys = vec![0.01];
        let mut y = 0.31;
        while y < 0.72 {
            ys.push(y);
            y += SLOT_PERIOD;
        }
        ys.push(RACK_H);
        for w in ys.windows(2) {
            let (ya, yb) = (w[0], w[1]);
            let (da, db) = (offset(ya), offset(yb));
            let seg = mesh::extrude(&outline, yb - ya);
            let shear = (db - da) / (yb - ya);
            b.add(
                &seg,
                Affine3A::from_cols(Vec3::X.into(), Vec3::new(shear.x, 1.0, shear.z).into(), Vec3::Z.into(), (da + Vec3::Y * ya).into()),
            );
        }
    } else {
        b.add(&up, at(Vec3::new(0.0, 0.01, 0.0)));
    }
    b.add(&up, at(Vec3::new(DEPTH, 0.01, 0.0)) * rot_y(PI));
    let mut extra = MeshBuilder::new();
    let (xa, xb) = (UPRIGHT_D - 0.03, DEPTH - UPRIGHT_D + 0.03);
    let bs = Vec2::new(0.028, 0.034);
    for y in [0.15, RACK_H - 0.12] {
        strut(&mut extra, Vec3::new(xa, y, 0.0), Vec3::new(xb, y, 0.0), bs, 0.003);
    }
    for k in 0..BRACES {
        if replaced == Some(k) {
            continue;
        }
        let (p, q) = brace_ends(k);
        if dent > 0.0 && k == 0 {
            let mid = p.lerp(q, 0.35) + Vec3::new(0.0, 0.0, 0.035);
            strut(&mut extra, p, mid, bs, 0.003);
            strut(&mut extra, mid, q, bs, 0.003);
        } else {
            strut(&mut extra, p, q, bs, 0.003);
        }
    }
    for x in [0.0375, DEPTH - 0.0375] {
        extra.rounded_box(Vec3::new(0.13, 0.01, 0.15), 0.002, 1, at(Vec3::new(x, 0.005, 0.0)));
        for dz in [-0.055, 0.055] {
            extra.add(&Mesh::cylinder(0.008, 0.03, 8), at(Vec3::new(x, 0.025, dz)));
            extra.add(&Mesh::cylinder(0.014, 0.006, 6), at(Vec3::new(x, 0.013, dz)));
        }
    }
    let mut e = extra.build();
    for uv in &mut e.uvs {
        *uv = Vec2::new(solid, 0.3 * SLOT_PERIOD);
    }
    b.add(&e, Affine3A::IDENTITY);
    b.build()
}

fn beam_mesh(variant: usize, (perimeter, paint_u): (f32, f32)) -> Mesh {
    let mut body = mesh::extrude(&ccw(beam_profile()), BAY);
    for uv in &mut body.uvs {
        uv.y += variant as f32 * BAY;
    }
    let mut b = MeshBuilder::new();
    b.add(&body, at(Vec3::new(0.0, 0.0, BAY * 0.5)) * Affine3A::from_rotation_x(-FRAC_PI_2));
    let mut plates = MeshBuilder::new();
    for s in [-1.0f32, 1.0] {
        let zc = s * (BAY * 0.5 + 0.02);
        plates.rounded_box(Vec3::new(0.004, 0.2, 0.04), 0.001, 1, at(Vec3::new(-0.002, BEAM_H * 0.5, zc)));
        plates.rounded_box(Vec3::new(0.05, 0.2, 0.004), 0.001, 1, at(Vec3::new(0.025, BEAM_H * 0.5, s * (BAY * 0.5 - 0.002))));
        plates.add(&Mesh::cylinder(0.005, 0.012, 8), at(Vec3::new(-0.008, BEAM_H + 0.03, zc)) * Affine3A::from_rotation_z(FRAC_PI_2));
    }
    let mut p = plates.build();
    p.uvs.fill(Vec2::new(paint_u * perimeter, 0.5));
    b.add(&p, Affine3A::IDENTITY);
    b.build()
}

fn deck_mesh() -> Mesh {
    let (w, l) = (BAY * 0.5 - 0.01, DEPTH);
    let mut m = Mesh::new(
        vec![Vec3::new(0.0, 0.003, -w * 0.5), Vec3::new(0.0, 0.003, w * 0.5), Vec3::new(l, 0.003, w * 0.5), Vec3::new(l, 0.003, -w * 0.5)],
        vec![0, 1, 2, 0, 2, 3],
    )
    .with_uvs(vec![Vec2::new(0.0, -w * 0.5), Vec2::new(0.0, w * 0.5), Vec2::new(l, w * 0.5), Vec2::new(l, -w * 0.5)]);
    if m.normals[0].y < 0.0 {
        m.indices = vec![0, 2, 1, 0, 3, 2];
        m.compute_normals();
    }
    let mut b = MeshBuilder::new();
    b.add(&m, Affine3A::IDENTITY);
    let mut ch = MeshBuilder::new();
    for z in [-w * 0.35, 0.0, w * 0.35] {
        ch.add(&box_m(Vec3::new(0.05, -0.035, z - 0.02), Vec3::new(l - 0.05, 0.0, z + 0.02)), Affine3A::IDENTITY);
    }
    for x in [-0.004, l] {
        ch.add(&box_m(Vec3::new(x, -0.03, -w * 0.5), Vec3::new(x + 0.004, 0.004, w * 0.5)), Affine3A::IDENTITY);
    }
    let mut c = ch.build();
    c.uvs.fill(Vec2::ZERO);
    b.add(&c, Affine3A::IDENTITY);
    b.build()
}

fn guard_mesh() -> Mesh {
    let t = 0.006;
    let (x0, x1, w) = (-0.03, 0.06, 0.07);
    let outline: Vec<Vec2> = [(x1, -w), (x0, -w), (x0, w), (x1, w), (x1, w - t), (x0 + t, w - t), (x0 + t, -w + t), (x1, -w + t)]
        .map(|(a, b)| Vec2::new(a, b))
        .to_vec();
    let mut b = MeshBuilder::new();
    b.add(&mesh::extrude(&outline, 0.4), at(Vec3::new(0.0, 0.012, 0.0)));
    b.build()
}

fn end_barrier_mesh() -> Mesh {
    let mut b = MeshBuilder::new();
    for x in [-0.5, 0.5] {
        b.rounded_box(Vec3::new(0.1, 0.4, 0.1), 0.01, 2, at(Vec3::new(x, 0.2, 0.0)));
        b.cuboid(Vec3::new(x - 0.08, 0.0, -0.08), Vec3::new(x + 0.08, 0.01, 0.08));
    }
    b.rounded_box(Vec3::new(1.2, 0.15, 0.1), 0.02, 2, at(Vec3::new(0.0, 0.32, 0.0)));
    let mut m = b.build();
    for i in 0..m.positions.len() {
        let p = m.positions[i];
        m.uvs[i] = Vec2::new(p.x * 0.8, p.y * 2.0);
    }
    m
}

fn sign_board_mesh() -> Mesh {
    let mut m = Mesh::cuboid(Vec3::new(1.5, 0.5, 0.03));
    for i in 0..m.positions.len() {
        if m.normals[i].z < -0.5 {
            m.uvs[i].x = 1.0 - m.uvs[i].x;
        } else if m.normals[i].z.abs() < 0.5 {
            m.uvs[i] = Vec2::new(0.01, 0.01);
        }
    }
    m
}

fn truss_mesh() -> Mesh {
    let mut b = MeshBuilder::new();
    let (x0, x1) = (-WALL_X, WALL_X);
    let (yb, yt) = (CHORD_Y, CHORD_Y + 1.1);
    b.rounded_box(Vec3::new(x1 - x0, 0.12, 0.12), 0.006, 1, at(Vec3::new(0.0, yb, 0.0)));
    b.rounded_box(Vec3::new(x1 - x0, 0.12, 0.12), 0.006, 1, at(Vec3::new(0.0, yt, 0.0)));
    let n = 16;
    let dx = (x1 - x0) / n as f32;
    for i in 0..=n {
        let x = x0 + i as f32 * dx;
        b.rounded_box(Vec3::new(0.08, yt - yb - 0.12, 0.08), 0.004, 1, at(Vec3::new(x, (yb + yt) * 0.5, 0.0)));
    }
    for i in 0..n {
        let (xa, xb) = (x0 + i as f32 * dx, x0 + (i + 1) as f32 * dx);
        let (p, q) = if (xa + xb) * 0.5 < 0.0 {
            (Vec3::new(xa, yt - 0.06, 0.0), Vec3::new(xb, yb + 0.06, 0.0))
        } else {
            (Vec3::new(xa, yb + 0.06, 0.0), Vec3::new(xb, yt - 0.06, 0.0))
        };
        strut(&mut b, p, q, Vec2::new(0.07, 0.07), 0.004);
        b.cuboid(Vec3::new(xa - 0.12, yb - 0.05, -0.005), Vec3::new(xa + 0.12, yb + 0.12, 0.005));
    }
    b.build()
}

fn corrugated_deck(rects: &[(Vec2, Vec2)]) -> Mesh {
    let period = 0.25;
    let prof = |z: f32| {
        let t = z.rem_euclid(period) / period;
        let h = if t < 0.32 {
            0.0
        } else if t < 0.44 {
            (t - 0.32) / 0.12
        } else if t < 0.88 {
            1.0
        } else {
            1.0 - (t - 0.88) / 0.12
        };
        DECK_Y + 0.04 * h
    };
    let mut pos = Vec::new();
    let mut uvs = Vec::new();
    let mut idx = Vec::new();
    for (a, b) in rects {
        let mut zs = vec![a.y];
        let k0 = (a.y / period).floor() as i32;
        let k1 = (b.y / period).ceil() as i32;
        for k in k0..=k1 {
            for t in [0.32, 0.44, 0.88, 1.0] {
                let z = (k as f32 + t) * period;
                if z > a.y && z < b.y {
                    zs.push(z);
                }
            }
        }
        zs.push(b.y);
        zs.sort_by(f32::total_cmp);
        for w in zs.windows(2) {
            let base = pos.len() as u32;
            for &z in &[w[0], w[1]] {
                for &x in &[a.x, b.x] {
                    pos.push(Vec3::new(x, prof(z.clamp(w[0] + 1e-4, w[1] - 1e-4).min(z)), z));
                    uvs.push(Vec2::new(x, z));
                }
            }
            idx.extend([base, base + 1, base + 3, base, base + 3, base + 2]);
        }
    }
    for p in &mut pos {
        p.y = prof(p.z);
    }
    let mut m = Mesh::new(pos, idx).with_uvs(uvs);
    if m.normals.iter().map(|n| n.y).sum::<f32>() > 0.0 {
        for t in m.indices.as_chunks_mut::<3>().0 {
            t.swap(1, 2);
        }
        m.compute_normals();
    }
    m
}

fn fixture_mesh() -> Mesh {
    let mut b = MeshBuilder::new();
    let profile =
        [(0.148, 0.0), (0.165, 0.0), (0.172, 0.012), (0.17, 0.03), (0.09, 0.06), (0.07, 0.1), (0.07, 0.16), (0.03, 0.17), (0.0, 0.17)]
            .map(|(a, c)| Vec2::new(a, c));
    b.lathe(&profile, 40, Affine3A::IDENTITY);
    for k in 0..24 {
        let a = TAU * k as f32 / 24.0;
        b.rounded_box(
            Vec3::new(0.09, 0.05, 0.004),
            0.001,
            1,
            Affine3A::from_rotation_translation(Quat::from_rotation_y(a), Quat::from_rotation_y(a) * Vec3::new(0.12, 0.06, 0.0)),
        );
    }
    b.add(&Mesh::cylinder(0.012, 0.05, 10), at(Vec3::new(0.0, 0.195, 0.0)));
    b.tube(
        &(0..16)
            .map(|k| Vec3::new(0.0, 0.235 + 0.02 * (TAU * k as f32 / 16.0).sin(), 0.02 * (TAU * k as f32 / 16.0).cos()))
            .collect::<Vec<_>>(),
        0.004,
        6,
        true,
    );
    b.build()
}

pub fn build(assets: &Path, width: u32, height: u32) -> rrender::Result<(Scene, Camera)> {
    let mut scene = Scene::new();
    let m = make_materials(&mut scene, assets)?;
    let mut b = Builder {
        scene,
        m,
        rng: Rng::new(SEED),
        cartons: HashMap::new(),
        wraps: HashMap::new(),
        pallets: Vec::new(),
        cache: HashMap::new(),
        level: 0,
        force_torn: false,
        family: None,
        messy: false,
        old_pallets: false,
    };
    b.building()?;
    b.far_wall()?;
    b.racks()?;
    b.services()?;
    b.floor_marks()?;
    b.debris()?;
    b.forklift(at(Vec3::new(FORKLIFT.x, 0.0, FORKLIFT.y)) * rot_y(FORKLIFT_YAW))?;
    b.pallet_jack(at(Vec3::new(0.95, 0.0, 1.4)) * rot_y(2.6), true)?;
    b.clutter()?;
    b.staging()?;
    b.near_wall()?;
    let mut scene = b.scene;

    let to_sun = Vec3::new(0.03, 0.75, -0.66).normalize();
    scene.add_light(Light::Directional { direction: -to_sun, color: Vec3::new(1.0, 0.9, 0.78), irradiance: 50.0, angular_radius: 0.0047 });
    scene.set_environment(Environment::Hdri { image: Arc::new(sky(1024, to_sun, 0.0)), intensity: 1.8, rotation: 0.0 });

    let eye = Vec3::new(-0.25, 1.45, -0.5);
    let dir = (Vec3::new(0.1, 2.35, -12.0) - eye).normalize();
    let camera = Camera::look_at(eye, eye + dir * 3.6, Vec3::Y, 0.95, width, height);
    Ok((scene, camera))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn carton_print_reads_correctly_on_every_face() {
        let size = Vec3::new(0.588, 0.4, 0.388);
        for print in 0..PRINTS.len() {
            for crush in [0.0, 0.006, 0.03] {
                let m = carton_mesh(size, print, crush, 3);
                for dir in [Vec3::X, Vec3::NEG_X, Vec3::Z, Vec3::NEG_Z] {
                    let side: Vec<(Vec3, Vec2)> = m
                        .positions
                        .iter()
                        .zip(&m.uvs)
                        .zip(&m.normals)
                        .filter(|((p, _), n)| n.dot(dir) > 0.99 && p.dot(dir) > size.dot(dir.abs()) * 0.45)
                        .map(|((p, uv), _)| (*p, *uv))
                        .collect();
                    assert!(side.len() >= 4, "print {print} side {dir:?}");
                    let right = Vec3::Y.cross(dir);
                    for (a, ua) in &side {
                        for (b, ub) in &side {
                            let (dr, dy) = ((*b - *a).dot(right), b.y - a.y);
                            if dr > 0.05 {
                                assert!(ub.x >= ua.x, "print {print} crush {crush} side {dir:?}: text mirrored");
                            }
                            if dy > 0.05 {
                                assert!(ub.y <= ua.y, "print {print} crush {crush} side {dir:?}: text upside down");
                            }
                        }
                    }
                }
            }
        }
        let open = open_carton_mesh(size, &mut Rng::new(1));
        for uv in &open.uvs {
            assert_eq!(((uv.x * 4.0) as u32, (uv.y * 4.0) as u32), OPEN_CELL, "open carton samples a printed cell");
        }
    }

    #[test]
    fn carton_faces_map_to_their_atlas_cells() {
        let m = carton_mesh(Vec3::new(0.588, 0.4, 0.388), 1, 0.0, 0);
        let Print { top, x: side_x, z: side_z, z_back, .. } = PRINTS[1];
        for (i, (&n, &uv)) in m.normals.iter().zip(&m.uvs).enumerate() {
            if n.abs().max_element() < 0.99 || i % 7 != 0 {
                continue;
            }
            let cell = ((uv.x * 4.0) as u32, (uv.y * 4.0) as u32);
            let expected = if n.y > 0.99 {
                top
            } else if n.y < -0.99 {
                (2, 0)
            } else if n.x.abs() > 0.99 {
                side_x
            } else if n.z > 0.0 {
                side_z
            } else {
                z_back
            };
            assert_eq!(cell, expected, "normal {n:?}");
        }
    }
}
