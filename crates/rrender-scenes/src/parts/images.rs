use std::f32::consts::{PI, TAU};

use glam::{Vec2, Vec3, Vec4};
use rrender_model::Texture;

use super::materials::srgb;
use super::noise::{fbm2, hash, noise2, pfbm, pnoise, smooth};

pub const PALETTES: &[[Vec3; 5]] = &[
    [
        Vec3::new(0.78, 0.72, 0.6),
        Vec3::new(0.55, 0.12, 0.05),
        Vec3::new(0.05, 0.1, 0.22),
        Vec3::new(0.7, 0.45, 0.08),
        Vec3::new(0.1, 0.1, 0.1),
    ],
    [
        Vec3::new(0.85, 0.84, 0.8),
        Vec3::new(0.03, 0.2, 0.25),
        Vec3::new(0.6, 0.3, 0.25),
        Vec3::new(0.2, 0.35, 0.18),
        Vec3::new(0.85, 0.6, 0.35),
    ],
    [
        Vec3::new(0.12, 0.13, 0.16),
        Vec3::new(0.8, 0.5, 0.1),
        Vec3::new(0.7, 0.7, 0.66),
        Vec3::new(0.3, 0.05, 0.08),
        Vec3::new(0.2, 0.4, 0.6),
    ],
    [
        Vec3::new(0.6, 0.66, 0.7),
        Vec3::new(0.9, 0.85, 0.75),
        Vec3::new(0.08, 0.15, 0.3),
        Vec3::new(0.6, 0.2, 0.1),
        Vec3::new(0.25, 0.25, 0.22),
    ],
    [
        Vec3::new(0.9, 0.55, 0.45),
        Vec3::new(0.95, 0.85, 0.6),
        Vec3::new(0.2, 0.08, 0.2),
        Vec3::new(0.1, 0.45, 0.4),
        Vec3::new(0.98, 0.95, 0.9),
    ],
    [
        Vec3::new(0.3, 0.42, 0.25),
        Vec3::new(0.85, 0.8, 0.65),
        Vec3::new(0.5, 0.25, 0.1),
        Vec3::new(0.08, 0.08, 0.06),
        Vec3::new(0.75, 0.6, 0.2),
    ],
];

pub fn palette(seed: u32) -> [Vec3; 5] {
    PALETTES[(hash(seed as i32, 7, 3) * PALETTES.len() as f32) as usize % PALETTES.len()]
}

fn h(seed: u32, k: i32) -> f32 {
    hash(seed as i32, k, 11)
}

pub const ART_KINDS: u32 = 6;

pub fn art(seed: u32, aspect: f32) -> Texture {
    let (w, hgt) = if aspect >= 1.0 { (384, (384.0 / aspect) as u32) } else { ((384.0 * aspect) as u32, 384) };
    let p = palette(seed);
    let kind = seed % ART_KINDS;
    texture(w.max(16), hgt.max(16), |u, v| {
        let grain = 0.94 + 0.08 * noise2(Vec2::new(u, v) * 220.0, seed);
        let brush = fbm2(Vec2::new(u * 40.0, v * 9.0), 3, seed) - 0.5;
        let c = match kind {
            0 => {
                let split = 0.35 + 0.3 * h(seed, 1);
                let edge = |x: f32| smooth(-0.02, 0.02, x + brush * 0.03);
                let inset = smooth(0.03, 0.07, u.min(1.0 - u)) * smooth(0.03, 0.07, v.min(1.0 - v));
                let field = p[1].lerp(p[2], edge(v - split));
                p[0].lerp(field, inset) * (1.0 + 0.2 * brush)
            }
            1 => {
                let mut c = p[0];
                for k in 0..5 {
                    let center = Vec2::new(h(seed, 10 + k), h(seed, 20 + k));
                    let r = 0.1 + 0.25 * h(seed, 30 + k);
                    let q = Vec2::new(u * aspect.max(1.0), v / aspect.min(1.0));
                    let inside = if k % 2 == 0 {
                        q.distance(center * Vec2::new(aspect.max(1.0), 1.0 / aspect.min(1.0))) < r
                    } else {
                        (u - center.x).abs() < r * 0.6 && (v - center.y).abs() < r
                    };
                    if inside {
                        c = p[1 + (k as usize % 4)];
                    }
                }
                c * grain
            }
            2 => {
                let y = v + brush * 0.02;
                let mut c = p[0].lerp(p[4] * 0.6 + Vec3::splat(0.2), smooth(0.0, 0.5, y));
                for k in 0..3 {
                    let base = 0.45 + 0.12 * k as f32;
                    let top = base
                        + 0.06 * (u * (1.5 + k as f32) * TAU + h(seed, k) * 6.0).sin()
                        + 0.03 * fbm2(Vec2::new(u * 6.0, k as f32), 3, seed);
                    if y > top {
                        c = p[1 + k as usize] * (0.5 + 0.2 * k as f32) * (0.9 + 0.3 * brush);
                    }
                }
                c
            }
            3 => {
                let paper = Vec3::new(0.78, 0.74, 0.64) * (0.97 + 0.05 * fbm2(Vec2::new(u, v) * 30.0, 2, seed));
                let (x, y) = ((u - 0.5) * 1.4, (v - 0.55) * 1.2);
                let along = y + 0.3;
                let width = 0.22 * (along.clamp(0.0, 0.75) * PI / 0.75).sin().powf(0.8);
                let off = x - 0.03 * (along * 3.0 + seed as f32).sin();
                let inside = (0.0..0.75).contains(&along) && off.abs() < width;
                let vein = inside && ((along - off.abs() * 0.8) * 22.0).fract() < 0.08;
                if (off.abs() < 0.006 && (-0.15..0.75).contains(&along)) || vein {
                    Vec3::new(0.06, 0.09, 0.05)
                } else if inside {
                    p[3].lerp(Vec3::new(0.1, 0.25, 0.08), 0.6) * (0.85 + 0.3 * fbm2(Vec2::new(u, v) * 20.0, 2, seed))
                } else {
                    paper
                }
            }
            4 => {
                let horizon = 0.4 + 0.3 * h(seed, 2);
                let sky = Vec3::new(0.5, 0.62, 0.8).lerp(Vec3::new(0.9, 0.75, 0.6), h(seed, 3));
                let ground = p[3] * 0.6 + p[2] * 0.2;
                let mut c = sky.lerp(ground, smooth(horizon - 0.03, horizon + 0.03, v + 0.05 * fbm2(Vec2::new(u * 4.0, 0.0), 3, seed)));
                let blob = fbm2(Vec2::new(u * 5.0, v * 4.0), 4, seed + 9);
                c = c.lerp(p[1] * 0.7, smooth(0.6, 0.75, blob) * 0.8);
                let vig = 1.0 - 0.5 * (Vec2::new(u, v) - 0.5).length_squared();
                c * vig
            }
            _ => {
                let paper = Vec3::new(0.85, 0.82, 0.74) * grain;
                let mut ink = 0.0f32;
                for k in 0..6 {
                    let a = h(seed, 40 + k) * PI;
                    let d = (u - 0.5) * a.cos() + (v - 0.5) * a.sin() - (h(seed, 50 + k) - 0.5) * 0.6;
                    let wobble = 0.004 * (fbm2(Vec2::new(u, v) * 12.0, 2, seed + k as u32) - 0.5);
                    ink = ink.max(smooth(0.004, 0.0015, (d + wobble).abs()));
                }
                let r = (Vec2::new(u, v) - Vec2::new(0.5 + 0.2 * (h(seed, 60) - 0.5), 0.45)).length();
                ink = ink.max(smooth(0.005, 0.002, (r - 0.18).abs()));
                paper.lerp(Vec3::splat(0.04), ink)
            }
        };
        srgb(c)
    })
}

pub fn clock_face(seed: u32) -> Texture {
    let dark = h(seed, 1) < 0.25;
    let (ground, ink) = if dark {
        (Vec3::splat(0.03), Vec3::splat(0.8))
    } else {
        (Vec3::new(0.85, 0.83, 0.78).lerp(Vec3::new(0.8, 0.72, 0.55), h(seed, 2)), Vec3::splat(0.03))
    };
    texture(256, 256, |u, v| {
        let q = Vec2::new(u - 0.5, 0.5 - v) * 2.0;
        let (r, a) = (q.length(), q.y.atan2(q.x));
        let tick = (a / TAU * 60.0).rem_euclid(1.0);
        let hour = ((a / TAU * 12.0).rem_euclid(1.0) - 0.5).abs() > 0.47;
        let minute = (tick - 0.5).abs() > 0.45;
        let mark = (hour && (0.72..0.9).contains(&r)) || (minute && (0.84..0.9).contains(&r));
        let numeral = h(seed, 3) < 0.5 && hour && (0.56..0.68).contains(&r);
        srgb(if mark || numeral { ink } else { ground })
    })
}

pub const RUG_KINDS: u32 = 5;

pub fn rug(seed: u32) -> Texture {
    let p = palette(seed + 200);
    let kind = seed % RUG_KINDS;
    texture(512, 384, |u, v| {
        let wool = 0.88 + 0.2 * fbm2(Vec2::new(u * 90.0, v * 70.0), 3, seed);
        let border = u.min(1.0 - u).min(v.min(1.0 - v) * 0.75);
        let c = match kind {
            0 => {
                let band = ((u * (6.0 + 8.0 * h(seed, 1))).floor() as i32).rem_euclid(4) as usize;
                p[band + 1].lerp(p[0], 0.3)
            }
            1 => {
                if border < 0.06 {
                    p[2]
                } else if border < 0.075 {
                    p[0]
                } else {
                    p[1] * (0.9 + 0.2 * fbm2(Vec2::new(u, v) * 6.0, 2, seed))
                }
            }
            2 => {
                let q = Vec2::new(u * 8.0, v * 6.0);
                let f = q.fract() - 0.5;
                let diamond = f.x.abs() + f.y.abs();
                let field = if diamond < 0.25 {
                    p[1]
                } else if diamond < 0.32 {
                    p[4]
                } else {
                    p[0]
                };
                if border < 0.05 { p[2] } else { field }
            }
            3 => {
                let q = (Vec2::new(u * 10.0, v * 7.0)).floor();
                if (q.x + q.y) as i32 % 2 == 0 { p[0] } else { p[3].lerp(p[0], 0.4) }
            }
            _ => {
                p[(seed as usize / RUG_KINDS as usize) % 5].lerp(Vec3::splat(0.4), 0.3)
                    * (0.85 + 0.3 * fbm2(Vec2::new(u, v) * 9.0, 3, seed))
            }
        };
        let worn = 1.0 + 0.12 * smooth(0.3, 0.0, (u - 0.5).abs()) * smooth(0.4, 0.1, (v - 0.5).abs());
        let stain = smooth(0.7, 0.8, fbm2(Vec2::new(u * 7.0, v * 5.0), 3, seed + 5)) * 0.25;
        srgb((c * wool * worn).lerp(Vec3::new(0.2, 0.15, 0.1), stain) * 0.92)
    })
}

pub fn screen(seed: u32) -> Texture {
    let p = palette(seed + 300);
    texture(320, 200, |u, v| {
        let mut c = p[2].lerp(p[3], v) * 0.6;
        let win = |x0: f32, y0: f32, x1: f32, y1: f32| (x0..x1).contains(&u) && (y0..y1).contains(&v);
        if win(0.08, 0.1, 0.62, 0.85) {
            c = Vec3::splat(0.9);
            if v < 0.15 {
                c = Vec3::splat(0.7);
            } else if ((v - 0.15) * 60.0).fract() < 0.4 && u < 0.58 && hash((u * 40.0) as i32, (v * 60.0) as i32, seed) > 0.15 {
                c = Vec3::splat(0.25);
            }
        }
        if win(0.5, 0.3, 0.92, 0.75) {
            c = p[1].lerp(p[4], fbm2(Vec2::new(u, v) * 6.0, 3, seed));
        }
        if v > 0.95 {
            c = Vec3::splat(0.15);
        }
        srgb(c)
    })
}

pub fn wood(seed: u32, tone: Vec3) -> Texture {
    texture(128, 256, |u, v| {
        let warp = fbm2(Vec2::new(u * 3.0, v * 0.6), 3, seed) * 2.5;
        let ring = ((u * 18.0 + warp * 3.0 + (v * 2.0 + u * 5.0).sin() * 0.4).fract() - 0.5).abs() * 2.0;
        let late = smooth(0.55, 0.95, ring);
        let pores = noise2(Vec2::new(u * 160.0, v * 12.0), seed + 1);
        let figure = fbm2(Vec2::new(u * 8.0, v * 2.0), 2, seed + 2);
        let c = tone * (0.82 + 0.25 * figure) * (1.0 - 0.28 * late) * (0.95 + 0.08 * pores);
        srgb(c)
    })
}

pub fn cork(seed: u32) -> Texture {
    texture(256, 256, |u, v| {
        let grain = noise2(Vec2::new(u, v) * 120.0, seed);
        let fine = noise2(Vec2::new(u, v) * 400.0, seed + 1);
        let c = Vec3::new(0.45, 0.28, 0.14) * (0.7 + 0.35 * grain) * (0.85 + 0.2 * fine);
        srgb(if fine > 0.85 { c * 0.55 } else { c })
    })
}

pub fn weave() -> Texture {
    normal_map(64, 64, 1.5, |u, v| {
        let (a, b) = ((u * 4.0 * TAU).sin(), (v * 4.0 * TAU).sin());
        let over = ((u * 4.0).floor() + (v * 4.0).floor()) as i32 % 2 == 0;
        0.004 * if over { a.abs() } else { b.abs() }
    })
}

pub fn planks(tone: usize, seed: u32) -> Texture {
    texture(1024, 512, move |u, v| {
        let uv = Vec2::new(u, v);
        let warp = pfbm(uv, [3, 4], 3, seed) - 0.5;
        let across = v * 0.5 + warp * 0.03;
        let ring = ((across * TAU / 0.0105) + 5.0 * (pfbm(uv, [5, 12], 2, seed + 1) - 0.5)).sin() * 0.5 + 0.5;
        let late = ring.powf(5.0);
        let fine = pnoise(Vec2::new(u * 40.0, v * 300.0), [40, 300], seed + 2);
        let shade = pfbm(uv, [4, 3], 3, seed + 3);
        let (light, dark) = match tone % 4 {
            0 => (Vec3::new(0.80, 0.68, 0.50), Vec3::new(0.62, 0.47, 0.31)),
            1 => (Vec3::new(0.62, 0.60, 0.56), Vec3::new(0.42, 0.40, 0.37)),
            2 => (Vec3::new(0.82, 0.62, 0.38), Vec3::new(0.64, 0.42, 0.22)),
            _ => (Vec3::new(0.45, 0.30, 0.19), Vec3::new(0.28, 0.17, 0.10)),
        };
        let mut c = light.lerp(dark, late * 0.65 + fine * 0.15) * (0.86 + 0.2 * shade);
        if tone % 4 == 1 && pnoise(Vec2::new(u * 160.0, v * 180.0), [160, 180], seed + 4) > 0.84 {
            c *= 0.65;
        }
        let (cu, cv) = ((u * 5.0).floor() as i32, (v * 4.0).floor() as i32);
        if hash(cu, cv, seed + 5) > 0.72 {
            let center =
                Vec2::new((cu as f32 + 0.2 + 0.6 * hash(cu, cv, seed + 6)) / 5.0, (cv as f32 + 0.2 + 0.6 * hash(cu, cv, seed + 7)) / 4.0);
            let r = ((uv - center) / Vec2::new(0.018, 0.018)).length();
            if r < 1.0 {
                c = dark * 0.6 * (0.8 + 0.3 * (r * 9.0).sin().abs());
            } else if r < 2.2 {
                c *= 0.86 + 0.14 * (r - 1.0) / 1.2;
            }
        }
        c.extend(1.0).to_array()
    })
}

pub fn molded_plastic(seed: u32) -> (Texture, Texture) {
    let color = texture(512, 512, move |u, v| {
        let uv = Vec2::new(u, v);
        let mottle = pfbm(uv, [6, 6], 4, seed);
        let flow = pfbm(uv, [3, 24], 2, seed + 1);
        let streak = pnoise(Vec2::new(u * 8.0, v * 160.0), [8, 160], seed + 2);
        let patch = pfbm(uv, [5, 5], 2, seed + 3);
        let c = 0.93 + 0.06 * mottle + 0.03 * (flow - 0.5);
        let c = c * (1.0 - 0.14 * smooth(0.72, 0.85, streak) * smooth(0.5, 0.65, patch));
        let c = Vec3::splat(c.min(1.0));
        c.extend(1.0).to_array()
    });
    let normal = normal_map(512, 512, 0.002, move |u, v| pfbm(Vec2::new(u, v), [128, 128], 2, seed + 4));
    (color, normal)
}

pub fn sample_grid<T: Send>(width: u32, height: u32, f: impl Fn(f32, f32) -> T + Sync) -> Vec<T> {
    let rows: Vec<u32> = (0..height).collect();
    rrender_model::par_map(&rows, |&y| {
        (0..width).map(|x| f((x as f32 + 0.5) / width as f32, (y as f32 + 0.5) / height as f32)).collect::<Vec<T>>()
    })
    .into_iter()
    .flatten()
    .collect()
}

pub fn from_texels<T>(width: u32, height: u32, texels: &[T], f: impl Fn(&T) -> [f32; 4]) -> Texture {
    let data = texels.iter().flat_map(|t| f(t).map(|v| (v.clamp(0.0, 1.0) * 255.0 + 0.5) as u8)).collect();
    Texture { width, height, data }
}

pub fn height_normals(width: u32, height: u32, strength: f32, h: &[f32], wrap: bool) -> Texture {
    let (w, hh) = (width as i32, height as i32);
    let at = |x: i32, y: i32| -> f32 {
        let (x, y) = if wrap { (x.rem_euclid(w), y.rem_euclid(hh)) } else { (x.clamp(0, w - 1), y.clamp(0, hh - 1)) };
        h[(y * w + x) as usize]
    };
    let texels = sample_grid(width, height, |u, v| {
        let (x, y) = ((u * width as f32) as i32, (v * height as f32) as i32);
        let dx = (at(x + 1, y) - at(x - 1, y)) * 0.5 * width as f32;
        let dy = (at(x, y + 1) - at(x, y - 1)) * 0.5 * height as f32;
        let n = Vec3::new(-dx * strength, dy * strength, 1.0).normalize();
        [n.x * 0.5 + 0.5, n.y * 0.5 + 0.5, n.z * 0.5 + 0.5, 1.0]
    });
    from_texels(width, height, &texels, |t| *t)
}

pub fn bilinear(t: &Texture, u: f32, v: f32) -> Vec4 {
    let (w, h) = (t.width as i32, t.height as i32);
    let (x, y) = (u.rem_euclid(1.0) * w as f32 - 0.5, v.rem_euclid(1.0) * h as f32 - 0.5);
    let (x0, y0) = (x.floor(), y.floor());
    let (fx, fy) = (x - x0, y - y0);
    let px = |xi: i32, yi: i32| {
        let i = ((yi.rem_euclid(h) * w + xi.rem_euclid(w)) * 4) as usize;
        Vec4::new(t.data[i] as f32, t.data[i + 1] as f32, t.data[i + 2] as f32, t.data[i + 3] as f32) / 255.0
    };
    let (x0, y0) = (x0 as i32, y0 as i32);
    let top = px(x0, y0).lerp(px(x0 + 1, y0), fx);
    let bottom = px(x0, y0 + 1).lerp(px(x0 + 1, y0 + 1), fx);
    top.lerp(bottom, fy)
}

#[derive(Clone, Copy, Debug)]
pub struct Tiles {
    pub tile: Vec2,
    pub grout: f32,
    pub bond: f32,
    pub cols: u32,
    pub rows: u32,
    pub color: Vec3,
    pub grout_color: Vec3,
    pub variation: f32,
    pub gloss: f32,
    pub tilt: f32,
}

impl Tiles {
    pub fn repeat(&self) -> Vec2 {
        Vec2::new(self.cols as f32 * self.tile.x, self.rows as f32 * self.tile.y)
    }

    pub fn textures(&self, seed: u32) -> (Texture, Texture, Texture) {
        let rep = self.repeat();
        let w = 1024u32;
        let h = ((w as f32 * rep.y / rep.x).round() as u32).clamp(64, 2048);
        let t = *self;
        let at = move |u: f32, v: f32| Vec2::new(u * rep.x, (1.0 - v) * rep.y);
        let cell = move |p: Vec2| {
            let row = (p.y / t.tile.y).floor();
            let shift = t.bond * t.tile.x * (row as i32).rem_euclid(3) as f32;
            let shift = if t.bond == 0.5 { t.bond * t.tile.x * (row as i32).rem_euclid(2) as f32 } else { shift };
            let col = ((p.x + shift) / t.tile.x).floor();
            let f = Vec2::new(p.x + shift - col * t.tile.x, p.y - row * t.tile.y);
            (f, (col as i32).rem_euclid(t.cols as i32), (row as i32).rem_euclid(t.rows as i32))
        };
        let edge = move |f: Vec2| f.x.min(t.tile.x - f.x).min(f.y).min(t.tile.y - f.y);
        let g = t.grout * 0.5;
        let fy = ((8.0 * rep.y / rep.x).round() as i32).max(1);
        let color = texture(w, h, |u, v| {
            let p = at(u, v);
            let (f, i, j) = cell(p);
            let c = if edge(f) < g {
                let dirt = 1.0 - 0.35 * (-p.y / 0.06).exp();
                t.grout_color * dirt * (0.85 + 0.3 * pfbm(Vec2::new(u, v), [64, fy * 8], 2, seed + 7))
            } else {
                let tone = 1.0 + t.variation * 2.0 * (hash(i, j, seed + 2) - 0.5);
                let cloud = 1.0 + t.variation * (pfbm(Vec2::new(u, v), [8, fy], 3, seed + 3) - 0.5);
                t.color * tone * cloud
            };
            srgb(c)
        });
        let rough = texture(w, h, |u, v| {
            let (f, _, _) = cell(at(u, v));
            let r = if edge(f) < g { 0.9 } else { t.gloss * (0.8 + 0.4 * pfbm(Vec2::new(u, v), [16, fy * 2], 2, seed + 5)) };
            [1.0, r, 0.0, 1.0]
        });
        let height = move |p: Vec2| -> f32 {
            let (f, i, j) = cell(p);
            let e = edge(f);
            if e < g {
                return -0.0015;
            }
            let bevel = ((e - g) / 0.002).min(1.0);
            let tilt = Vec2::new(hash(i, j, seed + 11) - 0.5, hash(i, j, seed + 12) - 0.5) * t.tilt;
            -0.0012 * (1.0 - bevel).powi(2) + tilt.dot(f - t.tile * 0.5)
        };
        let rows: Vec<u32> = (0..h).collect();
        let heights = rrender_model::par_map(&rows, |&y| {
            (0..w).map(|x| height(at((x as f32 + 0.5) / w as f32, (y as f32 + 0.5) / h as f32))).collect::<Vec<f32>>()
        })
        .concat();
        let (sx, sy) = (rep.x / w as f32, rep.y / h as f32);
        let hgt = |x: i64, y: i64| heights[(y.rem_euclid(h as i64) * w as i64 + x.rem_euclid(w as i64)) as usize];
        let normals = texture(w, h, |u, v| {
            let (x, y) = ((u * w as f32) as i64, (v * h as f32) as i64);
            let dx = (hgt(x + 1, y) - hgt(x - 1, y)) / (2.0 * sx);
            let dy = (hgt(x, y - 1) - hgt(x, y + 1)) / (2.0 * sy);
            let n = Vec3::new(-dx, -dy, 1.0).normalize();
            [n.x * 0.5 + 0.5, n.y * 0.5 + 0.5, n.z * 0.5 + 0.5, 1.0]
        });
        (color, rough, normals)
    }
}

pub fn speckled(base: Vec3, flecks: &[Vec3; 3], density: f32, seed: u32) -> Texture {
    let flecks = *flecks;
    texture(1024, 1024, move |u, v| {
        let uv = Vec2::new(u, v);
        let mut c = base * (0.8 + 0.4 * pfbm(uv, [6, 6], 4, seed));
        for (k, n) in [90i32, 180, 350].into_iter().enumerate() {
            let q = uv * n as f32;
            let cell = q.floor();
            let (i, j) = ((cell.x as i32).rem_euclid(n), (cell.y as i32).rem_euclid(n));
            if hash(i, j, seed + k as u32 * 3) < density * (0.5 + 0.25 * k as f32) {
                let center = cell + Vec2::new(hash(i, j, seed + 40), hash(i, j, seed + 41)) * 0.6 + Vec2::splat(0.2);
                if q.distance(center) < 0.2 + 0.3 * hash(i, j, seed + 42) {
                    c = flecks[(hash(i, j, seed + 43) * 3.0) as usize % 3] * (0.8 + 0.4 * hash(i, j, seed + 44));
                }
            }
        }
        srgb(c)
    })
}

pub fn blotches(seed: u32, frequency: f32, edge_noise: f32, radius: f32) -> Texture {
    texture(128, 128, move |u, v| {
        let cell = Vec2::new((u * 2.0).fract(), (v * 2.0).fract()) - Vec2::splat(0.5);
        let k = (u * 2.0).floor() as u32 + 2 * (v * 2.0).floor() as u32;
        let n = fbm2(Vec2::new(u, v) * frequency, 4, seed + k);
        let r = cell.length() * 2.0 + (n - 0.5) * edge_noise;
        [1.0, 1.0, 1.0, if r < radius { 1.0 } else { 0.0 }]
    })
}

pub fn texture(width: u32, height: u32, f: impl Fn(f32, f32) -> [f32; 4] + Sync) -> Texture {
    let rows: Vec<u32> = (0..height).collect();
    let data = rrender_model::par_map(&rows, |&y| {
        let mut row = Vec::with_capacity(width as usize * 4);
        for x in 0..width {
            let c = f((x as f32 + 0.5) / width as f32, (y as f32 + 0.5) / height as f32);
            row.extend(c.map(|v| (v.clamp(0.0, 1.0) * 255.0 + 0.5) as u8));
        }
        row
    })
    .concat();
    Texture { width, height, data }
}

pub fn normal_map(width: u32, height: u32, strength: f32, h: impl Fn(f32, f32) -> f32 + Sync) -> Texture {
    let (du, dv) = (1.0 / width as f32, 1.0 / height as f32);
    texture(width, height, |u, v| {
        let dx = (h(u + du, v) - h(u - du, v)) * 0.5 / du;
        let dy = (h(u, v + dv) - h(u, v - dv)) * 0.5 / dv;
        let n = Vec3::new(-dx * strength, dy * strength, 1.0).normalize();
        [n.x * 0.5 + 0.5, n.y * 0.5 + 0.5, n.z * 0.5 + 0.5, 1.0]
    })
}
