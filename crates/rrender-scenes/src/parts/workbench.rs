use std::f32::consts::{FRAC_PI_2, PI, TAU};

use crate::stage::{FitKind, StageAssets};
use glam::{Affine3A, Vec2, Vec3, Vec3A};
use rrender::Result;
use rrender::scene::{MaterialId, Scene};
use rrender_model::{Material, Mesh, Rng};

use super::containers::{Shape, Supplies};
use super::factory::{self, Shop};
use super::feet::{Castors, Foot};
use super::fixtures::profile_outline;
use super::furniture::{Lamp, LampKind};
use super::images::texture;
use super::materials::{Grain, Palette, brushed, srgb};
use super::mesh::{MeshBuilder, rounded_box};
use super::place::{Boxes, at};
use super::shapes::{At, disc, picture};
use super::{images, print, props};
use crate::stages::fits;

const WOOD_TOPS: &[&str] = &["wood_table_001", "stained_pine", "white_oak_veneer", "silver_oak_veneer_01"];

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Frame {
    Profile,
    Steel,
    Wood,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Back {
    Louvre,
    Perforated,
    Pegboard,
    Board,
    Open,
}

#[derive(Clone, Debug)]
pub struct BenchLook {
    pub frame: Frame,
    pub frame_mat: MaterialId,
    pub top: MaterialId,
    pub thickness: f32,
    pub back: Back,
    pub panel: MaterialId,
    pub upper: f32,
    pub shelf: bool,
    pub light: bool,
    pub rails: usize,
    pub drawers: bool,
    pub low_shelf: bool,
}

impl BenchLook {
    pub fn new(scene: &mut Scene, assets: &mut StageAssets, kit: &mut Supplies, shop: &Shop, frame: Frame, rng: &mut Rng) -> Result<Self> {
        let frame_mat = match frame {
            Frame::Profile => {
                let m = scene.add_material(brushed(Vec3::splat(rng.range(&(0.7..0.85))), rng.range(&(0.3..0.45)), Grain::V));
                kit.worn(scene, m, rng)?;
                m
            }
            Frame::Steel => *rng.choose(&[shop.dark, shop.accent, shop.cabinet, shop.dark]),
            Frame::Wood => kit.wood_material(scene, rng)?,
        };
        let laminate = |scene: &mut Scene, rng: &mut Rng| {
            let c = *rng.choose(&[Vec3::splat(0.5), Vec3::new(0.35, 0.42, 0.5), Vec3::new(0.38, 0.45, 0.4), Vec3::splat(0.68)]);
            scene.add_material(Material::plastic(c * rng.range(&(0.85..1.1)), rng.range(&(0.45..0.7))))
        };
        let top = match (frame, rng.below(4)) {
            (Frame::Profile, 0 | 1) | (Frame::Steel, 0) => laminate(scene, rng),
            (Frame::Wood, _) | (_, 2) => match assets.named_material(scene, WOOD_TOPS, rng)? {
                Some(m) => m,
                None => kit.wood_material(scene, rng)?,
            },
            (Frame::Steel, 1) => scene.add_material(brushed(Vec3::splat(rng.range(&(0.55..0.7))), rng.range(&(0.25..0.4)), Grain::U)),
            _ => shop.top,
        };
        kit.worn(scene, top, rng)?;
        let thickness = match frame {
            Frame::Profile => rng.range(&(0.025..0.04)),
            Frame::Steel => rng.range(&(0.03..0.05)),
            Frame::Wood => rng.range(&(0.04..0.06)),
        };
        let backs: [(Back, f32); 5] = match frame {
            Frame::Profile => {
                [(Back::Louvre, 0.45), (Back::Perforated, 0.25), (Back::Pegboard, 0.05), (Back::Board, 0.05), (Back::Open, 0.2)]
            }
            Frame::Steel => [(Back::Louvre, 0.2), (Back::Perforated, 0.4), (Back::Pegboard, 0.15), (Back::Board, 0.05), (Back::Open, 0.2)],
            Frame::Wood => [(Back::Louvre, 0.05), (Back::Perforated, 0.05), (Back::Pegboard, 0.4), (Back::Board, 0.25), (Back::Open, 0.25)],
        };
        let back = rng.weighted(&backs);
        let panel = match back {
            Back::Louvre => *rng.choose(&[shop.blue, shop.cabinet, shop.dark, shop.galvanized, shop.blue]),
            Back::Perforated => {
                let c = *rng.choose(&[Vec3::new(0.6, 0.6, 0.57), Vec3::new(0.05, 0.12, 0.35), Vec3::splat(0.06), Vec3::splat(0.4)]);
                holes(scene, kit, c, 0.038, 0.01, true, rng)?
            }
            Back::Pegboard => {
                let c = *rng.choose(&[Vec3::new(0.42, 0.29, 0.17), Vec3::new(0.82, 0.81, 0.78), Vec3::splat(0.3)]);
                holes(scene, kit, c, 0.0254, 0.006, false, rng)?
            }
            Back::Board => match rng.below(3) {
                0 => kit.wood_material(scene, rng)?,
                _ => shop.cabinet,
            },
            Back::Open => shop.cabinet,
        };
        let upper = if back != Back::Open || rng.chance(0.5) { rng.range(&(0.65..1.0)) } else { 0.0 };
        let framed = upper > 0.0;
        Ok(Self {
            frame,
            frame_mat,
            top,
            thickness,
            back,
            panel,
            upper,
            shelf: framed && rng.chance(0.5),
            light: framed && rng.chance(if frame == Frame::Profile { 0.75 } else { 0.5 }),
            rails: if framed && back != Back::Louvre && rng.chance(0.45) { 1 + rng.below(2) } else { 0 },
            drawers: rng.chance(if frame == Frame::Steel { 0.7 } else { 0.25 }),
            low_shelf: rng.chance(0.45),
        })
    }

    fn section(&self) -> f32 {
        match self.frame {
            Frame::Profile => 0.04,
            Frame::Steel => 0.05,
            Frame::Wood => 0.07,
        }
    }

    fn member(&self, a: &mut At, p: Vec3, q: Vec3, section: f32) {
        if self.frame == Frame::Profile {
            let mut b = MeshBuilder::new();
            super::fixtures::profile(&mut b, &profile_outline(section), p, q);
            a.mesh(self.frame_mat, &b.build(), Affine3A::IDENTITY);
        } else {
            let along = (q - p).abs().cmpgt(Vec3::splat(1e-5));
            let pad = Vec3::select(along, Vec3::ZERO, Vec3::splat(section * 0.5));
            a.block(self.frame_mat, p.min(q) - pad, p.max(q) + pad);
        }
    }
}

fn holes(scene: &mut Scene, kit: &mut Supplies, color: Vec3, pitch: f32, hole: f32, square: bool, rng: &mut Rng) -> Result<MaterialId> {
    let r = hole / pitch * 0.5;
    let tex = scene.add_texture(texture(32, 32, move |u, v| {
        let d = Vec2::new(u - 0.5, v - 0.5).abs();
        let inside = if square { d.max_element() < r } else { d.length() < r };
        srgb(if inside { Vec3::splat(0.015) } else { color })
    }))?;
    let m = scene.add_material(Material::plastic(Vec3::ONE, rng.range(&(0.4..0.7))).base_texture(tex).uv_scale(Vec2::splat(1.0 / pitch)));
    kit.worn(scene, m, rng)?;
    Ok(m)
}

pub struct Bench {
    pub boxes: Boxes,
    pub blockers: Boxes,
    pub top: f32,
    pub back_strip: f32,
    pub face: f32,
    pub wall: Option<(f32, f32)>,
    pub span: (f32, f32),
    pub rows: Vec<f32>,
    pub crossbar: Option<f32>,
    pub shelf: Option<(f32, f32)>,
    pub lamp: Option<Lamp>,
}

pub fn bench(a: &mut At, shop: &Shop, supplies: &Supplies, look: &BenchLook, glow: MaterialId, rng: &mut Rng, size: Vec3) -> Bench {
    let (hx, hz, h, t) = (size.x * 0.5, size.z * 0.5, size.y, look.thickness);
    let s = look.section();
    let under = h - t;
    let inset = if look.frame == Frame::Wood { 0.05 } else { 0.0 };
    let (lx, lz) = (hx - s * 0.5 - inset, hz - s * 0.5 - inset);
    let catalog = if look.frame == Frame::Profile { Foot::pick(supplies, s) } else { None };
    let foot = match (look.frame, catalog) {
        (Frame::Profile, Some(f)) => f.leg_end(),
        (Frame::Profile, None) => 0.03,
        _ => 0.0,
    };
    for (sx, sz) in [(-1.0f32, -1.0f32), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
        look.member(a, Vec3::new(sx * lx, foot, sz * lz), Vec3::new(sx * lx, under, sz * lz), s);
        if let Some(f) = catalog {
            f.place(supplies, a.pose * at(Vec3::new(sx * lx, 0.0, sz * lz)));
        } else if foot > 0.0 {
            a.mesh(shop.black, &Mesh::cylinder(0.025, 0.012, 14), at(Vec3::new(sx * lx, 0.006, sz * lz)));
            a.tube(shop.steel, &[Vec3::new(sx * lx, 0.012, sz * lz), Vec3::new(sx * lx, foot, sz * lz)], 0.006, 8);
        }
    }
    let rail = if look.frame == Frame::Wood { 0.09 } else { s };
    let ry = under - rail * 0.5;
    for z in [-lz, lz] {
        if look.frame == Frame::Wood {
            a.block(look.frame_mat, Vec3::new(-lx, under - rail, z - 0.012), Vec3::new(lx, under, z + 0.012));
        } else {
            look.member(a, Vec3::new(-lx + s * 0.5, ry, z), Vec3::new(lx - s * 0.5, ry, z), s);
        }
    }
    for x in [-lx, lx] {
        look.member(a, Vec3::new(x, ry, -lz + s * 0.5), Vec3::new(x, ry, lz - s * 0.5), s.min(0.05));
        look.member(a, Vec3::new(x, 0.15, -lz + s * 0.5), Vec3::new(x, 0.15, lz - s * 0.5), s.min(0.05));
    }
    look.member(a, Vec3::new(-lx + s * 0.5, 0.15, -lz), Vec3::new(lx - s * 0.5, 0.15, -lz), s.min(0.05));
    a.block(look.top, Vec3::new(-hx, under, -hz), Vec3::new(hx, h, hz));
    if look.frame == Frame::Profile && rng.chance(0.6) {
        a.block(shop.black, Vec3::new(-hx, under, hz), Vec3::new(hx, h, hz + 0.002));
    }
    if look.low_shelf {
        let y = 0.15 + s * 0.5;
        let m = match look.frame {
            Frame::Wood => look.frame_mat,
            _ if rng.chance(0.5) => look.top,
            _ => shop.galvanized,
        };
        a.block(m, Vec3::new(-lx, y, -lz), Vec3::new(lx, y + 0.018, lz));
    }
    if look.drawers {
        let side = if rng.chance(0.5) { 1.0 } else { -1.0 };
        let (dw, dh) = (0.5f32.min(size.x * 0.35), rng.range(&(0.25..(under - 0.2).max(0.3))));
        let dx = side * (lx - s * 0.5 - dw * 0.5);
        let m = if rng.chance(0.5) { shop.accent } else { shop.dark };
        a.block(m, Vec3::new(dx - dw * 0.5, under - dh, -lz + 0.02), Vec3::new(dx + dw * 0.5, under - 0.005, hz - 0.02));
        let n = (dh / 0.12).round().max(1.0) as usize;
        for k in 0..n {
            let y = under - dh + dh * (k as f32 + 0.5) / n as f32;
            a.block(
                shop.black,
                Vec3::new(dx - dw * 0.5 + 0.005, y + dh * 0.5 / n as f32 - 0.003, hz - 0.02),
                Vec3::new(dx + dw * 0.5 - 0.005, y + dh * 0.5 / n as f32, hz - 0.017),
            );
            a.block(
                shop.steel,
                Vec3::new(dx - dw * 0.25, y + dh * 0.25 / n as f32 - 0.006, hz - 0.02),
                Vec3::new(dx + dw * 0.25, y + dh * 0.25 / n as f32, hz - 0.008),
            );
        }
    }
    let mut out = Bench {
        boxes: vec![(Vec3::new(-hx, 0.0, -hz), Vec3::new(hx, h, hz + 0.01))],
        blockers: vec![(Vec3::new(-hx, 0.0, -hz), Vec3::new(hx, h - 0.012, hz))],
        top: h,
        back_strip: 0.0,
        face: -hz,
        wall: None,
        span: (-hx, hx),
        rows: Vec::new(),
        crossbar: None,
        shelf: None,
        lamp: None,
    };
    if look.upper <= 0.0 {
        return out;
    }

    let us = s.min(0.05);
    let (ux, uz) = (hx - us * 0.5, -hz + us * 0.5);
    let top_y = h + look.upper;
    for x in [-ux, ux] {
        look.member(a, Vec3::new(x, h, uz), Vec3::new(x, top_y, uz), us);
    }
    look.member(a, Vec3::new(-ux + us * 0.5, top_y - us * 0.5, uz), Vec3::new(ux - us * 0.5, top_y - us * 0.5, uz), us);
    out.crossbar = Some(top_y - us);
    out.back_strip = us;
    let face = uz + 0.006;
    out.face = face;
    let (x0, x1) = (-ux + us * 0.5, ux - us * 0.5);
    let (y0, y1) = (h + 0.02, top_y - us);
    out.span = (x0, x1);
    if look.back != Back::Open {
        a.block(look.panel, Vec3::new(x0, y0, uz - 0.006), Vec3::new(x1, y1, face));
        out.wall = Some((y0, y1));
        out.blockers.push((Vec3::new(x0, y0, uz - us * 0.5), Vec3::new(x1, y1, face)));
    }
    if look.back == Back::Louvre {
        let pitch = rng.range(&(0.1..0.14));
        let mut y = y1 - 0.05;
        while y > y0 + 0.06 {
            let mut x = x0 + 0.02;
            while x + 0.06 < x1 - 0.02 {
                let w = (x1 - 0.02 - x).min(0.12);
                a.block(shop.black, Vec3::new(x, y - 0.02, face), Vec3::new(x + w, y - 0.004, face + 0.0008));
                a.block(look.panel, Vec3::new(x, y - 0.004, face), Vec3::new(x + w, y, face + 0.01));
                x += w + 0.016;
            }
            out.rows.push(y);
            y -= pitch;
        }
    }
    let mut y = y0 + rng.range(&(0.18..0.24));
    for _ in 0..look.rails {
        if y > y1 - 0.08 {
            break;
        }
        a.block(shop.galvanized, Vec3::new(-ux - us * 0.5, y - 0.035, face), Vec3::new(ux + us * 0.5, y, face + 0.012));
        a.block(shop.galvanized, Vec3::new(-ux - us * 0.5, y - 0.004, face + 0.012), Vec3::new(ux + us * 0.5, y, face + 0.02));
        out.rows.push(y);
        y += rng.range(&(0.22..0.3));
    }
    let mut lamp_y = top_y - us;
    let mut lamp_z = uz + rng.range(&(0.12..0.2));
    if look.shelf {
        let arm = if look.frame == Frame::Profile {
            fits::profile_within(&supplies.fits(FitKind::Profile), 0.18..(size.z * 0.5 - 0.02 - us).min(0.34))
        } else {
            None
        };
        let depth = arm.map_or_else(|| rng.range(&(0.25..0.35)).min(size.z * 0.5), |(_, l)| l + 0.02 + us);
        let sy = top_y;
        a.block(look.panel, Vec3::new(-hx, sy, -hz), Vec3::new(hx, sy + 0.02, -hz + depth));
        a.block(look.panel, Vec3::new(-hx, sy + 0.02, -hz + depth - 0.012), Vec3::new(hx, sy + 0.05, -hz + depth));
        let brackets = supplies.fits(FitKind::CornerBracket).into_iter().find(|b| b[0] == 40);
        for x in [-ux, ux] {
            let Some((spec, len)) = arm else {
                look.member(a, Vec3::new(x, sy - us * 0.5, uz + us * 0.5), Vec3::new(x, sy - us * 0.5, -hz + depth - 0.02), us * 0.8);
                continue;
            };
            let start = Vec3::new(x, sy - 0.02, uz + us * 0.5);
            supplies.place(
                FitKind::Profile,
                spec,
                a.pose * at(start) * Affine3A::from_rotation_x(FRAC_PI_2),
                Vec2::splat(0.0205),
                len + 0.001,
                Some(0.0),
            );
            if let Some(b) = brackets {
                let corner = Affine3A::from_cols(Vec3A::Z, Vec3A::NEG_Y, Vec3A::X, Vec3A::from(start - Vec3::Y * 0.02));
                let (pose, half, height) = fits::bracket_mount(b, a.pose * corner);
                supplies.place(FitKind::CornerBracket, b, pose, half, height, Some(0.0));
            }
        }
        out.shelf = Some((sy, depth));
        out.blockers.push((Vec3::new(-hx, sy - us, -hz), Vec3::new(hx, sy + 0.4, -hz + depth)));
        lamp_y = sy - us;
        lamp_z = -hz + depth - 0.05;
    }
    if look.light {
        let len = size.x - 0.3;
        let (ly0, ly1) = (lamp_y - 0.035, lamp_y);
        if !look.shelf {
            for x in [-len * 0.4, len * 0.4] {
                a.block(shop.dark, Vec3::new(x - 0.01, ly1 - 0.005, uz), Vec3::new(x + 0.01, ly1, lamp_z));
            }
        }
        a.block(shop.dark, Vec3::new(-len * 0.5, ly0, lamp_z - 0.03), Vec3::new(len * 0.5, ly1, lamp_z + 0.03));
        a.block(glow, Vec3::new(-len * 0.5 + 0.02, ly0 - 0.002, lamp_z - 0.022), Vec3::new(len * 0.5 - 0.02, ly0, lamp_z + 0.022));
        out.blockers.push((Vec3::new(-len * 0.5, ly0 - 0.01, lamp_z - 0.04), Vec3::new(len * 0.5, ly1 + 0.01, lamp_z + 0.04)));
        out.lamp = Some(Lamp {
            kind: LampKind::Desk,
            position: Vec3::new(0.0, ly0 - 0.02, lamp_z),
            radius: 0.02,
            spot: Some((Vec3::new(0.0, -1.0, 0.5).normalize(), 0.9)),
            glow: vec![(glow, 1.0 / ((len - 0.04) * 0.044))],
            intensity: 1.0..6.0,
        });
    }
    out.boxes.push((Vec3::new(-hx, h, -hz), Vec3::new(hx, top_y + if look.shelf { 0.4 } else { 0.0 }, face + 0.25)));
    out
}

pub fn tools_on_wall(a: &mut At, shop: &Shop, rng: &mut Rng, (x0, x1): (f32, f32), (y0, y1): (f32, f32), z: f32) {
    let grips = [shop.red, shop.accent, shop.yellow, shop.black, shop.blue];
    let mut y = y1 - 0.05;
    while y > y0 + 0.1 {
        let mut x = x0 + rng.range(&(0.02..0.08));
        let reach = (y - y0).min(0.3);
        loop {
            let kind = rng.below(6);
            let w = [0.035, 0.04, 0.05, 0.11, 0.05, 0.09][kind];
            if x + w > x1 - 0.02 {
                break;
            }
            if rng.chance(0.75) {
                let hook = Vec3::new(x + w * 0.5, y, z);
                a.tube(shop.steel, &[hook, hook + Vec3::new(0.0, 0.0, 0.045), hook + Vec3::new(0.0, 0.012, 0.055)], 0.0022, 6);
                let grip = *rng.choose(&grips);
                hanging_tool(a, shop, grip, kind, hook + Vec3::Z * 0.028, reach, rng);
            }
            x += w + rng.range(&(0.02..0.08));
        }
        y -= rng.range(&(0.2..0.3));
    }
}

fn hanging_tool(a: &mut At, shop: &Shop, grip: MaterialId, kind: usize, hang: Vec3, low: f32, rng: &mut Rng) {
    match kind {
        0 => {
            screwdriver(a, shop, grip, hang - Vec3::Y * 0.1, rng.range(&(0.08..0.15)).min(low - 0.1).max(0.03));
        }
        1 => {
            let len = rng.range(&(0.13..0.24)).min(low);
            let w = len * 0.09;
            a.mesh(shop.steel, &rounded_box(Vec3::new(w, len, 0.005), 0.002, 2), at(hang - Vec3::Y * (len * 0.5)));
            a.mesh(shop.steel, &Mesh::cylinder(w * 0.9, 0.006, 14), at(hang - Vec3::Y * len) * Affine3A::from_rotation_x(FRAC_PI_2));
            a.mesh(shop.steel, &Mesh::cylinder(w * 0.8, 0.005, 14), at(hang) * Affine3A::from_rotation_x(FRAC_PI_2));
        }
        2 | 4 => {
            let len = if kind == 2 { 0.13 } else { 0.1 };
            a.mesh(shop.steel, &rounded_box(Vec3::new(0.018, 0.05, 0.009), 0.003, 2), at(hang + Vec3::Y * 0.005));
            for sx in [-1.0f32, 1.0] {
                a.tube(
                    grip,
                    &[hang + Vec3::new(sx * 0.004, -0.025, 0.0), hang + Vec3::new(sx * 0.016, -0.025 - len * 0.8, 0.0)],
                    0.0055,
                    8,
                );
            }
        }
        3 => {
            let len = rng.range(&(0.25..0.32)).min(low + 0.03);
            let handle = if rng.chance(0.5) { grip } else { shop.wood };
            a.mesh(handle, &rounded_box(Vec3::new(0.022, len, 0.014), 0.006, 2), at(hang - Vec3::Y * (len * 0.5 - 0.03)));
            a.mesh(shop.steel, &rounded_box(Vec3::new(0.1, 0.025, 0.025), 0.004, 2), at(hang + Vec3::Y * 0.03));
        }
        _ => {
            let r = rng.range(&(0.035..0.05));
            let ring: Vec<Vec3> = (0..=24)
                .map(|k| {
                    let t = k as f32 / 24.0 * TAU;
                    hang + Vec3::new(t.sin() * r, -r + t.cos() * r, 0.006 * (k % 2) as f32)
                })
                .collect();
            a.tube(if rng.chance(0.5) { shop.hose } else { grip }, &ring, 0.005, 6);
        }
    }
}

fn screwdriver(a: &mut At, shop: &Shop, grip: MaterialId, base: Vec3, blade: f32) {
    let profile = [
        Vec2::new(0.0, 0.0),
        Vec2::new(0.007, 0.0),
        Vec2::new(0.011, 0.02),
        Vec2::new(0.013, 0.085),
        Vec2::new(0.01, 0.1),
        Vec2::new(0.0, 0.1),
    ];
    a.lathe(grip, &profile, 12, base);
    a.tube(shop.steel, &[base, base - Vec3::Y * blade], 0.003, 8);
}

pub fn screwdriver_stand(a: &mut At, shop: &Shop, rng: &mut Rng) -> Boxes {
    let n = 4 + rng.below(5);
    let w = 0.03 * n as f32 + 0.02;
    let m = *rng.choose(&[shop.dark, shop.black, shop.accent, shop.galvanized]);
    a.mesh(m, &rounded_box(Vec3::new(w, 0.04, 0.05), 0.004, 2), at(Vec3::Y * 0.02));
    let grip = *rng.choose(&[shop.red, shop.yellow, shop.blue, shop.black, shop.accent]);
    for k in 0..n {
        let x = -w * 0.5 + 0.025 + 0.03 * k as f32;
        let lift = rng.range(&(0.06..0.12));
        screwdriver(a, shop, grip, Vec3::new(x, 0.04 + lift, 0.0), lift + 0.02);
    }
    vec![(Vec3::new(-w * 0.5, 0.0, -0.03), Vec3::new(w * 0.5, 0.27, 0.03))]
}

pub fn magnifier_lamp(a: &mut At, shop: &Shop, glass: MaterialId, glow: MaterialId, rng: &mut Rng, head: Vec3) -> (Lamp, Boxes) {
    let m = *rng.choose(&[shop.white, shop.dark, shop.white, shop.blue]);
    a.mesh(m, &rounded_box(Vec3::splat(0.05), 0.006, 2), at(Vec3::Y * 0.025));
    let post = Vec3::Y * rng.range(&(0.12..0.2));
    a.tube(m, &[Vec3::Y * 0.05, post], 0.009, 10);
    let elbow = post + (head - post) * 0.5 + Vec3::Y * rng.range(&(0.12..0.22));
    for (p, q) in [(post, elbow), (elbow, head + Vec3::Y * 0.04)] {
        for off in [-0.006f32, 0.006] {
            a.tube(m, &[p + Vec3::Y * off, q + Vec3::Y * off], 0.004, 6);
        }
        a.tube(shop.steel, &[p.lerp(q, 0.2) + Vec3::Y * 0.015, p.lerp(q, 0.7) + Vec3::Y * 0.015], 0.003, 6);
    }
    a.mesh(m, &Mesh::uv_sphere(0.012, 10, 6), at(elbow));
    let r = rng.range(&(0.085..0.11));
    let ring = [Vec2::new(r * 0.62, 0.0), Vec2::new(r, 0.0), Vec2::new(r, 0.03), Vec2::new(r * 0.62, 0.035)];
    a.lathe(m, &ring, 36, head - Vec3::Y * 0.01);
    for turn in [-FRAC_PI_2, FRAC_PI_2] {
        a.mesh(glass, &disc(r * 0.64, 36), at(head + Vec3::Y * 0.004) * Affine3A::from_rotation_x(turn));
    }
    a.lathe(glow, &[Vec2::new(r * 0.95, 0.0), Vec2::new(r * 0.66, 0.0)], 36, head - Vec3::Y * 0.0105);
    a.tube(m, &[head + Vec3::new(r, 0.02, 0.0), head + Vec3::new(r + 0.05, 0.03, 0.0)], 0.008, 8);
    let area = PI * r * r * (0.95 * 0.95 - 0.66 * 0.66);
    let lamp = Lamp {
        kind: LampKind::Desk,
        position: head - Vec3::Y * 0.03,
        radius: r * 0.8,
        spot: Some((Vec3::NEG_Y, 1.0)),
        glow: vec![(glow, 1.0 / area)],
        intensity: 0.3..2.0,
    };
    let arms = (Vec3::new(-0.03, 0.0, -0.03).min(elbow - Vec3::splat(0.02)), Vec3::new(0.03, post.y, 0.03).max(elbow + Vec3::splat(0.02)));
    let head_box = (head - Vec3::new(r + 0.06, 0.02, r + 0.01), head + Vec3::new(r + 0.06, 0.06, r + 0.01));
    (lamp, vec![arms, head_box])
}

pub fn monitor_arm(a: &mut At, scene: &mut Scene, shop: &Shop, rng: &mut Rng, screen: Vec3, width: f32) -> Result<Boxes> {
    let m = if rng.chance(0.6) { shop.dark } else { shop.galvanized };
    let pole_top = screen.y + 0.05;
    a.mesh(m, &rounded_box(Vec3::new(0.06, 0.03, 0.08), 0.005, 2), at(Vec3::Y * 0.015));
    a.tube(m, &[Vec3::ZERO, Vec3::Y * pole_top], 0.016, 12);
    let mount = screen - Vec3::Z * 0.06;
    let elbow = Vec3::new((mount.x * 0.5).clamp(-0.15, 0.15), screen.y, (mount.z * 0.5).max(0.05));
    a.tube(m, &[Vec3::new(0.0, screen.y, 0.0), elbow, mount], 0.012, 10);
    let h = width * 0.6;
    let tilt = at(screen) * Affine3A::from_rotation_x(-rng.range(&(0.0..0.12)));
    a.mesh(shop.black, &rounded_box(Vec3::new(width, h, 0.025), 0.005, 2), tilt * at(Vec3::Z * -0.0125));
    a.mesh(shop.black, &rounded_box(Vec3::new(0.12, 0.12, 0.03), 0.005, 2), tilt * at(Vec3::Z * -0.035));
    let glass = if rng.chance(0.7) {
        let tex = scene.add_texture(images::screen(rng.below(10_000) as u32))?;
        scene.add_material(Material {
            emission_texture: Some(tex),
            emission: Vec3::ONE,
            emission_strength: rng.range(&(0.3..0.9)),
            ..Material::plastic(Vec3::splat(0.02), 0.1)
        })
    } else {
        scene.add_material(Material::plastic(Vec3::splat(0.015), 0.05).clearcoat(1.0, 0.02))
    };
    a.mesh(glass, &picture(Vec2::new(width - 0.014, h - 0.014)), tilt * at(Vec3::Z * 0.0005));
    Ok(vec![
        (Vec3::new(-0.04, 0.0, -0.05), Vec3::new(0.04, pole_top, 0.05)),
        (screen - Vec3::new(width * 0.5 + 0.01, h * 0.5 + 0.02, 0.1), screen + Vec3::new(width * 0.5 + 0.01, h * 0.5 + 0.02, 0.03)),
    ])
}

pub const AIR_UNIT: (Vec2, f32) = (Vec2::new(0.3, 0.13), 0.13);

pub fn air_drop(a: &mut At, shop: &Shop, rng: &mut Rng, from: f32, low: f32, gun: Vec3) -> (Boxes, Affine3A) {
    let (half, depth) = AIR_UNIT;
    let mid = low + half.y;
    a.tube(shop.pipe, &[Vec3::Y * from, Vec3::new(0.0, mid + half.y, -0.045)], 0.011, 8);
    a.block(shop.galvanized, Vec3::new(-0.05, mid - half.y, -0.05), Vec3::new(0.05, mid + half.y + 0.02, -0.03));
    let mount = super::place::on_wall(Vec3::new(0.0, mid, -0.03), Vec3::Z);
    let start = Vec3::new(0.04, low - 0.01, 0.0);
    let turns = rng.range(&(3.0..6.0));
    let drop = (low - 0.12).max(0.05);
    let mut path: Vec<Vec3> = (0..=40)
        .map(|k| {
            let t = k as f32 / 40.0;
            let ang = t * TAU * turns;
            start + Vec3::new(0.05 * ang.cos(), -drop * 0.6 * t, 0.05 * ang.sin() + 0.06)
        })
        .collect();
    let end = *path.last().expect("the coil has points");
    path.insert(0, Vec3::new(0.04, mid - half.y, 0.02));
    path.push(end.lerp(gun, 0.5) + Vec3::Y * 0.02);
    path.push(gun + Vec3::new(-0.07, 0.015, 0.0));
    a.tube(shop.hose, &path, 0.0045, 6);
    blow_gun(a, shop, gun);
    let lo = Vec3::new(-half.x, 0.0, -0.06).min(gun - Vec3::new(0.1, 0.0, 0.06)).min(end - Vec3::new(0.06, end.y, 0.06));
    let hi = Vec3::new(half.x, from, depth).max(gun + Vec3::new(0.12, 0.04, 0.06));
    (vec![(lo, hi)], mount)
}

fn blow_gun(a: &mut At, shop: &Shop, p: Vec3) {
    a.mesh(shop.blue, &rounded_box(Vec3::new(0.06, 0.03, 0.022), 0.008, 2), at(p + Vec3::new(-0.04, 0.011, 0.0)));
    a.mesh(
        shop.blue,
        &rounded_box(Vec3::new(0.08, 0.026, 0.02), 0.006, 2),
        at(p + Vec3::new(-0.03, 0.011, 0.035)) * Affine3A::from_rotation_y(-0.6),
    );
    a.tube(shop.steel, &[p + Vec3::new(-0.01, 0.011, 0.0), p + Vec3::new(0.09, 0.011, 0.0)], 0.0035, 8);
}

pub fn balancer(a: &mut At, shop: &Shop, rng: &mut Rng, drop: f32) -> Boxes {
    let housing = *rng.choose(&[shop.yellow, shop.blue, shop.dark, shop.red]);
    a.tube(shop.steel, &[Vec3::ZERO, Vec3::Y * -0.03], 0.004, 6);
    a.mesh(housing, &Mesh::cylinder(0.055, 0.07, 24), at(Vec3::Y * -0.09) * Affine3A::from_rotation_z(FRAC_PI_2));
    a.mesh(housing, &rounded_box(Vec3::new(0.05, 0.05, 0.06), 0.006, 2), at(Vec3::Y * -0.055));
    let tool = Vec3::Y * -drop;
    a.tube(shop.black, &[Vec3::Y * -0.145, tool + Vec3::Y * 0.02], 0.0015, 4);
    let body = *rng.choose(&[shop.dark, shop.black, shop.accent]);
    let housing_box = (Vec3::new(-0.06, -0.15, -0.06), Vec3::new(0.06, 0.0, 0.06));
    if rng.chance(0.5) {
        let len = rng.range(&(0.25..0.35));
        let profile = [
            Vec2::new(0.0, 0.0),
            Vec2::new(0.008, 0.0),
            Vec2::new(0.012, 0.015),
            Vec2::new(0.02, 0.05),
            Vec2::new(0.02, len * 0.45),
            Vec2::new(0.024, len * 0.5),
            Vec2::new(0.024, len),
            Vec2::new(0.0, len),
        ];
        a.lathe(body, &profile, 16, tool - Vec3::Y * len);
        a.block(shop.steel, tool - Vec3::new(0.005, len + 0.012, 0.005), tool - Vec3::new(-0.005, len, -0.005));
        let cable: Vec<Vec3> = (0..=8)
            .map(|k| {
                let t = k as f32 / 8.0;
                tool + Vec3::new(0.03 + 0.15 * t, -0.25 * (t * PI).sin(), 0.05 * t)
            })
            .collect();
        a.tube(shop.black, &cable, 0.004, 6);
        vec![housing_box, (tool - Vec3::new(0.05, len + 0.02, 0.05), tool + Vec3::new(0.2, 0.0, 0.1))]
    } else {
        a.mesh(body, &rounded_box(Vec3::new(0.05, 0.18, 0.06), 0.015, 2), at(tool - Vec3::Y * 0.09));
        a.mesh(body, &rounded_box(Vec3::new(0.035, 0.035, 0.12), 0.01, 2), at(tool + Vec3::new(0.0, -0.05, 0.08)));
        a.mesh(shop.steel, &Mesh::cylinder(0.012, 0.04, 12), at(tool - Vec3::Y * 0.2));
        vec![housing_box, (tool - Vec3::new(0.04, 0.23, 0.04), tool + Vec3::new(0.04, 0.02, 0.15))]
    }
}

pub fn inspection_camera(
    a: &mut At,
    shop: &Shop,
    supplies: &Supplies,
    glow: MaterialId,
    rng: &mut Rng,
    head: Vec3,
) -> (Boxes, Option<Lamp>) {
    let alu = if rng.chance(0.6) { shop.galvanized } else { shop.dark };
    let drop = rng.range(&(0.12..0.2));
    a.mesh(shop.dark, &rounded_box(Vec3::new(0.2, 0.015, 0.2), 0.004, 2), at(Vec3::Y * 0.0075));
    let post = fits::profile_within(&supplies.fits(FitKind::Profile), (head.y + drop - 0.215)..(head.y + drop + 0.185));
    let head = post.map_or(head, |(_, len)| Vec3::new(head.x, 0.015 + len - drop, head.z));
    let top = head.y + drop;
    match post {
        Some((spec, len)) => {
            supplies.place(FitKind::Profile, spec, a.pose * at(Vec3::Y * 0.015), Vec2::splat(0.0205), len + 0.001, Some(0.0));
            if let Some(b) = supplies.fits(FitKind::CornerBracket).into_iter().find(|b| b[0] == 40) {
                for k in 0..2 {
                    let turn = Affine3A::from_rotation_y(k as f32 * PI + if head.x.abs() > head.z.abs() { FRAC_PI_2 } else { 0.0 });
                    let corner = a.pose * turn * at(Vec3::new(0.02, 0.015, 0.0));
                    let (pose, half, height) = fits::bracket_mount(b, corner);
                    supplies.place(FitKind::CornerBracket, b, pose, half, height, Some(0.0));
                }
            }
        }
        None => {
            let mut b = MeshBuilder::new();
            super::fixtures::profile(&mut b, &profile_outline(0.04), Vec3::ZERO, Vec3::Y * top);
            a.mesh(alu, &b.build(), Affine3A::IDENTITY);
        }
    }
    a.tube(alu, &[Vec3::Y * (top - 0.03), Vec3::new(head.x, top - 0.03, head.z)], 0.012, 10);
    let body = *rng.choose(&[shop.black, shop.dark, shop.white, shop.blue]);
    a.mesh(body, &rounded_box(Vec3::new(0.05, 0.06, 0.05), 0.004, 2), at(Vec3::new(head.x, top - 0.06, head.z)));
    let lens = top - 0.09 - head.y;
    a.lathe(shop.black, &[Vec2::new(0.0, 0.0), Vec2::new(0.02, 0.0), Vec2::new(0.02, lens), Vec2::new(0.0, lens)], 16, head);
    a.mesh(shop.glass, &disc(0.014, 16), at(head - Vec3::Y * 0.0005) * Affine3A::from_rotation_x(FRAC_PI_2));
    let lamp = rng.chance(0.5).then(|| {
        let r = rng.range(&(0.05..0.08));
        a.lathe(
            shop.dark,
            &[Vec2::new(r * 0.5, 0.0), Vec2::new(r, 0.0), Vec2::new(r, 0.02), Vec2::new(r * 0.5, 0.02)],
            28,
            head - Vec3::Y * 0.01,
        );
        a.lathe(glow, &[Vec2::new(r * 0.95, 0.0), Vec2::new(r * 0.55, 0.0)], 28, head - Vec3::Y * 0.0105);
        Lamp {
            kind: LampKind::Desk,
            position: head - Vec3::Y * 0.03,
            radius: r * 0.75,
            spot: Some((Vec3::NEG_Y, 0.8)),
            glow: vec![(glow, 1.0 / (PI * r * r * (0.95 * 0.95 - 0.55 * 0.55)))],
            intensity: 0.2..1.5,
        }
    });
    let boxes = vec![
        (Vec3::new(-0.1, 0.0, -0.1), Vec3::new(0.1, top, 0.1)),
        (head - Vec3::new(0.09, 0.03, 0.09), Vec3::new(head.x + 0.09, top, head.z + 0.09)),
    ];
    (boxes, lamp)
}

pub fn label_printer(a: &mut At, shop: &Shop, rng: &mut Rng) -> Boxes {
    let body = *rng.choose(&[shop.dark, shop.white, shop.black, shop.cabinet]);
    let (w, h, d) = (rng.range(&(0.1..0.14)), rng.range(&(0.1..0.15)), rng.range(&(0.17..0.24)));
    a.mesh(body, &rounded_box(Vec3::new(w, h * 0.55, d), 0.01, 2), at(Vec3::Y * h * 0.275));
    a.mesh(body, &rounded_box(Vec3::new(w, h * 0.45, d * 0.8), 0.02, 2), at(Vec3::new(0.0, h * 0.75, -d * 0.08)));
    a.block(shop.black, Vec3::new(-w * 0.35, h * 0.45, d * 0.5 - 0.001), Vec3::new(w * 0.35, h * 0.48, d * 0.5 + 0.0005));
    if rng.chance(0.6) {
        let len = rng.range(&(0.02..0.06));
        a.block(shop.white, Vec3::new(-w * 0.3, h * 0.46, d * 0.5), Vec3::new(w * 0.3, h * 0.462, d * 0.5 + len));
    }
    a.block(shop.screen, Vec3::new(-w * 0.3, h - 0.002, d * 0.1), Vec3::new(w * 0.1, h + 0.001, d * 0.25));
    vec![(Vec3::new(-w * 0.5, 0.0, -d * 0.5), Vec3::new(w * 0.5, h, d * 0.5 + 0.06))]
}

pub fn instruction_stand(a: &mut At, scene: &mut Scene, pal: &Palette, shop: &Shop, rng: &mut Rng) -> Result<Boxes> {
    let tex = scene.add_texture(print::page(rng.below(10_000) as u32))?;
    let page = scene.add_material(Material::plastic(Vec3::ONE, 0.8).base_texture(tex));
    let holder = *rng.choose(&[shop.black, shop.dark, shop.galvanized, pal.white_plastic]);
    let size = if rng.chance(0.4) { Vec2::new(0.297, 0.21) } else { Vec2::new(0.21, 0.297) };
    let lean = rng.range(&(0.25..0.45));
    let pose = at(Vec3::new(0.0, size.y * 0.5 * lean.cos() + 0.01, 0.0)) * Affine3A::from_rotation_x(-lean);
    a.mesh(holder, &rounded_box(Vec3::new(size.x + 0.02, size.y + 0.02, 0.004), 0.002, 1), pose * at(Vec3::Z * -0.003));
    a.mesh(page, &picture(size), pose);
    a.block(holder, Vec3::new(-size.x * 0.5 - 0.01, 0.0, -0.01), Vec3::new(size.x * 0.5 + 0.01, 0.012, 0.03));
    let back = size.y * lean.sin() * 0.5 + 0.06;
    a.tube(holder, &[Vec3::new(0.0, 0.0, -back), pose.transform_point3(Vec3::new(0.0, 0.0, -0.005))], 0.004, 6);
    Ok(vec![(Vec3::new(-size.x * 0.5 - 0.01, 0.0, -back - 0.01), Vec3::new(size.x * 0.5 + 0.01, size.y * lean.cos() + 0.03, 0.035))])
}

pub fn esd_material(scene: &mut Scene, rng: &mut Rng) -> MaterialId {
    let c =
        *rng.choose(&[Vec3::splat(0.25), Vec3::new(0.06, 0.13, 0.28), Vec3::new(0.08, 0.22, 0.12), Vec3::splat(0.03), Vec3::splat(0.4)]);
    scene.add_material(Material::plastic(c * rng.range(&(0.85..1.15)), rng.range(&(0.55..0.85))))
}

pub fn esd_mat(a: &mut At, shop: &Shop, m: MaterialId, size: Vec2, thickness: f32) {
    let h = size * 0.5;
    a.mesh(m, &rounded_box(Vec3::new(size.x, thickness, size.y), thickness * 0.45, 1), at(Vec3::Y * thickness * 0.5));
    let stud = Vec3::new(h.x - 0.04, thickness, -h.y + 0.04);
    a.mesh(shop.steel, &Mesh::cylinder(0.006, 0.006, 12), at(stud + Vec3::Y * 0.003));
    a.tube(shop.black, &[stud + Vec3::Y * 0.006, stud + Vec3::new(0.0, 0.004, -0.03), stud + Vec3::new(0.0, 0.001, -0.06)], 0.002, 5);
}

pub fn insert(a: &mut At, m: MaterialId, shape: &Shape, cells: (usize, usize), foam: Option<f32>) -> (Boxes, f32) {
    let inner = shape.floor_half() - Vec2::splat(0.001);
    let (base, top, t) = match foam {
        Some(below) => (shape.floor + 0.008, (shape.height - below).max(shape.floor + 0.025), 0.014),
        None => (shape.floor, shape.height - 0.006, 0.0025),
    };
    let mut walls: Boxes = Vec::new();
    if foam.is_some() {
        a.block(m, Vec3::new(-inner.x, shape.floor, -inner.y), Vec3::new(inner.x, base, inner.y));
        walls.push((Vec3::new(-inner.x, base, -inner.y), Vec3::new(inner.x, top, -inner.y + t)));
        walls.push((Vec3::new(-inner.x, base, inner.y - t), Vec3::new(inner.x, top, inner.y)));
        walls.push((Vec3::new(-inner.x, base, -inner.y), Vec3::new(-inner.x + t, top, inner.y)));
        walls.push((Vec3::new(inner.x - t, base, -inner.y), Vec3::new(inner.x, top, inner.y)));
    }
    for i in 1..cells.0 {
        let x = -inner.x + 2.0 * inner.x * i as f32 / cells.0 as f32;
        walls.push((Vec3::new(x - t * 0.5, base, -inner.y), Vec3::new(x + t * 0.5, top, inner.y)));
    }
    for j in 1..cells.1 {
        let z = -inner.y + 2.0 * inner.y * j as f32 / cells.1 as f32;
        walls.push((Vec3::new(-inner.x, base, z - t * 0.5), Vec3::new(inner.x, top, z + t * 0.5)));
    }
    for &(lo, hi) in &walls {
        a.block(m, lo, hi);
    }
    (walls, base)
}

pub struct Cart {
    pub shelves: Vec<f32>,
    pub lip: f32,
    pub half: Vec2,
}

#[allow(clippy::too_many_arguments)]
pub fn kitting_cart(a: &mut At, shop: &Shop, supplies: &Supplies, m: MaterialId, shelf: MaterialId, rng: &mut Rng, size: Vec3) -> Cart {
    let (hx, hz) = (size.x * 0.5, size.z * 0.5);
    let t = 0.03;
    let castors = Castors::pick(supplies, rng);
    let wheel = castors.map_or(0.1, |c| c.height - 0.02);
    for (sx, sz) in [(-1.0f32, -1.0f32), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
        let p = Vec3::new(sx * (hx - t * 0.5), 0.0, sz * (hz - t * 0.5));
        a.block(m, p + Vec3::new(-t * 0.5, wheel + 0.02, -t * 0.5), p + Vec3::new(t * 0.5, size.y + 0.04, t * 0.5));
        if let Some(c) = castors {
            c.place(supplies, a.pose * at(p));
            continue;
        }
        a.block(shop.dark, p + Vec3::new(-0.03, wheel, -0.03), p + Vec3::new(0.03, wheel + 0.02, 0.03));
        a.mesh(
            shop.black,
            &Mesh::cylinder(wheel * 0.45, 0.03, 16),
            at(p + Vec3::new(0.0, wheel * 0.45, 0.01)) * Affine3A::from_rotation_z(FRAC_PI_2),
        );
    }
    let n = 2 + rng.below(2);
    let lip = rng.range(&(0.02..0.04));
    let low = wheel + 0.12;
    let mut shelves = Vec::new();
    for k in 0..n {
        let y = low + (size.y - low) * k as f32 / (n - 1) as f32;
        a.block(shelf, Vec3::new(-hx, y - 0.015, -hz), Vec3::new(hx, y, hz));
        for (lo, hi) in [
            (Vec3::new(-hx, y, -hz), Vec3::new(hx, y + lip, -hz + 0.004)),
            (Vec3::new(-hx, y, hz - 0.004), Vec3::new(hx, y + lip, hz)),
            (Vec3::new(-hx, y, -hz), Vec3::new(-hx + 0.004, y + lip, hz)),
            (Vec3::new(hx - 0.004, y, -hz), Vec3::new(hx, y + lip, hz)),
        ] {
            a.block(shelf, lo, hi);
        }
        shelves.push(y);
    }
    let side = if rng.chance(0.5) { 1.0 } else { -1.0 };
    let hy = size.y + rng.range(&(0.1..0.2));
    let x = side * (hx + 0.06);
    let handle = [
        Vec3::new(side * hx, size.y - 0.1, -hz + 0.05),
        Vec3::new(x, hy, -hz + 0.05),
        Vec3::new(x, hy, hz - 0.05),
        Vec3::new(side * hx, size.y - 0.1, hz - 0.05),
    ];
    a.tube(m, &handle, 0.012, 8);
    Cart { shelves, lip, half: Vec2::new(hx - 0.004, hz - 0.004) }
}

pub fn stool(a: &mut At, shop: &Shop, rng: &mut Rng) -> Boxes {
    let h = rng.range(&(0.55..0.8));
    let seat = *rng.choose(&[shop.black, shop.dark, shop.blue]);
    for k in 0..5 {
        let d = Vec2::from_angle(TAU * k as f32 / 5.0) * 0.3;
        a.tube(shop.dark, &[Vec3::Y * 0.06, Vec3::new(d.x, 0.03, d.y)], 0.014, 6);
        a.mesh(shop.black, &Mesh::cylinder(0.02, 0.03, 10), at(Vec3::new(d.x, 0.015, d.y)));
    }
    a.tube(shop.steel, &[Vec3::Y * 0.06, Vec3::Y * (h - 0.05)], 0.025, 12);
    let cushion = [Vec2::new(0.0, 0.0), Vec2::new(0.17, 0.0), Vec2::new(0.18, 0.04), Vec2::new(0.16, 0.06), Vec2::new(0.0, 0.065)];
    a.lathe(seat, &cushion, 28, Vec3::Y * (h - 0.06));
    vec![(Vec3::new(-0.3, 0.0, -0.3), Vec3::new(0.3, h + 0.01, 0.3))]
}

pub fn floor_mat(a: &mut At, shop: &Shop, size: Vec2) {
    a.mesh(shop.black, &rounded_box(Vec3::new(size.x, 0.014, size.y), 0.006, 1), at(Vec3::Y * 0.007));
}

pub fn shelf_things(a: &mut At, shop: &Shop, pal: &Palette, rng: &mut Rng, (x0, x1): (f32, f32), room: f32, depth: f32) {
    let mut x = x0 + rng.range(&(0.0..0.1));
    while x < x1 - 0.1 {
        let w = rng.range(&(0.1..0.35)).min(x1 - x);
        if rng.chance(0.7) {
            let mut b = a.then(at(Vec3::new(x + w * 0.5, 0.0, 0.0)));
            match rng.below(3) {
                0 => {
                    props::binders(&mut b, pal, rng, Vec3::new(w, room.min(0.32), depth));
                }
                1 => {
                    let h = (room * rng.range(&(0.4..0.9))).min(0.3);
                    props::carton(&mut b, pal, rng, Vec3::new(w - 0.01, h, depth - 0.03))
                }
                _ => factory::small_bin(&mut b, *rng.choose(&shop.bins), Vec3::new(w - 0.01, room.min(0.15), depth - 0.03)),
            }
        }
        x += w + rng.range(&(0.01..0.1));
    }
}
