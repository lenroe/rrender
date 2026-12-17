use std::f32::consts::{FRAC_PI_2, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender::Result;
use rrender::scene::Scene;
use rrender_model::{Material, Mesh, Rng};

use super::images;
use super::materials::Palette;
use super::mesh::lathe;
use super::noise::fbm2;
use super::place::{Boxes, at, at_ypr};
use super::print;
use super::props;
use super::shapes::{At, disc, grid_surface, picture, shell};

pub fn framed_art(a: &mut At, scene: &mut Scene, pal: &Palette, rng: &mut Rng, size: Vec2, y: f32) -> Result<Boxes> {
    let border = rng.range(&(0.015..0.045));
    let depth = rng.range(&(0.015..0.035));
    let frame = *rng.choose(&[pal.wood, pal.wood2, pal.black, pal.painted, pal.brass, pal.white_plastic]);
    let mat = rng.chance(0.55);
    let inner = size - Vec2::splat(2.0 * border);
    let image = if mat { inner * rng.range(&(0.6..0.8)) } else { inner };
    let tex = scene.add_texture(images::art(rng.below(100_000) as u32, image.x / image.y))?;
    let print = scene.add_material(Material::plastic(Vec3::ONE, if rng.chance(0.3) { 0.2 } else { 0.7 }).base_texture(tex));
    let tilt = rng.range(&(-0.012..0.012));
    let mut f = a.then(at_ypr(Vec3::new(0.0, y, 0.0), 0.0, 0.0, tilt));
    let (hx, hy) = (size.x * 0.5, size.y * 0.5);
    for (min, max) in [
        (Vec3::new(-hx, hy - border, 0.0), Vec3::new(hx, hy, depth)),
        (Vec3::new(-hx, -hy, 0.0), Vec3::new(hx, -hy + border, depth)),
        (Vec3::new(-hx, -hy + border, 0.0), Vec3::new(-hx + border, hy - border, depth)),
        (Vec3::new(hx - border, -hy + border, 0.0), Vec3::new(hx, hy - border, depth)),
    ] {
        f.rounded(frame, (min + max) * 0.5, max - min, 0.003);
    }
    let back = depth * 0.4;
    if mat {
        f.mesh(pal.paper, &picture(inner), at(Vec3::Z * back));
    }
    f.mesh(print, &picture(image), at(Vec3::Z * (back + 0.001)));
    let r = (hx + hy) * tilt.abs() + 0.002;
    Ok(vec![(Vec3::new(-hx - r, y - hy - r, 0.0), Vec3::new(hx + r, y + hy + r, depth))])
}

pub fn poster(a: &mut At, scene: &mut Scene, pal: &Palette, rng: &mut Rng, width: f32, y: f32) -> Result<Boxes> {
    let size = Vec2::new(width, width * 1.41);
    let seed = rng.below(100_000) as u32;
    let tex = scene.add_texture(print::poster(images::palette(seed + 100), seed))?;
    let m = scene.add_material(Material::plastic(Vec3::ONE, 0.5).base_texture(tex));
    let curl = rng.range(&(0.0..0.012));
    let mut sheet = grid_surface(8, 10, |u, v| {
        let (x, yy) = ((u - 0.5) * size.x, (0.5 - v) * size.y);
        let corner = ((u - 0.5).abs() * 2.0).powi(3) * ((v - 0.5).abs() * 2.0).powi(3);
        Vec3::new(x, yy, 0.002 + curl * corner + 0.002 * (u * 7.0 + v * 3.0).sin().abs())
    });
    sheet.compute_normals();
    a.mesh(m, &sheet, at(Vec3::Y * y));
    for (sx, sy) in [(-1.0f32, 1.0f32), (1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)] {
        let c = Vec3::new(sx * (size.x * 0.5 - 0.02), y + sy * (size.y * 0.5 - 0.02), 0.0045);
        a.mesh(pal.tape, &Mesh::cuboid(Vec3::new(0.04, 0.015, 0.001)), at_ypr(c, 0.0, 0.0, sx * sy * 0.785));
    }
    Ok(vec![(Vec3::new(-size.x * 0.5, y - size.y * 0.5, 0.0), Vec3::new(size.x * 0.5, y + size.y * 0.5, 0.02))])
}

pub fn pinboard(a: &mut At, scene: &mut Scene, pal: &Palette, rng: &mut Rng, size: Vec2, y: f32) -> Result<Boxes> {
    let tex = scene.add_texture(images::cork(rng.below(1000) as u32))?;
    let cork =
        scene.add_material(Material { base_color_texture: Some(tex), uv_scale: Vec2::splat(3.0), ..Material::plastic(Vec3::ONE, 0.95) });
    let (hx, hy) = (size.x * 0.5, size.y * 0.5);
    a.block(cork, Vec3::new(-hx, y - hy, 0.0), Vec3::new(hx, y + hy, 0.012));
    let frame = *rng.choose(&[pal.wood, pal.wood2, pal.steel, pal.black]);
    let f = 0.015;
    for (min, max) in [
        (Vec3::new(-hx - f, y + hy, 0.0), Vec3::new(hx + f, y + hy + f, 0.018)),
        (Vec3::new(-hx - f, y - hy - f, 0.0), Vec3::new(hx + f, y - hy, 0.018)),
        (Vec3::new(-hx - f, y - hy, 0.0), Vec3::new(-hx, y + hy, 0.018)),
        (Vec3::new(hx, y - hy, 0.0), Vec3::new(hx + f, y + hy, 0.018)),
    ] {
        a.block(frame, min, max);
    }
    let page = scene.add_texture(print::page(rng.below(10_000) as u32))?;
    let page = scene.add_material(Material::plastic(Vec3::ONE, 0.8).base_texture(page));
    let seed = rng.below(10_000) as u32;
    let poster = scene.add_texture(print::poster(images::palette(seed + 100), seed))?;
    let poster = scene.add_material(Material::plastic(Vec3::ONE, 0.5).base_texture(poster));
    let notes = [
        scene.add_material(Material::plastic(Vec3::new(0.85, 0.75, 0.2), 0.8)),
        scene.add_material(Material::plastic(Vec3::new(0.4, 0.7, 0.75), 0.8)),
        scene.add_material(Material::plastic(Vec3::new(0.85, 0.45, 0.55), 0.8)),
    ];
    let n = 3 + rng.below(6);
    for k in 0..n {
        let (m, s) = match k % 4 {
            0 => (page, Vec2::new(0.21, 0.297) * rng.range(&(0.6..1.0))),
            1 => (poster, Vec2::new(0.1, 0.15)),
            _ => (notes[rng.below(3)], Vec2::splat(0.076)),
        };
        let s = s.min(size - Vec2::splat(0.04));
        let c = Vec2::new(rng.range(&(-1.0..1.0)) * (hx - s.x * 0.5 - 0.01), y + rng.range(&(-1.0..1.0)) * (hy - s.y * 0.5 - 0.01));
        let z = 0.0125 + 0.0008 * k as f32;
        a.mesh(m, &picture(s), at_ypr(Vec3::new(c.x, c.y, z), 0.0, 0.0, rng.range(&(-0.12..0.12))));
        let pin = *rng.choose(&[pal.accent, pal.cloth, pal.brass]);
        a.mesh(pin, &Mesh::uv_sphere(0.005, 8, 6), at(Vec3::new(c.x, c.y + s.y * 0.4, z + 0.004)));
    }
    Ok(vec![(Vec3::new(-hx - f, y - hy - f, 0.0), Vec3::new(hx + f, y + hy + f, 0.03))])
}

pub fn clock(a: &mut At, scene: &mut Scene, pal: &Palette, rng: &mut Rng, radius: f32, y: f32) -> Result<Boxes> {
    let rim = *rng.choose(&[pal.black, pal.wood, pal.steel, pal.white_plastic, pal.brass]);
    let d = rng.range(&(0.03..0.05));
    let profile = [
        Vec2::new(radius - 0.016, d - 0.006),
        Vec2::new(radius - 0.01, d),
        Vec2::new(radius, d - 0.004),
        Vec2::new(radius, 0.004),
        Vec2::new(radius - 0.012, 0.0),
    ];
    let face = a.pose * at(Vec3::Y * y) * Affine3A::from_rotation_x(FRAC_PI_2);
    a.kit.add(rim, &lathe(&profile, 48), face);
    let tex = scene.add_texture(images::clock_face(rng.below(10_000) as u32))?;
    let dial = scene.add_material(Material::plastic(Vec3::ONE, 0.5).base_texture(tex));
    a.mesh(dial, &disc(radius - 0.012, 40), at(Vec3::new(0.0, y, d - 0.012)));
    let t = rng.f32();
    for (angle, len, w, z) in [(t * TAU, 0.55, 0.012, d - 0.009), ((t * 12.0).fract() * TAU, 0.8, 0.008, d - 0.007)] {
        let rot = Affine3A::from_rotation_z(-angle);
        a.mesh(
            pal.black_plastic,
            &Mesh::cuboid(Vec3::new(w, radius * len, 0.002)),
            at(Vec3::new(0.0, y, z)) * rot * at(Vec3::Y * radius * len * 0.4),
        );
    }
    Ok(vec![(Vec3::new(-radius, y - radius, 0.0), Vec3::new(radius, y + radius, d))])
}

pub fn mirror(a: &mut At, scene: &mut Scene, pal: &Palette, rng: &mut Rng, size: Vec2, y: f32) -> Boxes {
    let glass = scene.add_material(Material::metal(Vec3::splat(0.85), rng.range(&(0.01..0.04))).worn(0.0, rng.range(&(0.0..0.6)), 0.0));
    let border = if rng.chance(0.6) { rng.range(&(0.02..0.05)) } else { 0.0 };
    let frame = *rng.choose(&[pal.wood, pal.black, pal.brass, pal.painted]);
    let (hx, hy) = (size.x * 0.5, size.y * 0.5);
    if border > 0.0 {
        for (min, max) in [
            (Vec3::new(-hx, hy - border, 0.0), Vec3::new(hx, hy, 0.03)),
            (Vec3::new(-hx, -hy, 0.0), Vec3::new(hx, -hy + border, 0.03)),
            (Vec3::new(-hx, -hy + border, 0.0), Vec3::new(-hx + border, hy - border, 0.03)),
            (Vec3::new(hx - border, -hy + border, 0.0), Vec3::new(hx, hy - border, 0.03)),
        ] {
            a.rounded(frame, (min + max) * 0.5 + Vec3::Y * y, max - min, 0.004);
        }
    }
    let inner = size - Vec2::splat(2.0 * border);
    a.block(pal.black_plastic, Vec3::new(-inner.x * 0.5, y - inner.y * 0.5, 0.0), Vec3::new(inner.x * 0.5, y + inner.y * 0.5, 0.012));
    a.mesh(glass, &picture(inner - Vec2::splat(0.004)), at(Vec3::new(0.0, y, 0.0125)));
    vec![(Vec3::new(-hx, y - hy, 0.0), Vec3::new(hx, y + hy, 0.03))]
}

pub fn curtains(a: &mut At, scene: &mut Scene, pal: &Palette, rng: &mut Rng, width: f32, top: f32, bottom: f32) -> Boxes {
    let rod_y = top + rng.range(&(0.08..0.16));
    let z = 0.11;
    let half = width * 0.5 + rng.range(&(0.15..0.28));
    let rod = *rng.choose(&[pal.black, pal.brass, pal.steel, pal.wood2]);
    a.tube(rod, &[Vec3::new(-half - 0.04, rod_y, z), Vec3::new(half + 0.04, rod_y, z)], 0.011, 12);
    for sx in [-1.0f32, 1.0] {
        a.mesh(rod, &Mesh::uv_sphere(0.022, 12, 8), at(Vec3::new(sx * (half + 0.04), rod_y, z)));
        a.block(rod, Vec3::new(sx * (half - 0.08) - 0.01, rod_y - 0.01, 0.0), Vec3::new(sx * (half - 0.08) + 0.01, rod_y + 0.01, z));
    }
    let colors = [
        Vec3::new(0.75, 0.7, 0.6),
        Vec3::splat(0.7),
        Vec3::new(0.2, 0.25, 0.3),
        Vec3::new(0.45, 0.35, 0.2),
        Vec3::new(0.3, 0.35, 0.25),
        Vec3::new(0.5, 0.15, 0.1),
    ];
    let fabric = pal.fabric(scene, *rng.choose(&colors) * rng.range(&(0.8..1.15)));
    let panels: &[f32] = if rng.chance(0.75) {
        &[-1.0, 1.0]
    } else if rng.chance(0.5) {
        &[-1.0]
    } else {
        &[1.0]
    };
    let drop = rod_y - 0.03 - bottom;
    for &side in panels {
        let cover = rng.range(&(0.12..0.4)) * width * if panels.len() == 1 { 1.5 } else { 1.0 };
        let pw = (half - width * 0.5) + cover;
        let x0 = side * (half - pw * 0.5);
        let seed = rng.below(1000) as u32;
        let folds = (pw / 0.09).max(3.0);
        let phase = rng.f32() * TAU;
        let amp = rng.range(&(0.018..0.03));
        let mut mesh = grid_surface((folds * 8.0) as u32, 20, |u, v| {
            let wobble = (fbm2(Vec2::new(u * 3.0, v * 1.5), 3, seed) - 0.5) * 2.0;
            let ph = u * folds * TAU + phase + wobble;
            let x = (u - 0.5) * pw * (1.0 + 0.1 * v * v);
            Vec3::new(x0 + x, rod_y - 0.03 - v * drop, z + amp * ph.sin() * (0.7 + 0.3 * v))
        });
        for (uv, p) in mesh.uvs.iter_mut().zip(&mesh.positions) {
            *uv = Vec2::new(p.x, p.y) * 0.0125;
        }
        a.mesh(fabric, &mesh, Affine3A::IDENTITY);
    }
    vec![(Vec3::new(-half - 0.07, bottom, 0.0), Vec3::new(half + 0.07, rod_y + 0.025, z + 0.04))]
}

pub fn venetian_blind(a: &mut At, pal: &Palette, rng: &mut Rng, width: f32, bottom: f32, top: f32) -> Boxes {
    let m = *rng.choose(&[pal.white_plastic, pal.enamel, pal.wood, pal.steel, pal.black]);
    let w = width + 0.08;
    let head = top + 0.06;
    a.block(m, Vec3::new(-w * 0.5, head, 0.025), Vec3::new(w * 0.5, head + 0.04, 0.075));
    let lowered = rng.range(&(0.15..0.9));
    let low = top - (top - bottom - 0.03) * lowered;
    let tilt = rng.range(&(0.0..1.2));
    let pitch = 0.022;
    let stack = ((1.0 - lowered) * (top - bottom) / pitch).max(1.0) as u32;
    let mut y = head - 0.004;
    let mut k = 0;
    while y > low || k < stack {
        let stacked = k < stack;
        let slat = Mesh::cuboid(Vec3::new(w - 0.01, 0.0015, 0.025));
        a.mesh(m, &slat, at_ypr(Vec3::new(0.0, y, 0.05), 0.0, if stacked { 0.0 } else { tilt }, 0.0));
        y -= if stacked { 0.003 } else { pitch };
        k += 1;
    }
    a.block(m, Vec3::new(-w * 0.5 + 0.005, y - 0.01, 0.036), Vec3::new(w * 0.5 - 0.005, y, 0.064));
    a.tube(
        pal.white_plastic,
        &[Vec3::new(w * 0.5 - 0.03, head, 0.07), Vec3::new(w * 0.5 - 0.03, (y + 0.2).min(head - 0.1), 0.072)],
        0.0015,
        4,
    );
    vec![(Vec3::new(-w * 0.5, y - 0.011, 0.0), Vec3::new(w * 0.5, head + 0.04, 0.08))]
}

pub fn roller_blind(a: &mut At, scene: &mut Scene, pal: &Palette, rng: &mut Rng, width: f32, bottom: f32, top: f32) -> Boxes {
    let colors = [Vec3::splat(0.8), Vec3::new(0.75, 0.7, 0.6), Vec3::splat(0.35), Vec3::new(0.25, 0.3, 0.35)];
    let fabric = pal.fabric(scene, *rng.choose(&colors));
    let w = width + 0.06;
    let roll_y = top + 0.08;
    a.tube(pal.white_plastic, &[Vec3::new(-w * 0.5, roll_y, 0.05), Vec3::new(w * 0.5, roll_y, 0.05)], 0.025, 16);
    let low = top - (top - bottom - 0.05) * rng.range(&(0.1..0.6));
    a.mesh(fabric, &picture(Vec2::new(w - 0.02, roll_y - low)), at(Vec3::new(0.0, (roll_y + low) * 0.5, 0.026)));
    a.block(pal.white_plastic, Vec3::new(-w * 0.5 + 0.01, low - 0.02, 0.02), Vec3::new(w * 0.5 - 0.01, low, 0.034));
    vec![(Vec3::new(-w * 0.5, low - 0.02, 0.0), Vec3::new(w * 0.5, roll_y + 0.026, 0.076))]
}

pub fn vessel(a: &mut At, pal: &Palette, rng: &mut Rng) -> Boxes {
    let m = if rng.chance(0.6) { pal.ceramic } else { pal.terracotta };
    if rng.chance(0.5) {
        let (r, h) = (rng.range(&(0.1..0.15)), rng.range(&(0.05..0.09)));
        let profile = [Vec2::new(0.0, 0.0), Vec2::new(r * 0.5, 0.0), Vec2::new(r * 0.9, h * 0.6), Vec2::new(r, h)];
        a.lathe(m, &shell(&profile, 0.005), 32, Vec3::ZERO);
        return vec![(Vec3::new(-r, 0.0, -r), Vec3::new(r, h, r))];
    }
    let (r, h) = (rng.range(&(0.05..0.08)), rng.range(&(0.18..0.3)));
    props::vase(a, m, rng, r, h);
    vec![(Vec3::new(-r, 0.0, -r), Vec3::new(r, h, r))]
}
