use std::f32::consts::{FRAC_PI_2, PI};

use glam::{Affine3A, Vec2, Vec3};
use rrender::Result;
use rrender::scene::{MaterialId, Scene};
use rrender_model::{Material, Mesh, Rng};

use super::images;
use super::materials::{Palette, fabric_color};
use super::mesh::rounded_box;
use super::place::{Boxes, at, at_yaw, at_ypr};
use super::print;
use super::props;
use super::shapes::{At, picture, shell, soft_box};

fn screen(scene: &mut Scene, rng: &mut Rng) -> Result<MaterialId> {
    Ok(if rng.chance(0.55) {
        let tex = scene.add_texture(images::screen(rng.below(10_000) as u32))?;
        scene.add_material(Material {
            emission_texture: Some(tex),
            emission: Vec3::ONE,
            emission_strength: rng.range(&(0.3..0.9)),
            ..Material::plastic(Vec3::splat(0.02), 0.1)
        })
    } else {
        scene.add_material(Material::plastic(Vec3::splat(0.015), 0.05).clearcoat(1.0, 0.02))
    })
}

pub fn monitor(a: &mut At, scene: &mut Scene, pal: &Palette, rng: &mut Rng, width: f32) -> Result<Boxes> {
    let body = if rng.chance(0.7) { pal.black_plastic } else { pal.steel };
    let h = width * rng.range(&(0.56..0.62));
    a.rounded(body, Vec3::new(0.0, 0.006, -0.02), Vec3::new(0.22, 0.012, 0.17), 0.006);
    let lift = rng.range(&(0.08..0.15));
    a.mesh(
        body,
        &rounded_box(Vec3::new(0.05, lift + h * 0.5, 0.025), 0.006, 2),
        at_ypr(Vec3::new(0.0, (lift + h * 0.5) * 0.5, -0.07), 0.0, -0.08, 0.0),
    );
    let panel = at_ypr(Vec3::new(0.0, lift + h * 0.5, -0.045), 0.0, -0.06, 0.0);
    a.mesh(body, &rounded_box(Vec3::new(width, h, 0.022), 0.005, 2), panel);
    a.mesh(body, &rounded_box(Vec3::new(width * 0.4, h * 0.4, 0.03), 0.01, 2), panel * at(Vec3::Z * -0.02));
    let glass = screen(scene, rng)?;
    a.mesh(glass, &picture(Vec2::new(width - 0.016, h - 0.02)), panel * at(Vec3::Z * 0.0112));
    Ok(vec![(Vec3::new(-width * 0.5, 0.0, -0.12), Vec3::new(width * 0.5, lift + h + 0.02, 0.07))])
}

pub fn laptop(a: &mut At, scene: &mut Scene, pal: &Palette, rng: &mut Rng) -> Result<Boxes> {
    let body = *rng.choose(&[pal.steel, pal.black_plastic, pal.white_plastic]);
    let (w, d) = (rng.range(&(0.3..0.36)), rng.range(&(0.21..0.25)));
    a.rounded(body, Vec3::new(0.0, 0.008, 0.0), Vec3::new(w, 0.016, d), 0.006);
    if rng.chance(0.3) {
        a.rounded(body, Vec3::new(0.0, 0.0205, 0.0), Vec3::new(w, 0.009, d), 0.004);
        return Ok(vec![(Vec3::new(-w * 0.5, 0.0, -d * 0.5), Vec3::new(w * 0.5, 0.025, d * 0.5))]);
    }
    a.block(pal.black_plastic, Vec3::new(-w * 0.42, 0.016, -d * 0.4), Vec3::new(w * 0.42, 0.0165, -d * 0.02));
    a.block(body, Vec3::new(-w * 0.15, 0.016, d * 0.08), Vec3::new(w * 0.15, 0.0163, d * 0.42));
    let open = rng.range(&(1.75..2.05));
    let hinge = at(Vec3::new(0.0, 0.016, -d * 0.5)) * Affine3A::from_rotation_x(-(PI - open));
    a.mesh(body, &rounded_box(Vec3::new(w, 0.007, d), 0.003, 1), hinge * at(Vec3::new(0.0, 0.0035, d * 0.5)));
    let glass = screen(scene, rng)?;
    let face = hinge * at(Vec3::new(0.0, -0.0002, d * 0.5)) * Affine3A::from_rotation_x(FRAC_PI_2);
    a.mesh(glass, &picture(Vec2::new(w - 0.02, d - 0.02)), face);
    let back = (PI - open).sin() * d;
    Ok(vec![(
        Vec3::new(-w * 0.5, 0.0, -d * 0.5 - (-(open.cos()) * d).max(0.0) - 0.01),
        Vec3::new(w * 0.5, 0.02 + back.max(0.0) + 0.01, d * 0.5),
    )])
}

pub fn keyboard(a: &mut At, pal: &Palette, rng: &mut Rng) -> Boxes {
    let body = if rng.chance(0.6) { pal.black_plastic } else { pal.white_plastic };
    let keys = if rng.chance(0.7) { body } else { pal.white_plastic };
    let (w, d) = (rng.range(&(0.36..0.44)), 0.13);
    a.mesh(body, &rounded_box(Vec3::new(w, 0.018, d), 0.005, 2), at_ypr(Vec3::new(0.0, 0.011, 0.0), 0.0, 0.05, 0.0));
    let pitch = 0.019;
    let cols = ((w - 0.02) / pitch) as i32;
    for row in 0..5 {
        for col in 0..cols {
            let x = -w * 0.5 + 0.012 + (col as f32 + 0.5) * pitch;
            let z = -d * 0.5 + 0.016 + row as f32 * pitch;
            if row == 4 && (col > cols / 4 && col < cols * 3 / 4) {
                continue;
            }
            a.rounded(keys, Vec3::new(x, 0.022 - row as f32 * 0.001, z), Vec3::new(0.016, 0.006, 0.016), 0.002);
        }
    }
    a.rounded(keys, Vec3::new(0.0, 0.018, -d * 0.5 + 0.016 + 4.0 * pitch), Vec3::new(w * 0.45, 0.006, 0.016), 0.002);
    let mut out = vec![(Vec3::new(-w * 0.5, 0.0, -d * 0.5), Vec3::new(w * 0.5, 0.03, d * 0.5))];
    if rng.chance(0.7) {
        let p = Vec3::new(w * 0.5 + 0.09, 0.0, rng.range(&(-0.03..0.03)));
        let mouse = soft_box(Vec3::new(0.062, 0.034, 0.11), 0.016, 3, 4, &|q, _| {
            let dome = 1.0 - (q.z / 0.055 - 0.2).powi(2) * 0.6;
            Vec3::new(q.x, (q.y + 0.017) * dome.max(0.3), q.z)
        });
        a.mesh(body, &mouse, at_yaw(p, rng.range(&(-0.3..0.3))));
        out.push((p - Vec3::new(0.065, 0.0, 0.065), p + Vec3::new(0.065, 0.04, 0.065)));
    }
    out
}

pub fn papers(a: &mut At, scene: &mut Scene, pal: &Palette, rng: &mut Rng) -> Result<Boxes> {
    let tex = scene.add_texture(print::page(rng.below(10_000) as u32))?;
    let page = scene.add_material(Material::plastic(Vec3::ONE, 0.8).base_texture(tex));
    let n = 1 + rng.below(4);
    let size = Vec2::new(0.21, 0.297);
    let mut reach = 0.0f32;
    for k in 0..n {
        let yaw = rng.range(&(-0.35..0.35));
        let off = Vec3::new(rng.range(&(-0.02..0.02)), 0.0005 + k as f32 * 0.0006, rng.range(&(-0.02..0.02)));
        let pose = at_yaw(off, yaw);
        a.mesh(pal.paper, &Mesh::cuboid(Vec3::new(size.x, 0.0004, size.y)), pose);
        a.mesh(page, &picture(size - Vec2::splat(0.001)), pose * at(Vec3::Y * 0.00025) * Affine3A::from_rotation_x(-FRAC_PI_2));
        reach = reach.max((size.x + size.y) * 0.5 * yaw.abs() + off.x.abs().max(off.z.abs()));
    }
    let h = size * 0.5 + Vec2::splat(reach + 0.005);
    Ok(vec![(Vec3::new(-h.x, 0.0, -h.y), Vec3::new(h.x, 0.004, h.y))])
}

pub fn notebook(a: &mut At, scene: &mut Scene, pal: &Palette, rng: &mut Rng) -> Boxes {
    let color = fabric_color(rng);
    let cover = scene.add_material(Material::plastic(color, rng.range(&(0.4..0.8))));
    let (w, d, t) = (rng.range(&(0.13..0.18)), rng.range(&(0.19..0.24)), rng.range(&(0.008..0.018)));
    a.rounded(cover, Vec3::new(0.0, t * 0.5, 0.0), Vec3::new(w, t, d), 0.002);
    a.block(pal.paper, Vec3::new(-w * 0.5 + 0.004, 0.001, -d * 0.5 + 0.002), Vec3::new(w * 0.5 + 0.0005, t - 0.001, d * 0.5 - 0.002));
    if rng.chance(0.5) {
        let yaw = rng.range(&(-0.6..0.6));
        let dir = Vec3::new(yaw.sin(), 0.0, yaw.cos()) * 0.07;
        a.tube(pal.black_plastic, &[Vec3::new(0.0, t + 0.005, 0.0) - dir, Vec3::new(0.0, t + 0.005, 0.0) + dir], 0.005, 8);
    }
    vec![(Vec3::new(-w * 0.5 - 0.01, 0.0, -d * 0.5 - 0.01), Vec3::new(w * 0.5 + 0.01, t + 0.012, d * 0.5 + 0.01))]
}

pub fn pen_cup(a: &mut At, scene: &mut Scene, pal: &Palette, rng: &mut Rng) -> Boxes {
    let r = rng.range(&(0.03..0.045));
    let h = rng.range(&(0.08..0.11));
    let m = *rng.choose(&[pal.ceramic, pal.steel, pal.black, pal.terracotta]);
    a.lathe(m, &shell(&[Vec2::new(0.0, 0.0), Vec2::new(r, 0.0), Vec2::new(r, h)], 0.003), 24, Vec3::ZERO);
    let n = 3 + rng.below(5);
    let mut top = h;
    for _ in 0..n {
        let color = *rng.choose(&[
            Vec3::new(0.02, 0.05, 0.3),
            Vec3::splat(0.02),
            Vec3::new(0.5, 0.02, 0.02),
            Vec3::new(0.7, 0.55, 0.05),
            Vec3::splat(0.8),
        ]);
        let pen = scene.add_material(Material::plastic(color, 0.4));
        let base = Vec2::from_angle(rng.f32() * PI * 2.0) * r * rng.range(&(0.0..0.6));
        let len = rng.range(&(0.13..0.17));
        let lean = Vec2::from_angle(rng.f32() * PI * 2.0) * rng.range(&(0.02..0.04));
        let p0 = Vec3::new(base.x, 0.004, base.y);
        let mut dir = Vec3::new(lean.x, 1.0, lean.y).normalize() * len;
        let at_rim = Vec2::new(p0.x + dir.x * h / dir.y, p0.z + dir.z * h / dir.y);
        if at_rim.length() > r - 0.006 {
            dir = Vec3::new(-lean.x, 1.0, -lean.y).normalize() * len;
        }
        a.tube(pen, &[p0, p0 + dir], 0.0045, 6);
        top = top.max(p0.y + dir.y);
    }
    vec![(Vec3::new(-r - 0.03, 0.0, -r - 0.03), Vec3::new(r + 0.03, top + 0.005, r + 0.03))]
}

pub fn mug(a: &mut At, scene: &mut Scene, scans: &props::Scans, rng: &mut Rng) -> Boxes {
    if let Some(s) = scans.mug() {
        scans.put(props::YCB_MUG, s, a.pose, rng.range(&(0.0..std::f32::consts::TAU)));
        let r = 0.5 * s.x.hypot(s.z);
        return vec![(Vec3::new(-r, 0.0, -r), Vec3::new(r, s.y, r))];
    }
    if scans.has(crate::stage::Household::Mug) {
        let (r, h) = (0.08, 0.115);
        scans.put_household(crate::stage::Household::Mug, a.pose, glam::Vec2::splat(r), h);
        return vec![(Vec3::new(-r, 0.0, -r), Vec3::new(r, h, r))];
    }
    let r = rng.range(&(0.037..0.045));
    let h = rng.range(&(0.085..0.105));
    let color =
        *rng.choose(&[Vec3::splat(0.8), Vec3::new(0.05, 0.1, 0.2), Vec3::new(0.6, 0.1, 0.05), Vec3::splat(0.05), Vec3::new(0.7, 0.6, 0.3)]);
    let glaze = scene.add_material(Material::plastic(color, 0.1).clearcoat(0.8, 0.03));
    let coffee = rng.chance(0.4).then(|| scene.add_material(Material::plastic(Vec3::new(0.05, 0.025, 0.01), 0.05)));
    props::cup(a, glaze, coffee, r, h, false);
    vec![(Vec3::new(-r, 0.0, -r), Vec3::new(r, h, r))]
}

pub fn phone(a: &mut At, pal: &Palette, rng: &mut Rng) -> Boxes {
    let (w, d) = (rng.range(&(0.068..0.078)), rng.range(&(0.145..0.163)));
    let case = *rng.choose(&[pal.black_plastic, pal.accent, pal.cloth, pal.white_plastic]);
    a.rounded(case, Vec3::new(0.0, 0.0045, 0.0), Vec3::new(w, 0.009, d), 0.004);
    a.mesh(pal.black_plastic, &picture(Vec2::new(w - 0.006, d - 0.008)), at(Vec3::Y * 0.0091) * Affine3A::from_rotation_x(-FRAC_PI_2));
    vec![(Vec3::new(-w * 0.5, 0.0, -d * 0.5), Vec3::new(w * 0.5, 0.01, d * 0.5))]
}

pub fn bottle(a: &mut At, scene: &mut Scene, pal: &Palette, rng: &mut Rng) -> Boxes {
    let r = rng.range(&(0.03..0.04));
    let h = rng.range(&(0.2..0.27));
    let color = *rng.choose(&[Vec3::new(0.1, 0.3, 0.5), Vec3::splat(0.7), Vec3::new(0.2, 0.4, 0.2), Vec3::new(0.6, 0.2, 0.3)]);
    let m = scene.add_material(Material::plastic(color, 0.3));
    props::bottle(a, m, pal.black_plastic, None, r, h, r * 0.5, 0.72);
    vec![(Vec3::new(-r, 0.0, -r), Vec3::new(r, h, r))]
}
