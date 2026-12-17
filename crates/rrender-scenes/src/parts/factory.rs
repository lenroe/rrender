use std::f32::consts::{FRAC_PI_2, PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender::Result;
use rrender::scene::{MaterialId, Scene};
use rrender_model::{Material, Mesh, Rng};

use crate::stage::FitKind;

use super::containers::Supplies;
use super::furniture::{Lamp, LampKind};
use super::materials::{Grain, Palette, brushed, industrial};
use super::mesh::rounded_box;
use super::place::{Boxes, at, standing};
use super::props;
use super::shapes::{At, disc, wire_panel};
use crate::stages::fits;

#[derive(Clone, Debug)]
pub struct Shop {
    pub machine: MaterialId,
    pub accent: MaterialId,
    pub dark: MaterialId,
    pub yellow: MaterialId,
    pub black: MaterialId,
    pub upright: MaterialId,
    pub beam: MaterialId,
    pub galvanized: MaterialId,
    pub steel: MaterialId,
    pub cabinet: MaterialId,
    pub glass: MaterialId,
    pub red: MaterialId,
    pub green: MaterialId,
    pub blue: MaterialId,
    pub white: MaterialId,
    pub top: MaterialId,
    pub wood: MaterialId,
    pub film: MaterialId,
    pub signals: [MaterialId; 3],
    pub screen: MaterialId,
    pub fence: MaterialId,
    pub mesh: MaterialId,
    pub mesh_cell: Vec2,
    pub bins: [MaterialId; 3],
    pub hose: MaterialId,
    pub pipe: MaterialId,
}

impl Shop {
    pub fn new(scene: &mut Scene, kit: &mut Supplies, rng: &mut Rng) -> Result<Self> {
        let machine_color = *rng.choose(&[Vec3::splat(0.72), Vec3::new(0.75, 0.74, 0.7), Vec3::splat(0.55), Vec3::new(0.7, 0.68, 0.6)]);
        let accent_color = *rng.choose(&[
            Vec3::new(0.02, 0.1, 0.35),
            Vec3::new(0.03, 0.2, 0.08),
            Vec3::new(0.45, 0.03, 0.02),
            Vec3::new(0.75, 0.25, 0.01),
            Vec3::splat(0.05),
        ]);
        let (upright, beam) = *rng.choose(&[
            (Vec3::new(0.02, 0.09, 0.3), Vec3::new(0.8, 0.25, 0.01)),
            (Vec3::new(0.02, 0.09, 0.3), Vec3::new(0.02, 0.09, 0.3)),
            (Vec3::splat(0.35), Vec3::new(0.8, 0.25, 0.01)),
            (Vec3::new(0.6, 0.62, 0.63), Vec3::new(0.75, 0.45, 0.01)),
        ]);
        let fence_color = *rng.choose(&[Vec3::new(0.75, 0.5, 0.01), Vec3::splat(0.03), Vec3::splat(0.35), Vec3::new(0.75, 0.5, 0.01)]);
        let mesh_color = if rng.chance(0.7) { Vec3::splat(0.03) } else { fence_color };
        let fence = kit.worn_material(scene, Material::plastic(fence_color, rng.range(&(0.3..0.55))), rng)?;
        let mesh = kit.worn_material(scene, Material::plastic(mesh_color, 0.5), rng)?;
        let mesh_cell = *rng.choose(&[Vec2::new(0.02, 0.1), Vec2::new(0.03, 0.1), Vec2::splat(0.05)]);
        let top = if rng.chance(0.6) {
            Material::plastic(Vec3::new(0.62, 0.45, 0.28) * rng.range(&(0.8..1.1)), rng.range(&(0.4..0.6)))
        } else {
            brushed(Vec3::splat(0.6), rng.range(&(0.25..0.45)), Grain::U)
        };
        let signal = |scene: &mut Scene, c: Vec3, on: bool| {
            scene.add_material(Material { emission: c, emission_strength: if on { 3.0 } else { 0.0 }, ..Material::plastic(c * 0.5, 0.2) })
        };
        let lit = rng.below(3);
        let signals = [
            signal(scene, Vec3::new(1.0, 0.05, 0.02), lit == 0),
            signal(scene, Vec3::new(1.0, 0.5, 0.02), lit == 1),
            signal(scene, Vec3::new(0.1, 1.0, 0.1), lit == 2),
        ];
        let bin_colors = [Vec3::new(0.04, 0.13, 0.36), Vec3::new(0.4, 0.42, 0.43), Vec3::new(0.5, 0.03, 0.03)];
        let bins = [
            kit.worn_material(scene, Material::plastic(bin_colors[0], 0.5), rng)?,
            kit.worn_material(scene, Material::plastic(bin_colors[1], 0.5), rng)?,
            kit.worn_material(
                scene,
                Material::plastic(*rng.choose(&[bin_colors[2], Vec3::new(0.75, 0.5, 0.02), Vec3::splat(0.03)]), 0.5),
                rng,
            )?,
        ];
        Ok(Self {
            machine: kit.worn_material(scene, Material::plastic(machine_color * rng.range(&(0.9..1.1)), rng.range(&(0.25..0.45))), rng)?,
            accent: kit.worn_material(scene, Material::plastic(accent_color, rng.range(&(0.25..0.45))), rng)?,
            dark: kit.worn_material(scene, Material::plastic(Vec3::splat(0.04), rng.range(&(0.35..0.6))), rng)?,
            yellow: kit.worn_material(scene, Material::plastic(Vec3::new(0.78, 0.52, 0.01), rng.range(&(0.3..0.55))), rng)?,
            black: scene.add_material(Material::plastic(Vec3::splat(0.02), 0.6)),
            upright: kit.worn_material(scene, Material::plastic(upright, rng.range(&(0.3..0.5))), rng)?,
            beam: kit.worn_material(scene, Material::plastic(beam, rng.range(&(0.3..0.5))), rng)?,
            galvanized: kit.worn_material(scene, Material::metal(Vec3::new(0.62, 0.64, 0.65), rng.range(&(0.3..0.5))), rng)?,
            steel: scene.add_material(brushed(Vec3::splat(0.65), rng.range(&(0.2..0.35)), Grain::U)),
            cabinet: kit.worn_material(scene, Material::plastic(Vec3::new(0.6, 0.6, 0.57), rng.range(&(0.3..0.45))), rng)?,
            glass: scene.add_material(Material::plastic(Vec3::new(0.02, 0.025, 0.03), 0.05).clearcoat(1.0, 0.02)),
            red: kit.worn_material(scene, Material::plastic(Vec3::new(0.6, 0.02, 0.02), 0.3), rng)?,
            green: scene.add_material(Material::plastic(Vec3::new(0.0, 0.25, 0.08), 0.4)),
            blue: scene.add_material(Material::plastic(Vec3::new(0.0, 0.1, 0.4), 0.4)),
            white: scene.add_material(Material::plastic(Vec3::splat(0.8), 0.4)),
            top: kit.worn_material(scene, top, rng)?,
            wood: kit.wood_material(scene, rng)?,
            film: scene.add_material(Material::plastic(Vec3::splat(0.7), 0.15).clearcoat(0.6, 0.1)),
            signals,
            screen: scene.add_material(Material {
                emission: Vec3::new(0.6, 0.75, 1.0),
                emission_strength: 0.6,
                ..Material::plastic(Vec3::splat(0.02), 0.1)
            }),
            fence,
            mesh,
            mesh_cell,
            bins,
            hose: scene.add_material(Material::plastic(Vec3::new(0.02, 0.15, 0.5), 0.35)),
            pipe: scene.add_material(if rng.chance(0.6) {
                Material::plastic(Vec3::new(0.03, 0.12, 0.4), 0.35)
            } else {
                Material::metal(Vec3::splat(0.7), 0.3)
            }),
        })
    }
}

fn stand(a: &mut At, m: MaterialId, center: Vec2, y: f32, size: Vec3) {
    a.block(
        m,
        Vec3::new(center.x - size.x * 0.5, y, center.y - size.z * 0.5),
        Vec3::new(center.x + size.x * 0.5, y + size.y, center.y + size.z * 0.5),
    );
}

fn rod(a: &mut At, m: MaterialId, p: Vec3, q: Vec3, radius: f32, segments: u32) {
    a.tube(m, &[p, q], radius, segments);
}

pub fn machine_tool(a: &mut At, shop: &Shop, rng: &mut Rng, size: Vec3) -> (Boxes, Vec3) {
    let (hx, hz) = (size.x * 0.5, size.z * 0.5);
    let plinth = rng.range(&(0.08..0.15));
    a.block(shop.dark, Vec3::new(-hx + 0.03, 0.0, -hz + 0.03), Vec3::new(hx - 0.03, plinth, hz - 0.03));
    let body = Vec3::new(size.x, size.y - plinth, size.z);
    a.rounded(shop.machine, Vec3::new(0.0, plinth + body.y * 0.5, 0.0), body, 0.04);
    let band = rng.range(&(0.12..0.3));
    a.rounded(shop.accent, Vec3::new(0.0, size.y - band * 0.5, 0.0), Vec3::new(size.x + 0.006, band, size.z + 0.006), 0.04);
    let door = Vec2::new(size.x * rng.range(&(0.45..0.6)), (size.y - band - plinth) * rng.range(&(0.75..0.9)));
    let door_x = -hx + 0.1 + door.x * 0.5 + rng.range(&(0.0..(size.x - door.x - 0.7).max(0.01)));
    let door_y = plinth + 0.08;
    a.rounded(shop.machine, Vec3::new(door_x, door_y + door.y * 0.5, hz + 0.015), Vec3::new(door.x, door.y, 0.03), 0.01);
    let window = Vec2::new(door.x * 0.6, door.y * 0.45);
    a.block(
        shop.glass,
        Vec3::new(door_x - window.x * 0.5, door_y + door.y * 0.42, hz + 0.028),
        Vec3::new(door_x + window.x * 0.5, door_y + door.y * 0.42 + window.y, hz + 0.032),
    );
    let handle_x = door_x + door.x * 0.5 - 0.06;
    a.block(
        shop.dark,
        Vec3::new(handle_x - 0.015, door_y + door.y * 0.3, hz + 0.03),
        Vec3::new(handle_x + 0.015, door_y + door.y * 0.65, hz + 0.07),
    );
    let panel_x = (door_x + door.x * 0.5 + 0.35).min(hx - 0.1);
    let py = rng.range(&(1.35..1.6));
    let arm = Vec3::new(panel_x, py + 0.35, hz);
    rod(a, shop.dark, arm, arm + Vec3::new(0.0, 0.0, 0.25), 0.03, 12);
    a.rounded(shop.dark, Vec3::new(panel_x, py, hz + 0.3), Vec3::new(0.48, 0.6, 0.1), 0.015);
    a.block(shop.screen, Vec3::new(panel_x - 0.2, py, hz + 0.351), Vec3::new(panel_x + 0.2, py + 0.25, hz + 0.353));
    a.mesh(
        shop.red,
        &Mesh::cylinder(0.02, 0.025, 14),
        at(Vec3::new(panel_x + 0.15, py - 0.2, hz + 0.36)) * Affine3A::from_rotation_x(FRAC_PI_2),
    );
    a.block(shop.yellow, Vec3::new(panel_x + 0.11, py - 0.24, hz + 0.351), Vec3::new(panel_x + 0.19, py - 0.16, hz + 0.352));
    let mut boxes = vec![(Vec3::new(-hx, 0.0, -hz), Vec3::new(hx, size.y, hz + 0.36))];
    let corner = Vec3::new(if rng.chance(0.5) { hx - 0.15 } else { -hx + 0.15 }, size.y, -hz + 0.15);
    boxes.push((corner - Vec3::new(0.06, 0.0, 0.06), corner + Vec3::new(0.06, 0.6, 0.06)));
    if rng.chance(0.4) {
        let s = if rng.chance(0.5) { 1.0 } else { -1.0 };
        let len = rng.range(&(0.8..1.3));
        let (x0, x1) = (s * hx, s * (hx + len));
        let z = rng.range(&(-hz * 0.5..hz * 0.5));
        let rise = Vec3::new(x1 - x0, 0.7, 0.0);
        let dir = rise.normalize();
        let mid = Vec3::new((x0 + x1) * 0.5, 0.35 + 0.15, z);
        a.mesh(
            shop.accent,
            &rounded_box(Vec3::new(rise.length(), 0.18, 0.35), 0.02, 2),
            at(mid) * Affine3A::from_rotation_z(dir.y.atan2(dir.x)),
        );
        let bin = Vec3::new(x1 + s * 0.05, 0.0, z);
        a.rounded(shop.dark, bin + Vec3::new(0.0, 0.3, 0.0), Vec3::new(0.6, 0.6, 0.5), 0.02);
        let (lo, hi) = (x0.min(x1 + s * 0.4), x0.max(x1 + s * 0.4));
        boxes.push((Vec3::new(lo, 0.0, z - 0.3), Vec3::new(hi, 1.0, z + 0.3)));
    }
    (boxes, corner)
}

pub fn catalog_cabinet(supplies: &Supplies, size: Vec3) -> Option<([u16; 4], Vec3)> {
    let off = |s: Vec3| (s.x - size.x).abs() + (s.y - size.y).abs();
    let cabinets = supplies.fits(FitKind::ControlCabinet).into_iter().map(|s| (s, fits::cabinet_size(s)));
    cabinets.min_by(|a, b| off(a.1).total_cmp(&off(b.1)))
}

pub fn place_cabinet(supplies: &Supplies, spec: [u16; 4], pose: Affine3A) -> Boxes {
    let size = fits::cabinet_size(spec);
    supplies.place(FitKind::ControlCabinet, spec, pose, Vec2::new(size.x, size.z) * 0.5 + Vec2::splat(0.006), size.y + 0.005, Some(0.0));
    vec![standing(size)]
}

pub fn cabinet(a: &mut At, shop: &Shop, supplies: &Supplies, rng: &mut Rng, size: Vec3) -> (Boxes, Option<[u16; 4]>) {
    match catalog_cabinet(supplies, size) {
        Some((spec, size)) => (vec![standing(size)], Some(spec)),
        None => (control_cabinet(a, shop, rng, size), None),
    }
}

fn control_cabinet(a: &mut At, shop: &Shop, rng: &mut Rng, size: Vec3) -> Boxes {
    let (hx, hz) = (size.x * 0.5, size.z * 0.5);
    let plinth = if rng.chance(0.7) { 0.1 } else { 0.0 };
    if plinth > 0.0 {
        a.block(shop.dark, Vec3::new(-hx, 0.0, -hz), Vec3::new(hx, plinth, hz));
    }
    a.rounded(shop.cabinet, Vec3::new(0.0, plinth + (size.y - plinth) * 0.5, 0.0), Vec3::new(size.x, size.y - plinth, size.z), 0.008);
    let doors = if size.x > 0.9 { 2 } else { 1 };
    let front = hz + 0.002;
    for d in 0..doors {
        let x0 = -hx + size.x * d as f32 / doors as f32;
        let x1 = x0 + size.x / doors as f32;
        for x in [x0 + 0.02, x1 - 0.02] {
            a.block(shop.dark, Vec3::new(x - 0.002, plinth + 0.03, front - 0.001), Vec3::new(x + 0.002, size.y - 0.03, front));
        }
        let handle_x = if d == 0 { x1 - 0.08 } else { x0 + 0.08 };
        a.block(
            shop.dark,
            Vec3::new(handle_x - 0.015, plinth + (size.y - plinth) * 0.5 - 0.06, front),
            Vec3::new(handle_x + 0.015, plinth + (size.y - plinth) * 0.5 + 0.06, front + 0.03),
        );
        let vx = (x0 + x1) * 0.5;
        for y in [plinth + 0.15, size.y - 0.3] {
            a.block(shop.dark, Vec3::new(vx - 0.1, y, front), Vec3::new(vx + 0.1, y + 0.12, front + 0.006));
        }
    }
    let sx = -hx + size.x / doors as f32 * 0.5;
    a.block(shop.yellow, Vec3::new(sx - 0.05, size.y - 0.55, front), Vec3::new(sx + 0.05, size.y - 0.46, front + 0.0008));
    if rng.chance(0.35) && size.y > 1.4 {
        a.block(shop.dark, Vec3::new(sx - 0.17, 1.35, front), Vec3::new(sx + 0.17, 1.62, front + 0.012));
        a.block(shop.screen, Vec3::new(sx - 0.15, 1.37, front + 0.012), Vec3::new(sx + 0.15, 1.6, front + 0.013));
    }
    let mut top = size.y;
    if rng.chance(0.4) {
        a.block(shop.galvanized, Vec3::new(-0.1, size.y, -hz + 0.05), Vec3::new(0.1, size.y + 0.1, hz - 0.1));
        top += 0.1;
    }
    vec![(Vec3::new(-hx, 0.0, -hz), Vec3::new(hx, top, hz + 0.04))]
}

pub fn small_bin(a: &mut At, m: MaterialId, size: Vec3) {
    let (hx, hz, t) = (size.x * 0.5, size.z * 0.5, 0.005);
    a.block(m, Vec3::new(-hx, 0.0, -hz), Vec3::new(hx, 0.01, hz));
    a.block(m, Vec3::new(-hx, 0.0, -hz), Vec3::new(hx, size.y, -hz + t));
    a.block(m, Vec3::new(-hx, 0.0, hz - t), Vec3::new(hx, size.y, hz));
    a.block(m, Vec3::new(-hx, 0.0, -hz), Vec3::new(-hx + t, size.y, hz));
    a.block(m, Vec3::new(hx - t, 0.0, -hz), Vec3::new(hx, size.y, hz));
    a.block(m, Vec3::new(-hx - 0.006, size.y - 0.012, -hz - 0.006), Vec3::new(hx + 0.006, size.y, hz + 0.006));
}

pub fn pallet(a: &mut At, shop: &Shop) {
    for z in [-0.35f32, 0.0, 0.35] {
        let w = if z == 0.0 { 0.145 } else { 0.1 };
        a.block(shop.wood, Vec3::new(-0.6, 0.0, z - w * 0.5), Vec3::new(0.6, 0.022, z + w * 0.5));
        for x in [-0.5275f32, 0.0, 0.5275] {
            a.block(shop.wood, Vec3::new(x - 0.0725, 0.022, z - w * 0.5), Vec3::new(x + 0.0725, 0.1, z + w * 0.5));
        }
    }
    for x in [-0.5275f32, 0.0, 0.5275] {
        a.block(shop.wood, Vec3::new(x - 0.0725, 0.1, -0.4), Vec3::new(x + 0.0725, 0.122, 0.4));
    }
    for (z, w) in [(-0.3275f32, 0.145), (-0.16375, 0.1), (0.0, 0.145), (0.16375, 0.1), (0.3275, 0.145)] {
        a.block(shop.wood, Vec3::new(-0.6, 0.122, z - w * 0.5), Vec3::new(0.6, 0.144, z + w * 0.5));
    }
}

pub fn loaded_pallet(a: &mut At, shop: &Shop, pal: &Palette, rng: &mut Rng, max_height: f32) -> f32 {
    pallet(a, shop);
    let room = (max_height - 0.15).max(0.0);
    if room < 0.15 || rng.chance(0.12) {
        return 0.144;
    }
    let base = 0.144;
    let h = room * rng.range(&(0.4..1.0));
    match rng.below(5) {
        0 | 1 => {
            let size = Vec3::new(rng.range(&(0.25..0.6)), rng.range(&(0.2..0.4)), rng.range(&(0.2..0.4)));
            let (nx, nz) = ((1.2 / size.x).floor().max(1.0) as i32, (0.8 / size.z).floor().max(1.0) as i32);
            let layers = ((h / size.y).floor() as i32).max(1);
            for l in 0..layers {
                for i in 0..nx {
                    for k in 0..nz {
                        if l + 1 == layers && rng.chance(0.25) {
                            continue;
                        }
                        let x = -0.6 + size.x * (i as f32 + 0.5) + (1.2 - nx as f32 * size.x) * 0.5;
                        let z = -0.4 + size.z * (k as f32 + 0.5) + (0.8 - nz as f32 * size.z) * 0.5;
                        let pose = at(Vec3::new(x + rng.range(&(-0.01..0.01)), base + l as f32 * size.y, z))
                            * Affine3A::from_rotation_y(rng.range(&(-0.03..0.03)));
                        props::carton(&mut a.then(pose), pal, rng, size - Vec3::splat(0.004));
                    }
                }
            }
            base + layers as f32 * size.y
        }
        2 => {
            a.rounded(shop.film, Vec3::new(0.0, base + h * 0.5, 0.0), Vec3::new(1.2, h, 0.8), 0.03);
            base + h
        }
        3 => {
            let m = *rng.choose(&shop.bins);
            let bh = *rng.choose(&[0.147f32, 0.22, 0.28]);
            let layers = ((h / bh).floor() as i32).max(1);
            for l in 0..layers {
                for (x, z) in [(-0.3f32, -0.2f32), (0.3, -0.2), (-0.3, 0.2), (0.3, 0.2)] {
                    small_bin(&mut a.then(at(Vec3::new(x, base + l as f32 * bh, z))), m, Vec3::new(0.595, bh - 0.003, 0.395));
                }
            }
            base + layers as f32 * bh
        }
        _ => {
            let (r, dh) = (0.29f32, 0.88f32.min(room));
            let m = *rng.choose(&[shop.accent, shop.blue, shop.dark, shop.galvanized]);
            for (x, z) in [(-0.3f32, -0.1f32), (0.3, -0.1)] {
                let profile =
                    [Vec2::new(0.0, 0.0), Vec2::new(r, 0.0), Vec2::new(r, dh), Vec2::new(r - 0.01, dh + 0.01), Vec2::new(0.0, dh + 0.01)];
                a.lathe(m, &profile, 28, Vec3::new(x, base, z + 0.1 - r * 0.2));
            }
            base + dh + 0.01
        }
    }
}

pub fn pallet_rack(a: &mut At, shop: &Shop, pal: &Palette, rng: &mut Rng, bays: usize, depth: f32, height: f32) -> Boxes {
    let (bay, post) = (2.7f32, Vec2::new(0.09, 0.075));
    let len = bays as f32 * (bay + post.x) + post.x;
    let (x0, hz) = (-len * 0.5, depth * 0.5);
    let level_step = rng.range(&(1.4..1.8));
    let levels: Vec<f32> = (1..).map(|k| k as f32 * level_step).take_while(|&y| y < height - 0.6).collect();
    for i in 0..=bays {
        let x = x0 + i as f32 * (bay + post.x) + post.x * 0.5;
        for z in [-hz + post.y * 0.5, hz - post.y * 0.5] {
            stand(a, shop.upright, Vec2::new(x, z), 0.0, Vec3::new(post.x, height, post.y));
            a.block(shop.galvanized, Vec3::new(x - 0.08, 0.0, z - 0.07), Vec3::new(x + 0.08, 0.008, z + 0.07));
        }
        let mut y = 0.15;
        let mut front = true;
        while y + 0.6 < height {
            let (za, zb) = if front { (hz - post.y, -hz + post.y) } else { (-hz + post.y, hz - post.y) };
            rod(a, shop.upright, Vec3::new(x, y, za), Vec3::new(x, y + 0.6, zb), 0.015, 6);
            y += 0.6;
            front = !front;
        }
    }
    for b in 0..bays {
        let xa = x0 + b as f32 * (bay + post.x) + post.x;
        let cx = xa + bay * 0.5;
        let floors = std::iter::once(0.0).chain(levels.iter().copied());
        let mut tops = levels.iter().copied().chain(std::iter::once(height + 1.0));
        for y in floors {
            let next = tops.next().unwrap_or(height);
            if y > 0.0 {
                for z in [-hz, hz - 0.05] {
                    a.block(shop.beam, Vec3::new(xa, y - 0.11, z), Vec3::new(xa + bay, y, z + 0.05));
                }
            }
            for k in 0..2 {
                if rng.chance(0.2) {
                    continue;
                }
                let x = cx + (k as f32 - 0.5) * 1.3;
                let pose = at(Vec3::new(x, y, 0.0)) * Affine3A::from_rotation_y(FRAC_PI_2);
                loaded_pallet(&mut a.then(pose * Affine3A::from_rotation_y(rng.range(&(-0.02..0.02)))), shop, pal, rng, next - y - 0.15);
            }
        }
    }
    vec![(Vec3::new(x0, 0.0, -hz), Vec3::new(-x0, height, hz))]
}

pub fn shelving(a: &mut At, shop: &Shop, pal: &Palette, rng: &mut Rng, size: Vec3) -> Boxes {
    let (hx, hz) = (size.x * 0.5, size.z * 0.5);
    let m = if rng.chance(0.5) { shop.galvanized } else { shop.upright };
    for (sx, sz) in [(-1.0f32, -1.0f32), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
        stand(a, m, Vec2::new(sx * (hx - 0.02), sz * (hz - 0.02)), 0.0, Vec3::new(0.04, size.y, 0.04));
    }
    let shelves = ((size.y - 0.1) / rng.range(&(0.35..0.5))).floor().max(2.0) as usize;
    for s in 0..shelves {
        let y = 0.1 + (size.y - 0.15) * s as f32 / (shelves - 1) as f32;
        a.block(m, Vec3::new(-hx, y - 0.03, -hz), Vec3::new(hx, y, hz));
        if s + 1 == shelves {
            break;
        }
        let clear = (size.y - 0.15) / (shelves - 1) as f32 - 0.06;
        let mut x = -hx + 0.03;
        let kind = rng.below(3);
        while x < hx - 0.15 {
            let w = match kind {
                0 => *rng.choose(&[0.2f32, 0.3]),
                1 => 0.105,
                _ => rng.range(&(0.25..0.45)),
            };
            if x + w > hx - 0.02 {
                break;
            }
            if rng.chance(0.85) {
                let pose = at(Vec3::new(x + w * 0.5, y, 0.0));
                match kind {
                    0 => small_bin(&mut a.then(pose), *rng.choose(&shop.bins), Vec3::new(w - 0.005, clear.min(0.15) - 0.01, size.z - 0.06)),
                    1 => small_bin(&mut a.then(pose), shop.bins[0], Vec3::new(w - 0.005, (clear * 0.5).min(0.13), size.z - 0.08)),
                    _ => {
                        let h = (clear * rng.range(&(0.4..0.9))).min(0.4);
                        props::carton(&mut a.then(pose), pal, rng, Vec3::new(w - 0.01, h, size.z - 0.08))
                    }
                }
            }
            x += w + 0.01;
        }
    }
    vec![standing(size)]
}

pub fn workbench(a: &mut At, shop: &Shop, glow: MaterialId, rng: &mut Rng, size: Vec3) -> (Boxes, Lamp) {
    let (hx, hz) = (size.x * 0.5, size.z * 0.5);
    let t = 0.04;
    a.block(shop.top, Vec3::new(-hx, size.y - t, -hz), Vec3::new(hx, size.y, hz));
    for (sx, sz) in [(-1.0f32, -1.0f32), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
        stand(a, shop.dark, Vec2::new(sx * (hx - 0.05), sz * (hz - 0.05)), 0.0, Vec3::new(0.05, size.y - t, 0.05));
    }
    a.block(shop.dark, Vec3::new(-hx + 0.05, 0.12, -hz + 0.05), Vec3::new(hx - 0.05, 0.15, hz - 0.05));
    let side = if rng.chance(0.5) { 1.0 } else { -1.0 };
    let (dw, dh) = (0.55f32.min(size.x * 0.4), size.y - t - 0.18);
    let dx = side * (hx - 0.05 - dw * 0.5);
    let drawer_mat = if rng.chance(0.5) { shop.accent } else { shop.dark };
    a.block(drawer_mat, Vec3::new(dx - dw * 0.5, 0.16, -hz + 0.08), Vec3::new(dx + dw * 0.5, 0.16 + dh, hz - 0.03));
    let n = 4 + rng.below(3);
    for k in 0..n {
        let y = 0.16 + dh * (k as f32 + 0.5) / n as f32;
        a.block(shop.steel, Vec3::new(dx - dw * 0.3, y - 0.008, hz - 0.03), Vec3::new(dx + dw * 0.3, y + 0.008, hz - 0.01));
    }
    let panel_h = rng.range(&(0.6..0.9));
    let (y0, y1) = (size.y + 0.05, size.y + 0.05 + panel_h);
    stand(a, shop.dark, Vec2::new(-hx + 0.03, -hz + 0.02), size.y, Vec3::new(0.04, panel_h + 0.05, 0.04));
    stand(a, shop.dark, Vec2::new(hx - 0.03, -hz + 0.02), size.y, Vec3::new(0.04, panel_h + 0.05, 0.04));
    let panel = if rng.chance(0.5) { shop.galvanized } else { shop.cabinet };
    a.block(panel, Vec3::new(-hx + 0.05, y0, -hz + 0.005), Vec3::new(hx - 0.05, y1, -hz + 0.02));
    let mut x = -hx + 0.15;
    while x < hx - 0.15 {
        let len = rng.range(&(0.12..0.3));
        let tool = *rng.choose(&[shop.steel, shop.red, shop.black, shop.accent]);
        let y = y1 - 0.08 - len * 0.5;
        a.block(tool, Vec3::new(x - 0.01, y - len * 0.5, -hz + 0.022), Vec3::new(x + 0.01, y + len * 0.5, -hz + 0.035));
        x += rng.range(&(0.06..0.15));
    }
    a.block(shop.dark, Vec3::new(-hx + 0.1, y1 - 0.02, -hz + 0.02), Vec3::new(hx - 0.1, y1 + 0.04, -hz + 0.2));
    a.block(glow, Vec3::new(-hx + 0.15, y1 - 0.021, -hz + 0.05), Vec3::new(hx - 0.15, y1 - 0.019, -hz + 0.17));
    let vx = -side * (hx - 0.18);
    a.block(shop.accent, Vec3::new(vx - 0.08, size.y, hz - 0.2), Vec3::new(vx + 0.08, size.y + 0.1, hz - 0.02));
    a.block(shop.steel, Vec3::new(vx - 0.075, size.y + 0.1, hz - 0.2), Vec3::new(vx + 0.075, size.y + 0.13, hz - 0.02));
    rod(a, shop.steel, Vec3::new(vx, size.y + 0.06, hz - 0.02), Vec3::new(vx, size.y + 0.06, hz + 0.15), 0.008, 8);
    let lamp = Lamp {
        kind: LampKind::Desk,
        position: Vec3::new(0.0, y1 - 0.03, -hz + 0.11),
        radius: 0.02,
        spot: Some((Vec3::new(0.0, -1.0, 0.25).normalize(), 1.2)),
        glow: vec![(glow, 1.0 / ((size.x - 0.3) * 0.12))],
        intensity: 1.0..6.0,
    };
    (vec![(Vec3::new(-hx, 0.0, -hz), Vec3::new(hx, y1 + 0.05, hz + 0.16))], lamp)
}

pub fn fence(a: &mut At, shop: &Shop, len: f32, height: f32, panel: f32) -> Boxes {
    let n = (len / panel).round().max(1.0) as usize;
    let w = len / n as f32;
    for i in 0..=n {
        let x = i as f32 * w;
        stand(a, shop.fence, Vec2::new(x, 0.0), 0.0, Vec3::new(0.05, height, 0.05));
        stand(a, shop.fence, Vec2::new(x, 0.0), 0.0, Vec3::new(0.12, 0.008, 0.12));
    }
    for i in 0..n {
        let (xa, xb) = (i as f32 * w + 0.03, (i + 1) as f32 * w - 0.03);
        let (y0, y1) = (0.15, height - 0.02);
        for y in [y0, y1 - 0.02] {
            a.block(shop.fence, Vec3::new(xa, y, -0.01), Vec3::new(xb, y + 0.02, 0.01));
        }
        for x in [xa, xb - 0.02] {
            a.block(shop.fence, Vec3::new(x, y0, -0.01), Vec3::new(x + 0.02, y1, 0.01));
        }
        let size = Vec2::new(xb - xa - 0.03, y1 - y0 - 0.03);
        a.mesh(shop.mesh, &wire_panel(size, shop.mesh_cell, 0.003), at(Vec3::new((xa + xb) * 0.5, (y0 + y1) * 0.5, 0.0)));
    }
    vec![(Vec3::new(-0.06, 0.0, -0.06), Vec3::new(len + 0.06, height, 0.06))]
}

pub fn light_curtain(a: &mut At, shop: &Shop, height: f32) -> Boxes {
    stand(a, shop.dark, Vec2::ZERO, 0.0, Vec3::new(0.15, 0.01, 0.15));
    stand(a, shop.galvanized, Vec2::ZERO, 0.01, Vec3::new(0.045, height - 0.01, 0.035));
    for y in [0.25, height - 0.08] {
        stand(a, shop.dark, Vec2::ZERO, y, Vec3::new(0.05, 0.06, 0.04));
    }
    a.block(shop.signals[0], Vec3::new(-0.008, 0.33, 0.017), Vec3::new(0.008, height - 0.12, 0.019));
    vec![(Vec3::new(-0.08, 0.0, -0.08), Vec3::new(0.08, height, 0.08))]
}

pub fn bollard(a: &mut At, shop: &Shop, height: f32, radius: f32) -> Boxes {
    a.block(shop.galvanized, Vec3::new(-radius - 0.04, 0.0, -radius - 0.04), Vec3::new(radius + 0.04, 0.01, radius + 0.04));
    let mut y = 0.01;
    for (k, h) in [height * 0.55, 0.08, height * 0.17, 0.08].into_iter().enumerate() {
        let m = if k % 2 == 0 { shop.yellow } else { shop.black };
        a.lathe(m, &[Vec2::new(0.0, 0.0), Vec2::new(radius, 0.0), Vec2::new(radius, h), Vec2::new(0.0, h)], 20, Vec3::new(0.0, y, 0.0));
        y += h;
    }
    a.lathe(
        shop.yellow,
        &[Vec2::new(radius, 0.0), Vec2::new(radius * 0.8, radius * 0.5), Vec2::new(0.0, radius * 0.6)],
        20,
        Vec3::new(0.0, y, 0.0),
    );
    vec![(Vec3::new(-radius - 0.04, 0.0, -radius - 0.04), Vec3::new(radius + 0.04, y + radius * 0.6, radius + 0.04))]
}

pub fn guard_rail(a: &mut At, shop: &Shop, rng: &mut Rng, len: f32) -> Boxes {
    let n = (len / 1.5).ceil().max(1.0) as usize;
    let (h, two) = (rng.range(&(0.4..1.1)), rng.chance(0.6));
    for i in 0..=n {
        let x = i as f32 * len / n as f32;
        stand(a, shop.yellow, Vec2::new(x, 0.0), 0.0, Vec3::new(0.08, h, 0.08));
        stand(a, shop.black, Vec2::new(x, 0.0), h - 0.12, Vec3::new(0.082, 0.06, 0.082));
        stand(a, shop.galvanized, Vec2::new(x, 0.0), 0.0, Vec3::new(0.18, 0.01, 0.18));
    }
    let rails: &[f32] = if two { &[0.3, 0.75] } else { &[0.7] };
    for &f in rails {
        let y = h * f;
        a.block(shop.yellow, Vec3::new(0.0, y - 0.06, 0.04), Vec3::new(len, y + 0.06, 0.08));
    }
    vec![(Vec3::new(-0.09, 0.0, -0.09), Vec3::new(len + 0.09, h, 0.09))]
}

pub fn column_guard(a: &mut At, shop: &Shop, half: Vec2, height: f32) -> Boxes {
    let e = half + Vec2::splat(0.06);
    let bands = (height / 0.2).round().max(1.0) as usize;
    for k in 0..bands {
        let m = if k % 2 == 0 { shop.yellow } else { shop.black };
        let (y0, y1) = (height * k as f32 / bands as f32, height * (k + 1) as f32 / bands as f32);
        a.block(m, Vec3::new(-e.x, y0, -e.y), Vec3::new(e.x, y1, e.y));
    }
    vec![(Vec3::new(-e.x, 0.0, -e.y), Vec3::new(e.x, height, e.y))]
}

pub fn fire_point(a: &mut At, shop: &Shop, rng: &mut Rng) -> Boxes {
    let (r, h) = (rng.range(&(0.075..0.1)), rng.range(&(0.45..0.6)));
    let y = rng.range(&(0.15..0.9));
    let c = Vec3::new(0.0, y, r + 0.03);
    a.lathe(
        shop.red,
        &[Vec2::new(0.0, 0.0), Vec2::new(r, 0.0), Vec2::new(r, h - r * 0.6), Vec2::new(r * 0.4, h), Vec2::new(0.0, h)],
        24,
        c,
    );
    a.lathe(shop.black, &[Vec2::new(0.0, 0.0), Vec2::new(0.025, 0.0), Vec2::new(0.02, 0.08), Vec2::new(0.0, 0.08)], 12, c + Vec3::Y * h);
    a.block(shop.black, c + Vec3::new(-0.06, h + 0.05, -0.01), c + Vec3::new(0.04, h + 0.065, 0.01));
    a.tube(
        shop.black,
        &[c + Vec3::new(0.02, h + 0.04, 0.0), c + Vec3::new(r + 0.02, h * 0.7, 0.01), c + Vec3::new(r + 0.01, h * 0.3, 0.0)],
        0.008,
        6,
    );
    a.block(shop.galvanized, Vec3::new(-0.04, y + h * 0.6, 0.0), Vec3::new(0.04, y + h * 0.7, 0.03));
    let sy = (y + h + 0.3).max(1.6);
    a.block(shop.red, Vec3::new(-0.1, sy, 0.0), Vec3::new(0.1, sy + 0.2, 0.004));
    a.block(shop.white, Vec3::new(-0.03, sy + 0.03, 0.004), Vec3::new(0.03, sy + 0.15, 0.005));
    vec![(Vec3::new(-r - 0.02, 0.0, 0.0), Vec3::new(r + 0.06, sy + 0.2, 2.0 * r + 0.06))]
}

pub fn sign(a: &mut At, shop: &Shop, rng: &mut Rng, y: f32) -> Boxes {
    let s = rng.range(&(0.2..0.35));
    match rng.below(5) {
        0 => {
            let tri = |r: f32| (0..3).map(|k| Vec2::from_angle(FRAC_PI_2 + k as f32 * TAU / 3.0) * r).collect::<Vec<_>>();
            let mut flat = |m: MaterialId, r: f32, z: f32| {
                let pts: Vec<Vec2> = tri(r).iter().map(|p| Vec2::new(p.x, -p.y)).collect();
                a.mesh(m, &crate::parts::mesh::extrude(&pts, 0.002), at(Vec3::new(0.0, y, z)) * Affine3A::from_rotation_x(FRAC_PI_2));
            };
            flat(shop.black, s * 0.6, 0.0);
            flat(shop.yellow, s * 0.5, 0.002);
        }
        1 | 2 => {
            let (ring, face) = if rng.chance(0.5) { (shop.white, shop.blue) } else { (shop.red, shop.white) };
            a.mesh(ring, &disc(s * 0.5, 32), at(Vec3::new(0.0, y, 0.002)));
            a.mesh(face, &disc(s * 0.42, 32), at(Vec3::new(0.0, y, 0.003)));
            a.block(shop.white, Vec3::new(-s * 0.15, y - s * 0.15, 0.0), Vec3::new(s * 0.15, y + s * 0.15, 0.0035));
        }
        3 => {
            a.block(shop.green, Vec3::new(-s, y - s * 0.4, 0.0), Vec3::new(s, y + s * 0.4, 0.004));
            a.block(shop.white, Vec3::new(-s * 0.8, y - s * 0.15, 0.004), Vec3::new(s * 0.2, y + s * 0.15, 0.005));
        }
        _ => {
            a.block(shop.white, Vec3::new(-s * 1.4, y - s, 0.0), Vec3::new(s * 1.4, y + s, 0.008));
            a.block(shop.blue, Vec3::new(-s * 1.4, y + s * 0.7, 0.008), Vec3::new(s * 1.4, y + s, 0.009));
        }
    }
    vec![(Vec3::new(-s * 1.4, y - s, 0.0), Vec3::new(s * 1.4, y + s, 0.01))]
}

pub fn cable_tray(a: &mut At, shop: &Shop, rng: &mut Rng, len: f32, width: f32, hang: f32) {
    let w = width * 0.5;
    a.block(shop.galvanized, Vec3::new(0.0, 0.0, -w), Vec3::new(len, 0.003, w));
    for z in [-w, w - 0.003] {
        a.block(shop.galvanized, Vec3::new(0.0, 0.0, z), Vec3::new(len, 0.06, z + 0.003));
    }
    let n = (len / 1.5).ceil() as usize;
    for i in 0..=n {
        let x = i as f32 * len / n as f32;
        a.block(shop.galvanized, Vec3::new(x - 0.02, -0.03, -w - 0.03), Vec3::new(x + 0.02, 0.0, w + 0.03));
        for z in [-w - 0.02, w + 0.02] {
            rod(a, shop.galvanized, Vec3::new(x, -0.03, z), Vec3::new(x, hang, z), 0.005, 6);
        }
    }
    for k in 0..2 + rng.below(4) {
        let z = -w + 0.02 + (2.0 * w - 0.04) * rng.f32();
        let r = rng.range(&(0.006..0.015));
        let m = if k % 3 == 0 { shop.dark } else { shop.black };
        rod(a, m, Vec3::new(0.0, 0.003 + r, z), Vec3::new(len, 0.003 + r, z + rng.range(&(-0.02..0.02))), r, 6);
    }
}

pub fn air_line(a: &mut At, shop: &Shop, len: f32, off: f32, drops: &[f32], low: f32) -> Vec<Affine3A> {
    let (half, depth) = super::workbench::AIR_UNIT;
    rod(a, shop.pipe, Vec3::ZERO, Vec3::X * len, 0.02, 10);
    let mut mounts = Vec::new();
    for &x in drops {
        let p = Vec3::new(x, 0.0, 0.0);
        let (unit, face) = (p - Vec3::Y * low, 0.012 - off);
        let mid = face + depth * 0.5;
        a.tube(shop.pipe, &[p, p - Vec3::Y * (low - half.y - 0.04), Vec3::new(x, -low + half.y, mid)], 0.012, 8);
        a.block(shop.galvanized, Vec3::new(x - 0.05, -low - half.y, -off), Vec3::new(x + 0.05, -low + half.y + 0.02, face));
        mounts.push(super::place::on_wall(Vec3::new(x, unit.y, face), Vec3::Z));
        let coil: Vec<Vec3> = (0..=48)
            .map(|k| {
                let t = k as f32 / 48.0;
                let a = t * TAU * 6.0;
                Vec3::new(x + 0.04, unit.y - half.y - 0.02, mid) + Vec3::new(0.06 * a.cos(), -0.5 * t, 0.06 * a.sin() + 0.06)
            })
            .collect();
        a.tube(shop.hose, &coil, 0.005, 6);
    }
    mounts
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Fixture {
    Round,
    Linear,
    Batten,
}

pub fn fixture(a: &mut At, shop: &Shop, glow: MaterialId, kind: Fixture, drop: f32) -> (Vec3, f32) {
    let y = -drop;
    match kind {
        Fixture::Round => {
            rod(a, shop.galvanized, Vec3::ZERO, Vec3::new(0.0, y + 0.18, 0.0), 0.006, 6);
            let r = 0.2;
            a.lathe(
                shop.dark,
                &[
                    Vec2::new(0.0, 0.18),
                    Vec2::new(0.06, 0.18),
                    Vec2::new(0.07, 0.1),
                    Vec2::new(r, 0.02),
                    Vec2::new(r, 0.0),
                    Vec2::new(0.0, 0.0),
                ],
                32,
                Vec3::new(0.0, y, 0.0),
            );
            for k in 0..16 {
                let d = Vec2::from_angle(TAU * k as f32 / 16.0);
                let fin = at(Vec3::new(d.x * 0.13, y + 0.06, d.y * 0.13)) * Affine3A::from_rotation_y(-d.to_angle());
                a.mesh(shop.dark, &Mesh::cuboid(Vec3::new(0.12, 0.08, 0.004)), fin);
            }
            a.mesh(glow, &disc(r - 0.015, 32), at(Vec3::new(0.0, y - 0.001, 0.0)) * Affine3A::from_rotation_x(FRAC_PI_2));
            (Vec3::new(0.0, y - 0.001, 0.0), PI * (r - 0.015) * (r - 0.015))
        }
        Fixture::Linear => {
            let (len, w) = (1.2, 0.3);
            for x in [-len * 0.4, len * 0.4] {
                rod(a, shop.galvanized, Vec3::new(x, 0.0, 0.0), Vec3::new(x, y + 0.08, 0.0), 0.003, 4);
            }
            a.block(shop.machine, Vec3::new(-len * 0.5, y, -w * 0.5), Vec3::new(len * 0.5, y + 0.08, w * 0.5));
            a.block(glow, Vec3::new(-len * 0.5 + 0.03, y - 0.002, -w * 0.5 + 0.03), Vec3::new(len * 0.5 - 0.03, y, w * 0.5 - 0.03));
            (Vec3::new(0.0, y - 0.002, 0.0), (len - 0.06) * (w - 0.06))
        }
        Fixture::Batten => {
            let (len, w) = (1.5, 0.16);
            for x in [-len * 0.4, len * 0.4] {
                rod(a, shop.galvanized, Vec3::new(x, 0.0, 0.0), Vec3::new(x, y + 0.06, 0.0), 0.003, 4);
            }
            a.block(shop.white, Vec3::new(-len * 0.5, y + 0.03, -w * 0.5), Vec3::new(len * 0.5, y + 0.06, w * 0.5));
            for z in [-0.035, 0.035] {
                a.mesh(
                    glow,
                    &Mesh::cylinder(0.013, len - 0.1, 12),
                    at(Vec3::new(0.0, y + 0.012, z)) * Affine3A::from_rotation_z(FRAC_PI_2),
                );
            }
            (Vec3::new(0.0, y, 0.0), 2.0 * (len - 0.1) * 0.026)
        }
    }
}

pub fn structure(rng: &mut Rng) -> Material {
    match rng.below(4) {
        0 => Material::plastic(Vec3::splat(rng.range(&(0.4..0.7))), rng.range(&(0.4..0.7))),
        1 => Material::plastic(Vec3::new(0.02, 0.07, 0.22), 0.5),
        2 => Material::plastic(Vec3::new(0.25, 0.04, 0.03), 0.6),
        _ => industrial(rng),
    }
}
