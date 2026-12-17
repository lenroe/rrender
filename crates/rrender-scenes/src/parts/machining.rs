use std::f32::consts::{FRAC_PI_2, FRAC_PI_4, PI, TAU};

use crate::stage::FitKind;
use glam::{Affine3A, Quat, Vec2, Vec3};
use rrender::Result;
use rrender::scene::{MaterialId, Scene};
use rrender_industrial::families::workholding::GridHole;
use rrender_model::{AlphaMode, Material, Mesh, Rng};

use super::containers::Supplies;
use super::factory::Shop;
use super::feet::Castors;
use super::images::blotches;
use super::materials::{Grain, brushed};
use super::mesh::{rounded_box, tube};
use super::place::{Boxes, at, obstacle};
use super::shapes::At;
use crate::stages::fits;

pub type Obstacles = Vec<(Affine3A, Vec3)>;

#[derive(Clone, Debug)]
pub struct Finish {
    pub liner: MaterialId,
    pub iron: MaterialId,
    pub cover: MaterialId,
    pub bellows: MaterialId,
    pub holder: MaterialId,
    pub tool: MaterialId,
    pub nozzle: MaterialId,
    pub pane: MaterialId,
    pub glow: MaterialId,
    pub chips: MaterialId,
    pub coolant: MaterialId,
    pub plate: MaterialId,
}

impl Finish {
    pub fn new(scene: &mut Scene, kit: &mut Supplies, rng: &mut Rng) -> Result<Self> {
        let liner = if rng.chance(0.7) {
            brushed(Vec3::splat(rng.range(&(0.4..0.65))), rng.range(&(0.22..0.4)), Grain::U)
        } else {
            Material::plastic(Vec3::splat(rng.range(&(0.45..0.75))), rng.range(&(0.3..0.5)))
        };
        let liner = kit.worn_material(scene, liner, rng)?;
        let iron = kit.worn_material(scene, Material::metal(Vec3::splat(rng.range(&(0.3..0.48))), rng.range(&(0.22..0.4))), rng)?;
        let cover = kit.worn_material(scene, brushed(Vec3::splat(rng.range(&(0.5..0.7))), rng.range(&(0.2..0.4)), Grain::U), rng)?;
        let tool = match rng.below(3) {
            0 => Material::metal(Vec3::new(0.55, 0.55, 0.57), 0.25),
            1 => Material::metal(Vec3::new(0.75, 0.55, 0.2), 0.2),
            _ => Material::metal(Vec3::splat(0.1), 0.3),
        };
        let nozzle = *rng.choose(&[Vec3::new(0.7, 0.2, 0.01), Vec3::new(0.03, 0.12, 0.45), Vec3::splat(0.03), Vec3::new(0.75, 0.5, 0.02)]);
        let chips = match rng.below(4) {
            0 => Material::metal(Vec3::splat(0.6), 0.3),
            1 => Material::metal(Vec3::splat(0.85), 0.22),
            2 => Material::metal(Vec3::new(0.8, 0.6, 0.3), 0.25),
            _ => Material::metal(Vec3::new(0.22, 0.2, 0.3), 0.3).thin_film(rng.range(&(250.0..450.0)), 2.0),
        };
        let coolant_mask = scene.add_texture(blotches(rng.below(1000) as u32, 7.0, 1.1, 0.7))?;
        let coolant = Material {
            alpha_mode: AlphaMode::Mask(0.5),
            base_color_texture: Some(coolant_mask),
            ..Material::plastic(Vec3::new(0.1, 0.09, 0.07) * rng.range(&(0.5..1.3)), rng.range(&(0.02..0.08))).clearcoat(1.0, 0.02)
        };
        let plate = match rng.below(3) {
            0 => brushed(Vec3::splat(rng.range(&(0.75..0.9))), rng.range(&(0.25..0.4)), Grain::U),
            1 => Material::metal(Vec3::splat(0.05), rng.range(&(0.3..0.45))),
            _ => Material::metal(Vec3::splat(0.12), rng.range(&(0.35..0.5))),
        };
        Ok(Self {
            liner,
            iron,
            cover,
            bellows: scene.add_material(Material::plastic(Vec3::splat(0.025), 0.65)),
            holder: scene.add_material(Material::metal(Vec3::splat(0.38), 0.22)),
            tool: scene.add_material(tool),
            nozzle: scene.add_material(Material::plastic(nozzle, 0.35)),
            pane: scene.add_material(Material::thin_glass(Vec3::new(0.82, 0.86, 0.84) * rng.range(&(0.85..1.0)))),
            glow: scene.add_material(Material { base_color: Vec3::splat(0.9), ..Material::emissive(Vec3::ONE, 0.0) }),
            chips: scene.add_material(chips),
            coolant: scene.add_material(coolant),
            plate: kit.worn_material(scene, plate, rng)?,
        })
    }
}

#[derive(Clone, Debug)]
pub struct Bed {
    pub center: Vec3,
    pub half: Vec2,
    pub surface: Vec2,
    pub clearance: f32,
    pub obstacles: Obstacles,
}

impl Bed {
    pub fn moved(&self, pose: Affine3A) -> Self {
        Self {
            center: pose.transform_point3(self.center),
            obstacles: self.obstacles.iter().map(|&(p, h)| (pose * p, h)).collect(),
            ..self.clone()
        }
    }
}

pub struct Machine {
    pub boxes: Boxes,
    pub blockers: Boxes,
    pub table: Bed,
    pub tip: Vec3,
    pub pan: Bed,
    pub cavity: (Vec3, Vec3),
    pub light_area: f32,
    pub light_distance: f32,
    pub stack_light: Vec3,
}

pub fn machining_center(a: &mut At, shop: &Shop, f: &Finish, rng: &mut Rng, size: Vec3) -> Machine {
    let (hx, hz, h) = (size.x * 0.5, size.z * 0.5, size.y);
    let front = hz;
    let zf = front - 0.04;
    let plinth = rng.range(&(0.06..0.12));
    let side = if rng.chance(0.5) { 1.0f32 } else { -1.0 };
    let door_w = rng.range(&(0.85..1.3)).min(size.x - 0.8);
    let cavity_half = (door_w * 0.5 + rng.range(&(0.08..0.25))).min(hx - 0.12);
    let cx = -side * rng.range(&(0.0..1.0)) * (hx - 0.12 - cavity_half).max(0.0);
    let (x0, x1) = (cx - cavity_half, cx + cavity_half);
    let zb = -hz + rng.range(&(0.45..0.7));
    let y_table = rng.range(&(0.82..0.98));
    let y_pan = y_table - rng.range(&(0.26..0.38));
    let y_roof = h - rng.range(&(0.2..0.32));
    let door_x = Vec2::new(cx - door_w * 0.5, cx + door_w * 0.5);
    let door_y = Vec2::new(y_table - rng.range(&(0.0..0.08)), y_roof - rng.range(&(0.0..0.12)));
    let mut blockers: Boxes = Vec::new();

    a.block(shop.dark, Vec3::new(-hx + 0.03, 0.0, -hz + 0.03), Vec3::new(hx - 0.03, plinth, hz - 0.03));
    let shell = [
        (Vec3::new(-hx, plinth, -hz), Vec3::new(x0, h, zf)),
        (Vec3::new(x1, plinth, -hz), Vec3::new(hx, h, zf)),
        (Vec3::new(x0, plinth, -hz), Vec3::new(x1, h, zb)),
        (Vec3::new(x0, y_roof, zb), Vec3::new(x1, h, zf)),
        (Vec3::new(x0, plinth, zb), Vec3::new(x1, y_pan, zf)),
        (Vec3::new(-hx, plinth, zf), Vec3::new(door_x.x, h, front)),
        (Vec3::new(door_x.y, plinth, zf), Vec3::new(hx, h, front)),
        (Vec3::new(door_x.x, door_y.y, zf), Vec3::new(door_x.y, h, front)),
        (Vec3::new(door_x.x, plinth, zf), Vec3::new(door_x.y, door_y.x, front)),
    ];
    for (lo, hi) in shell {
        a.block(shop.machine, lo, hi);
        blockers.push((lo, hi));
    }
    let band = rng.range(&(0.08..0.2)).min(h - door_y.y - 0.02);
    a.block(shop.accent, Vec3::new(-hx - 0.003, h - band, -hz - 0.003), Vec3::new(hx + 0.003, h, front + 0.003));
    for (lo, hi) in [
        (Vec3::new(door_x.x - 0.012, door_y.x, front), Vec3::new(door_x.x, door_y.y, front + 0.006)),
        (Vec3::new(door_x.y, door_y.x, front), Vec3::new(door_x.y + 0.012, door_y.y, front + 0.006)),
    ] {
        a.block(f.bellows, lo, hi);
    }

    let t = 0.003;
    for (lo, hi) in [
        (Vec3::new(x0, y_pan, zb), Vec3::new(x0 + t, y_roof, zf)),
        (Vec3::new(x1 - t, y_pan, zb), Vec3::new(x1, y_roof, zf)),
        (Vec3::new(x0, y_pan, zb), Vec3::new(x1, y_roof, zb + t)),
        (Vec3::new(x0, y_roof - t, zb), Vec3::new(x1, y_roof, zf)),
        (Vec3::new(x0, y_pan, zb), Vec3::new(x1, y_pan + t, zf)),
        (Vec3::new(x0, y_pan, zf - t), Vec3::new(x1, door_y.x, zf)),
    ] {
        a.block(f.liner, lo, hi);
    }
    let slope = rng.range(&(0.1..0.18));
    let depth = zf - zb;
    let mut guards = Obstacles::new();
    for (wall_x, inward) in [(x0, 1.0f32), (x1, -1.0)] {
        let turn = Quat::from_rotation_z(-inward * FRAC_PI_4);
        let center = Vec3::new(wall_x + inward * slope * 0.5, y_pan + slope * 0.5, (zb + zf) * 0.5);
        let len = slope * std::f32::consts::SQRT_2;
        a.mesh(f.liner, &Mesh::cuboid(Vec3::new(len, t, depth)), Affine3A::from_rotation_translation(turn, center));
        let up = turn * Vec3::Y;
        guards.push((Affine3A::from_rotation_translation(turn, center - up * 0.01), Vec3::new(len * 0.5, 0.01, depth * 0.5)));
        let (a_, b_) = (wall_x, wall_x + inward * slope * 0.5);
        blockers.push((Vec3::new(a_.min(b_), y_pan, zb), Vec3::new(a_.max(b_), y_pan + slope * 0.5, zf)));
    }

    let pan_depth = rng.range(&(0.2..0.34));
    let table_half =
        Vec2::new(rng.range(&(0.28..0.6)).min(cavity_half - 0.15), rng.range(&(0.17..0.28)).min((depth - pan_depth - 0.2) * 0.5));
    let table_front = zf - pan_depth;
    let tz = table_front - table_half.y;
    let tx = cx + rng.range(&(-0.6..0.6)) * (cavity_half - 0.12 - table_half.x).max(0.0);
    let thick = 0.09;
    let slots = ((2.0 * table_half.y / rng.range(&(0.09..0.13))).round() as usize).saturating_sub(1).max(2);
    let slot_w = rng.range(&(0.014..0.022));
    let mut z = tz - table_half.y;
    for k in 0..=slots {
        let edge = if k < slots {
            tz - table_half.y + 2.0 * table_half.y * (k + 1) as f32 / (slots + 1) as f32 - slot_w * 0.5
        } else {
            tz + table_half.y
        };
        a.block(f.iron, Vec3::new(tx - table_half.x, y_table - thick, z), Vec3::new(tx + table_half.x, y_table, edge));
        if k < slots {
            a.block(
                f.iron,
                Vec3::new(tx - table_half.x, y_table - thick, edge),
                Vec3::new(tx + table_half.x, y_table - 0.028, edge + slot_w),
            );
        }
        z = edge + slot_w;
    }
    let y_base = y_table - rng.range(&(0.18..0.24));
    let saddle = table_half.x * rng.range(&(0.5..0.8));
    a.block(f.iron, Vec3::new(tx - saddle, y_base, tz - table_half.y), Vec3::new(tx + saddle, y_table - thick, table_front));
    a.block(f.liner, Vec3::new(x0, y_pan, zb), Vec3::new(x1, y_base, table_front));
    blockers.push((Vec3::new(x0, y_pan, zb), Vec3::new(x1, y_base, table_front)));
    blockers.push((Vec3::new(tx - table_half.x, y_base, tz - table_half.y), Vec3::new(tx + table_half.x, y_table - 0.06, table_front)));
    let sections = 3 + rng.below(3);
    for (from, to) in [(tx - table_half.x, x0), (tx + table_half.x, x1)] {
        let len = (to - from).abs();
        if len < 0.02 {
            continue;
        }
        for s in 0..sections {
            let (xa, xb) = (
                from + (to - from) * s as f32 / sections as f32,
                from + (to - from) * (s + 1) as f32 / sections as f32 + (to - from).signum() * 0.01,
            );
            let top = y_table - 0.035 - s as f32 * 0.006;
            let inset = s as f32 * 0.004;
            a.block(f.cover, Vec3::new(xa.min(xb), y_base, tz - table_half.y + inset), Vec3::new(xa.max(xb), top, table_front - inset));
        }
    }
    let back = tz - table_half.y;
    for s in 0..sections {
        let (za, zb_) = (back - (back - zb) * s as f32 / sections as f32, back - (back - zb) * (s + 1) as f32 / sections as f32 - 0.01);
        let top = y_base + 0.07 - s as f32 * 0.006;
        let w = saddle + 0.08 - s as f32 * 0.005;
        a.block(f.cover, Vec3::new(tx - w, y_base, zb_), Vec3::new(tx + w, top, za));
    }
    blockers.push((Vec3::new(x0, y_base, zb), Vec3::new(x1, y_table - 0.06, table_front)));

    let clearance = rng.range(&(0.17..0.42));
    let tip = y_table + clearance;
    let spindle = Vec2::new(tx + rng.range(&(-0.7..0.7)) * table_half.x, tz + rng.range(&(-0.6..0.2)) * table_half.y);
    let (tool_top, tool_r) = tool(a, f, rng, Vec3::new(spindle.x, tip, spindle.y));
    let nose = Vec3::new(spindle.x, tool_top + 0.09, spindle.y);
    holder(a, f, rng, Vec3::new(spindle.x, tool_top, spindle.y));
    let nose_r = rng.range(&(0.06..0.085));
    a.lathe(
        f.holder,
        &[Vec2::new(0.0, 0.0), Vec2::new(nose_r * 0.7, 0.0), Vec2::new(nose_r, 0.012), Vec2::new(nose_r, 0.1), Vec2::new(0.0, 0.1)],
        28,
        nose - Vec3::Y * 0.02,
    );
    let head_w = rng.range(&(0.15..0.2));
    let head_top = (nose.y + rng.range(&(0.35..0.6))).min(y_roof - 0.03);
    let head_m = if rng.chance(0.6) { shop.machine } else { shop.dark };
    let head = (Vec3::new(spindle.x - head_w, nose.y + 0.08, zb), Vec3::new(spindle.x + head_w, head_top, spindle.y + 0.13));
    a.rounded(head_m, (head.0 + head.1) * 0.5, head.1 - head.0, 0.02);
    blockers.push(head);
    blockers.push((Vec3::new(spindle.x - 0.06, tip, spindle.y - 0.06), Vec3::new(spindle.x + 0.06, nose.y + 0.1, spindle.y + 0.06)));
    let pleat = rng.range(&(0.02..0.035));
    let mut y = y_base;
    while y < y_roof - pleat {
        if y + pleat < head.0.y || y > head_top {
            a.block(
                f.bellows,
                Vec3::new(spindle.x - head_w - 0.03, y, zb),
                Vec3::new(spindle.x + head_w + 0.03, y + pleat * 0.5, zb + 0.025),
            );
            a.block(
                f.bellows,
                Vec3::new(spindle.x - head_w - 0.03, y + pleat * 0.5, zb),
                Vec3::new(spindle.x + head_w + 0.03, y + pleat, zb + 0.012),
            );
        }
        y += pleat;
    }
    let aim = Vec3::new(spindle.x, tip + rng.range(&(0.01..0.05)) + tool_r, spindle.y);
    let first = rng.f32() * TAU;
    let n = 1 + rng.below(4);
    for k in 0..n {
        let angle = first + TAU * k as f32 / n as f32 + rng.range(&(-0.3..0.3));
        let root = nose + Vec3::new(angle.cos() * (nose_r + 0.03), 0.07, angle.sin() * (nose_r + 0.03));
        nozzle(a, f.nozzle, root, aim, rng);
    }

    let light_x = if rng.chance(0.5) { x0 + t } else { x1 - t };
    let inward = if light_x < cx { 1.0 } else { -1.0 };
    let len = rng.range(&(0.25..0.5)).min(depth * 0.5);
    let light_z = zf - rng.range(&(0.08..0.25)) - len * 0.5;
    let light_y = y_roof - rng.range(&(0.06..0.15));
    let (lo, hi) = (
        Vec3::new(light_x, light_y - 0.035, light_z - len * 0.5),
        Vec3::new(light_x + inward * 0.045, light_y + 0.035, light_z + len * 0.5),
    );
    a.block(shop.dark, lo.min(hi), lo.max(hi));
    let (lo, hi) = (
        Vec3::new(light_x + inward * 0.045, light_y - 0.025, light_z - len * 0.5 + 0.01),
        Vec3::new(light_x + inward * 0.047, light_y + 0.025, light_z + len * 0.5 - 0.01),
    );
    a.block(f.glow, lo.min(hi), lo.max(hi));
    let light_area = 0.05 * (len - 0.02);
    let light_distance = Vec3::new(light_x, light_y, light_z).distance(Vec3::new(tx, y_table, tz));

    let leaf_h = (door_y.x - 0.03, door_y.y + 0.04);
    let room = (door_x.x + hx, hx - door_x.y);
    let leaves: Vec<(f32, f32)> = if room.0 > door_w * 0.5 + 0.05 && room.1 > door_w * 0.5 + 0.05 && rng.chance(0.6) {
        let w = door_w * 0.5 + 0.04;
        let shut = |rng: &mut Rng| if rng.chance(0.2) { rng.range(&(0.05..0.3)) * w } else { 0.0 };
        vec![(door_x.x - w + shut(rng), -1.0), (door_x.y + w - shut(rng), 1.0)]
    } else {
        let w = door_w + 0.06;
        let s = if room.0 > room.1 { -1.0 } else { 1.0 };
        let edge = if s < 0.0 { door_x.x } else { door_x.y };
        let free = if s < 0.0 { room.0 } else { room.1 };
        let shut = (w - free).max(0.0) + if rng.chance(0.2) { rng.range(&(0.05..0.25)) * w } else { 0.0 };
        vec![(edge + s * (w - shut), s)]
    };
    let leaf_w = if leaves.len() == 2 { door_w * 0.5 + 0.04 } else { door_w + 0.06 };
    for &(outer, s) in &leaves {
        let (xa, xb) = if s < 0.0 { (outer, outer + leaf_w) } else { (outer - leaf_w, outer) };
        let (z0, z1) = (front + 0.008, front + 0.04);
        let rail = 0.05;
        let sill = leaf_h.0 + (leaf_h.1 - leaf_h.0) * rng.range(&(0.2..0.35));
        for (lo, hi) in [
            (Vec3::new(xa, leaf_h.0, z0), Vec3::new(xb, sill, z1)),
            (Vec3::new(xa, leaf_h.1 - rail, z0), Vec3::new(xb, leaf_h.1, z1)),
            (Vec3::new(xa, sill, z0), Vec3::new(xa + rail, leaf_h.1 - rail, z1)),
            (Vec3::new(xb - rail, sill, z0), Vec3::new(xb, leaf_h.1 - rail, z1)),
        ] {
            a.block(shop.machine, lo, hi);
        }
        a.block(f.pane, Vec3::new(xa + rail, sill, z0 + 0.012), Vec3::new(xb - rail, leaf_h.1 - rail, z0 + 0.016));
        let hx_ = if s < 0.0 { xb - 0.03 } else { xa + 0.03 };
        a.block(shop.dark, Vec3::new(hx_ - 0.012, sill - 0.05, z1), Vec3::new(hx_ + 0.012, sill + 0.35, z1 + 0.04));
        blockers.push((Vec3::new(xa, leaf_h.0, front), Vec3::new(xb, leaf_h.1, z1 + 0.04)));
    }

    let panel_x = if side > 0.0 { (door_x.y + 0.35).min(hx - 0.05) } else { (door_x.x - 0.35).max(-hx + 0.05) };
    let py = rng.range(&(1.3..1.55));
    let arm = Vec3::new(panel_x, py + 0.4, front);
    a.tube(shop.dark, &[arm, arm + Vec3::Z * 0.28], 0.03, 12);
    let turn = -side * rng.range(&(0.0..0.5));
    let mut p = a.then(at(Vec3::new(panel_x, py, front + 0.32)) * Affine3A::from_rotation_y(turn));
    p.rounded(shop.dark, Vec3::ZERO, Vec3::new(0.48, 0.62, 0.1), 0.015);
    p.block(shop.screen, Vec3::new(-0.2, 0.0, 0.051), Vec3::new(0.2, 0.25, 0.053));
    p.mesh(shop.red, &Mesh::cylinder(0.02, 0.025, 14), at(Vec3::new(0.15, -0.2, 0.06)) * Affine3A::from_rotation_x(FRAC_PI_2));
    p.block(shop.yellow, Vec3::new(0.11, -0.24, 0.051), Vec3::new(0.19, -0.16, 0.052));
    for k in 0..8 {
        let (bx, by) = (-0.19 + (k % 4) as f32 * 0.06, -0.08 - (k / 4) as f32 * 0.06);
        p.block(shop.black, Vec3::new(bx - 0.02, by - 0.02, 0.05), Vec3::new(bx + 0.02, by + 0.02, 0.058));
    }
    let panel = (Vec3::new(panel_x - 0.3, py - 0.35, front), Vec3::new(panel_x + 0.3, py + 0.45, front + 0.42));
    blockers.push(panel);
    let stack_light = Vec3::new(if side > 0.0 { hx - 0.15 } else { -hx + 0.15 }, h, -hz + 0.15);
    let plate_y = (door_y.y + h - band) * 0.5;
    let plate_w = (door_w * 0.4).min(0.4);
    a.block(shop.dark, Vec3::new(cx - plate_w * 0.5, plate_y - 0.04, front), Vec3::new(cx + plate_w * 0.5, plate_y + 0.04, front + 0.004));
    a.block(
        shop.white,
        Vec3::new(cx - plate_w * 0.4, plate_y - 0.012, front + 0.004),
        Vec3::new(cx + plate_w * 0.1, plate_y + 0.012, front + 0.005),
    );
    let face = side * (hx + 0.002);
    let (dz0, dz1) = (-hz + 0.15, (-hz + 0.15 + rng.range(&(0.6..0.9))).min(hz - 0.2));
    let (dy0, dy1) = (plinth + 0.1, h - band - 0.1);
    for (lo, hi) in [
        (Vec3::new(face, dy0, dz0), Vec3::new(face + side * 0.002, dy1, dz0 + 0.004)),
        (Vec3::new(face, dy0, dz1 - 0.004), Vec3::new(face + side * 0.002, dy1, dz1)),
        (Vec3::new(face, dy0, dz0), Vec3::new(face + side * 0.002, dy0 + 0.004, dz1)),
        (Vec3::new(face, dy1 - 0.004, dz0), Vec3::new(face + side * 0.002, dy1, dz1)),
        (Vec3::new(face, (dy0 + dy1) * 0.5 - 0.08, dz1 - 0.08), Vec3::new(face + side * 0.03, (dy0 + dy1) * 0.5 + 0.08, dz1 - 0.05)),
    ] {
        a.block(shop.dark, lo.min(hi), lo.max(hi));
    }
    for k in 0..6 {
        let y = dy0 + 0.1 + k as f32 * 0.03;
        let (lo, hi) = (Vec3::new(face, y, dz0 + 0.1), Vec3::new(face + side * 0.006, y + 0.012, dz1 - 0.15));
        a.block(shop.dark, lo.min(hi), lo.max(hi));
    }
    let mut boxes = Vec::new();
    if rng.chance(0.5) {
        let s = -side;
        let len = rng.range(&(0.8..1.2));
        let z = rng.range(&(-0.3..0.3)) * hz;
        let (xa, xb) = (s * hx, s * (hx + len));
        let rise = Vec3::new(xb - xa, 0.75, 0.0);
        let mid = Vec3::new((xa + xb) * 0.5, 0.5, z);
        a.mesh(
            shop.accent,
            &rounded_box(Vec3::new(rise.length(), 0.18, 0.35), 0.02, 2),
            at(mid) * Affine3A::from_rotation_z(rise.y.atan2(rise.x)),
        );
        let cart = Vec3::new(xb + s * 0.1, 0.0, z);
        a.rounded(shop.dark, cart + Vec3::new(0.0, 0.33, 0.0), Vec3::new(0.6, 0.5, 0.5), 0.02);
        for dz in [-0.2f32, 0.2] {
            a.mesh(
                shop.black,
                &Mesh::cylinder(0.04, 0.03, 12),
                at(cart + Vec3::new(s * 0.2, 0.04, dz)) * Affine3A::from_rotation_x(FRAC_PI_2),
            );
        }
        let (lo, hi) = (xa.min(xb + s * 0.42), xa.max(xb + s * 0.42));
        boxes.push((Vec3::new(lo, 0.0, z - 0.3), Vec3::new(hi, 1.0, z + 0.3)));
        blockers.push((Vec3::new(lo, 0.0, z - 0.3), Vec3::new(hi, 0.9, z + 0.3)));
    }

    let dirt = rng.f32();
    let mut chips = Chips::new(rng);
    let pan_center = Vec3::new(cx, y_pan + t, (table_front + zf) * 0.5);
    let pan_half = Vec2::new(cavity_half - slope - 0.01, pan_depth * 0.5 - 0.01);
    chips.scatter(a, f.chips, rng, pan_center, pan_half, (dirt * 500.0) as usize);
    chips.scatter(a, f.chips, rng, Vec3::new(tx, y_table, tz), table_half, (dirt * dirt * 80.0) as usize);
    for (xa, xb) in [(x0, tx - table_half.x), (tx + table_half.x, x1)] {
        let half = Vec2::new(((xb - xa) * 0.5 - 0.01).max(0.005), table_half.y);
        chips.scatter(a, f.chips, rng, Vec3::new((xa + xb) * 0.5, y_table - 0.035, tz), half, (dirt * 60.0) as usize);
    }
    puddles(a, f.coolant, rng, pan_center + Vec3::Y * 0.0005, pan_half, (dirt * 6.0) as usize + 1);
    puddles(a, f.coolant, rng, Vec3::new(tx, y_table + 0.0004, tz), table_half, (dirt * 4.0) as usize);

    let mut pan_obstacles = guards;
    pan_obstacles.push(obstacle(Vec3::new(x0, y_pan, zf - t), Vec3::new(x1, door_y.x, zf + 0.04)));
    pan_obstacles.push(obstacle(Vec3::new(x0, y_pan, table_front - 0.04), Vec3::new(x1, y_base, table_front)));
    boxes.push((Vec3::new(-hx, 0.0, -hz), Vec3::new(hx, h + 0.36, front + 0.06)));
    boxes.push(panel);
    Machine {
        boxes,
        blockers,
        table: Bed { center: Vec3::new(tx, y_table, tz), half: table_half, surface: table_half, clearance, obstacles: Vec::new() },
        tip: Vec3::new(spindle.x, tip, spindle.y),
        pan: Bed {
            center: pan_center,
            half: pan_half,
            surface: pan_half + Vec2::splat(0.01),
            clearance: f32::INFINITY,
            obstacles: pan_obstacles,
        },
        cavity: (Vec3::new(x0, y_pan, zb), Vec3::new(x1, y_roof, zf)),
        light_area,
        light_distance,
        stack_light,
    }
}

fn tool(a: &mut At, f: &Finish, rng: &mut Rng, tip: Vec3) -> (f32, f32) {
    match rng.below(4) {
        0 => {
            let (r, len) = (rng.range(&(0.003..0.01)), rng.range(&(0.04..0.09)));
            a.lathe(
                f.tool,
                &[Vec2::new(0.0, 0.0), Vec2::new(r * 0.9, 0.0), Vec2::new(r, 0.002), Vec2::new(r, len), Vec2::new(0.0, len)],
                14,
                tip,
            );
            let flute: Vec<Vec3> = (0..=24)
                .map(|k| {
                    let s = k as f32 / 24.0;
                    let a = s * TAU * 1.2;
                    tip + Vec3::new(a.cos() * r, 0.002 + s * len * 0.6, a.sin() * r)
                })
                .collect();
            a.tube(f.holder, &flute, r * 0.12, 4);
            (tip.y + len, r)
        }
        1 => {
            let (r, len) = (rng.range(&(0.002..0.006)), rng.range(&(0.06..0.12)));
            a.lathe(f.tool, &[Vec2::new(0.0, 0.0), Vec2::new(r, r * 0.6), Vec2::new(r, len), Vec2::new(0.0, len)], 12, tip);
            (tip.y + len, r)
        }
        2 => {
            let (r, len) = (rng.range(&(0.025..0.04)), rng.range(&(0.035..0.05)));
            a.lathe(
                f.holder,
                &[
                    Vec2::new(0.0, 0.0),
                    Vec2::new(r, 0.0),
                    Vec2::new(r, 0.015),
                    Vec2::new(r * 0.6, len * 0.6),
                    Vec2::new(r * 0.6, len),
                    Vec2::new(0.0, len),
                ],
                24,
                tip,
            );
            let n = 4 + rng.below(4);
            for k in 0..n {
                let d = Vec2::from_angle(TAU * k as f32 / n as f32);
                let pose = Affine3A::from_rotation_translation(
                    Quat::from_rotation_y(-d.to_angle()),
                    tip + Vec3::new(d.x * (r - 0.004), 0.004, d.y * (r - 0.004)),
                );
                a.mesh(f.tool, &Mesh::cuboid(Vec3::new(0.01, 0.008, 0.01)), pose);
            }
            (tip.y + len, r)
        }
        _ => {
            let len = rng.range(&(0.04..0.06));
            a.mesh(f.nozzle, &Mesh::uv_sphere(0.002, 10, 6), at(tip + Vec3::Y * 0.002));
            a.lathe(
                f.tool,
                &[Vec2::new(0.0, 0.0), Vec2::new(0.0015, 0.0), Vec2::new(0.0015, len), Vec2::new(0.0, len)],
                8,
                tip + Vec3::Y * 0.003,
            );
            a.lathe(
                f.cover,
                &[Vec2::new(0.0, 0.0), Vec2::new(0.008, 0.0), Vec2::new(0.02, 0.02), Vec2::new(0.02, 0.07), Vec2::new(0.0, 0.07)],
                20,
                tip + Vec3::Y * (len + 0.003),
            );
            (tip.y + len + 0.073, 0.002)
        }
    }
}

fn holder(a: &mut At, f: &Finish, rng: &mut Rng, base: Vec3) {
    let nut = rng.range(&(0.016..0.025));
    a.lathe(
        f.holder,
        &[
            Vec2::new(0.0, 0.0),
            Vec2::new(nut * 0.6, 0.0),
            Vec2::new(nut, 0.006),
            Vec2::new(nut, 0.022),
            Vec2::new(nut * 1.1, 0.03),
            Vec2::new(0.028, 0.055),
            Vec2::new(0.032, 0.058),
            Vec2::new(0.032, 0.064),
            Vec2::new(0.026, 0.068),
            Vec2::new(0.032, 0.072),
            Vec2::new(0.032, 0.078),
            Vec2::new(0.022, 0.09),
            Vec2::new(0.0, 0.09),
        ],
        28,
        base,
    );
}

fn nozzle(a: &mut At, m: MaterialId, root: Vec3, aim: Vec3, rng: &mut Rng) {
    let to = aim - root;
    let reach = to.length() * rng.range(&(0.55..0.8));
    let mid = root + Vec3::Y * -0.04 + (to - Vec3::Y * to.y) * 0.25;
    let end = root + to.normalize() * reach;
    let path = super::shapes::spline(&[root, mid, end], 12);
    let segment = [
        Vec2::new(0.0, 0.0),
        Vec2::new(0.004, 0.0),
        Vec2::new(0.0068, 0.004),
        Vec2::new(0.0065, 0.009),
        Vec2::new(0.004, 0.012),
        Vec2::new(0.0, 0.012),
    ];
    let mut along = 0.0;
    let mut last = path[0];
    let mut dir = Vec3::NEG_Y;
    for w in path.windows(2) {
        let step = w[1] - w[0];
        let d = step.length();
        dir = step / d.max(1e-6);
        along += d;
        while along >= 0.011 {
            let p = last + dir * 0.011;
            a.mesh(
                m,
                &crate::parts::mesh::lathe(&segment, 10),
                Affine3A::from_rotation_translation(Quat::from_rotation_arc(Vec3::Y, dir), last),
            );
            last = p;
            along -= 0.011;
        }
    }
    let q = Quat::from_rotation_arc(Vec3::Y, dir);
    a.mesh(m, &rounded_box(Vec3::new(0.014, 0.018, 0.004), 0.0015, 1), Affine3A::from_rotation_translation(q, last + dir * 0.009));
}

pub struct Chips {
    shapes: Vec<(Mesh, f32)>,
}

impl Chips {
    pub fn new(rng: &mut Rng) -> Self {
        let shapes = (0..6)
            .map(|k| {
                let (path, wire): (Vec<Vec3>, f32) = match k % 3 {
                    0 => {
                        let (r, pitch, turns) = (rng.range(&(0.0015..0.004)), rng.range(&(0.001..0.004)), rng.range(&(1.5..4.0)));
                        let n = (turns * 8.0) as usize;
                        (
                            (0..=n)
                                .map(|i| {
                                    let s = i as f32 / 8.0 * TAU;
                                    Vec3::new(s / TAU * pitch, r * s.cos(), r * s.sin())
                                })
                                .collect(),
                            rng.range(&(0.0003..0.0006)),
                        )
                    }
                    1 => {
                        let (r, span) = (rng.range(&(0.002..0.005)), rng.range(&(PI..1.7 * PI)));
                        (
                            (0..=10)
                                .map(|i| {
                                    let s = span * i as f32 / 10.0;
                                    Vec3::new(r * s.cos(), r * s.sin(), 0.0)
                                })
                                .collect(),
                            rng.range(&(0.0005..0.001)),
                        )
                    }
                    _ => {
                        let len = rng.range(&(0.004..0.012));
                        let bend = rng.range(&(0.0005..0.002));
                        (
                            (0..=4)
                                .map(|i| {
                                    let s = i as f32 / 4.0;
                                    Vec3::new(len * (s - 0.5), bend * (s * PI).sin(), 0.0)
                                })
                                .collect(),
                            rng.range(&(0.0003..0.0007)),
                        )
                    }
                };
                let mesh = tube(&path, wire, 4, false);
                let lift = -mesh.bounds().min.y;
                (mesh, lift)
            })
            .collect();
        Self { shapes }
    }

    pub fn scatter(&mut self, a: &mut At, m: MaterialId, rng: &mut Rng, center: Vec3, half: Vec2, count: usize) {
        for _ in 0..count {
            let (mesh, lift) = &self.shapes[rng.below(self.shapes.len())];
            let p = center + Vec3::new(rng.range(&(-half.x..half.x)), *lift, rng.range(&(-half.y..half.y)));
            a.mesh(m, mesh, at(p) * Affine3A::from_rotation_y(rng.f32() * TAU));
        }
    }
}

pub fn puddles(a: &mut At, m: MaterialId, rng: &mut Rng, center: Vec3, half: Vec2, count: usize) {
    for _ in 0..count {
        let s = rng.range(&(0.04..0.2)).min(2.0 * half.min_element());
        let cell = Vec2::new(rng.below(2) as f32, rng.below(2) as f32) * 0.5;
        let mut quad = Mesh::plane(1.0, 1.0);
        for uv in &mut quad.uvs {
            *uv = cell + *uv * 0.5;
        }
        let room = (half - Vec2::splat(s * 0.4)).max(Vec2::ZERO);
        let p = center + Vec3::new(rng.range(&(-room.x..room.x + 1e-4)), rng.f32() * 0.0003, rng.range(&(-room.y..room.y + 1e-4)));
        a.mesh(
            m,
            &quad,
            at(p) * Affine3A::from_rotation_y(rng.f32() * TAU) * Affine3A::from_scale(Vec3::new(s, 1.0, s * rng.range(&(0.6..1.0)))),
        );
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Hold {
    Pins,
    Pockets,
}

#[derive(Clone, Copy, Debug)]
pub struct GridSpec {
    pub hold: Hold,
    pub size: Vec2,
    pub pitch: Vec2,
    pub height: f32,
    pub base: f32,
    pub wall: f32,
    pub rim: bool,
}

impl GridSpec {
    pub fn random(hold: Hold, size: Vec2, rng: &mut Rng) -> Self {
        let pitch = match hold {
            Hold::Pins => rng.range(&(0.03..0.07)),
            Hold::Pockets => rng.range(&(0.045..0.1)),
        };
        let pitch = Vec2::new(pitch, pitch * rng.range(&(0.8..1.25)));
        let (height, wall) = match hold {
            Hold::Pins => (rng.range(&(0.012..0.035)), rng.range(&(0.005..0.012))),
            Hold::Pockets => (rng.range(&(0.008..0.025)), rng.range(&(0.003..0.015))),
        };
        Self { hold, size, pitch, height, base: rng.range(&(0.008..0.02)), wall, rim: rng.chance(0.5) }
    }
}

pub fn grid_plate(a: &mut At, spec: &GridSpec, plate: MaterialId, pins: MaterialId) -> (Bed, Boxes) {
    let half = spec.size * 0.5;
    a.block(plate, Vec3::new(-half.x, 0.0, -half.y), Vec3::new(half.x, spec.base, half.y));
    let y = spec.base;
    let mut obstacles = Obstacles::new();
    let margin = if spec.rim { 0.012 } else { 0.0 };
    let inner = half - Vec2::splat(margin);
    let (nx, nz) = (((2.0 * inner.x) / spec.pitch.x).floor().max(1.0) as usize, ((2.0 * inner.y) / spec.pitch.y).floor().max(1.0) as usize);
    let cell = Vec2::new(2.0 * inner.x / nx as f32, 2.0 * inner.y / nz as f32);
    match spec.hold {
        Hold::Pins => {
            let r = spec.wall * 0.5;
            let profile = [
                Vec2::new(0.0, 0.0),
                Vec2::new(r, 0.0),
                Vec2::new(r, spec.height - r * 0.7),
                Vec2::new(r * 0.45, spec.height),
                Vec2::new(0.0, spec.height),
            ];
            let pin = crate::parts::mesh::lathe(&profile, 10);
            for i in 1..nx {
                for k in 1..nz {
                    let p = Vec3::new(-inner.x + cell.x * i as f32, y, -inner.y + cell.y * k as f32);
                    a.mesh(pins, &pin, at(p));
                    obstacles.push(obstacle(p - Vec3::new(r, 0.0, r), p + Vec3::new(r, spec.height, r)));
                }
            }
        }
        Hold::Pockets => {
            let t = spec.wall * 0.5;
            for i in 1..nx {
                let x = -inner.x + cell.x * i as f32;
                let (lo, hi) = (Vec3::new(x - t, y, -inner.y), Vec3::new(x + t, y + spec.height, inner.y));
                a.block(plate, lo, hi);
                obstacles.push(obstacle(lo, hi));
            }
            for k in 1..nz {
                let z = -inner.y + cell.y * k as f32;
                let (lo, hi) = (Vec3::new(-inner.x, y, z - t), Vec3::new(inner.x, y + spec.height, z + t));
                a.block(plate, lo, hi);
                obstacles.push(obstacle(lo, hi));
            }
        }
    }
    if spec.rim {
        let top = y + spec.height.max(0.012);
        for (lo, hi) in [
            (Vec3::new(-half.x, y, -half.y), Vec3::new(half.x, top, -inner.y)),
            (Vec3::new(-half.x, y, inner.y), Vec3::new(half.x, top, half.y)),
            (Vec3::new(-half.x, y, -inner.y), Vec3::new(-inner.x, top, inner.y)),
            (Vec3::new(inner.x, y, -inner.y), Vec3::new(half.x, top, inner.y)),
        ] {
            a.block(plate, lo, hi);
            obstacles.push(obstacle(lo, hi));
        }
    }
    let bed = Bed { center: Vec3::Y * y, half: inner - Vec2::splat(0.003), surface: inner, clearance: f32::INFINITY, obstacles };
    (bed, vec![(Vec3::new(-half.x, 0.0, -half.y), Vec3::new(half.x, y + spec.height.max(0.012), half.y))])
}

pub struct Holder<'a> {
    pub supplies: &'a Supplies,
    pub plate: MaterialId,
    pub pins: MaterialId,
    pub buttons: bool,
    pub foam: bool,
}

const OVERHANG: f32 = 0.005;

impl Holder<'_> {
    pub fn place(&self, a: &mut At, spec: &GridSpec, rng: &mut Rng) -> (Bed, Boxes) {
        match self.choose(spec) {
            (Some((FitKind::FoamInsert, s)), _) => self.foam_insert(a, s),
            (Some((FitKind::BlisterTray, s)), _) => self.blister_tray(a, s, &mut Rng::new(0)),
            (Some((_, s)), _) => self.fixture_plate(a, s, spec.pitch.min_element(), rng),
            (None, _) => grid_plate(a, spec, self.plate, self.pins),
        }
    }

    pub fn footprint(&self, spec: &GridSpec) -> Vec2 {
        self.choose(spec).1
    }

    fn choose(&self, spec: &GridSpec) -> (Option<(FitKind, [u16; 4])>, Vec2) {
        let fits = |s: Vec2| s.cmple(spec.size + Vec2::splat(OVERHANG)).all();
        let thin = |kind: FitKind, s: [u16; 4]| kind != FitKind::FoamInsert || s[2] <= 50;
        let largest = |kind: FitKind, size: &dyn Fn([u16; 4]) -> Vec2| {
            let specs = self.supplies.fits(kind).into_iter().filter(|&s| thin(kind, s)).map(|s| (s, size(s))).filter(|s| fits(s.1));
            specs.max_by(|a, b| (a.1.x * a.1.y).total_cmp(&(b.1.x * b.1.y))).map(|(s, size)| ((kind, s), size))
        };
        let flat = |s: [u16; 4]| Vec2::new(fits::mm(s[0]), fits::mm(s[1]));
        if spec.hold == Hold::Pockets {
            let (foam, blister) = (largest(FitKind::FoamInsert, &flat), largest(FitKind::BlisterTray, &flat));
            if let Some((fit, size)) = foam.filter(|_| self.foam || blister.is_none()).or(blister) {
                return (Some(fit), size);
            }
        }
        match largest(FitKind::FixturePlate, &|s| fits::fixture_plate(s, &mut Rng::new(0)).size()) {
            Some((fit, size)) => (Some(fit), size),
            None => (None, spec.size),
        }
    }

    fn fixture_plate(&self, a: &mut At, s: [u16; 4], pitch: f32, rng: &mut Rng) -> (Bed, Boxes) {
        let plate = fits::fixture_plate(s, &mut Rng::new(0));
        let (size, top) = (plate.size(), plate.top());
        self.supplies.place(FitKind::FixturePlate, s, a.pose, size * 0.5 + Vec2::splat(0.002), top + 0.002, Some(0.0));
        let (thread, dowel) = fits::plate_holes(s[0]);
        let pin = if self.buttons {
            self.supplies.fits(FitKind::RestButton).into_iter().min_by_key(|b| (f32::from(b[0]) - 2.0 * thread).abs() as u32).map(|b| {
                let button = fits::rest_button(b, &mut Rng::new(0));
                let (_, shank) = button.shank();
                (FitKind::RestButton, b, 0.0005 * button.diameter, 0.0005 * button.diameter, 0.0, button.top(), shank * 0.001)
            })
        } else {
            self.supplies.fits(FitKind::LocatingPin).into_iter().find(|p| f32::from(p[0]) == dowel).map(|p| {
                let pin = fits::locating_pin(p, &mut Rng::new(0));
                let (collar_r, collar_h) = pin.collar();
                (FitKind::LocatingPin, p, 0.0005 * pin.diameter, collar_r, collar_h, pin.tip(), pin.shank_length())
            })
        };
        let mut obstacles = Obstacles::new();
        if let Some((kind, p, r, collar_r, collar_h, tip, shank)) = pin {
            let step = fits::plate_pitch(&plate);
            let every = ((pitch / step).round() as usize).max(1);
            let holes: Vec<Vec2> = plate
                .holes()
                .into_iter()
                .filter(|(_, h)| match h {
                    GridHole::Tapped(_) => self.buttons,
                    GridHole::Dowel(_) | GridHole::Bushed(..) => !self.buttons,
                    _ => false,
                })
                .map(|(c, _)| c)
                .collect();
            let (xs, zs) = (lattice(holes.iter().map(|c| c.x)), lattice(holes.iter().map(|c| c.y)));
            let (ox, oz) = (rng.below(every), rng.below(every));
            for c in holes {
                let (i, k) = (xs.iter().position(|&x| (x - c.x).abs() < 1e-4), zs.iter().position(|&z| (z - c.y).abs() < 1e-4));
                if i.is_none_or(|i| (i + ox) % every != 0) || k.is_none_or(|k| (k + oz) % every != 0) {
                    continue;
                }
                let p3 = Vec3::new(c.x, top, c.y);
                self.supplies.place(kind, p, a.pose * at(p3 - Vec3::Y * shank), Vec2::splat(collar_r + 0.002), shank + tip + 0.002, None);
                obstacles.push(obstacle(p3 - Vec3::new(collar_r, 0.0, collar_r), p3 + Vec3::new(collar_r, collar_h, collar_r)));
                obstacles.push(obstacle(p3 - Vec3::new(r, 0.0, r), p3 + Vec3::new(r, tip, r)));
            }
        }
        let half = size * 0.5;
        let bed = Bed { center: Vec3::Y * top, half: half - Vec2::splat(0.006), surface: half, clearance: f32::INFINITY, obstacles };
        (bed, vec![(Vec3::new(-half.x, 0.0, -half.y), Vec3::new(half.x, top + 0.03, half.y))])
    }

    pub fn blister_tray(&self, a: &mut At, s: [u16; 4], any: &mut Rng) -> (Bed, Boxes) {
        let tray = fits::blister_tray(s, any);
        let (t, top) = (tray.thickness, tray.top());
        self.supplies.place(FitKind::BlisterTray, s, a.pose, tray.size * 0.5 + Vec2::splat(0.007), top + t + 0.002, Some(0.0));
        let (cols, rows, mouth) = fits::blister_grid(s);
        let depth = fits::mm(s[3]);
        let inner = tray.size - Vec2::splat(2.0 * fits::BLISTER_MARGIN);
        let thick = fits::BLISTER_LAND + depth * tray.draft.tan();
        let walls = fits::pocket_walls(inner, cols, rows, mouth, fits::BLISTER_LAND, thick, t, t + depth)
            .into_iter()
            .map(|(lo, hi)| obstacle(lo, hi))
            .collect();
        let half = tray.size * 0.5;
        let bed =
            Bed { center: Vec3::Y * t, half: inner * 0.5 - Vec2::splat(0.004), surface: half, clearance: f32::INFINITY, obstacles: walls };
        (bed, vec![(Vec3::new(-half.x, 0.0, -half.y), Vec3::new(half.x, top + t, half.y))])
    }

    fn foam_insert(&self, a: &mut At, s: [u16; 4]) -> (Bed, Boxes) {
        let size = Vec2::new(fits::mm(s[0]), fits::mm(s[1]));
        let height = fits::mm(s[2]);
        self.supplies.place(FitKind::FoamInsert, s, a.pose, size * 0.5 + Vec2::splat(0.002), height + 0.002, Some(0.0));
        let inner = size - Vec2::splat(2.0 * fits::FOAM_BORDER);
        let walls = fits::foam_walls(s).into_iter().map(|(lo, hi)| obstacle(lo, hi)).collect();
        let half = size * 0.5;
        let bed = Bed {
            center: Vec3::Y * fits::FOAM_FLOOR,
            half: inner * 0.5 - Vec2::splat(0.003),
            surface: half,
            clearance: f32::INFINITY,
            obstacles: walls,
        };
        (bed, vec![(Vec3::new(-half.x, 0.0, -half.y), Vec3::new(half.x, height, half.y))])
    }
}

fn lattice(v: impl Iterator<Item = f32>) -> Vec<f32> {
    let mut out: Vec<f32> = v.collect();
    out.sort_by(f32::total_cmp);
    out.dedup_by(|a, b| (*a - *b).abs() < 1e-4);
    out
}

pub fn tool_setter(a: &mut At, body: MaterialId, f: &Finish) -> (Vec3, Vec3) {
    a.lathe(body, &[Vec2::new(0.0, 0.0), Vec2::new(0.028, 0.0), Vec2::new(0.028, 0.05), Vec2::new(0.0, 0.05)], 20, Vec3::ZERO);
    a.lathe(f.holder, &[Vec2::new(0.0, 0.0), Vec2::new(0.006, 0.0), Vec2::new(0.006, 0.025), Vec2::new(0.0, 0.025)], 12, Vec3::Y * 0.05);
    a.lathe(f.tool, &[Vec2::new(0.0, 0.0), Vec2::new(0.013, 0.0), Vec2::new(0.013, 0.006), Vec2::new(0.0, 0.006)], 16, Vec3::Y * 0.075);
    (Vec3::new(-0.03, 0.0, -0.03), Vec3::new(0.03, 0.081, 0.03))
}

#[allow(clippy::too_many_arguments)]
pub fn drawer_cabinet(
    a: &mut At,
    shop: &Shop,
    f: &Finish,
    holder: &Holder,
    rng: &mut Rng,
    size: Vec3,
    drawers: usize,
    open: usize,
    pull: f32,
    spec: &GridSpec,
) -> (Bed, Boxes) {
    let (hx, hz) = (size.x * 0.5, size.z * 0.5);
    let body = if rng.chance(0.6) { shop.cabinet } else { shop.accent };
    let plinth = 0.08;
    a.block(shop.dark, Vec3::new(-hx + 0.02, 0.0, -hz + 0.02), Vec3::new(hx - 0.02, plinth, hz - 0.02));
    let step = (size.y - plinth - 0.04) / drawers as f32;
    let open_y = size.y - 0.04 - step * (open + 1) as f32;
    a.block(body, Vec3::new(-hx, size.y - 0.04, -hz), Vec3::new(hx, size.y, hz));
    a.block(body, Vec3::new(-hx, plinth, -hz), Vec3::new(-hx + 0.02, size.y, hz));
    a.block(body, Vec3::new(hx - 0.02, plinth, -hz), Vec3::new(hx, size.y, hz));
    a.block(body, Vec3::new(-hx, plinth, -hz), Vec3::new(hx, size.y, -hz + 0.02));
    a.block(shop.dark, Vec3::new(-hx + 0.02, open_y, -hz + 0.02), Vec3::new(hx - 0.02, open_y + step, hz - 0.05));
    let front_m = if rng.chance(0.5) { body } else { shop.machine };
    for k in 0..drawers {
        let y0 = size.y - 0.04 - step * (k + 1) as f32;
        let z = if k == open { hz + pull } else { hz };
        a.block(front_m, Vec3::new(-hx + 0.022, y0 + 0.003, z - 0.02), Vec3::new(hx - 0.022, y0 + step - 0.003, z));
        a.block(shop.steel, Vec3::new(-hx * 0.5, y0 + step * 0.6, z), Vec3::new(hx * 0.5, y0 + step * 0.6 + 0.015, z + 0.025));
        a.block(shop.white, Vec3::new(-0.04, y0 + step * 0.25, z), Vec3::new(0.04, y0 + step * 0.25 + 0.025, z + 0.001));
    }
    let wall = (step * 0.5).min(0.06);
    let (zb, zfr) = (hz + pull - size.z + 0.06, hz + pull - 0.02);
    let (xl, xr) = (-hx + 0.03, hx - 0.03);
    let floor = open_y + 0.01;
    a.block(f.plate, Vec3::new(xl, open_y, zb), Vec3::new(xr, floor, zfr));
    let mut obstacles = Obstacles::new();
    for (lo, hi) in [
        (Vec3::new(xl, floor, zb), Vec3::new(xl + 0.006, floor + wall, zfr)),
        (Vec3::new(xr - 0.006, floor, zb), Vec3::new(xr, floor + wall, zfr)),
    ] {
        a.block(shop.galvanized, lo, hi);
        obstacles.push(obstacle(lo, hi));
    }
    let plate = GridSpec { size: Vec2::new(xr - xl - 0.014, zfr - zb - 0.01), ..*spec };
    let foot = holder.footprint(&plate);
    let pz = (zfr - 0.025 - foot.y * 0.5).max((zb + zfr) * 0.5);
    let place = at(Vec3::new(0.0, floor, pz));
    let (bed, _) = holder.place(&mut a.then(place), &plate, rng);
    obstacles.extend(bed.obstacles.iter().map(|&(p, h)| (place * p, h)));
    obstacles.push(obstacle(Vec3::new(xl, floor, hz - 0.02), Vec3::new(xr, floor + step, hz)));
    obstacles.push(obstacle(Vec3::new(xl, floor, zfr - 0.02), Vec3::new(xr, floor + step, zfr)));
    let y = floor + bed.center.y;
    let out = ((hz + 0.005).max(pz - bed.half.y), (zfr - 0.005).min(pz + bed.half.y));
    let half = Vec2::new(bed.half.x, (out.1 - out.0) * 0.5);
    let bed = Bed { center: Vec3::new(0.0, y, (out.0 + out.1) * 0.5), half, surface: half, clearance: f32::INFINITY, obstacles };
    let boxes =
        vec![(Vec3::new(-hx, 0.0, -hz), Vec3::new(hx, size.y, hz)), (Vec3::new(-hx, open_y, hz), Vec3::new(hx, open_y + step, hz + pull))];
    (bed, boxes)
}

pub fn pedestal(a: &mut At, shop: &Shop, supplies: &Supplies, rng: &mut Rng, height: f32) -> (Vec3, Vec3) {
    if rng.chance(0.5) {
        let m = if rng.chance(0.5) { shop.dark } else { shop.accent };
        a.block(shop.galvanized, Vec3::new(-0.22, 0.0, -0.22), Vec3::new(0.22, 0.02, 0.22));
        a.block(m, Vec3::new(-0.09, 0.02, -0.09), Vec3::new(0.09, height - 0.02, 0.09));
        a.block(shop.galvanized, Vec3::new(-0.15, height - 0.02, -0.15), Vec3::new(0.15, height, 0.15));
        (Vec3::new(-0.22, 0.0, -0.22), Vec3::new(0.22, height, 0.22))
    } else {
        let m = *rng.choose(&[shop.cabinet, shop.dark, shop.machine]);
        let castors = Castors::pick(supplies, rng);
        let low = castors.map_or(0.1, |c| c.height);
        for (x, z) in [(-0.24f32, -0.24f32), (0.24, -0.24), (0.24, 0.24), (-0.24, 0.24)] {
            if let Some(c) = castors {
                c.place(supplies, a.pose * at(Vec3::new(x, 0.0, z)));
                continue;
            }
            a.mesh(shop.black, &Mesh::cylinder(0.04, 0.03, 14), at(Vec3::new(x, 0.04, z)) * Affine3A::from_rotation_z(FRAC_PI_2));
            a.block(shop.galvanized, Vec3::new(x - 0.03, 0.07, z - 0.03), Vec3::new(x + 0.03, 0.1, z + 0.03));
        }
        a.rounded(m, Vec3::new(0.0, (low + height) * 0.5, 0.0), Vec3::new(0.6, height - low, 0.6), 0.015);
        a.tube(
            shop.steel,
            &[
                Vec3::new(-0.2, height - 0.15, -0.3),
                Vec3::new(-0.2, height - 0.15, -0.36),
                Vec3::new(0.2, height - 0.15, -0.36),
                Vec3::new(0.2, height - 0.15, -0.3),
            ],
            0.012,
            8,
        );
        (Vec3::new(-0.3, 0.0, -0.37), Vec3::new(0.3, height, 0.3))
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Pallet {
    pub kind: FitKind,
    pub spec: [u16; 4],
    pub side: f32,
    pub thickness: f32,
}

pub fn changer_pallet(supplies: &Supplies, rng: &mut Rng) -> Option<Pallet> {
    let any = &mut Rng::new(0);
    let mut pallets: Vec<Pallet> = supplies
        .fits(FitKind::TSlotPallet)
        .into_iter()
        .map(|spec| {
            let t = fits::t_slot_pallet(spec);
            Pallet { kind: FitKind::TSlotPallet, spec, side: t.width(), thickness: t.top() }
        })
        .chain(supplies.fits(FitKind::ZeroPointPallet).into_iter().map(|spec| {
            let z = fits::zero_point_pallet(spec, any);
            Pallet { kind: FitKind::ZeroPointPallet, spec, side: z.outline().max_element(), thickness: z.top() }
        }))
        .collect();
    rng.shuffle(&mut pallets);
    pallets.pop()
}

#[allow(clippy::too_many_arguments)]
pub fn pallet_changer(
    a: &mut At,
    shop: &Shop,
    f: &Finish,
    supplies: &Supplies,
    rng: &mut Rng,
    top: f32,
    side: f32,
    pallet: Option<Pallet>,
) -> (Bed, Boxes) {
    let h = side * 0.5;
    let r = h + rng.range(&(0.0..0.08));
    let body = if rng.chance(0.5) { shop.machine } else { shop.dark };
    let y0 = top - pallet.map_or(0.06, |p| p.thickness);
    a.lathe(
        body,
        &[Vec2::new(0.0, 0.0), Vec2::new(r * 0.75, 0.0), Vec2::new(r * 0.75, y0 - 0.14), Vec2::new(0.0, y0 - 0.14)],
        32,
        Vec3::ZERO,
    );
    a.lathe(shop.accent, &[Vec2::new(0.0, 0.0), Vec2::new(r, 0.0), Vec2::new(r, 0.06), Vec2::new(0.0, 0.06)], 40, Vec3::Y * (y0 - 0.14));
    a.block(shop.accent, Vec3::new(-0.12, y0 - 0.08, -h - 0.08), Vec3::new(0.12, y0 - 0.02, h));
    for (x, z) in [(-1.0f32, -1.0f32), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
        let c = Vec2::new(x, z) * (h - 0.05);
        a.block(f.holder, Vec3::new(c.x - 0.03, y0 - 0.08, c.y - 0.03), Vec3::new(c.x + 0.03, y0, c.y + 0.03));
    }
    if let Some(p) = pallet {
        supplies.place(p.kind, p.spec, a.pose * at(Vec3::Y * y0), Vec2::splat(h + 0.003), p.thickness + 0.002, Some(0.0));
    } else if rng.chance(0.5) {
        let slots = ((side / 0.1).round() as usize).saturating_sub(1).max(2);
        let w = rng.range(&(0.014..0.022));
        let mut z = -h;
        for k in 0..=slots {
            let edge = if k < slots { -h + side * (k + 1) as f32 / (slots + 1) as f32 - w * 0.5 } else { h };
            a.block(f.iron, Vec3::new(-h, y0, z), Vec3::new(h, top, edge));
            if k < slots {
                a.block(f.iron, Vec3::new(-h, y0, edge), Vec3::new(h, top - 0.02, edge + w));
            }
            z = edge + w;
        }
    } else {
        a.block(f.iron, Vec3::new(-h, y0, -h), Vec3::new(h, top, h));
        let pitch = rng.range(&(0.04..0.06));
        let n = (side / pitch).floor() as i32;
        let hole = crate::parts::shapes::disc(rng.range(&(0.004..0.007)), 10);
        for i in 0..n {
            for k in 0..n {
                let p = Vec3::new(
                    -h + pitch * (i as f32 + 0.5) + (side - n as f32 * pitch) * 0.5,
                    top + 0.0003,
                    -h + pitch * (k as f32 + 0.5) + (side - n as f32 * pitch) * 0.5,
                );
                a.mesh(shop.black, &hole, at(p) * Affine3A::from_rotation_x(-FRAC_PI_2));
            }
        }
    }
    let half = Vec2::splat(h - 0.01);
    let bed = Bed { center: Vec3::Y * top, half, surface: Vec2::splat(h), clearance: f32::INFINITY, obstacles: Vec::new() };
    (bed, vec![(Vec3::new(-r, 0.0, -h - 0.08), Vec3::new(r, top, r.max(h)))])
}
