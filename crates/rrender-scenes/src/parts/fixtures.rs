use std::f32::consts::{FRAC_PI_2, PI};

use crate::random::color_temperature;
use crate::stage::{Fill, StageAssets};
use glam::{Affine3A, Quat, Vec2, Vec3};
use rrender::Result;
use rrender::scene::{MaterialId, Scene};
use rrender_model::{Aabb, Material, Mesh, Rng};

use super::containers::{Shape, Supplies};
use super::materials::{Grain, Palette, brushed, industrial};
use super::mesh::{MeshBuilder, lathe, rounded_box, world_box};
use super::place::at;
use super::props;
use super::shapes::Kit;

const TOPS: &[&str] =
    &["black_walnut_veneer_02", "silver_oak_veneer_01", "white_oak_veneer", "wood_table_001", "stained_pine", "brushed_concrete"];

pub fn add(scene: &mut Scene, mesh: Mesh, material: MaterialId, pose: Affine3A) -> Result<()> {
    if !mesh.indices.is_empty() {
        let id = scene.add_mesh(mesh)?;
        scene.add_instance(id, material, pose);
    }
    Ok(())
}

pub fn pallet(scene: &mut Scene, kit: &mut Supplies, pose: Affine3A, width: f32, rng: &mut Rng) -> Result<()> {
    let s = width / 0.8;
    let mut b = MeshBuilder::new();
    let board = |b: &mut MeshBuilder, center: Vec3, size: Vec3, along: usize, rng: &mut Rng| {
        let size = size - Vec3::new(rng.range(&(0.0..0.004)), rng.range(&(0.0..0.0015)), rng.range(&(0.0..0.003)));
        let mut m = rounded_box(size, 0.003, 1);
        let off = Vec2::new(rng.f32(), rng.f32() * 0.5);
        let (o1, o2) = ((along + 1) % 3, (along + 2) % 3);
        for i in 0..m.positions.len() {
            let p = m.positions[i];
            m.uvs[i] = Vec2::new(p[along], p[o1] + p[o2]) + off;
        }
        let turn = Quat::from_rotation_y(rng.range(&(-0.005..0.005)));
        b.add(
            &m,
            Affine3A::from_rotation_translation(turn, center + Vec3::new(rng.range(&(-0.003..0.003)), 0.0, rng.range(&(-0.002..0.002)))),
        );
    };
    for z in [-0.35, 0.0, 0.35] {
        board(&mut b, Vec3::new(0.0, 0.011, z * s), Vec3::new(1.2, 0.022, if z == 0.0 { 0.145 } else { 0.1 }), 0, rng);
    }
    for x in [-0.5275, 0.0, 0.5275] {
        for z in [-0.35, 0.0, 0.35] {
            board(&mut b, Vec3::new(x, 0.061, z * s), Vec3::new(0.145, 0.078, if z == 0.0 { 0.145 } else { 0.1 }), 1, rng);
        }
        board(&mut b, Vec3::new(x, 0.111, 0.0), Vec3::new(0.145, 0.022, width), 2, rng);
    }
    let tops = [(-0.3275, 0.145), (-0.16375, 0.1), (0.0, 0.145), (0.16375, 0.1), (0.3275, 0.145)];
    for (z, w) in tops {
        board(&mut b, Vec3::new(0.0, 0.133, z * s), Vec3::new(1.2, 0.022, w), 0, rng);
    }
    let m = kit.wood_material(scene, rng)?;
    if rng.chance(0.2) {
        let mat = scene.material_mut(m);
        mat.base_color = Vec3::new(0.08, 0.2, 0.55);
        mat.roughness = 0.6;
    }
    add(scene, b.build(), m, pose)
}

#[allow(clippy::too_many_arguments)]
pub fn table(
    scene: &mut Scene,
    assets: &mut StageAssets,
    kit: &mut Supplies,
    pal: &Palette,
    pose: Affine3A,
    size: Vec2,
    height: f32,
    rng: &mut Rng,
) -> Result<()> {
    let thickness = rng.range(&(0.025..0.05));
    let top_mat = match rng.below(4) {
        0 | 1 => assets.named_material(scene, TOPS, rng)?,
        2 => Some(scene.add_material(Material::plastic(Vec3::splat(rng.range(&(0.25..0.7))), rng.range(&(0.4..0.7))))),
        _ => Some(scene.add_material(brushed(Vec3::splat(rng.range(&(0.55..0.8))), rng.range(&(0.25..0.5)), Grain::U))),
    };
    let top_mat = match top_mat {
        Some(m) => m,
        None => kit.wood_material(scene, rng)?,
    };
    kit.worn(scene, top_mat, rng)?;
    let top = world_box(Vec3::new(-size.x * 0.5, height - thickness, -size.y * 0.5), Vec3::new(size.x * 0.5, height, size.y * 0.5));
    add(scene, top, top_mat, pose)?;
    let frame_mat = scene.add_material(industrial(rng));
    kit.worn(scene, frame_mat, rng)?;
    let mut frame = MeshBuilder::new();
    let leg = rng.range(&(0.035..0.06));
    let inset = rng.range(&(0.03..0.1));
    let (ax, az) = (size.x * 0.5 - inset, size.y * 0.5 - inset);
    let y_top = height - thickness;
    for (sx, sz) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
        let p = Vec3::new(sx * ax, 0.0, sz * az);
        frame.cuboid(p - Vec3::new(leg * 0.5, 0.0, leg * 0.5), p + Vec3::new(leg * 0.5, y_top, leg * 0.5));
    }
    let apron = rng.range(&(0.04..0.09));
    for (min, max) in [
        (Vec3::new(-ax, y_top - apron, -az - 0.01), Vec3::new(ax, y_top, -az + 0.01)),
        (Vec3::new(-ax, y_top - apron, az - 0.01), Vec3::new(ax, y_top, az + 0.01)),
        (Vec3::new(-ax - 0.01, y_top - apron, -az), Vec3::new(-ax + 0.01, y_top, az)),
        (Vec3::new(ax - 0.01, y_top - apron, -az), Vec3::new(ax + 0.01, y_top, az)),
    ] {
        frame.cuboid(min, max);
    }
    if rng.chance(0.5) {
        let y = rng.range(&(0.12..0.25));
        let shelf = world_box(Vec3::new(-ax, y, -az), Vec3::new(ax, y + 0.018, az));
        add(scene, shelf, top_mat, pose)?;
        let mut boxes = Kit::new();
        let mut x = -ax + 0.05;
        while x < ax - 0.3 && rng.chance(0.7) {
            let s = Vec3::new(
                rng.range(&(0.2..0.45)),
                rng.range(&(0.12..(y_top - y - 0.06).clamp(0.13, 0.35))),
                rng.range(&(0.2..(2.0 * az - 0.04).max(0.21))),
            );
            if x + s.x > ax {
                break;
            }
            let p = Vec3::new(x + s.x * 0.5, y + 0.018, rng.range(&(-(az - s.z * 0.5)..(az - s.z * 0.5).max(-(az - s.z * 0.5) + 1e-3))));
            let turn = rng.range(&(-0.05..0.05));
            props::carton(&mut boxes.at(pose * at(p) * Affine3A::from_rotation_y(turn)), pal, rng, s);
            x += s.x + rng.range(&(0.02..0.15));
        }
        boxes.build(scene, "boxes")?;
    }
    add(scene, frame.build(), frame_mat, pose)
}

#[allow(clippy::too_many_arguments)]
pub fn conveyor(
    scene: &mut Scene,
    kit: &mut Supplies,
    pose: Affine3A,
    len: f32,
    inner: f32,
    height: f32,
    guides: bool,
    rng: &mut Rng,
) -> Result<()> {
    let r = rng.range(&(0.02..0.03));
    let pitch = rng.range(&((2.0 * r + 0.012)..(2.0 * r + 0.06)));
    let rail = Vec2::new(rng.range(&(0.003..0.005)), rng.range(&(0.08..0.12)));
    let flange = rng.range(&(0.025..0.04));
    let frame_top = -r * 0.4;
    let mut frame = MeshBuilder::new();
    for s in [1.0f32, -1.0] {
        let z = s * (inner * 0.5 + rail.x * 0.5);
        frame.cuboid(Vec3::new(-len * 0.5, frame_top - rail.y, z - rail.x * 0.5), Vec3::new(len * 0.5, frame_top, z + rail.x * 0.5));
        for y in [frame_top - rail.x, frame_top - rail.y] {
            let (z0, z1) = (z + s * rail.x * 0.5, z + s * (rail.x * 0.5 + flange));
            frame.cuboid(Vec3::new(-len * 0.5, y, z0.min(z1)), Vec3::new(len * 0.5, y + rail.x, z0.max(z1)));
        }
    }
    let legs = ((len / 1.5).ceil() as usize).max(1) + 1;
    let leg = rng.range(&(0.035..0.05));
    let bottom = frame_top - rail.y;
    for k in 0..legs {
        let x = -len * 0.5 + 0.08 + (len - 0.16) * k as f32 / (legs - 1) as f32;
        for s in [1.0f32, -1.0] {
            let z = s * (inner * 0.5 + rail.x + leg * 0.5);
            frame.cuboid(Vec3::new(x - leg * 0.5, -height + 0.008, z - leg * 0.5), Vec3::new(x + leg * 0.5, bottom, z + leg * 0.5));
            frame.cuboid(Vec3::new(x - 0.05, -height, z - 0.05), Vec3::new(x + 0.05, -height + 0.008, z + 0.05));
        }
        let yb = -height + rng.range(&(0.15..0.3));
        frame.cuboid(Vec3::new(x - leg * 0.4, yb, -inner * 0.5), Vec3::new(x + leg * 0.4, yb + leg * 0.8, inner * 0.5));
    }
    let frame_mat =
        scene.add_material(if rng.chance(0.5) { brushed(Vec3::splat(0.62), rng.range(&(0.3..0.5)), Grain::U) } else { industrial(rng) });
    kit.worn(scene, frame_mat, rng)?;
    add(scene, frame.build(), frame_mat, pose)?;
    let mut rollers = MeshBuilder::new();
    let roller = Mesh::cylinder(r, inner - 0.004, 24);
    let n = (len / pitch).floor() as i32;
    for k in 0..n {
        let x = -len * 0.5 + pitch * (k as f32 + 0.5) + (len - n as f32 * pitch) * 0.5;
        rollers.add(&roller, at(Vec3::new(x, -r, 0.0)) * Affine3A::from_rotation_x(FRAC_PI_2));
    }
    let roller_mat = scene.add_material(if rng.chance(0.65) {
        Material::metal(Vec3::splat(rng.range(&(0.7..0.85))), rng.range(&(0.15..0.35)))
    } else {
        Material::plastic(Vec3::splat(rng.range(&(0.3..0.6))), 0.4)
    });
    kit.worn(scene, roller_mat, rng)?;
    add(scene, rollers.build(), roller_mat, pose)?;
    if guides {
        let mut g = MeshBuilder::new();
        let y = rng.range(&(0.03..0.07));
        for s in [1.0f32, -1.0] {
            let z = s * (inner * 0.5 + 0.012);
            g.tube(&[Vec3::new(-len * 0.5, y, z), Vec3::new(len * 0.5, y, z)], 0.008, 12, false);
            for k in 0..legs {
                let x = -len * 0.5 + 0.08 + (len - 0.16) * k as f32 / (legs - 1) as f32;
                g.cuboid(Vec3::new(x - 0.006, frame_top, z - 0.006), Vec3::new(x + 0.006, y, z + 0.006));
            }
        }
        add(scene, g.build(), frame_mat, pose)?;
    }
    Ok(())
}

pub fn profile_outline(size: f32) -> Vec<Vec2> {
    let (h, slot, depth) = (size * 0.5, size * 0.2, size * 0.12);
    let mut pts = Vec::new();
    for k in 0..4 {
        let rot = |p: Vec2| Vec2::from_angle(k as f32 * FRAC_PI_2).rotate(p);
        for p in [Vec2::new(h, -h), Vec2::new(h, -slot), Vec2::new(h - depth, -slot), Vec2::new(h - depth, slot), Vec2::new(h, slot)] {
            pts.push(rot(p));
        }
    }
    pts
}

pub fn profile(b: &mut MeshBuilder, outline: &[Vec2], a: Vec3, c: Vec3) {
    let d = c - a;
    let len = d.length();
    let q = Quat::from_rotation_arc(Vec3::Y, d / len);
    b.extrude(outline, len, Affine3A::from_rotation_translation(q, a));
}

#[derive(Clone, Copy, Debug)]
pub struct WorkLight {
    pub glow: MaterialId,
    pub area: f32,
    pub distance: f32,
}

impl WorkLight {
    pub fn set(&self, scene: &mut Scene, irradiance: f32, kelvin: f32) {
        let m = scene.material_mut(self.glow);
        m.emission = color_temperature(kelvin);
        m.emission_strength = irradiance * self.distance * self.distance / self.area;
    }
}

#[allow(clippy::too_many_arguments)]
pub fn robot_cell(
    scene: &mut Scene,
    assets: &mut StageAssets,
    kit: &mut Supplies,
    pal: &Palette,
    pose: Affine3A,
    size: Vec2,
    height: f32,
    margin: f32,
    target: Vec3,
    clear: f32,
    rng: &mut Rng,
) -> Result<(Vec<Aabb>, Option<WorkLight>)> {
    table(scene, assets, kit, pal, pose, size, height, rng)?;
    let p = 0.04;
    let outline = profile_outline(p);
    let top = rng.range(&(1.9..2.3));
    let half = size * 0.5 + Vec2::splat(margin);
    let mut b = MeshBuilder::new();
    let mut blockers = Vec::new();
    for (sx, sz) in [(-1.0f32, -1.0f32), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
        let c = Vec3::new(sx * half.x, 0.0, sz * half.y);
        profile(&mut b, &outline, c, c + Vec3::Y * top);
        let w = pose.transform_point3(c);
        blockers.push(Aabb { min: w - Vec3::new(0.04, 0.0, 0.04), max: w + Vec3::new(0.04, top, 0.04) });
        b.cuboid(c - Vec3::new(0.05, 0.0, 0.05), c + Vec3::new(0.05, 0.008, 0.05));
    }
    let levels = [0.12, top - p * 0.5];
    for y in levels {
        for s in [-1.0f32, 1.0] {
            profile(&mut b, &outline, Vec3::new(-half.x + p * 0.5, y, s * half.y), Vec3::new(half.x - p * 0.5, y, s * half.y));
            profile(&mut b, &outline, Vec3::new(s * half.x, y, -half.y + p * 0.5), Vec3::new(s * half.x, y, half.y - p * 0.5));
        }
    }
    let side = if rng.chance(0.5) { 1.0 } else { -1.0 };
    let x = (target.x + side * clear).clamp(-half.x + p, half.x - p);
    let (a, c) = (Vec3::new(x, top - p * 1.5, -half.y + p * 0.5), Vec3::new(x, top - p * 1.5, half.y - p * 0.5));
    profile(&mut b, &outline, a, c);
    let ends = [pose.transform_point3(a), pose.transform_point3(c)];
    blockers.push(Aabb { min: ends[0].min(ends[1]) - Vec3::splat(0.04), max: ends[0].max(ends[1]) + Vec3::splat(0.04) });
    let alu = if rng.chance(0.75) {
        Material::metal(Vec3::splat(rng.range(&(0.7..0.88))), rng.range(&(0.25..0.45)))
    } else {
        Material::plastic(Vec3::splat(0.03), 0.4)
    };
    let alu = scene.add_material(alu);
    kit.worn(scene, alu, rng)?;
    if rng.chance(0.5) {
        let sheet = scene.add_material(industrial(rng));
        let mut s = MeshBuilder::new();
        s.cuboid(Vec3::new(-half.x + p * 0.5, 0.15, -half.y - 0.003), Vec3::new(half.x - p * 0.5, height - 0.06, -half.y + 0.001));
        if rng.chance(0.5) {
            for sx in [-1.0f32, 1.0] {
                let x0 = sx * half.x;
                s.cuboid(Vec3::new(x0 - 0.002, 0.15, -half.y + p * 0.5), Vec3::new(x0 + 0.002, height - 0.06, half.y - p * 0.5));
            }
        }
        add(scene, s.build(), sheet, pose)?;
    }
    if rng.chance(0.5) {
        let tape = scene.add_material(Material::plastic(Vec3::new(0.7, 0.5, 0.02), 0.5));
        kit.worn(scene, tape, rng)?;
        let (o, w) = (rng.range(&(0.15..0.4)), 0.05);
        let e = half + Vec2::splat(o);
        let mut t = MeshBuilder::new();
        t.cuboid(Vec3::new(-e.x, 0.0, e.y - w), Vec3::new(e.x, 0.0006, e.y));
        t.cuboid(Vec3::new(-e.x, 0.0, -e.y), Vec3::new(e.x, 0.0006, -e.y + w));
        t.cuboid(Vec3::new(-e.x, 0.0, -e.y + w), Vec3::new(-e.x + w, 0.0006, e.y - w));
        t.cuboid(Vec3::new(e.x - w, 0.0, -e.y + w), Vec3::new(e.x, 0.0006, e.y - w));
        add(scene, t.build(), tape, pose)?;
    }

    let lamp = if rng.chance(0.75) {
        let ring = rng.chance(0.6);
        let y = target.y + rng.range(&(0.45..0.9)).min(top - p * 2.0 - target.y - 0.05);
        let housing = scene.add_material(Material::plastic(Vec3::splat(rng.range(&(0.02..0.3))), 0.4));
        let glow = scene.add_material(Material::emissive(Vec3::ONE, 0.0));
        let mut body = MeshBuilder::new();
        let mut lit = MeshBuilder::new();
        let lamp_at = Vec3::new(x, y, target.z);
        let rod = |body: &mut MeshBuilder, z: f32| profile(body, &outline, Vec3::new(x, y + 0.01, z), Vec3::new(x, top - p * 2.0, z));
        let mut keep_out = |points: &[Vec3]| {
            let world: Vec<Vec3> = points.iter().map(|&q| pose.transform_point3(q)).collect();
            let b = Aabb::from_points(&world);
            blockers.push(Aabb { min: b.min - Vec3::splat(0.05), max: b.max + Vec3::splat(0.05) });
        };
        let area = if ring {
            let (r0, r1) = (rng.range(&(0.07..0.14)), 0.0);
            let r1 = r1 + r0 + rng.range(&(0.03..0.05));
            let profile = [Vec2::new(r1, 0.0), Vec2::new(r1, 0.03), Vec2::new(r0, 0.03), Vec2::new(r0, 0.0)];
            body.lathe(&profile, 48, at(lamp_at));
            let edge = target.x + (x - target.x).signum() * (r1 - 0.01);
            body.cuboid(Vec3::new(edge.min(x), y + 0.01, target.z - 0.012), Vec3::new(edge.max(x), y + 0.03, target.z + 0.012));
            rod(&mut body, target.z);
            lit.add(&annulus(r0 + 0.004, r1 - 0.004, 48), at(lamp_at - Vec3::Y * 0.001));
            for k in 0..12 {
                let (d0, d1) = (Vec2::from_angle(k as f32 * PI / 6.0), Vec2::from_angle((k + 1) as f32 * PI / 6.0));
                let on = |d: Vec2, r: f32| lamp_at + Vec3::new(d.x * r, 0.0, d.y * r);
                let mid = (d0 + d1).normalize();
                keep_out(&[on(d0, r0), on(d0, r1), on(d1, r0), on(d1, r1), on(mid, r1) + Vec3::Y * 0.03]);
            }
            PI * ((r1 - 0.004).powi(2) - (r0 + 0.004).powi(2))
        } else {
            let (len, w) = (rng.range(&(0.25..0.5)), rng.range(&(0.03..0.05)));
            let spread = rng.range(&(0.15..0.3));
            let tilt = rng.range(&(0.4..0.8));
            for s in [1.0f32, -1.0] {
                let z = target.z + s * spread;
                rod(&mut body, z);
                body.cuboid(Vec3::new(x.min(target.x), y + 0.02, z - 0.01), Vec3::new(x.max(target.x), y + 0.04, z + 0.01));
                let frame = at(lamp_at + Vec3::new(0.0, 0.0, s * spread)) * Affine3A::from_rotation_x(s * tilt);
                let (lo, hi) = (Vec3::new(-len * 0.5, 0.0, -w * 0.5 - 0.006), Vec3::new(len * 0.5, 0.03, w * 0.5 + 0.006));
                body.add(&world_box(lo, hi), frame);
                let corners: Vec<Vec3> = (0..8)
                    .map(|k| frame.transform_point3(Vec3::select(glam::BVec3::new(k & 1 == 1, k & 2 == 2, k & 4 == 4), hi, lo)))
                    .collect();
                keep_out(&corners);
                lit.add(
                    &Mesh::plane(1.0, 1.0),
                    frame * at(Vec3::new(0.0, -0.001, 0.0)) * Affine3A::from_scale(Vec3::new(len, 1.0, w)) * Affine3A::from_rotation_x(PI),
                );
            }
            2.0 * len * w
        };
        add(scene, body.build(), housing, pose)?;
        add(scene, lit.build(), glow, pose)?;
        Some(WorkLight { glow, area, distance: y - target.y })
    } else {
        None
    };
    add(scene, b.build(), alu, pose)?;
    Ok((blockers, lamp))
}

pub fn annulus(r0: f32, r1: f32, segments: u32) -> Mesh {
    let mut m = lathe(&[Vec2::new(r1, 0.0), Vec2::new(r0, 0.0)], segments);
    m.normals.iter_mut().for_each(|n| *n = Vec3::NEG_Y);
    for t in m.indices.as_chunks_mut::<3>().0 {
        let [a, b, c] = t.map(|i| m.positions[i as usize]);
        if (b - a).cross(c - a).y > 0.0 {
            t.swap(1, 2);
        }
    }
    m
}

pub struct Stock {
    pub fills: Vec<Fill>,
    film: MaterialId,
    bags: Kit,
}

const BAGGED: f32 = 0.2;

impl Stock {
    pub fn new(scene: &mut Scene, kit: &mut Supplies, rng: &mut Rng) -> Result<Self> {
        let film = scene.add_material(Material::plastic(Vec3::splat(rng.range(&(0.55..0.85))), 0.2).clearcoat(0.7, 0.05));
        kit.worn(scene, film, rng)?;
        Ok(Self { fills: Vec::new(), film, bags: Kit::new() })
    }

    pub fn container(&mut self, shape: &Shape, pose: Affine3A, rng: &mut Rng) {
        let amount = rng.range(&(0.3..0.85));
        self.add(shape.fill(pose, amount), rng);
    }

    pub fn add(&mut self, fill: Fill, rng: &mut Rng) {
        if fill.height.min(fill.clearance) > 0.03 && rng.chance(BAGGED) {
            self.bag(&fill, rng);
        } else {
            self.fills.push(fill);
        }
    }

    fn bag(&mut self, fill: &Fill, rng: &mut Rng) {
        let (nx, nz) = (1 + rng.below(3), 1 + rng.below(2));
        let cell = fill.half * 2.0 / Vec2::new(nx as f32, nz as f32);
        let t = rng.range(&(0.012..0.03)).min(fill.height.min(fill.clearance) * 0.45);
        let size = Vec3::new(cell.x * 0.82, t, cell.y * 0.82);
        let mesh = rounded_box(size, t * 0.45, 3);
        let layers = if fill.height > 2.2 * t { 1 + rng.below(2) } else { 1 };
        for layer in 0..layers {
            for i in 0..nx {
                for j in 0..nz {
                    if layer > 0 && rng.chance(0.4) {
                        continue;
                    }
                    let c = -fill.half + cell * Vec2::new(i as f32 + 0.5, j as f32 + 0.5);
                    let turn = Quat::from_rotation_y(rng.range(&(-0.12..0.12)));
                    let p = Vec3::new(c.x, t * (0.5 + layer as f32) + 0.0005, c.y);
                    self.bags.add(self.film, &mesh, fill.pose * Affine3A::from_rotation_translation(turn, p));
                }
            }
        }
    }

    pub fn finish(self, scene: &mut Scene) -> Result<(Vec<Fill>, usize)> {
        let triangles = self.bags.build(scene, "bags")?;
        Ok((self.fills, triangles))
    }
}

fn strut(b: &mut MeshBuilder, a: Vec3, c: Vec3, size: Vec2, radius: f32) {
    let d = c - a;
    let q = Quat::from_rotation_arc(Vec3::Y, d.normalize());
    b.rounded_box(Vec3::new(size.x, d.length(), size.y), radius, 3, Affine3A::from_rotation_translation(q, (a + c) * 0.5));
}

fn joint(b: &mut MeshBuilder, p: Vec3, axis: Vec3, radius: f32, width: f32) {
    let q = Quat::from_rotation_arc(Vec3::Y, axis);
    b.add(&Mesh::cylinder(radius, width, 32), Affine3A::from_rotation_translation(q, p));
}

pub fn robot_arm(scene: &mut Scene, kit: &mut Supplies, pose: Affine3A, rng: &mut Rng) -> Result<()> {
    let color = *rng.choose(&[Vec3::new(0.8, 0.25, 0.02), Vec3::splat(0.72), Vec3::new(0.75, 0.55, 0.02), Vec3::new(0.25, 0.3, 0.35)]);
    let shell = scene.add_material(Material::plastic(color, rng.range(&(0.3..0.5))));
    kit.worn(scene, shell, rng)?;
    let dark = scene.add_material(Material::plastic(Vec3::splat(0.04), 0.45));
    let steel = scene.add_material(Material::metal(Vec3::splat(0.7), 0.3));
    let s = rng.range(&(0.8..1.1));
    let (l1, l2) = (rng.range(&(0.3..0.42)) * s, rng.range(&(0.28..0.38)) * s);
    let shoulder = Vec3::new(0.0, 0.2 * s, 0.0);
    let a1 = rng.range(&(-0.35..0.25));
    let elbow = shoulder + Vec3::new(0.0, a1.cos(), a1.sin()) * l1;
    let a2 = rng.range(&(-0.2..0.7));
    let wrist = elbow + Vec3::new(0.0, -a2.sin(), a2.cos()) * l2;
    let mut body = MeshBuilder::new();
    let mut joints = MeshBuilder::new();
    let mut tool = MeshBuilder::new();
    joints.lathe(&[Vec2::new(0.0, 0.0), Vec2::new(0.1 * s, 0.0), Vec2::new(0.1 * s, 0.03), Vec2::new(0.0, 0.03)], 40, Affine3A::IDENTITY);
    body.lathe(
        &[Vec2::new(0.0, 0.03), Vec2::new(0.08 * s, 0.03), Vec2::new(0.075 * s, shoulder.y), Vec2::new(0.0, shoulder.y + 0.02)],
        40,
        Affine3A::IDENTITY,
    );
    joints.add(&Mesh::cylinder(0.072 * s, 0.17 * s, 32), at(shoulder) * Affine3A::from_rotation_z(FRAC_PI_2));
    strut(&mut body, shoulder, elbow, Vec2::new(0.11, 0.09) * s, 0.03 * s);
    joint(&mut joints, elbow, Vec3::X, 0.058 * s, 0.14 * s);
    strut(&mut body, elbow, wrist, Vec2::new(0.075, 0.07) * s, 0.025 * s);
    joint(&mut joints, wrist, Vec3::X, 0.045 * s, 0.1 * s);
    let flange = wrist - Vec3::Y * 0.08 * s;
    strut(&mut body, wrist, flange, Vec2::splat(0.06 * s), 0.02 * s);
    tool.add(&Mesh::cylinder(0.035 * s, 0.03, 24), at(flange - Vec3::Y * 0.015));
    let open = rng.range(&(0.01..0.035));
    for side in [1.0f32, -1.0] {
        tool.cuboid(flange + Vec3::new(-0.012, -0.11, side * open - 0.006), flange + Vec3::new(0.012, -0.03, side * open + 0.006));
    }
    tool.cuboid(flange + Vec3::new(-0.02, -0.045, -open - 0.012), flange + Vec3::new(0.02, -0.03, open + 0.012));
    add(scene, body.build(), shell, pose)?;
    add(scene, joints.build(), dark, pose)?;
    add(scene, tool.build(), steel, pose)
}
