use std::f32::consts::{FRAC_PI_2, PI, TAU};

use crate::random::WearRandomizer;
use crate::stage::{CameraSpace, Lighting, Mount, Stage, StageAssets, Support, Views};
use glam::{Affine3A, Quat, Vec2, Vec3};
use rrender::Result;
use rrender::scene::Scene;
use rrender_model::{Aabb, Material, Rng};

use super::room::Room;
use crate::parts::furniture::{self, ChairLook, ChairStyle, Lamp};
use crate::parts::materials::{self, Palette};
use crate::parts::mesh::{circle, extrude, rounded_box};
use crate::parts::place::{Boxes, at, at_yaw, overlaps, standing, world_boxes};
use crate::parts::shapes::{At, Kit};
use crate::parts::{decor, desk, props};

const TOPS: &[&str] = &[
    "black_walnut_veneer_02",
    "cherry_veneer",
    "flamed_black_veneer",
    "silver_oak_veneer_01",
    "walnut_veneer",
    "white_oak_veneer",
    "wood_table_001",
    "stained_pine",
    "japanese_sycamore",
    "brushed_concrete",
];

#[derive(Clone, Copy, Debug, PartialEq)]
enum Base {
    Legs,
    Sled,
    Pedestal,
    Hairpin,
    Column,
}

pub struct RoomTable {
    room: Room,
    supports: Vec<Support>,
    mounts: Vec<Mount>,
}

pub fn build(scene: &mut Scene, assets: &mut StageAssets, rng: &mut Rng) -> Result<Box<dyn Stage>> {
    Ok(Box::new(build_table(scene, assets, rng)?))
}

fn build_table(scene: &mut Scene, assets: &mut StageAssets, rng: &mut Rng) -> Result<RoomTable> {
    let mut room = Room::shell(scene, assets, rng)?;
    let against_wall = rng.chance(0.6);
    let base = match rng.f32() {
        u if u < 0.35 => Base::Legs,
        u if u < 0.55 => Base::Sled,
        u if u < 0.72 && against_wall => Base::Pedestal,
        u if u < 0.85 => Base::Hairpin,
        _ if !against_wall => Base::Column,
        _ => Base::Legs,
    };
    let round = base == Base::Column;
    let pal = room.palette.clone();
    let size = if round {
        Vec2::splat(rng.range(&(0.8..1.2)))
    } else if against_wall {
        Vec2::new(rng.range(&(1.0..1.8)), rng.range(&(0.6..0.85)))
    } else {
        Vec2::new(rng.range(&(1.0..2.0)), rng.range(&(0.7..1.0)))
    };
    let height = rng.range(&(0.71..0.77));
    let thickness = rng.range(&(0.02..0.045));
    let (hx, hz) = (size.x * 0.5, size.y * 0.5);
    let pose = if against_wall {
        let along = (room.wall_length(0) - size.x) * 0.5 - 0.1;
        room.wall_frame(0) * Affine3A::from_translation(Vec3::new(rng.range(&(-along..along.max(-along + 0.01))), 0.0, hz + 0.02))
    } else {
        room.stage_zone = None;
        let free = (room.size * 0.5 - Vec3::splat(1.2)).max(Vec3::ZERO);
        let p = Vec3::new(rng.range(&(-free.x..free.x + 0.01)), 0.0, rng.range(&(-free.z..free.z + 0.01)));
        Affine3A::from_rotation_translation(Quat::from_rotation_y(rng.range(&(-0.4..0.4))), p)
    };
    let mut kit = Kit::new();

    let top_mat = if rng.chance(0.3) {
        scene.add_material(scene.material(pal.wood).clone())
    } else {
        match assets.named_material(scene, TOPS, rng)? {
            Some(m) => m,
            None => scene.add_material(Material::plastic(Vec3::new(0.5, 0.36, 0.22) * rng.range(&(0.4..1.4)), 0.45)),
        }
    };
    let mut wear = WearRandomizer { clearcoat_probability: 0.3, library: assets.finishes.clone(), ..Default::default() };
    wear.apply(scene, top_mat, rng)?;
    let mut a = kit.at(pose);
    if round {
        a.mesh(top_mat, &extrude(&circle(hx, 72), thickness), at(Vec3::Y * (height - thickness)));
    } else {
        a.mesh(top_mat, &rounded_box(Vec3::new(size.x, thickness, size.y), thickness * 0.3, 2), at(Vec3::Y * (height - thickness * 0.5)));
    }
    let mut reserved = table_base(&mut a, &pal, rng, base, size, height, thickness);

    let (center, half) = drop_area(size, round, against_wall, rng);
    let mut obstacles = Vec::new();
    let scans = props::Scans::new(assets);
    let (things, lamps, mounts) =
        add_desk_things(&mut kit.at(pose * at(Vec3::Y * height)), scene, &pal, &scans, rng, size, round, against_wall, (center, half))?;
    room.lamps.extend(lamps);
    let top = things.iter().map(|b| b.1.y).fold(0.0f32, f32::max);
    let above = if against_wall { top } else { top.max(0.3) };
    reserved.push((Vec3::new(-hx, height - thickness - 0.1, -hz), Vec3::new(hx, height + above + 0.01, hz)));
    for (min, max) in &things {
        let b = Aabb { min: *min, max: *max }.transform(&(pose * at(Vec3::Y * height)));
        obstacles.push((Affine3A::from_translation(b.center()), (b.max - b.min) * 0.5));
    }
    if against_wall {
        let x = rng.range(&(-0.4..0.4)) * size.x;
        let o_local = Vec3::new(x + rng.range(&(-0.3..0.3)), rng.range(&(0.22..0.35)), -hz - 0.02);
        furniture::outlet(&mut kit.at(pose * at(o_local)), &pal, false, rng.chance(0.6));
        if rng.chance(0.6) {
            let path = [
                Vec3::new(x, height + 0.003, -hz + 0.04),
                Vec3::new(x, height + 0.004, -hz + 0.005),
                Vec3::new(x, height - 0.03, -hz - 0.01),
                Vec3::new((x + o_local.x) * 0.5, (height + o_local.y) * 0.5, -hz - 0.012),
                Vec3::new(o_local.x, o_local.y + 0.04, -hz - 0.012),
                Vec3::new(o_local.x, o_local.y, -hz - 0.008),
            ];
            furniture::cable(&mut kit.at(pose), pal.rubber, &path, 0.0028);
        }
    }

    let chairs = chairs(&mut kit, &pal, rng, pose, size, against_wall, &reserved, &room);
    room.reserve("table", world_boxes(pose, &reserved), false);
    for c in chairs {
        room.reserve("chair", c, true);
    }
    if against_wall {
        let wall = pose * at(Vec3::Z * (-hz - 0.02));
        for _ in 0..1 + rng.below(2) {
            let kind = rng.below(5);
            let size = match kind {
                0 => Vec2::new(rng.range(&(0.5..0.9)), rng.range(&(0.4..0.6))),
                1 => {
                    let w = rng.range(&(0.3..0.7));
                    Vec2::new(w, w * rng.range(&(0.7..1.3)))
                }
                2 => Vec2::new(0.42, 0.59),
                3 => Vec2::new(rng.range(&(0.6..1.0)), 0.35),
                _ => Vec2::splat(0.3),
            };
            let x = rng.range(&(-1.0..1.0)) * (hx - size.x * 0.5).max(0.0);
            let bottom = height + top.max(0.25) + rng.range(&(0.08..0.3));
            let y = (bottom + size.y * 0.5).min(room.size.y - size.y * 0.5 - 0.15);
            let mut k = Kit::new();
            let mut a = k.at(wall * at(Vec3::X * x));
            let boxes = match kind {
                0 => decor::pinboard(&mut a, scene, &pal, rng, size, y)?,
                1 => decor::framed_art(&mut a, scene, &pal, rng, size, y)?,
                2 => decor::poster(&mut a, scene, &pal, rng, size.x, y)?,
                3 => furniture::wall_shelf(&mut a, &pal, rng, size.x, y),
                _ => decor::clock(&mut a, scene, &pal, rng, size.x * 0.5, y)?,
            };
            let wall_boxes = world_boxes(wall * at(Vec3::X * x), &boxes);
            let inside = wall_boxes.iter().all(|b| b.min.x > -room.size.x * 0.5 && b.max.x < room.size.x * 0.5 && b.max.y < room.size.y);
            let clear = wall_boxes.iter().all(|b| room.items.iter().flat_map(|i| &i.boxes).all(|o| !overlaps(b, o, -0.04)));
            if inside && clear {
                kit.absorb(k);
                room.reserve("desk wall", wall_boxes, false);
            }
        }
        for (p, bin) in [(0.5, true), (0.3, false)] {
            if !rng.chance(p) {
                continue;
            }
            let side = if rng.chance(0.5) { 1.0 } else { -1.0 };
            let local = at_yaw(Vec3::new(side * (hx + 0.22), 0.0, -hz + 0.02 + 0.17), rng.range(&(-0.4..0.4)));
            let mut k = Kit::new();
            let boxes = if bin {
                furniture::waste_bin(&mut k.at(pose * local), &pal, rng)
            } else {
                furniture::bag(&mut k.at(pose * local * at(Vec3::Z * -0.17)), &pal, rng)
            };
            let shift = if bin { Affine3A::IDENTITY } else { at(Vec3::Z * -0.17) };
            let w = world_boxes(pose * local * shift, &boxes);
            let hw = room.size * 0.5;
            let inside = w.iter().all(|b| b.min.x > -hw.x && b.max.x < hw.x && b.min.z > -hw.z && b.max.z < hw.z);
            let clear = w.iter().all(|b| room.items.iter().flat_map(|i| &i.boxes).all(|o| !overlaps(b, o, 0.0)));
            if inside && clear {
                kit.absorb(k);
                room.reserve(if bin { "waste bin" } else { "bag" }, w, true);
            }
        }
    }
    room.focus = pose.transform_point3(Vec3::new(center.x, height, center.y));
    room.triangles += kit.build(scene, "table")?;
    room.furnish(scene, assets, rng)?;

    let (_, rotation, _) = pose.to_scale_rotation_translation();
    let yaw = rotation.to_euler(glam::EulerRot::YXZ).0;
    let surface = if round { Vec2::splat((hx - center.length()) * 0.7) } else { Vec2::new(hx - center.x.abs(), hz - center.y.abs()) };
    let mut support =
        Support { center: room.focus, yaw, half, surface, clearance: room.size.y - height, obstacles, views: Views::default() };
    if against_wall {
        support.views.azimuth = -1.3..1.3;
        support.obstacles.push(room.wall_box(0));
    }
    let mounts = mounts.into_iter().chain(room.mounts.iter().copied()).collect();
    Ok(RoomTable { room, supports: vec![support], mounts })
}

fn table_base(a: &mut At, pal: &Palette, rng: &mut Rng, base: Base, size: Vec2, height: f32, thickness: f32) -> Boxes {
    let (hx, hz) = (size.x * 0.5, size.y * 0.5);
    let under = height - thickness;
    let metal = |rng: &mut Rng| *rng.choose(&[pal.black, pal.steel, pal.black, pal.enamel]);
    let mut boxes = Vec::new();
    match base {
        Base::Legs => {
            let metal_legs = rng.chance(0.4);
            let m = if metal_legs { metal(rng) } else { *rng.choose(&[pal.wood, pal.wood2, pal.painted]) };
            let leg = rng.range(&(0.035..0.06));
            let inset = rng.range(&(0.04..0.12));
            let round = metal_legs && rng.chance(0.5);
            for (sx, sz) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
                let p = Vec3::new(sx * (hx - inset), 0.0, sz * (hz - inset));
                if round {
                    a.tube(m, &[p, p + Vec3::Y * under], leg * 0.5, 12);
                } else if !metal_legs && rng.chance(0.5) {
                    a.mesh(m, &furniture::tapered_leg(under, leg * 0.35, leg * 0.55), at(p));
                } else {
                    a.block(m, p - Vec3::new(leg * 0.5, 0.0, leg * 0.5), p + Vec3::new(leg * 0.5, under, leg * 0.5));
                }
                boxes.push((p - Vec3::new(leg * 0.5, 0.0, leg * 0.5), p + Vec3::new(leg * 0.5, under, leg * 0.5)));
            }
            let apron = rng.range(&(0.05..0.1));
            let (ax, az) = (hx - inset, hz - inset);
            for (min, max) in [
                (Vec3::new(-ax, under - apron, -az - 0.01), Vec3::new(ax, under, -az + 0.01)),
                (Vec3::new(-ax, under - apron, az - 0.01), Vec3::new(ax, under, az + 0.01)),
                (Vec3::new(-ax - 0.01, under - apron, -az), Vec3::new(-ax + 0.01, under, az)),
                (Vec3::new(ax - 0.01, under - apron, -az), Vec3::new(ax + 0.01, under, az)),
            ] {
                a.block(m, min, max);
            }
        }
        Base::Sled => {
            let m = metal(rng);
            let (w, d) = (0.05, 0.025);
            let x = hx - rng.range(&(0.05..0.12));
            let z = hz - 0.05;
            for sx in [-1.0f32, 1.0] {
                let px = sx * x;
                a.block(m, Vec3::new(px - d * 0.5, 0.0, -z), Vec3::new(px + d * 0.5, w * 0.6, z));
                a.block(m, Vec3::new(px - d * 0.5, under - w * 0.6, -z), Vec3::new(px + d * 0.5, under, z));
                for sz in [-1.0f32, 1.0] {
                    a.block(m, Vec3::new(px - d * 0.5, 0.0, sz * z - w * 0.5), Vec3::new(px + d * 0.5, under, sz * z + w * 0.5));
                }
                boxes.push((Vec3::new(px - d * 0.5, 0.0, -z - w * 0.5), Vec3::new(px + d * 0.5, under, z + w * 0.5)));
            }
            a.block(m, Vec3::new(-x, under - 0.12, -z + 0.02), Vec3::new(x, under - 0.08, -z + 0.06));
        }
        Base::Pedestal => {
            let w = rng.range(&(0.38..0.45));
            let side = if rng.chance(0.5) { 1.0 } else { -1.0 };
            let cx = side * (hx - w * 0.5 - 0.02);
            let mut c = a.then(at(Vec3::new(cx, 0.0, 0.0)));
            let unit = furniture::cabinet(&mut c, pal, rng, Vec3::new(w, under - 0.01, size.y - 0.08), true);
            boxes.extend(unit.iter().map(|&(min, max)| (min + Vec3::X * cx, max + Vec3::X * cx)));
            let panel = *rng.choose(&[pal.wood, pal.painted, pal.wood2]);
            let px = -side * (hx - 0.04);
            a.block(panel, Vec3::new(px - 0.0125, 0.0, -hz + 0.03), Vec3::new(px + 0.0125, under, hz - 0.03));
            boxes.push((Vec3::new(px - 0.0125, 0.0, -hz + 0.03), Vec3::new(px + 0.0125, under, hz - 0.03)));
            let (x0, x1) = if side > 0.0 { (px + 0.0125, cx - w * 0.5) } else { (cx + w * 0.5, px - 0.0125) };
            a.block(panel, Vec3::new(x0, under - 0.4, -hz + 0.05), Vec3::new(x1, under, -hz + 0.068));
        }
        Base::Hairpin => {
            let m = metal(rng);
            let inset = 0.06;
            for (sx, sz) in [(-1.0f32, -1.0f32), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
                let top = Vec3::new(sx * (hx - inset), under, sz * (hz - inset));
                let inner = top - Vec3::new(0.0, 0.0, sz * 0.16);
                let foot = Vec3::new(top.x + sx * 0.015, 0.0, top.z - sz * 0.07);
                a.tube(m, &[top, foot, inner], 0.0055, 8);
                a.block(m, top.min(inner) - Vec3::new(0.035, 0.006, 0.01), top.max(inner) + Vec3::new(0.035, 0.0, 0.01));
                boxes
                    .push((top.min(inner).min(foot) - Vec3::new(0.035, 0.0, 0.01), top.max(inner).max(foot) + Vec3::new(0.035, 0.0, 0.01)));
            }
        }
        Base::Column => {
            let m = metal(rng);
            let r = rng.range(&(0.035..0.06));
            a.tube(m, &[Vec3::ZERO, Vec3::Y * under], r, 16);
            let foot = rng.range(&(0.22..0.32));
            if rng.chance(0.5) {
                a.lathe(
                    m,
                    &[
                        Vec2::new(0.0, 0.0),
                        Vec2::new(foot, 0.0),
                        Vec2::new(foot, 0.012),
                        Vec2::new(foot * 0.5, 0.03),
                        Vec2::new(0.0, 0.035),
                    ],
                    40,
                    Vec3::ZERO,
                );
            } else {
                for k in 0..4 {
                    let d = Vec2::from_angle(FRAC_PI_2 * k as f32 + 0.785) * foot;
                    a.block(m, Vec3::new(-0.025, 0.0, -0.025), Vec3::new(0.025, 0.04, 0.025));
                    a.tube(m, &[Vec3::new(0.0, 0.03, 0.0), Vec3::new(d.x, 0.02, d.y)], 0.02, 8);
                }
            }
            a.lathe(
                m,
                &[Vec2::new(0.0, under - 0.02), Vec2::new(0.15, under - 0.01), Vec2::new(0.15, under), Vec2::new(0.0, under)],
                24,
                Vec3::ZERO,
            );
            boxes.push((Vec3::new(-foot, 0.0, -foot), Vec3::new(foot, under, foot)));
        }
    }
    boxes
}

fn drop_area(size: Vec2, round: bool, against_wall: bool, rng: &mut Rng) -> (Vec2, Vec2) {
    let h = size * 0.5;
    if round {
        let half = Vec2::splat(h.x * rng.range(&(0.4..0.5)));
        let c = Vec2::from_angle(rng.f32() * PI * 2.0) * h.x * rng.range(&(0.0..0.12));
        return (c, half);
    }
    let half = Vec2::new((h.x * rng.range(&(0.4..0.6))).clamp(0.2, 0.45), (h.y * rng.range(&(0.45..0.65))).clamp(0.18, 0.32));
    let room = h - half - Vec2::splat(0.05);
    let cx = rng.range(&(-1.0..1.0)) * room.x.max(0.0);
    let cz = if against_wall { room.y.max(0.0) * rng.range(&(0.3..1.0)) } else { rng.range(&(-0.6..0.6)) * room.y.max(0.0) };
    (Vec2::new(cx, cz), half)
}

#[allow(clippy::too_many_arguments)]
fn add_desk_things(
    a: &mut At,
    scene: &mut Scene,
    pal: &Palette,
    scans: &props::Scans,
    rng: &mut Rng,
    size: Vec2,
    round: bool,
    desk: bool,
    (center, half): (Vec2, Vec2),
) -> Result<(Boxes, Vec<Lamp>, Vec<Mount>)> {
    let h = size * 0.5;
    let keep = |b: &(Vec3, Vec3)| -> bool {
        let on = if round {
            Vec2::new(b.0.x.abs().max(b.1.x.abs()), b.0.z.abs().max(b.1.z.abs())).length() < h.x - 0.01
        } else {
            b.0.x > -h.x + 0.01 && b.1.x < h.x - 0.01 && b.0.z > -h.y + 0.01 && b.1.z < h.y - 0.01
        };
        let clear = b.1.x < center.x - half.x - 0.04
            || b.0.x > center.x + half.x + 0.04
            || b.1.z < center.y - half.y - 0.04
            || b.0.z > center.y + half.y + 0.04;
        on && clear
    };
    let monitor = desk && rng.chance(0.4);
    let mut kinds: Vec<u32> = Vec::new();
    for (kind, p) in [
        (0, if monitor { 1.0 } else { 0.0 }),
        (1, if monitor { 0.7 } else { 0.15 }),
        (2, if monitor { 0.1 } else { 0.3 }),
        (3, 0.35),
        (4, 0.45),
        (5, 0.3),
        (6, 0.35),
        (7, 0.4),
        (8, 0.25),
        (9, 0.2),
        (10, 0.25),
        (11, 0.15),
        (12, if desk { 0.0 } else { 0.12 }),
    ] {
        if rng.chance(p) {
            kinds.push(kind);
        }
    }
    let mut placed: Boxes = Vec::new();
    let mut lamps = Vec::new();
    let mut mounts = Vec::new();
    let (mut fruit, mut fruit_placed) = (None, false);
    for kind in kinds {
        for _ in 0..12 {
            let (x, z) = if kind == 0 && desk {
                (rng.range(&(-1.0..1.0)) * (h.x - 0.3).max(0.0), -h.y + 0.13)
            } else {
                (rng.range(&(-1.0..1.0)) * (h.x - 0.05), rng.range(&(-1.0..1.0)) * (h.y - 0.05))
            };
            let facing = if desk { 0.0 } else { (center.x - x).atan2(center.y - z) };
            let yaw = facing + rng.range(&(-0.3..0.3)) * if kind == 0 { 0.3 } else { 1.0 };
            let pose = at_yaw(Vec3::new(x, 0.0, z), yaw);
            let mut kit = Kit::new();
            let mut b = kit.at(a.pose * pose);
            let width = rng.range(&(0.48..0.62));
            let mut lamp = None;
            let boxes = match kind {
                0 => desk::monitor(&mut b, scene, pal, rng, width)?,
                1 => desk::keyboard(&mut b, pal, rng),
                2 => desk::laptop(&mut b, scene, pal, rng)?,
                3 => {
                    let aim = pose.inverse().transform_point3(Vec3::new(center.x, 0.0, center.y));
                    let (l, boxes) = furniture::desk_lamp(&mut b, scene, pal, rng, aim);
                    lamp = Some(l);
                    boxes
                }
                4 => desk::papers(&mut b, scene, pal, rng)?,
                5 => desk::notebook(&mut b, scene, pal, rng),
                6 => desk::pen_cup(&mut b, scene, pal, rng),
                7 => desk::mug(&mut b, scene, scans, rng),
                8 => vec![standing(props::book_stack(&mut b, pal, rng, Vec3::new(0.3, 0.2, 0.3)).unwrap_or(Vec3::splat(0.01)))],
                9 => {
                    let height = rng.range(&(0.2..0.4));
                    furniture::plant(&mut b, pal, rng, height)
                }
                10 => desk::phone(&mut b, pal, rng),
                11 => desk::bottle(&mut b, scene, pal, rng),
                _ if scans.bowl().is_some() => {
                    let s = scans.bowl().expect("checked");
                    scans.put(props::YCB_BOWL, s, b.pose, rng.range(&(0.0..TAU)));
                    let r = 0.5 * s.x.hypot(s.z);
                    vec![(Vec3::new(-r, 0.0, -r), Vec3::new(r, s.y, r))]
                }
                _ => {
                    let fruit = *fruit.get_or_insert_with(|| {
                        let mut add = |c: Vec3, long: bool| (scene.add_material(materials::fruit(c, 0.45)), long);
                        [
                            add(Vec3::new(0.45, 0.04, 0.03), false),
                            add(Vec3::new(0.8, 0.3, 0.02), false),
                            add(Vec3::new(0.8, 0.65, 0.05), true),
                        ]
                    });
                    props::fruit_bowl(&mut b, pal.ceramics[0], &fruit, pal.wood2, true, rng)
                }
            };
            let local: Boxes = boxes.iter().map(|&(min, max)| aabb_in(pose, min, max)).collect();
            let free = local.iter().all(|l| keep(l) && placed.iter().all(|p| !overlaps(&to_aabb(*l), &to_aabb(*p), -0.01)));
            let scanned = scans.take();
            if free {
                a.kit.absorb(kit);
                placed.extend(local);
                lamps.extend(lamp);
                mounts.extend(scanned);
                fruit_placed |= kind == 12;
                break;
            }
        }
    }
    for (m, _) in fruit.filter(|_| !fruit_placed).into_iter().flatten() {
        scene.material_mut(m).subsurface = 0.0;
    }
    Ok((placed, lamps, mounts))
}

fn to_aabb((min, max): (Vec3, Vec3)) -> Aabb {
    Aabb { min, max }
}

fn aabb_in(pose: Affine3A, min: Vec3, max: Vec3) -> (Vec3, Vec3) {
    let b = Aabb { min, max }.transform(&pose);
    (b.min, b.max)
}

#[allow(clippy::too_many_arguments)]
fn chairs(
    kit: &mut Kit,
    pal: &Palette,
    rng: &mut Rng,
    pose: Affine3A,
    size: Vec2,
    desk: bool,
    reserved: &Boxes,
    room: &Room,
) -> Vec<Vec<Aabb>> {
    let h = size * 0.5;
    let count = if desk { rng.chance(0.75) as usize } else { *rng.choose(&[0, 1, 2, 2, 3, 4]) };
    let style = if desk && rng.chance(0.45) { ChairStyle::Office } else { furniture::random_chair_style(rng) };
    let set = ChairLook::random(style, pal, rng);
    let matching = rng.chance(0.8);
    let mut out: Vec<Vec<Aabb>> = Vec::new();
    let table = world_boxes(pose, reserved);
    let (hx, hz) = (room.size.x * 0.5 - 0.02, room.size.z * 0.5 - 0.02);
    for k in 0..count {
        let look = if matching { set } else { ChairLook::random(furniture::random_chair_style(rng), pal, rng) };
        let half = look.half();
        let side = if desk || k % 2 == 0 { 1.0 } else { -1.0 };
        let per_side = if desk { 1 } else { count.div_ceil(2) };
        let slot = if desk { 0 } else { k / 2 };
        let x =
            if per_side == 1 { rng.range(&(-0.25..0.25)) * size.x } else { (-0.5 + (slot as f32 + 0.5) / per_side as f32) * size.x * 0.8 };
        let pulled = rng.chance(0.5);
        for step in 0..5 {
            let tuck = if pulled { -rng.range(&(0.05..0.35)) } else { rng.range(&(0.0..0.18)) } - step as f32 * 0.12;
            let yaw = if pulled { rng.range(&(-0.5..0.5)) } else { rng.range(&(-0.08..0.08)) };
            let local = at_yaw(Vec3::new(x, 0.0, side * (h.y + half.y - tuck)), if side > 0.0 { PI } else { 0.0 } + yaw);
            let mut c = Kit::new();
            let boxes = furniture::chair(&mut c.at(pose * local), &look, pal);
            let world = world_boxes(pose * local, &boxes);
            let inside = world.iter().all(|b| b.min.x > -hx && b.max.x < hx && b.min.z > -hz && b.max.z < hz);
            let clear = world.iter().all(|b| {
                table.iter().chain(out.iter().flatten()).all(|o| !overlaps(b, o, 0.0))
                    && room.items.iter().flat_map(|i| &i.boxes).all(|o| !overlaps(b, o, 0.0))
            });
            if inside && clear {
                kit.absorb(c);
                out.push(world);
                break;
            }
        }
    }
    out
}

impl Stage for RoomTable {
    fn name(&self) -> &str {
        "room_table"
    }

    fn supports(&self) -> &[Support] {
        &self.supports
    }

    fn camera_space(&self) -> &CameraSpace {
        &self.room.space
    }

    fn bright_spots(&self) -> &[Vec3] {
        &self.room.bright
    }

    fn mounts(&self) -> &[Mount] {
        &self.mounts
    }

    fn randomize(&mut self, scene: &mut Scene, assets: &mut StageAssets, rng: &mut Rng) -> Result<Lighting> {
        self.room.randomize_light(scene, assets, rng)?;
        Ok(Lighting { exposure: None })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::stages::room::tests::{check_room, no_assets};

    #[test]
    fn tables_and_chairs_fit_in_their_rooms() {
        let mut assets = no_assets();
        for seed in 0..80 {
            let mut scene = Scene::new();
            let mut rng = Rng::new(100 + seed);
            let stage = build_table(&mut scene, &mut assets, &mut rng).unwrap();
            check_room(&stage.room, seed);
            let s = &stage.supports[0];
            let h = stage.room.size * 0.5;
            assert!(
                s.center.x.abs() < h.x && s.center.z.abs() < h.z && (0.7..0.8).contains(&s.center.y),
                "seed {seed}: support at {}",
                s.center
            );
            assert!(s.half.cmpgt(Vec2::splat(0.15)).all() && s.surface.cmpge(s.half).all(), "seed {seed}: {:?} {:?}", s.half, s.surface);
            let intrinsics = rrender::Camera::look_at(Vec3::Z, Vec3::ZERO, Vec3::Y, 0.75, 64, 48);
            assert!(crate::stage::sample_view(s, &stage.room.space, &intrinsics, &mut rng).is_some(), "seed {seed}: no view");
        }
    }
}
