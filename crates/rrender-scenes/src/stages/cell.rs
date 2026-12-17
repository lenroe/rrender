use std::f32::consts::{FRAC_PI_2, TAU};

use crate::stage::{CablePort, Cabling, CameraSpace, Fill, Lighting, Mount, PortKind, Role, Stage, StageAssets, Support, Views};
use glam::{Affine3A, Vec2, Vec3};
use rrender::Result;
use rrender::scene::Scene;
use rrender_model::{Aabb, Material, Rng};

use super::hall::{Hall, Request};
use crate::parts::containers::{self, Container, Kind};
use crate::parts::factory;
use crate::parts::fixtures::{self, Stock, WorkLight};
use crate::parts::mesh::MeshBuilder;
use crate::parts::place::{Boxes, at, at_yaw, keep, on_wall, world_boxes};
use crate::parts::robot::{self, RobotLook};
use crate::parts::shapes::{At, Kit};

pub struct Cell {
    hall: Hall,
    space: CameraSpace,
    supports: Vec<Support>,
    fills: Vec<Fill>,
    mounts: Vec<Mount>,
    cabling: Cabling,
    steep: f32,
    floor: f32,
    lamp: Option<WorkLight>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Station {
    Pallet,
    Conveyor,
    Stand,
    Table,
    Floor,
}

fn pick_target(rng: &mut Rng) -> (Kind, Station) {
    let kind = rng.weighted(&[
        (Kind::Klt, 0.32),
        (Kind::Tote, 0.1),
        (Kind::Tray, 0.15),
        (Kind::PartsBox, 0.08),
        (Kind::SteelBin, 0.12),
        (Kind::Basket, 0.07),
        (Kind::Crate, 0.06),
        (Kind::MeshBox, 0.07),
    ]);
    let station = match kind {
        Kind::MeshBox => Station::Floor,
        Kind::Tray | Kind::PartsBox => rng.weighted(&[(Station::Table, 0.6), (Station::Conveyor, 0.2), (Station::Stand, 0.2)]),
        Kind::Basket | Kind::Crate => rng.weighted(&[(Station::Table, 0.4), (Station::Stand, 0.4), (Station::Pallet, 0.2)]),
        _ => rng.weighted(&[(Station::Pallet, 0.3), (Station::Conveyor, 0.3), (Station::Stand, 0.2), (Station::Table, 0.2)]),
    };
    (kind, station)
}

pub fn build(scene: &mut Scene, assets: &mut StageAssets, rng: &mut Rng) -> Result<Box<dyn Stage>> {
    Ok(Box::new(build_cell(scene, assets, rng)?))
}

struct Plan {
    blockers: Vec<Aabb>,
    support: Support,
    fills: Vec<Fill>,
    mounts: Vec<Mount>,
    steep: f32,
    inside: Aabb,
    lamp: Option<WorkLight>,
    ports: Vec<CablePort>,
    floor_boxes: Vec<Aabb>,
}

fn build_cell(scene: &mut Scene, assets: &mut StageAssets, rng: &mut Rng) -> Result<Cell> {
    let half = Vec2::new(rng.range(&(2.0..2.8)), rng.range(&(1.6..2.3)));
    let mut plan = None;
    let hall = Hall::build_with(scene, assets, rng, Request::zone(half), |hall, scene, assets, rng| {
        plan = Some(lay_out(hall, scene, assets, rng)?);
        Ok(())
    })?;
    let plan = plan.expect("laid out in the shell");
    let mut space = hall.space.clone();
    space.blockers.extend(plan.blockers);
    space.bounds = Aabb { min: space.bounds.min.max(plan.inside.min), max: space.bounds.max.min(plan.inside.max) };
    let floor = plan.support.half.max_element() * 2.0;
    let mut mounts = plan.mounts;
    mounts.extend(hall.mounts.iter().copied());
    let cabling = hall.cabling(plan.ports, plan.floor_boxes);
    Ok(Cell { hall, space, supports: vec![plan.support], fills: plan.fills, mounts, cabling, steep: plan.steep, floor, lamp: plan.lamp })
}

fn stack(scene: &mut Scene, design: &Container, pose: Affine3A, levels: usize, rng: &mut Rng) -> f32 {
    let step = design.shape.nest.unwrap_or(design.shape.height);
    for k in 0..levels {
        let drift = if k == 0 { Vec3::ZERO } else { Vec3::new(rng.range(&(-0.008..0.008)), 0.0, rng.range(&(-0.008..0.008))) };
        design.place(scene, pose * at(drift + Vec3::Y * step * k as f32) * Affine3A::from_rotation_y(rng.range(&(-0.02..0.02))));
    }
    step * levels as f32
}

fn container_stand(a: &mut At, m: rrender::scene::MaterialId, top: Vec2, height: f32) -> Boxes {
    let (hx, hz, t) = (top.x * 0.5, top.y * 0.5, 0.04);
    for (sx, sz) in [(-1.0f32, -1.0f32), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
        let c = Vec2::new(sx * (hx - t * 0.5), sz * (hz - t * 0.5));
        a.block(m, Vec3::new(c.x - t * 0.5, 0.0, c.y - t * 0.5), Vec3::new(c.x + t * 0.5, height, c.y + t * 0.5));
    }
    for y in [height - t, 0.12] {
        a.block(m, Vec3::new(-hx, y, -hz), Vec3::new(hx, y + t, -hz + t));
        a.block(m, Vec3::new(-hx, y, hz - t), Vec3::new(hx, y + t, hz));
        a.block(m, Vec3::new(-hx, y, -hz), Vec3::new(-hx + t, y + t, hz));
        a.block(m, Vec3::new(hx - t, y, -hz), Vec3::new(hx, y + t, hz));
    }
    for k in 1..4 {
        let x = -hx + top.x * k as f32 / 4.0;
        a.block(m, Vec3::new(x - 0.015, height - t, -hz), Vec3::new(x + 0.015, height, hz));
    }
    vec![(Vec3::new(-hx, 0.0, -hz), Vec3::new(hx, height, hz))]
}

fn profile(a: &mut At, m: rrender::scene::MaterialId, p: Vec3, q: Vec3, size: f32) {
    let mut b = MeshBuilder::new();
    fixtures::profile(&mut b, &fixtures::profile_outline(size), p, q);
    a.mesh(m, &b.build(), Affine3A::IDENTITY);
}

fn lay_out(hall: &mut Hall, scene: &mut Scene, assets: &mut StageAssets, rng: &mut Rng) -> Result<Plan> {
    let zone = hall.zone;
    let half = hall.zone_half;
    let shop = hall.shop.clone();
    let pal = hall.palette.clone();
    let mut kit = Kit::new();
    let mut boxes: Vec<Aabb> = Vec::new();
    let mut blockers: Vec<Aabb> = Vec::new();
    let mut mounts: Vec<Mount> = Vec::new();
    let mut ports: Vec<CablePort> = Vec::new();
    let mut floor_boxes: Vec<Aabb> = Vec::new();
    let cabinet_side = if rng.chance(0.5) { 1.0f32 } else { -1.0 };
    let (fx0, fx1) = if cabinet_side > 0.0 { (-half.x + 0.08, half.x - 0.85) } else { (-half.x + 0.85, half.x - 0.08) };
    let (fz0, fz1) = (-half.y + 0.08, half.y - 0.6);
    let fence_h = rng.range(&(1.8..2.3));

    let (kind, station) = pick_target(rng);
    let target = containers::make(scene, &mut hall.supplies, kind, containers::size(kind, rng), rng)?;
    let shape = target.shape;
    let loose = station == Station::Table && rng.chance(0.3);
    let (reach, floor_y, rim, area) = if loose {
        let area = Vec2::new(rng.range(&(0.15..0.3)), rng.range(&(0.12..0.22)));
        (area + Vec2::splat(0.05), 0.0, 0.0, area)
    } else {
        (shape.reach, shape.floor, shape.height, shape.floor_half())
    };
    let tx = (fx0 + fx1) * 0.5 + rng.range(&(-0.3..0.3)) * (fx1 - fx0 - 2.0 * reach.x - 0.6).max(0.0) * 0.5;
    let tz = rng.range(&(0.0..0.35)) * half.y;
    let quarter = if matches!(station, Station::Conveyor) || rng.chance(0.6) { 0.0 } else { FRAC_PI_2 };
    let yaw = quarter + rng.range(&(-0.08..0.08));
    let ext = crate::parts::place::turned(reach, yaw);
    let mut lamp = None;
    let (base_y, station_boxes): (f32, Boxes) = match station {
        Station::Floor => (0.0, Vec::new()),
        Station::Pallet => {
            fixtures::pallet(scene, &mut hall.supplies, zone * at(Vec3::new(tx, 0.0, tz)), 0.8, rng)?;
            let levels = if shape.kind.stacks() && rng.chance(0.6) { 1 + rng.below(3) } else { 0 };
            let y = 0.144 + stack(scene, &target, zone * at(Vec3::new(tx, 0.144, tz)) * Affine3A::from_rotation_y(yaw), levels, rng);
            (y, vec![(Vec3::new(tx - 0.6, 0.0, tz - 0.4), Vec3::new(tx + 0.6, 0.144, tz + 0.4))])
        }
        Station::Conveyor => {
            let height = rng.range(&(0.6..0.85));
            let inner = 2.0 * ext.x + rng.range(&(0.04..0.12));
            let (z0, z1) = (tz - ext.y - rng.range(&(0.3..0.8)), half.y);
            let pose = zone * at(Vec3::new(tx, height, (z0 + z1) * 0.5)) * Affine3A::from_rotation_y(FRAC_PI_2);
            fixtures::conveyor(scene, &mut hall.supplies, pose, z1 - z0, inner, height, rng.chance(0.5), rng)?;
            if rng.chance(0.5) && tz + 2.0 * ext.y + 0.1 < half.y - ext.y {
                let z = tz + 2.0 * ext.y + rng.range(&(0.05..0.3));
                let pose = zone * at(Vec3::new(tx, height, z.min(half.y - ext.y))) * Affine3A::from_rotation_y(rng.range(&(-0.08..0.08)));
                target.place(scene, pose);
            }
            (height, vec![(Vec3::new(tx - inner * 0.5 - 0.1, 0.0, z0), Vec3::new(tx + inner * 0.5 + 0.1, height, z1))])
        }
        Station::Stand => {
            let top = (ext * 2.0 + Vec2::splat(0.1)).max(Vec2::splat(0.5));
            let height = rng.range(&(0.45..0.8));
            let pose = zone * at(Vec3::new(tx, 0.0, tz));
            let m = if rng.chance(0.5) { shop.galvanized } else { shop.accent };
            let b = container_stand(&mut kit.at(pose), m, top, height);
            (height, b.iter().map(|&(lo, hi)| (lo + Vec3::new(tx, 0.0, tz), hi + Vec3::new(tx, 0.0, tz))).collect())
        }
        Station::Table => {
            let size = Vec2::new((2.0 * ext.x + rng.range(&(0.4..1.0))).max(1.0), (2.0 * ext.y + rng.range(&(0.15..0.4))).max(0.7));
            let height = rng.range(&(0.75..0.9));
            fixtures::table(scene, assets, &mut hall.supplies, &pal, zone * at(Vec3::new(tx, 0.0, tz)), size, height, rng)?;
            (height, vec![(Vec3::new(tx - size.x * 0.5, 0.0, tz - size.y * 0.5), Vec3::new(tx + size.x * 0.5, height, tz + size.y * 0.5))])
        }
    };
    let target_pose = zone * at(Vec3::new(tx, base_y, tz)) * Affine3A::from_rotation_y(yaw);
    if !loose {
        target.place(scene, target_pose);
    }
    let station_x = station_boxes.iter().map(|(lo, hi)| (tx - lo.x).max(hi.x - tx)).fold(ext.x, f32::max);
    let table = station_boxes.first().copied();
    let mut local: Boxes = station_boxes;
    let top = base_y + rim;
    local.push((Vec3::new(tx - ext.x, base_y, tz - ext.y), Vec3::new(tx + ext.x, top, tz + ext.y)));
    if base_y > 0.0 {
        blockers.push(
            Aabb {
                min: Vec3::new(tx - ext.x * 0.8, 0.0, tz - ext.y * 0.8),
                max: Vec3::new(tx + ext.x * 0.8, base_y - 0.02, tz + ext.y * 0.8),
            }
            .transform(&zone),
        );
    }
    let floor_center = target_pose.transform_point3(Vec3::Y * floor_y);

    let mut stock = Stock::new(scene, &mut hall.supplies, rng)?;
    if let (Station::Table, Some(table)) = (station, table) {
        let own = crate::parts::place::turned(shape.reach, yaw);
        for side in [-1.0f32, 1.0] {
            let x = tx + side * (ext.x + own.x + rng.range(&(0.03..0.1)));
            if x - own.x > table.0.x && x + own.x < table.1.x && (loose || rng.chance(0.7)) {
                let pose = zone
                    * at(Vec3::new(x, base_y, tz + rng.range(&(-0.03..0.03))))
                    * Affine3A::from_rotation_y(yaw + rng.range(&(-0.05..0.05)));
                target.place(scene, pose);
                if rng.chance(0.6) {
                    stock.container(&shape, pose, rng);
                }
            }
        }
    }

    let look = RobotLook::new(scene, &mut hall.supplies, rng)?;
    let rx = (tx + rng.range(&(-0.3..0.3))).clamp(fx0 + 0.5, fx1 - 0.5);
    let rz = (tz - ext.y - rng.range(&(0.3..0.5))).max(fz0 + 0.45);
    let pedestal = rng.range(&(0.4..0.8)).max(top - 0.25);
    let robot_base = Vec3::new(rx, pedestal, rz);
    {
        let mut a = kit.at(zone);
        a.block(shop.dark, Vec3::new(rx - 0.35, 0.0, rz - 0.35), Vec3::new(rx + 0.35, 0.02, rz + 0.35));
        let m = if rng.chance(0.5) { shop.dark } else { shop.accent };
        a.block(m, Vec3::new(rx - 0.26, 0.02, rz - 0.26), Vec3::new(rx + 0.26, pedestal, rz + 0.26));
    }
    floor_boxes.push(Aabb { min: Vec3::new(rx - 0.26, 0.0, rz - 0.26), max: Vec3::new(rx + 0.26, pedestal, rz + 0.26) }.transform(&zone));
    local.push((Vec3::new(rx - 0.35, 0.0, rz - 0.35), Vec3::new(rx + 0.35, pedestal + 0.3, rz + 0.35)));
    let place_side = if rx > tx { 1.0 } else { -1.0 };
    let px = (rx + place_side * rng.range(&(0.8..1.1))).clamp(fx0 + 0.45, fx1 - 0.45);
    let pz = rz + rng.range(&(0.0..0.5));
    let place_kind = *rng.choose(&[Kind::Tray, Kind::Klt, Kind::Tote, Kind::Tray]);
    let place = containers::make(scene, &mut hall.supplies, place_kind, containers::size(place_kind, rng), rng)?;
    let place_ext = place.shape.reach;
    let place_top = (place_ext * 2.0 + Vec2::splat(0.1)).max(Vec2::splat(0.5));
    let place_h = rng.range(&(0.55..0.85));
    let place_box = Aabb {
        min: Vec3::new(px - place_top.x * 0.5, 0.0, pz - place_top.y * 0.5),
        max: Vec3::new(px + place_top.x * 0.5, place_h + place.shape.height, pz + place_top.y * 0.5),
    };
    let clear_of_target = place_box.max.x < tx - ext.x - 0.05
        || place_box.min.x > tx + ext.x + 0.05
        || place_box.min.z > tz + ext.y + 0.05
        || place_box.max.z < tz - ext.y - 0.05;
    let robot_box = Aabb { min: Vec3::new(rx - 0.36, 0.0, rz - 0.36), max: Vec3::new(rx + 0.36, pedestal + 0.6, rz + 0.36) };
    let place_at =
        if clear_of_target && !crate::parts::place::overlaps(&place_box, &robot_box, 0.0) && place_box.min.x > fx0 && place_box.max.x < fx1
        {
            let m = if rng.chance(0.5) { shop.galvanized } else { shop.dark };
            container_stand(&mut kit.at(zone * at(Vec3::new(px, 0.0, pz))), m, place_top, place_h);
            let pose = zone * at(Vec3::new(px, place_h, pz)) * Affine3A::from_rotation_y(rng.range(&(-0.05..0.05)));
            place.place(scene, pose);
            if rng.chance(0.4) {
                stock.container(&place.shape, pose, rng);
            }
            local.push((place_box.min, place_box.max));
            blockers.push(Aabb { min: place_box.min, max: place_box.max - Vec3::Y * (place.shape.height + 0.02) }.transform(&zone));
            Some(Vec3::new(px, place_h + place.shape.height + 0.15, pz))
        } else {
            None
        };
    let (mut fills, triangles) = stock.finish(scene)?;
    hall.triangles += triangles;
    let spare = if rng.chance(0.5) { &place } else { &target };
    let spare_ext = spare.shape.reach + Vec2::splat(0.02);
    for x in [fx0 + 0.1 + spare_ext.x, fx1 - 0.1 - spare_ext.x] {
        let c = Vec2::new(x, fz0 + 0.1 + spare_ext.y);
        let footprint = (Vec3::new(c.x - spare_ext.x, 0.0, c.y - spare_ext.y), Vec3::new(c.x + spare_ext.x, 1.0, c.y + spare_ext.y));
        let clear = local.iter().all(|(lo, hi)| (0..3).any(|k| footprint.1[k] <= lo[k] || footprint.0[k] >= hi[k]));
        if clear && spare.shape.kind != Kind::MeshBox && rng.chance(0.7) {
            let height = stack(scene, spare, zone * at(Vec3::new(c.x, 0.0, c.y)), 2 + rng.below(5), rng);
            let top = height - spare.shape.nest.unwrap_or(spare.shape.height) + spare.shape.height;
            let b = (footprint.0, Vec3::new(footprint.1.x, top, footprint.1.z));
            blockers.push(Aabb { min: b.0, max: b.1 }.transform(&zone));
            local.push(b);
            break;
        }
    }

    {
        let near = (tz - ext.y - rz).min(rz - fz0) - 0.03;
        let side = match place_at {
            Some(_) => (px - rx).abs() - place_top.x * 0.5 - 0.03,
            None => 0.75,
        };
        let face = (tx - rx).atan2(tz - rz);
        mounts.push(Mount::new(
            zone * at_yaw(robot_base, face),
            Role::Robot,
            Vec2::new(side.clamp(0.2, 0.75), near.max(0.2)),
            1.3,
            Some(0.0),
        ));
        let base = Aabb { min: Vec3::new(rx - 0.2, pedestal, rz - 0.2), max: Vec3::new(rx + 0.2, pedestal + 0.5, rz + 0.2) };
        blockers.push(base.transform(&zone));
    }

    let cam_h = top + rng.range(&(0.9..1.5));
    let alu = scene.add_material(if rng.chance(0.7) {
        Material::metal(Vec3::splat(0.78), 0.35)
    } else {
        Material::plastic(Vec3::splat(0.04), 0.4)
    });
    let sensor_at = Vec3::new(tx + rng.range(&(-0.05..0.05)), cam_h, tz + rng.range(&(-0.08..0.08)));
    {
        let mut a = kit.at(zone);
        let span = (ext.x + rng.range(&(0.25..0.4))).max(station_x + 0.08);
        let sides: &[f32] = if rng.chance(0.6) {
            &[-1.0, 1.0]
        } else if rng.chance(0.5) {
            &[-1.0]
        } else {
            &[1.0]
        };
        for &s in sides {
            let x = tx + s * span;
            profile(&mut a, alu, Vec3::new(x, 0.0, sensor_at.z), Vec3::new(x, cam_h + 0.16, sensor_at.z), 0.06);
            a.block(shop.dark, Vec3::new(x - 0.1, 0.0, sensor_at.z - 0.1), Vec3::new(x + 0.1, 0.012, sensor_at.z + 0.1));
            let post =
                Aabb { min: Vec3::new(x - 0.05, 0.0, sensor_at.z - 0.05), max: Vec3::new(x + 0.05, cam_h + 0.16, sensor_at.z + 0.05) };
            blockers.push(post.transform(&zone));
            local.push((post.min, post.max));
        }
        let (x0, x1) = if sides.len() == 2 {
            (tx - span - 0.03, tx + span + 0.03)
        } else {
            (sensor_at.x.min(tx + sides[0] * span), sensor_at.x.max(tx + sides[0] * span))
        };
        profile(&mut a, alu, Vec3::new(x0, cam_h + 0.13, sensor_at.z), Vec3::new(x1, cam_h + 0.13, sensor_at.z), 0.06);
        blockers.push(
            Aabb { min: Vec3::new(x0, cam_h + 0.08, sensor_at.z - 0.05), max: Vec3::new(x1, cam_h + 0.18, sensor_at.z + 0.05) }
                .transform(&zone),
        );
        robot::vision_sensor(&mut a.then(at(sensor_at + Vec3::Y * 0.1)), &look, shop.glass, rng.range(&(0.25..0.45)));
        blockers.push(Aabb { min: sensor_at - Vec3::new(0.25, 0.05, 0.08), max: sensor_at + Vec3::new(0.25, 0.12, 0.08) }.transform(&zone));
    }
    if rng.chance(0.4) {
        let glow = scene.add_material(Material::emissive(Vec3::ONE, 0.0));
        let len = (2.0 * ext.x).clamp(0.3, 0.6);
        let mut a = kit.at(zone);
        for s in [-1.0f32, 1.0] {
            let z = sensor_at.z + s * 0.16;
            a.block(
                shop.dark,
                Vec3::new(sensor_at.x - len * 0.5, cam_h + 0.02, z - 0.03),
                Vec3::new(sensor_at.x + len * 0.5, cam_h + 0.07, z + 0.03),
            );
            a.block(
                glow,
                Vec3::new(sensor_at.x - len * 0.5 + 0.01, cam_h + 0.018, z - 0.025),
                Vec3::new(sensor_at.x + len * 0.5 - 0.01, cam_h + 0.02, z + 0.025),
            );
        }
        lamp = Some(WorkLight { glow, area: 2.0 * (len - 0.02) * 0.05, distance: cam_h - base_y - floor_y });
    }

    let open = (tx - ext.x - 0.35, tx + ext.x + 0.35);
    let open = (open.0.max(fx0 + 0.3), open.1.min(fx1 - 0.3));
    let panel = rng.range(&(1.0..1.5));
    let runs = [
        (Vec3::new(fx0, 0.0, fz0), 0.0, fx1 - fx0),
        (Vec3::new(fx1, 0.0, fz1), FRAC_PI_2, fz1 - fz0),
        (Vec3::new(fx0, 0.0, fz1), FRAC_PI_2, fz1 - fz0),
        (Vec3::new(fx0, 0.0, fz1), 0.0, open.0 - fx0),
        (Vec3::new(open.1, 0.0, fz1), 0.0, fx1 - open.1),
    ];
    for (start, turn, len) in runs {
        if len < 0.2 {
            continue;
        }
        let pose = zone * at_yaw(start, turn);
        let fb = factory::fence(&mut kit.at(pose), &shop, len, fence_h, panel);
        boxes.extend(world_boxes(pose, &fb));
    }
    for x in [open.0 - 0.06, open.1 + 0.06] {
        let pose = zone * at_yaw(Vec3::new(x, 0.0, fz1 + 0.08), if x < tx { FRAC_PI_2 } else { -FRAC_PI_2 });
        let b = factory::light_curtain(&mut kit.at(pose), &shop, fence_h - 0.1);
        floor_boxes.extend(world_boxes(pose, &b));
        keep(&mut boxes, &mut blockers, world_boxes(pose, &b), true);
    }
    mounts.push(Mount::new(zone * at(Vec3::new(open.1, fence_h, fz1)), Role::StackLight, Vec2::splat(0.06), 0.6, None));
    {
        let n = ((fx1 - fx0) / panel).round().max(1.0);
        let w = (fx1 - fx0) / n;
        let x = (0..n as usize).map(|i| fx0 + (i as f32 + 0.5) * w).max_by(|a, b| (a - rx).abs().total_cmp(&(b - rx).abs()));
        let width = (0.5 * w - 0.05).min(0.3);
        if let Some(x) = x.filter(|x| (x - rx).abs() > 0.9 && width > 0.15) {
            let y = rng.range(&(1.0..1.4));
            let pose = zone * on_wall(Vec3::new(x, y, fz0 + 0.011), Vec3::Z);
            mounts.push(Mount::new(pose, Role::ControlBox, Vec2::new(width, 0.35), 0.25, Some(0.0)));
            let b = Aabb { min: Vec3::new(x - width, y - 0.35, fz0), max: Vec3::new(x + width, y + 0.35, fz0 + 0.27) };
            blockers.push(b.transform(&zone));
        }
    }

    let cx = cabinet_side * (half.x - 0.38);
    let mut z = -half.y + 0.1;
    let face = cabinet_side * FRAC_PI_2;
    for k in 0..2 + rng.below(2) {
        let asked = if k == 0 {
            Vec3::new(0.8, rng.range(&(1.0..1.4)), 0.55)
        } else {
            Vec3::new(*rng.choose(&[0.6, 0.8, 1.0, 1.2]), rng.range(&(1.8..2.1)), 0.5)
        };
        let catalog = factory::catalog_cabinet(&hall.supplies, asked);
        let size = catalog.map_or(asked, |c| c.1);
        if z + size.x > half.y - 0.1 {
            break;
        }
        let pose = zone * at_yaw(Vec3::new(cx, 0.0, z + size.x * 0.5), face);
        let b = match catalog {
            Some((spec, _)) => factory::place_cabinet(&hall.supplies, spec, pose),
            None => factory::cabinet(&mut kit.at(pose), &shop, &hall.supplies, rng, size).0,
        };
        let (hx, hz) = (size.x * 0.5 - 0.08, size.z * 0.5);
        let entry = |x: f32| pose.transform_point3(Vec3::new(x, 0.0, -hz));
        ports.push(CablePort::new(PortKind::Cabinet, entry(-hx), entry(hx), pose.transform_vector3(Vec3::Z)));
        floor_boxes.extend(world_boxes(pose, &b));
        keep(&mut boxes, &mut blockers, world_boxes(pose, &b), true);
        z += size.x + rng.range(&(0.0..0.15));
    }
    {
        let x = if open.0 - fx0 > fx1 - open.1 { (fx0 + open.0) * 0.5 } else { (open.1 + fx1) * 0.5 };
        let pose = zone * at(Vec3::new(x, 0.0, half.y - 0.25));
        let mut a = kit.at(pose);
        a.block(shop.cabinet, Vec3::new(-0.04, 0.0, -0.04), Vec3::new(0.04, 1.05, 0.04));
        a.block(shop.cabinet, Vec3::new(-0.08, 1.05, -0.06), Vec3::new(0.08, 1.06, 0.06));
        a.block(shop.dark, Vec3::new(-0.2, 0.0, -0.2), Vec3::new(0.2, 0.015, 0.2));
        mounts.push(Mount::new(
            pose * at(Vec3::Y * 1.06) * Affine3A::from_rotation_x(0.35),
            Role::OperatorStation,
            Vec2::new(0.16, 0.08),
            0.12,
            Some(0.0),
        ));
        let post = Aabb { min: Vec3::new(-0.2, 0.0, -0.2), max: Vec3::new(0.2, 1.25, 0.2) }.transform(&pose);
        floor_boxes.push(post);
        keep(&mut boxes, &mut blockers, vec![post], true);
    }

    hall.triangles += kit.build(scene, "cell")?;
    boxes.extend(local.iter().map(|&(lo, hi)| Aabb { min: lo, max: hi }.transform(&zone)));
    floor_boxes.extend(local.iter().map(|&(lo, hi)| Aabb { min: lo, max: hi }.transform(&zone)));
    let zone_box = Aabb { min: Vec3::new(-half.x, 0.0, -half.y), max: Vec3::new(half.x, fence_h, half.y) }.transform(&zone);
    boxes.push(zone_box);
    hall.reserve("cell", boxes, false);
    hall.focus = floor_center;
    let inside = Aabb { min: Vec3::new(fx0 + 0.15, 0.0, fz0 + 0.15), max: Vec3::new(fx1 - 0.15, 3.0, fz1 + 0.4) }.transform(&zone);

    let (surface, obstacles, steep) = match table.filter(|_| loose) {
        Some((lo, hi)) => (Vec2::new(hi.x - lo.x, hi.z - lo.z) * 0.5, Vec::new(), 0.0),
        None => {
            let inner = shape.inner_at(shape.height);
            let steep = if shape.solid { ((shape.height - shape.floor) / inner.min_element()).atan() * 0.85 } else { 0.0 };
            (area, target.obstacles(target_pose), steep)
        }
    };
    if !loose {
        fills.push(Fill { support: Some(0), ..shape.fill(target_pose, rng.range(&(0.5..0.9))) });
    }
    let support = Support {
        center: floor_center,
        yaw: crate::parts::place::yaw_of(target_pose),
        half: area - Vec2::splat(0.004),
        surface,
        clearance: f32::INFINITY,
        obstacles,
        views: Views::default(),
    };
    Ok(Plan { blockers, support, fills, mounts, steep, inside, lamp, ports, floor_boxes })
}

impl Stage for Cell {
    fn name(&self) -> &str {
        "cell"
    }

    fn supports(&self) -> &[Support] {
        &self.supports
    }

    fn camera_space(&self) -> &CameraSpace {
        &self.space
    }

    fn bright_spots(&self) -> &[Vec3] {
        &self.hall.bright
    }

    fn fills(&self) -> &[Fill] {
        &self.fills
    }

    fn mounts(&self) -> &[Mount] {
        &self.mounts
    }

    fn cabling(&self) -> Option<&Cabling> {
        Some(&self.cabling)
    }

    fn randomize(&mut self, scene: &mut Scene, assets: &mut StageAssets, rng: &mut Rng) -> Result<Lighting> {
        self.hall.randomize_light(scene, assets, rng)?;
        if let Some(lamp) = &self.lamp {
            let e = if rng.chance(0.6) { rng.log_range(&(3.0..30.0)) } else { 0.0 };
            lamp.set(scene, e, rng.range(&(5000.0..6500.0)));
        }
        let l = self.floor;
        let close = rng.chance(if l > 0.8 { 0.7 } else { 0.4 });
        let distance = if close { (0.25 + 0.3 * l).max(0.3)..(0.4 + 0.6 * l) } else { (0.45 + 0.6 * l)..(0.6 + 1.3 * l).min(1.8) };
        let low: f32 = if rng.chance(0.25) { 0.55 } else { 0.95 };
        self.supports[0].views = Views {
            azimuth: 0.0..TAU,
            elevation: low.max(self.steep).min(1.3)..1.55,
            distance,
            target_jitter: if close { 0.15 * l } else { 0.04 },
        };
        Ok(Lighting { exposure: None })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cells_build_with_views_inside_the_fence() {
        let intrinsics = rrender::Camera::look_at(Vec3::Z, Vec3::ZERO, Vec3::Y, 0.75, 64, 48);
        let (mut missed, mut cabinets) = (0, 0);
        for seed in 0..16 {
            let mut assets =
                if seed % 2 == 0 { crate::stages::room::tests::no_assets() } else { crate::stages::room::tests::catalog_assets(seed) };
            let mut scene = Scene::new();
            let mut rng = Rng::new(seed);
            let start = std::time::Instant::now();
            let mut stage = build_cell(&mut scene, &mut assets, &mut rng).unwrap();
            eprintln!("seed {seed}: {:?} built in {:.2} s", stage.hall.look, start.elapsed().as_secs_f32());
            stage.randomize(&mut scene, &mut assets, &mut rng).unwrap();
            let triangles: usize = scene.meshes().map(|m| m.triangle_count()).sum();
            assert!(triangles < 1_500_000, "seed {seed}: {triangles} triangles");
            let space = stage.camera_space();
            let s = &stage.supports()[0];
            assert!(
                s.center.cmpge(space.bounds.min).all() && s.center.cmple(space.bounds.max).all(),
                "seed {seed}: support outside the camera space"
            );
            assert!(
                space.blockers.iter().all(|b| !(s.center.cmpge(b.min).all() && s.center.cmple(b.max).all())),
                "seed {seed}: support in a blocker"
            );
            missed += 10 - (0..10).filter(|_| crate::stage::sample_view(s, space, &intrinsics, &mut rng).is_some()).count();
            let fitted = |m: &&Mount| matches!(m.role, Role::Fitted(f) if f.kind == crate::stage::FitKind::ControlCabinet);
            cabinets += stage.mounts().iter().filter(fitted).count();
        }
        assert!(missed <= 8, "{missed} of 160 views found no camera");
        assert!(cabinets >= 16, "{cabinets} catalog control cabinets in 8 cells");
    }

    #[cfg(feature = "physics")]
    #[test]
    fn dropped_boxes_stay_in_the_container() {
        let drop = crate::stages::BoxDrop {
            size: Vec3::new(0.04, 0.02, 0.03),
            boxes: 8,
            seeds: &[2, 5, 11],
            min_kept: 4,
            randomize: false,
            every_support: false,
        };
        drop.check(build, |support, p| {
            let rim = support.surface + Vec2::splat(0.035);
            p.x.abs() < rim.x && p.z.abs() < rim.y && p.y > -0.01
        });
    }
}
