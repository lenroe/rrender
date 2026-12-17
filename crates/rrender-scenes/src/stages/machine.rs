use std::f32::consts::TAU;

use crate::stage::{CablePort, Cabling, CameraSpace, Fill, FitKind, Lighting, Mount, PortKind, Role, Stage, StageAssets, Support, Views};
use glam::{Affine3A, Vec2, Vec3};
use rrender::Result;
use rrender::scene::{MaterialId, Scene};
use rrender_model::{Aabb, Material, Rng};

use super::hall::{Hall, Look, Request};
use crate::parts::containers::Supplies;
use crate::parts::factory::Shop;
use crate::parts::fixtures::{self, WorkLight};
use crate::parts::machining::{self, Bed, Finish, GridSpec, Hold, Holder, Machine};
use crate::parts::place::{Boxes, at, at_yaw, obstacle, world_boxes, yaw_of};
use crate::parts::shapes::Kit;

#[derive(Clone, Copy, Debug, PartialEq)]
enum Place {
    Table,
    Pan,
    Station,
}

#[derive(Clone, Debug)]
struct Slot {
    support: Support,
    place: Place,
    weight: f32,
}

pub struct MachineStage {
    hall: Hall,
    space: CameraSpace,
    slots: Vec<Slot>,
    supports: Vec<Support>,
    fills: Vec<Fill>,
    mounts: Vec<Mount>,
    light: WorkLight,
    door: Vec3,
    cabling: Cabling,
}

pub fn build(scene: &mut Scene, assets: &mut StageAssets, rng: &mut Rng) -> Result<Box<dyn Stage>> {
    Ok(Box::new(build_machine(scene, assets, rng)?))
}

struct Plan {
    blockers: Vec<Aabb>,
    slots: Vec<Slot>,
    fills: Vec<Fill>,
    mounts: Vec<Mount>,
    light: WorkLight,
    door: Vec3,
    ports: Vec<CablePort>,
    floor_boxes: Vec<Aabb>,
}

fn build_machine(scene: &mut Scene, assets: &mut StageAssets, rng: &mut Rng) -> Result<MachineStage> {
    let size = Vec3::new(rng.range(&(2.0..3.0)), rng.range(&(2.3..2.8)), rng.range(&(1.8..2.4)));
    let half = Vec2::new(size.x * 0.5 + rng.range(&(1.2..1.8)), size.z * 0.5 + rng.range(&(1.1..1.5)));
    let look = rng.chance(0.55).then_some(Look::MachineShop);
    let mut plan = None;
    let hall = Hall::build_with(scene, assets, rng, Request { half, wall: None, look }, |hall, scene, assets, rng| {
        plan = Some(lay_out(hall, scene, assets, rng, size)?);
        Ok(())
    })?;
    let plan = plan.expect("laid out in the shell");
    let mut space = hall.space.clone();
    space.blockers.extend(plan.blockers);
    let zone = Aabb { min: Vec3::new(-half.x, 0.3, -half.y), max: Vec3::new(half.x, 2.3, half.y) }.transform(&hall.zone);
    space.bounds = Aabb { min: space.bounds.min.max(zone.min), max: space.bounds.max.min(zone.max) };
    let supports = vec![plan.slots[0].support.clone()];
    let mounts = plan.mounts.into_iter().chain(hall.mounts.iter().copied()).collect();
    let cabling = hall.cabling(plan.ports, plan.floor_boxes);
    Ok(MachineStage { hall, space, slots: plan.slots, supports, fills: plan.fills, mounts, light: plan.light, door: plan.door, cabling })
}

fn support(pose: Affine3A, bed: &Bed) -> Support {
    let bed = bed.moved(pose);
    Support {
        center: bed.center,
        yaw: yaw_of(pose),
        half: bed.half,
        surface: bed.surface,
        clearance: bed.clearance,
        obstacles: bed.obstacles,
        views: Views::default(),
    }
}

fn reframed(to: Affine3A, from: Affine3A, boxes: &Boxes) -> Boxes {
    world_boxes(to.inverse() * from, boxes).iter().map(|b| (b.min, b.max)).collect()
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Station {
    LoadingTable,
    Drawers,
    Cobot,
    Pallet,
    Changer,
}

struct Floor {
    half: Vec2,
    taken: Vec<(Vec2, Vec2)>,
}

impl Floor {
    fn free(&self, c: Vec2, ext: Vec2) -> bool {
        let (lo, hi) = (c - ext, c + ext);
        let inside = lo.cmpge(-self.half).all() && hi.cmple(self.half).all();
        inside && self.taken.iter().all(|(a, b)| hi.x + 0.1 <= a.x || lo.x >= b.x + 0.1 || hi.y + 0.1 <= a.y || lo.y >= b.y + 0.1)
    }

    fn claim(&mut self, ext: Vec2, rng: &mut Rng, mut spot: impl FnMut(&mut Rng) -> Vec2) -> Option<Vec2> {
        let c = (0..24).map(|_| spot(rng)).find(|&c| self.free(c, ext))?;
        self.taken.push((c - ext, c + ext));
        Some(c)
    }
}

fn lay_out(hall: &mut Hall, scene: &mut Scene, assets: &mut StageAssets, rng: &mut Rng, size: Vec3) -> Result<Plan> {
    let zone = hall.zone;
    let half = hall.zone_half;
    let shop = hall.shop.clone();
    let f = Finish::new(scene, &mut hall.supplies, rng)?;
    let mut kit = Kit::new();
    let mut boxes: Vec<Aabb> = Vec::new();
    let mut blockers: Vec<Aabb> = Vec::new();
    let mut slots = Vec::new();
    let mut mounts = Vec::new();

    let mx = rng.range(&(-0.5..0.5)) * (half.x - size.x * 0.5 - 0.1).max(0.0);
    let mz = -half.y + 0.05 + size.z * 0.5;
    let machine_pose = zone * at(Vec3::new(mx, 0.0, mz));
    let m = machining::machining_center(&mut kit.at(machine_pose), &shop, &f, rng, size);
    blockers.extend(world_boxes(machine_pose, &m.blockers));
    boxes.extend(world_boxes(machine_pose, &m.boxes));
    mounts.push(Mount::new(machine_pose * at(m.stack_light), Role::StackLight, Vec2::splat(0.08), 0.5, None));
    let mut floor =
        Floor { half, taken: m.boxes.iter().map(|(lo, hi)| (Vec2::new(lo.x + mx, lo.z + mz), Vec2::new(hi.x + mx, hi.z + mz))).collect() };
    let door = Vec2::new((m.cavity.0.x + m.cavity.1.x) * 0.5 + mx, (m.cavity.1.x - m.cavity.0.x) * 0.5);
    let front = mz + size.z * 0.5;
    let changer = rng.chance(0.3);
    if !changer {
        floor.taken.push((Vec2::new(door.x - door.y + 0.1, front), Vec2::new(door.x + door.y - 0.1, front + 0.7)));
    }

    let (table_pose, table_bed) = table_fixture(&mut kit, &mut mounts, &hall.supplies, &shop, &f, rng, machine_pose, &m);
    slots.push(Slot { support: support(table_pose, &table_bed), place: Place::Table, weight: 0.42 });
    slots.push(Slot { support: support(machine_pose, &m.pan), place: Place::Pan, weight: 0.12 });

    let mut kinds = vec![Station::LoadingTable, Station::Drawers, Station::Cobot, Station::Pallet];
    rng.shuffle(&mut kinds);
    kinds.truncate(1 + rng.below(3));
    if changer {
        kinds.retain(|&k| k != Station::Cobot);
        kinds.insert(0, Station::Changer);
    }
    let beside_door = |ext: Vec2, rng: &mut Rng| {
        let s = if rng.chance(0.5) { 1.0 } else { -1.0 };
        Vec2::new(door.x + s * (door.y + ext.x + rng.range(&(0.0..0.5))), front + 0.1 + ext.y + rng.range(&(0.0..0.5)))
    };
    let beside_machine = |ext: Vec2, rng: &mut Rng| {
        let s = if rng.chance(0.5) { 1.0 } else { -1.0 };
        Vec2::new(mx + s * (size.x * 0.5 + 0.2 + ext.x + rng.range(&(0.0..0.4))), mz + rng.range(&(-0.4..0.6)) * size.z * 0.5)
    };
    let before = |ext: Vec2, rng: &mut Rng| Vec2::new(door.x + rng.range(&(-1.0..1.0)), front + 0.85 + ext.y + rng.range(&(0.0..0.5)));
    let mut stock = fixtures::Stock::new(scene, &mut hall.supplies, rng)?;
    let share = 0.46 / kinds.len() as f32;
    for kind in kinds {
        let station = match kind {
            Station::LoadingTable => {
                let size = Vec2::new(rng.range(&(0.8..1.4)), rng.range(&(0.6..0.8)));
                let ext = size * 0.5;
                let spot = |rng: &mut Rng| match rng.below(3) {
                    0 => beside_door(ext, rng),
                    1 => beside_machine(ext, rng),
                    _ => before(ext, rng),
                };
                match floor.claim(ext, rng, spot) {
                    Some(c) => {
                        Some(loading_table(scene, assets, hall, &mut kit, &mut stock, &f, rng, zone * at(Vec3::new(c.x, 0.0, c.y)), size)?)
                    }
                    None => None,
                }
            }
            Station::Drawers => {
                let body = Vec3::new(rng.range(&(0.6..0.8)), rng.range(&(0.85..1.25)), rng.range(&(0.6..0.75)));
                let pull = rng.range(&(0.35..0.5)).min(body.z - 0.15);
                let ext = Vec2::new(body.x * 0.5, (body.z + pull) * 0.5);
                let spot = |rng: &mut Rng| if rng.chance(0.6) { beside_door(ext, rng) } else { beside_machine(ext, rng) };
                floor.claim(ext, rng, spot).map(|c| {
                    let pose = zone * at_yaw(Vec3::new(c.x, 0.0, c.y - pull * 0.5), rng.range(&(-0.03..0.03)));
                    let drawers = 3 + rng.below(5);
                    let open = rng.below(2).min(drawers - 1);
                    let spec = GridSpec::random(if rng.chance(0.5) { Hold::Pins } else { Hold::Pockets }, Vec2::ONE, rng);
                    let holder =
                        Holder { supplies: &hall.supplies, plate: f.plate, pins: shop.steel, buttons: false, foam: rng.chance(0.5) };
                    let (bed, b) = machining::drawer_cabinet(&mut kit.at(pose), &shop, &f, &holder, rng, body, drawers, open, pull, &spec);
                    blockers.extend(world_boxes(pose, &b[..1].to_vec()));
                    (pose, bed, b)
                })
            }
            Station::Cobot => {
                let table = Vec2::new(rng.range(&(0.7..1.0)), rng.range(&(0.5..0.7)));
                let ext = Vec2::new((0.62 + 0.05 + table.x) * 0.5, table.y.max(0.62) * 0.5);
                let spot = |rng: &mut Rng| beside_door(ext, rng);
                match floor.claim(ext, rng, spot) {
                    Some(c) => {
                        let at_door = Vec2::new(door.x, front);
                        Some(cobot(scene, assets, hall, &mut kit, &mut blockers, &mut mounts, &f, rng, zone, c, ext, table, at_door)?)
                    }
                    None => None,
                }
            }
            Station::Changer => {
                let pallet = machining::changer_pallet(&hall.supplies, rng);
                let side = pallet.map_or_else(|| rng.range(&(0.4..0.55)), |p| p.side);
                let ext = Vec2::splat(side * 0.5 + 0.1);
                let c = Vec2::new(door.x, front + 0.08 + side * 0.5);
                floor.taken.push((c - ext, c + ext));
                let pose = zone * at(Vec3::new(c.x, 0.0, c.y));
                let top = m.table.center.y;
                let (bed, b) = machining::pallet_changer(&mut kit.at(pose), &shop, &f, &hall.supplies, rng, top, side, pallet);
                if rng.chance(0.4) {
                    let hold = if rng.chance(0.5) { Hold::Pins } else { Hold::Pockets };
                    let spec = GridSpec::random(hold, Vec2::splat(side - rng.range(&(0.02..0.12))), rng);
                    let top = pose * at_yaw(bed.center, rng.range(&(-0.03..0.03)));
                    let holder = Holder { supplies: &hall.supplies, plate: f.plate, pins: shop.steel, buttons: false, foam: false };
                    let (plate, _) = holder.place(&mut kit.at(top), &spec, rng);
                    Some((top, plate, reframed(top, pose, &b)))
                } else {
                    Some((pose, bed, b))
                }
            }
            Station::Pallet => {
                let ext = Vec2::new(0.6, 0.4);
                let spot = |rng: &mut Rng| if rng.chance(0.6) { beside_machine(ext, rng) } else { before(ext, rng) };
                match floor.claim(ext, rng, spot) {
                    Some(c) => {
                        let pose = zone * at_yaw(Vec3::new(c.x, 0.0, c.y), rng.range(&(-0.05..0.05)));
                        Some(pallet_station(scene, hall, &mut kit, &f, rng, pose)?)
                    }
                    None => None,
                }
            }
        };
        if let Some((pose, bed, b)) = station {
            let world = world_boxes(pose, &b);
            let y = pose.transform_point3(bed.center).y - 0.04;
            blockers.extend(
                world.iter().map(|w| Aabb { min: w.min, max: Vec3::new(w.max.x, w.max.y.min(y), w.max.z) }).filter(|w| w.max.y > w.min.y),
            );
            boxes.extend(world);
            slots.push(Slot { support: support(pose, &bed), place: Place::Station, weight: share });
        }
    }
    let (fills, triangles) = stock.finish(scene)?;
    hall.triangles += triangles;

    hall.triangles += kit.build(scene, "machine")?;
    let ports = [-1.0f32, 1.0]
        .map(|s| {
            let side = |z: f32| machine_pose.transform_point3(Vec3::new(s * size.x * 0.5, 0.0, z));
            CablePort::new(PortKind::Cabinet, side(-size.z * 0.5 + 0.15), side(-0.1), machine_pose.transform_vector3(Vec3::X * -s))
        })
        .to_vec();
    let mut floor_boxes = boxes.clone();
    floor_boxes.extend(blockers.iter().copied());
    boxes.push(Aabb { min: Vec3::new(-half.x, 0.0, -half.y), max: Vec3::new(half.x, size.y, half.y) }.transform(&zone));
    hall.reserve("machine", boxes, false);
    hall.focus = slots[0].support.center;
    let door = zone.transform_point3(Vec3::new(door.x, m.table.center.y, front + 0.3));
    let light = WorkLight { glow: f.glow, area: m.light_area, distance: m.light_distance };
    Ok(Plan { blockers, slots, fills, mounts, light, door, ports, floor_boxes })
}

#[allow(clippy::too_many_arguments)]
fn table_fixture(
    kit: &mut Kit,
    mounts: &mut Vec<Mount>,
    supplies: &Supplies,
    shop: &Shop,
    f: &Finish,
    rng: &mut Rng,
    machine: Affine3A,
    m: &Machine,
) -> (Affine3A, Bed) {
    let table = &m.table;
    let top = machine * at(table.center);
    match rng.below(10) {
        0..=2 => (machine, Bed { half: table.half - Vec2::splat(0.01), ..table.clone() }),
        3..=5 => {
            let s = if m.tip.x < table.center.x { 1.0f32 } else { -1.0 };
            let width = rng.range(&(0.34..0.42));
            let len = 2.0 * table.half.y + 0.3;
            let n = if 2.0 * table.half.x > 4.0 * width + 0.3 && rng.chance(0.5) { 2 } else { 1 };
            let mut end = s * table.half.x;
            let mut obstacles = Vec::new();
            for _ in 0..n {
                let x = end - s * (width * 0.5 + 0.03);
                let tool = (table.center.x + x - m.tip.x).abs() - width * 0.5;
                let height = if tool > 0.1 { 0.42 } else { table.clearance - 0.02 };
                let pose = at(Vec3::new(x, 0.0, rng.range(&(-0.02..0.02))));
                mounts.push(Mount::new(top * pose, Role::Vise, Vec2::new(width, len) * 0.5, height, Some(rng.range(&(-0.03..0.03)))));
                let shift = Vec3::from(pose.translation);
                let half = Vec3::new(width * 0.5, 0.0, len * 0.5);
                obstacles.push(obstacle(shift - half, shift + half + Vec3::Y * height));
                end = x - s * (width * 0.5 + 0.03);
            }
            let (lo, hi) = if s > 0.0 { (-table.half.x, end) } else { (end, table.half.x) };
            let middle = (lo + hi) * 0.5;
            let mut bed = Bed {
                center: Vec3::ZERO,
                half: Vec2::new((hi - lo) * 0.5 - 0.01, table.half.y - 0.01),
                surface: Vec2::new(table.half.x + middle.abs(), table.half.y),
                clearance: table.clearance,
                obstacles,
            };
            if rng.chance(0.3) {
                let p = Vec3::new(middle + (hi - lo) * 0.4, 0.0, table.half.y * 0.7 * if rng.chance(0.5) { 1.0 } else { -1.0 });
                let (lo, hi) = machining::tool_setter(&mut kit.at(top * at(p)), shop.dark, f);
                bed.obstacles.push(obstacle(lo + p, hi + p));
            }
            let shift = at(Vec3::X * middle);
            bed.obstacles = bed.obstacles.iter().map(|&(q, h)| (shift.inverse() * q, h)).collect();
            (top * shift, bed)
        }
        k => {
            let hold = if k < 8 { Hold::Pins } else { Hold::Pockets };
            let size =
                Vec2::new(rng.range(&(0.3..0.6)).min(2.0 * table.half.x - 0.04), rng.range(&(0.25..0.4)).min(2.0 * table.half.y + 0.04));
            let spec = GridSpec::random(hold, size, rng);
            let pins = if rng.chance(0.6) { shop.steel } else { f.plate };
            let holder = Holder { supplies, plate: f.plate, pins, buttons: hold == Hold::Pockets, foam: false };
            let spec = if supplies.fits(FitKind::FixturePlate).is_empty() { spec } else { GridSpec { hold: Hold::Pins, ..spec } };
            let foot = holder.footprint(&spec);
            let x = rng.range(&(-1.0..1.0)) * (table.half.x - foot.x * 0.5).max(0.0);
            let pose = top * at_yaw(Vec3::new(x, 0.0, 0.0), rng.range(&(-0.02..0.02)));
            let (bed, _) = holder.place(&mut kit.at(pose), &spec, rng);
            let clearance = table.clearance - bed.center.y;
            (pose, Bed { clearance, ..bed })
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn loading_table(
    scene: &mut Scene,
    assets: &mut StageAssets,
    hall: &mut Hall,
    kit: &mut Kit,
    stock: &mut fixtures::Stock,
    f: &Finish,
    rng: &mut Rng,
    pose: Affine3A,
    size: Vec2,
) -> Result<(Affine3A, Bed, Boxes)> {
    let height = rng.range(&(0.75..0.92));
    fixtures::table(scene, assets, &mut hall.supplies, &hall.palette, pose, size, height, rng)?;
    let plate = Vec2::new(rng.range(&(0.35..0.6)).min(size.x - 0.1), rng.range(&(0.25..0.45)).min(size.y - 0.08));
    let x = rng.range(&(-1.0..1.0)) * (size.x - plate.x - 0.06) * 0.5;
    let top = pose * at_yaw(Vec3::new(x, height, rng.range(&(-0.02..0.02))), rng.range(&(-0.04..0.04)));
    let table = vec![(Vec3::new(-size.x * 0.5, 0.0, -size.y * 0.5), Vec3::new(size.x * 0.5, height, size.y * 0.5))];
    let boxes = reframed(top, pose, &table);
    let room = size.x * 0.5 - x.abs() - plate.x * 0.5;
    if room > 0.32 && rng.chance(0.7) {
        let kind = *rng.choose(&[crate::parts::containers::Kind::Tray, crate::parts::containers::Kind::Klt]);
        let tray = crate::parts::containers::make(scene, &mut hall.supplies, kind, Vec3::new(0.3, 0.07, 0.2), rng)?;
        let tx = -x.signum() * (size.x * 0.5 - 0.18);
        let p = pose * at_yaw(Vec3::new(tx, height, 0.0), rng.range(&(-0.1..0.1)));
        tray.place(scene, p);
        if rng.chance(0.7) {
            stock.container(&tray.shape, p, rng);
        }
    }
    if rng.chance(0.25) {
        let half = plate * 0.5;
        return Ok((
            top,
            Bed { center: Vec3::ZERO, half, surface: half + Vec2::splat(0.03), clearance: f32::INFINITY, obstacles: Vec::new() },
            boxes,
        ));
    }
    let spec = GridSpec::random(if rng.chance(0.5) { Hold::Pins } else { Hold::Pockets }, plate, rng);
    let pins = if rng.chance(0.6) { hall.shop.steel } else { f.plate };
    let soft = spec.hold == Hold::Pockets && rng.chance(0.4);
    let mat = if soft { foam(scene, rng) } else { f.plate };
    let holder = Holder { supplies: &hall.supplies, plate: mat, pins, buttons: false, foam: soft };
    let (bed, _) = holder.place(&mut kit.at(top), &spec, rng);
    Ok((top, bed, boxes))
}

fn foam(scene: &mut Scene, rng: &mut Rng) -> MaterialId {
    let c = *rng.choose(&[Vec3::splat(0.02), Vec3::splat(0.12), Vec3::new(0.02, 0.06, 0.2)]);
    scene.add_material(Material::plastic(c, 0.9))
}

#[allow(clippy::too_many_arguments)]
fn cobot(
    scene: &mut Scene,
    assets: &mut StageAssets,
    hall: &mut Hall,
    kit: &mut Kit,
    blockers: &mut Vec<Aabb>,
    mounts: &mut Vec<Mount>,
    f: &Finish,
    rng: &mut Rng,
    zone: Affine3A,
    c: Vec2,
    ext: Vec2,
    table: Vec2,
    door: Vec2,
) -> Result<(Affine3A, Bed, Boxes)> {
    let s = if c.x > door.x { 1.0 } else { -1.0 };
    let base = Vec2::new(c.x - s * (ext.x - 0.31), c.y);
    let height = rng.range(&(0.6..0.85));
    let pedestal_pose = zone * at(Vec3::new(base.x, 0.0, base.y));
    let (lo, hi) = machining::pedestal(&mut kit.at(pedestal_pose), &hall.shop, &hall.supplies, rng, height);
    blockers.extend(world_boxes(pedestal_pose, &vec![(lo, hi)]));
    let tc = Vec2::new(c.x + s * (ext.x - table.x * 0.5), c.y);
    let th = rng.range(&(0.75..0.9));
    let table_pose = zone * at(Vec3::new(tc.x, 0.0, tc.y));
    fixtures::table(scene, assets, &mut hall.supplies, &hall.palette, table_pose, table, th, rng)?;
    let two = rng.chance(0.6);
    let plate = Vec2::new(if two { table.x * 0.5 - 0.05 } else { (table.x - 0.1).min(0.6) }, table.y - 0.08);
    let spec = GridSpec::random(if rng.chance(0.6) { Hold::Pins } else { Hold::Pockets }, plate, rng);
    let pins = if rng.chance(0.6) { hall.shop.steel } else { f.plate };
    let holder = Holder { supplies: &hall.supplies, plate: f.plate, pins, buttons: false, foam: rng.chance(0.3) };
    let mut beds = Vec::new();
    for k in 0..if two { 2 } else { 1 } {
        let x = if two { (k as f32 - 0.5) * (plate.x + 0.04) } else { 0.0 };
        let pose = table_pose * at_yaw(Vec3::new(x, th, 0.0), rng.range(&(-0.02..0.02)));
        let (bed, _) = holder.place(&mut kit.at(pose), &spec, rng);
        beds.push((pose, bed));
    }
    let (bed_pose, bed) = beds.swap_remove(rng.below(beds.len()));

    let face = (door.x - base.x).atan2(door.y - base.y);
    mounts.push(Mount::new(
        zone * at_yaw(Vec3::new(base.x, height, base.y), face),
        Role::Cobot,
        Vec2::splat((0.33f32).min(base.y - door.y - 0.05)),
        1.2,
        Some(0.0),
    ));
    let arm = Aabb { min: Vec3::new(base.x - 0.12, height, base.y - 0.12), max: Vec3::new(base.x + 0.12, height + 0.35, base.y + 0.12) };
    blockers.push(arm.transform(&zone));
    let boxes = vec![(Vec3::new(-table.x * 0.5, 0.0, -table.y * 0.5), Vec3::new(table.x * 0.5, th, table.y * 0.5))];
    Ok((bed_pose, bed, reframed(bed_pose, table_pose, &boxes)))
}

fn pallet_station(
    scene: &mut Scene,
    hall: &mut Hall,
    kit: &mut Kit,
    f: &Finish,
    rng: &mut Rng,
    pose: Affine3A,
) -> Result<(Affine3A, Bed, Boxes)> {
    fixtures::pallet(scene, &mut hall.supplies, pose, 0.8, rng)?;
    if let Some(&s) = hall.supplies.fits(FitKind::BlisterTray).iter().find(|s| s[0] >= 590) {
        return Ok(blister_stacks(hall, kit, rng, pose, s));
    }
    let tray = if rng.chance(0.5) { Vec2::new(1.18, 0.78) } else { Vec2::new(0.59, 0.39) };
    let color = *rng.choose(&[
        Vec3::splat(0.03),
        Vec3::splat(0.3),
        Vec3::new(0.04, 0.12, 0.35),
        Vec3::new(0.6, 0.6, 0.57),
        Vec3::new(0.05, 0.25, 0.1),
    ]);
    let m = hall.supplies.plastic_material(scene, color, rng)?;
    let spec = GridSpec { hold: Hold::Pockets, base: 0.004, rim: true, ..GridSpec::random(Hold::Pockets, tray, rng) };
    let step = spec.base + spec.height.max(0.012) + 0.002;
    let levels = 1 + rng.below(6);
    let x = if tray.x < 1.0 { if rng.chance(0.5) { 0.3 } else { -0.3 } } else { 0.0 };
    let mut top = None;
    for k in 0..levels {
        let p = pose
            * at_yaw(
                Vec3::new(x + rng.range(&(-0.008..0.008)), 0.144 + k as f32 * step, rng.range(&(-0.008..0.008))),
                rng.range(&(-0.01..0.01)),
            );
        top = Some((p, machining::grid_plate(&mut kit.at(p), &spec, m, f.plate).0));
    }
    let (p, bed) = top.expect("at least one tray");
    let height = 0.144 + levels as f32 * step;
    Ok((p, bed, reframed(p, pose, &vec![(Vec3::new(-0.6, 0.0, -0.4), Vec3::new(0.6, height, 0.4))])))
}

fn blister_stacks(hall: &Hall, kit: &mut Kit, rng: &mut Rng, pose: Affine3A, s: [u16; 4]) -> (Affine3A, Bed, Boxes) {
    const PALLET: f32 = 0.144;
    const NEST: f32 = 0.006;
    let spots: Vec<Vec2> = if rng.chance(0.5) {
        vec![Vec2::new(if rng.chance(0.5) { 0.3 } else { -0.3 }, 0.0)]
    } else {
        [(-1.0, -1.0), (1.0, -1.0), (-1.0, 1.0), (1.0, 1.0)].map(|(x, z)| Vec2::new(x * 0.3, z * 0.2)).to_vec()
    };
    let holder = Holder { supplies: &hall.supplies, plate: hall.shop.dark, pins: hall.shop.steel, buttons: false, foam: false };
    let parts = rng.below(spots.len());
    let mut top = None;
    let mut height: f32 = 0.0;
    for (k, c) in spots.into_iter().enumerate() {
        let levels = 1 + rng.below(8);
        for l in 0..levels {
            let y = PALLET + l as f32 * NEST;
            let p = pose
                * at_yaw(Vec3::new(c.x + rng.range(&(-0.004..0.004)), y, c.y + rng.range(&(-0.004..0.004))), rng.range(&(-0.01..0.01)));
            let (bed, b) = holder.blister_tray(&mut kit.at(p), s, &mut Rng::new(0));
            height = height.max(y + b[0].1.y);
            if k == parts && l == levels - 1 {
                top = Some((p, bed));
            }
        }
    }
    let (p, bed) = top.expect("a stack holds the parts");
    (p, bed, reframed(p, pose, &vec![(Vec3::new(-0.6, 0.0, -0.4), Vec3::new(0.6, height, 0.4))]))
}

impl Stage for MachineStage {
    fn name(&self) -> &str {
        "machine"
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
        let weights: Vec<f32> = self.slots.iter().map(|s| s.weight).collect();
        let slot = &self.slots[rng.weighted_index(&weights)];
        self.hall.focus = if slot.place == Place::Station { slot.support.center } else { self.door };
        self.hall.randomize_light(scene, assets, rng)?;
        let on = rng.chance(if slot.place == Place::Station { 0.5 } else { 0.97 });
        let e = if on { rng.log_range(&(1.0..8.0)) } else { 0.0 };
        self.light.set(scene, e, rng.range(&(4000.0..6500.0)));
        let mut support = slot.support.clone();
        if slot.place == Place::Pan {
            let stretch = support.half.x.min(PAN_STRETCH);
            let shift = rng.range(&(-1.0..1.0)) * (support.half.x - stretch);
            support.center += support.frame().transform_vector3(Vec3::X * shift);
            (support.half.x, support.surface.x) = (stretch, support.surface.x - shift.abs());
        }
        support.views = views(slot.place, 2.0 * support.half.max_element(), rng);
        self.supports = vec![support];
        Ok(Lighting { exposure: None })
    }
}

const PAN_STRETCH: f32 = 0.2;

fn views(place: Place, l: f32, rng: &mut Rng) -> Views {
    let close = rng.chance(0.45);
    let distance = if close { (0.28 + 0.3 * l).max(0.32)..(0.45 + 0.5 * l) } else { (0.5 + 0.5 * l)..(0.7 + 1.0 * l).min(1.5) };
    let target_jitter = if close { (0.15 * l).min(0.06) } else { 0.03 };
    match place {
        Place::Table => Views { azimuth: -0.8..0.8, elevation: 0.45..1.3, distance, target_jitter },
        Place::Pan => Views { azimuth: -0.6..0.6, elevation: 0.9..1.45, distance: 0.32..0.7, target_jitter: 0.03 },
        Place::Station => Views { azimuth: 0.0..TAU, elevation: 0.6..1.45, distance, target_jitter },
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn machines_build_with_views_of_every_support() {
        let intrinsics = rrender::Camera::from_intrinsics(1066.778, 1067.487, 313.4869, 241.8109, 64, 48);
        let (mut missed, mut tried) = (0, 0);
        for seed in 0..16 {
            let mut assets =
                if seed % 2 == 0 { crate::stages::room::tests::no_assets() } else { crate::stages::room::tests::catalog_assets(seed) };
            let mut scene = Scene::new();
            let mut rng = Rng::new(seed);
            let start = std::time::Instant::now();
            let mut stage = build_machine(&mut scene, &mut assets, &mut rng).unwrap();
            let triangles: usize = scene.meshes().map(|m| m.triangle_count()).sum();
            eprintln!(
                "seed {seed}: {:?}, {} supports, built in {:.2} s, {triangles} triangles",
                stage.hall.look,
                stage.slots.len(),
                start.elapsed().as_secs_f32()
            );
            assert!(triangles < 1_500_000, "seed {seed}: {triangles} triangles");
            for _ in 0..12 {
                stage.randomize(&mut scene, &mut assets, &mut rng).unwrap();
                let s = &stage.supports()[0];
                let space = stage.camera_space();
                assert!(
                    space.blockers.iter().all(|b| !(s.center.cmpge(b.min).all() && s.center.cmple(b.max).all())),
                    "seed {seed}: support in a blocker"
                );
                tried += 1;
                missed += usize::from(crate::stage::sample_view(s, space, &intrinsics, &mut rng).is_none());
            }
        }
        assert!(missed * 50 <= tried, "{missed} of {tried} views found no camera");
    }

    #[cfg(feature = "physics")]
    #[test]
    fn dropped_boxes_settle_on_every_support() {
        use crate::physics::Physics;
        use rrender::scene::InstanceId;
        use rrender_model::Mesh;
        let mut physics = Physics::new(None);
        for (seed, catalog) in [(1, false), (4, false), (9, false), (2, true), (5, true), (6, true), (9, true)] {
            let mut assets = if catalog { crate::stages::room::tests::catalog_assets(seed) } else { StageAssets::open("missing") };
            let mut scene = Scene::new();
            let cube = scene.add_mesh(Mesh::cuboid(Vec3::new(0.03, 0.015, 0.02))).unwrap();
            let mat = scene.add_material(Material::default());
            let objects: Vec<Vec<InstanceId>> = (0..10).map(|_| vec![scene.add_instance(cube, mat, Affine3A::IDENTITY)]).collect();
            let mut rng = Rng::new(seed);
            let stage = build_machine(&mut scene, &mut assets, &mut rng).unwrap();
            for slot in &stage.slots {
                let support = &slot.support;
                let kept = physics.drop_objects(&mut scene, &objects, support, &mut rng).unwrap();
                eprintln!("seed {seed}: {:?} kept {kept} of 10", slot.place);
                assert!(kept >= 5, "seed {seed}: {:?}: {kept} of 10 kept", slot.place);
                let to_bed = support.frame().inverse();
                for o in objects.iter().filter(|o| scene.instance(o[0]).visible) {
                    let p = to_bed.transform_point3(scene.instance(o[0]).transform.translation.into());
                    assert!(p.y > -0.01 && p.y < 0.08, "seed {seed}: {:?}: off the bed: {p}", slot.place);
                }
            }
        }
    }
}
