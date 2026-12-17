use std::f32::consts::{FRAC_PI_2, PI, TAU};

use crate::stage::{CameraSpace, Fill, Lighting, Mount, Role, Stage, StageAssets, Support, Views};
use glam::{Affine3A, Vec2, Vec3};
use rrender::Result;
use rrender::scene::Scene;
use rrender_model::{Aabb, Rng};

use super::room::Room;
use crate::parts::containers::{self, Kind, Shape, Supplies};
use crate::parts::fixtures::{self, Stock, WorkLight};
use crate::parts::place::{at, turned, yaw_of};
use crate::parts::props;
use crate::parts::shapes::Kit;

pub struct Bin {
    room: Room,
    space: CameraSpace,
    supports: Vec<Support>,
    fills: Vec<Fill>,
    mounts: Vec<Mount>,
    steep: f32,
    lamp: Option<WorkLight>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Base {
    Floor,
    Table,
    Pallet,
    Conveyor,
    Cell,
}

fn pick_kind(base: Base, rng: &mut Rng) -> Kind {
    let weights: [f32; 4] = match base {
        Base::Conveyor => [0.75, 0.25, 0.0, 0.0],
        Base::Cell => [0.6, 0.1, 0.2, 0.1],
        _ => [0.45, 0.25, 0.13, 0.17],
    };
    let mut u = rng.f32() * weights.iter().sum::<f32>();
    for (k, w) in [Kind::Tote, Kind::Carton, Kind::Basket, Kind::Crate].into_iter().zip(weights) {
        u -= w;
        if u < 0.0 {
            return k;
        }
    }
    Kind::Tote
}

fn off_square(base: Base, rng: &mut Rng) -> f32 {
    match base {
        Base::Conveyor => rng.range(&(-0.15..0.15)),
        Base::Pallet => rng.range(&(-0.1..0.1)),
        Base::Floor => rng.range(&(-0.3..0.3)),
        Base::Table | Base::Cell if rng.chance(0.6) => rng.range(&(-0.09..0.09)),
        Base::Table | Base::Cell => rng.range(&(-0.44..0.44)),
    }
}

fn fitting_turn(reach: Vec2, quarter: f32, off: f32, room: Vec2) -> f32 {
    let fits = |t: f32| turned(reach, t).cmple(room).all();
    let halves = || std::iter::successors(Some(off), |o| Some(o * 0.5)).take(5);
    [quarter, 0.0].into_iter().find_map(|q| halves().map(|o| q + o).find(|&t| fits(t))).unwrap_or(0.0)
}

fn stack_drift(rng: &mut Rng) -> (Vec2, f32) {
    (Vec2::new(rng.range(&(-0.015..0.015)), rng.range(&(-0.015..0.015))), rng.range(&(-0.05..0.05)))
}

fn stack_margin(base: Base, reach: Vec2) -> f32 {
    if matches!(base, Base::Floor | Base::Pallet) { 0.015 + 0.05 * reach.length() } else { 0.0 }
}

fn inscribed(half: Vec2, yaw: f32) -> Vec2 {
    let (s, c) = (yaw.sin().abs(), yaw.cos().abs());
    let e = turned(half, yaw);
    let k = (half.x / (e.x * c + e.y * s)).min(half.y / (e.x * s + e.y * c));
    e * k
}

struct Layout {
    area: Vec2,
    overhang: f32,
    taken: Vec<(Vec2, Vec2)>,
}

impl Layout {
    fn fits(&self, center: Vec2, half: Vec2) -> bool {
        let inside = (center.abs() + half).cmple(self.area + Vec2::splat(self.overhang)).all();
        inside && self.taken.iter().all(|(c, h)| ((center - *c).abs() - (half + *h)).max_element() > 0.0)
    }

    fn beside(&self, half: Vec2, gap: f32, along_x: bool, rng: &mut Rng) -> Option<Vec2> {
        (0..12).find_map(|_| {
            let (c, h) = *rng.choose(&self.taken);
            let side = if along_x { rng.below(2) } else { rng.below(4) };
            let slide = |extent: f32, own: f32, rng: &mut Rng| if along_x { 0.0 } else { rng.range(&(-0.3..0.3)) * (extent - own).abs() };
            let p = match side {
                0 => Vec2::new(c.x + h.x + half.x + gap, c.y + slide(h.y, half.y, rng)),
                1 => Vec2::new(c.x - h.x - half.x - gap, c.y + slide(h.y, half.y, rng)),
                2 => Vec2::new(c.x + slide(h.x, half.x, rng), c.y + h.y + half.y + gap),
                _ => Vec2::new(c.x + slide(h.x, half.x, rng), c.y - h.y - half.y - gap),
            };
            self.fits(p, half).then_some(p)
        })
    }
}

struct Plan {
    blockers: Vec<Aabb>,
    support: Support,
    fills: Vec<Fill>,
    mounts: Vec<Mount>,
    steep: f32,
    lamp: Option<WorkLight>,
}

const WALKWAY: f32 = 0.4;

pub fn build(scene: &mut Scene, assets: &mut StageAssets, rng: &mut Rng) -> Result<Box<dyn Stage>> {
    Ok(Box::new(build_bin(scene, assets, rng)?))
}

fn build_bin(scene: &mut Scene, assets: &mut StageAssets, rng: &mut Rng) -> Result<Bin> {
    let mut plan = None;
    let room = Room::build_with(scene, assets, rng, |room, scene, assets, rng| {
        plan = Some(lay_out(room, scene, assets, rng)?);
        Ok(())
    })?;
    let plan = plan.expect("laid out in the shell");
    let mut space = room.space.clone();
    space.bounds.min.y = 0.0;
    space.blockers.extend(plan.blockers);
    let mounts = plan.mounts.into_iter().chain(room.mounts.iter().copied()).collect();
    Ok(Bin { room, space, supports: vec![plan.support], fills: plan.fills, mounts, steep: plan.steep, lamp: plan.lamp })
}

fn lay_out(room: &mut Room, scene: &mut Scene, assets: &mut StageAssets, rng: &mut Rng) -> Result<Plan> {
    let mut kit = Supplies::new(assets);
    let pal = room.palette.clone();
    let base = match rng.f32() {
        u if u < 0.2 => Base::Floor,
        u if u < 0.4 => Base::Table,
        u if u < 0.56 => Base::Pallet,
        u if u < 0.74 => Base::Conveyor,
        _ => Base::Cell,
    };
    let kind = pick_kind(base, rng);
    let target = containers::make(scene, &mut kit, kind, containers::size(kind, rng), rng)?;
    let shape = target.shape;

    let wall_len = room.wall_length(0);
    let (area, footprint, surface, against) = match base {
        Base::Floor => {
            let a = Vec2::new(rng.range(&(0.7..1.1)), rng.range(&(0.5..0.8)));
            (a, a, 0.0, rng.chance(0.5))
        }
        Base::Table => {
            let size = Vec2::new(rng.range(&(1.0..2.0)), rng.range(&(0.6..0.9))).max(shape.reach * 2.0 + Vec2::splat(0.1));
            (size * 0.5 - Vec2::splat(0.03), size * 0.5, rng.range(&(0.72..0.95)), rng.chance(0.65))
        }
        Base::Pallet => {
            let w = if rng.chance(0.7) { 0.8 } else { 1.0 };
            (Vec2::new(0.6, w * 0.5), Vec2::new(0.6, w * 0.5), 0.144, rng.chance(0.4))
        }
        Base::Conveyor => {
            let len = rng.range(&(1.6..3.0)).min(wall_len - 0.5).max(shape.reach.x * 2.0 + 0.3);
            let inner = shape.reach.y * 2.0 + rng.range(&(0.05..0.2));
            (Vec2::new(len * 0.5 - 0.05, inner * 0.5), Vec2::new(len * 0.5, inner * 0.5 + 0.08), rng.range(&(0.65..0.95)), rng.chance(0.2))
        }
        Base::Cell => {
            let size = Vec2::new(rng.range(&(1.0..1.5)), rng.range(&(0.7..1.0))).max(shape.reach * 2.0 + Vec2::splat(0.2));
            (size * 0.5 - Vec2::splat(0.03), size * 0.5 + Vec2::splat(0.25), rng.range(&(0.75..0.92)), rng.chance(0.3))
        }
    };
    let floor_frame = if against {
        let free = (wall_len * 0.5 - footprint.x - 0.1).max(0.0);
        let gap = if matches!(base, Base::Table | Base::Cell) { 0.01 } else { rng.range(&(0.03..0.2)) };
        room.wall_frame(0) * at(Vec3::new(rng.range(&(-free..free + 1e-4)), 0.0, footprint.y + gap))
    } else {
        let yaw = rng.below(4) as f32 * FRAC_PI_2 + rng.range(&(-0.12..0.12));
        let ext = turned(footprint, yaw);
        let free = (Vec2::new(room.size.x, room.size.z) * 0.5 - ext - Vec2::splat(0.8)).max(Vec2::ZERO);
        let p = Vec2::new(rng.range(&(-free.x..free.x + 1e-4)), rng.range(&(-free.y..free.y + 1e-4)));
        at(Vec3::new(p.x, 0.0, p.y)) * Affine3A::from_rotation_y(yaw)
    };
    let frame = floor_frame * at(Vec3::Y * surface);
    let base_yaw = yaw_of(frame);

    let mut layout = Layout { area, overhang: if base == Base::Pallet { 0.03 } else { 0.0 }, taken: Vec::new() };
    let quarter = if base != Base::Conveyor && rng.chance(0.25) { FRAC_PI_2 } else { 0.0 };
    let yaw = fitting_turn(shape.reach, quarter, off_square(base, rng), area + Vec2::splat(layout.overhang));
    let ext = turned(shape.reach, yaw) + Vec2::splat(stack_margin(base, shape.reach));
    let room_for = (area + Vec2::splat(layout.overhang) - ext).max(Vec2::ZERO);
    let pos = match base {
        Base::Conveyor => Vec2::new(rng.range(&(-room_for.x..room_for.x + 1e-4)), rng.range(&(-room_for.y..room_for.y + 1e-4))),
        _ => Vec2::new(rng.range(&(-room_for.x..room_for.x + 1e-4)), rng.range(&(-room_for.y..room_for.y + 1e-4))) * 0.8,
    };
    layout.taken.push((pos, ext));
    let catalog = assets.can_mount(Role::Robot);
    let arm = if base == Base::Cell && rng.chance(0.6) {
        let base_half = if catalog { 0.15 } else { 0.12 };
        let corner = Vec2::new(-pos.x.signum() * (area.x - base_half), -(area.y - base_half));
        let bin = layout.taken[0];
        let gap = (corner - bin.0).abs() - bin.1 - Vec2::splat(0.04);
        let mut envelope = Vec2::splat(base_half + 0.03 + 0.22 - 0.06);
        if gap.x < envelope.x && gap.y < envelope.y {
            if gap.x >= gap.y {
                envelope.x = gap.x;
            } else {
                envelope.y = gap.y;
            }
        }
        let half = if catalog {
            let lo = (corner - envelope).max(-area);
            let hi = (corner + envelope).min(area);
            ((hi - lo) * 0.5, (hi + lo) * 0.5)
        } else {
            (Vec2::splat(base_half), corner)
        };
        let ok = !catalog || envelope.min_element() >= 0.25;
        (ok && layout.fits(half.1, half.0)).then(|| {
            layout.taken.push((half.1, half.0));
            (corner, envelope)
        })
    } else {
        None
    };
    let mut mounts = Vec::new();

    let mut blockers: Vec<Aabb> = Vec::new();
    let mut tallest: f32 = 0.0;
    let mut stock = Stock::new(scene, &mut kit, rng)?;

    let mut lift = 0.0;
    let mut lid_used = false;
    if matches!(base, Base::Floor | Base::Pallet) && rng.chance(if base == Base::Floor { 0.3 } else { 0.15 }) {
        let levels = 1 + rng.below(2);
        for _ in 0..levels {
            let (drift, twist) = stack_drift(rng);
            let pose = frame * at(Vec3::new(pos.x + drift.x, lift, pos.y + drift.y)) * Affine3A::from_rotation_y(yaw + twist);
            match (&target.lid, shape.kind) {
                (Some(lid), _) => {
                    target.place(scene, pose);
                    lid.place(scene, pose * at(Vec3::Y * (shape.height - (lid.height - lid.plate))));
                    lift += shape.height + lid.plate;
                    lid_used = true;
                }
                (None, Kind::Crate) => {
                    target.place(scene, pose);
                    lift += shape.height;
                }
                _ => {
                    let size = Vec3::new(
                        shape.half.x * 2.0 + rng.range(&(0.0..0.04)),
                        rng.range(&(0.2..0.4)),
                        shape.half.y * 2.0 + rng.range(&(0.0..0.04)),
                    );
                    let mut carton = Kit::new();
                    props::carton(&mut carton.at(pose), &pal, rng, size);
                    carton.build(scene, "carton")?;
                    lift += size.y;
                }
            }
            if lift > 0.6 {
                break;
            }
        }
        let c = frame.transform_point3(Vec3::new(pos.x, 0.0, pos.y));
        let core = inscribed(shape.half, base_yaw + yaw);
        blockers.push(Aabb { min: c - Vec3::new(core.x, 0.0, core.y), max: c + Vec3::new(core.x, lift - 0.02, core.y) });
    }
    let target_pose = frame * at(Vec3::new(pos.x, lift, pos.y)) * Affine3A::from_rotation_y(yaw);
    target.place(scene, target_pose);
    tallest = tallest.max(lift + shape.height + target.lid.as_ref().map_or(0.0, |l| 2.0 * l.half.y));

    let neighbors = match base {
        Base::Floor | Base::Pallet => rng.below(5),
        Base::Table => rng.below(3),
        Base::Conveyor => rng.below(4),
        Base::Cell => rng.below(2),
    };
    for _ in 0..neighbors {
        let same = rng.chance(if base == Base::Conveyor { 0.7 } else { 0.45 }) && kind != Kind::Carton;
        let design = if same {
            None
        } else {
            let k = if base == Base::Conveyor { Kind::Tote } else { pick_kind(base, rng) };
            let mut size = containers::size(k, rng);
            if base == Base::Conveyor {
                size.z = size.z.min(area.y * 2.0 - rng.range(&(0.03..0.15)));
            }
            Some(containers::make(scene, &mut kit, k, size, rng)?)
        };
        let c = design.as_ref().unwrap_or(&target);
        let s = c.shape;
        let quarter = if base != Base::Conveyor && rng.chance(0.3) { FRAC_PI_2 } else { 0.0 };
        let turn = fitting_turn(s.reach, quarter, off_square(base, rng), area + Vec2::splat(layout.overhang));
        let half = turned(s.reach, turn) + Vec2::splat(0.005 + stack_margin(base, s.reach));
        let gap = rng.range(&(0.0..0.08)) + if s.kind == Kind::Carton || kind == Kind::Carton { 0.01 } else { 0.0 };
        let Some(mut p) = layout.beside(half, gap, base == Base::Conveyor, rng) else { continue };
        if base == Base::Conveyor {
            let across = (area.y + layout.overhang - half.y).max(0.0);
            let q = Vec2::new(p.x, rng.range(&(-across..across + 1e-4)));
            if layout.fits(q, half) {
                p = q;
            }
        }
        layout.taken.push((p, half));
        let max_levels = if matches!(base, Base::Floor | Base::Pallet) { 3 } else { 1 };
        let levels = 1 + rng.below(max_levels);
        let nested = s.nest.is_some() && rng.chance(0.4);
        let (mut y, mut top) = (0.0, 0.0);
        for level in 0..levels {
            let (drift, twist) = if level == 0 || nested { (Vec2::ZERO, rng.range(&(-0.01..0.01))) } else { stack_drift(rng) };
            let pose = frame * at(Vec3::new(p.x + drift.x, y, p.y + drift.y)) * Affine3A::from_rotation_y(turn + twist);
            c.place(scene, pose);
            top = y + s.height;
            let last = level + 1 == levels;
            if let Some(nest) = s.nest.filter(|_| nested) {
                y += nest;
                continue;
            }
            match (&c.lid, s.kind) {
                (Some(lid), _) if !last || rng.chance(0.3) => {
                    lid.place(scene, pose * at(Vec3::Y * (s.height - (lid.height - lid.plate))));
                    y += s.height + lid.plate;
                    top = y;
                }
                (_, Kind::Crate) if !last => y += s.height,
                _ => {
                    if rng.chance(0.65) {
                        stock.container(&s, pose, rng);
                    }
                    break;
                }
            }
            if y > 0.9 {
                break;
            }
        }
        tallest = tallest.max(top);
        let w = frame.transform_point3(Vec3::new(p.x, 0.0, p.y));
        let core = inscribed(s.half, base_yaw + turn);
        blockers.push(Aabb { min: w - Vec3::new(core.x, 0.0, core.y), max: w + Vec3::new(core.x, top, core.y) });
    }

    if let (Some(lid), false) = (&target.lid, lid_used)
        && base != Base::Conveyor
        && rng.chance(0.6)
    {
        blockers.extend(place_lid(scene, lid, &shape, frame, pos, lift, yaw, &mut layout, rng));
    }
    let (mut fills, _) = stock.finish(scene)?;

    let target_floor = Vec3::new(pos.x, lift + shape.floor, pos.y);
    let mut lamp = None;
    match base {
        Base::Floor => {}
        Base::Table => fixtures::table(scene, assets, &mut kit, &pal, floor_frame, footprint * 2.0, surface, rng)?,
        Base::Pallet => fixtures::pallet(scene, &mut kit, floor_frame, area.y * 2.0, rng)?,
        Base::Conveyor => {
            let guides = kind == Kind::Tote && rng.chance(0.5);
            fixtures::conveyor(scene, &mut kit, frame, footprint.x * 2.0, area.y * 2.0, surface, guides, rng)?
        }
        Base::Cell => {
            let (posts, l) = fixtures::robot_cell(
                scene,
                assets,
                &mut kit,
                &pal,
                floor_frame,
                (area + Vec2::splat(0.03)) * 2.0,
                surface,
                0.22,
                target_floor + Vec3::Y * surface,
                shape.reach.max_element() + 0.12,
                rng,
            )?;
            blockers.extend(posts);
            lamp = l;
            if let Some((corner, envelope)) = arm {
                let c = frame.transform_point3(Vec3::new(corner.x, 0.0, corner.y));
                if catalog {
                    let to = pos - corner;
                    mounts.push(Mount::new(
                        frame * at(Vec3::new(corner.x, 0.0, corner.y)),
                        Role::Robot,
                        envelope,
                        0.95,
                        Some(to.x.atan2(to.y)),
                    ));
                    blockers.push(Aabb { min: c - Vec3::new(0.12, 0.0, 0.12), max: c + Vec3::new(0.12, 0.4, 0.12) });
                } else {
                    let turn = pos.x.signum() * rng.range(&(0.0..0.5));
                    fixtures::robot_arm(
                        scene,
                        &mut kit,
                        frame * at(Vec3::new(corner.x, 0.0, corner.y)) * Affine3A::from_rotation_y(turn),
                        rng,
                    )?;
                    blockers.push(Aabb { min: c - Vec3::new(0.07, 0.0, 0.07), max: c + Vec3::new(0.07, 0.3, 0.07) });
                }
            }
        }
    }

    let floor_half = shape.floor_half();
    let depth = shape.height - shape.floor;
    let rim = shape.inner_at(shape.height);
    let steep = if shape.solid { (depth / rim.min_element()).atan() * 0.85 } else { 0.0 };
    let world_yaw = base_yaw + yaw;
    let size = shape.half.max_element() * 2.0;
    let views = Views {
        azimuth: if against { -yaw - 1.25..-yaw + 1.25 } else { 0.0..TAU },
        elevation: 0.7f32.max(steep).min(1.3)..1.5,
        distance: (0.45 + 0.4 * size).max(0.5)..(0.8 + 0.9 * size).min(1.4),
        target_jitter: 0.04,
    };
    fills.push(Fill { support: Some(0), ..shape.fill(target_pose, rng.range(&(0.5..0.9))) });
    let support = Support {
        center: target_pose.transform_point3(Vec3::Y * shape.floor),
        yaw: world_yaw,
        half: floor_half - Vec2::splat(0.004),
        surface: floor_half,
        clearance: f32::INFINITY,
        obstacles: target.obstacles(target_pose),
        views,
    };

    let mut boxes = vec![
        Aabb { min: Vec3::new(-footprint.x, 0.0, -footprint.y), max: Vec3::new(footprint.x, surface, footprint.y) }.transform(&floor_frame),
    ];
    if base == Base::Cell {
        boxes[0] = Aabb { min: Vec3::new(-footprint.x, 0.0, -footprint.y), max: Vec3::new(footprint.x, 2.35, footprint.y) }
            .transform(&floor_frame);
    }
    boxes.extend(layout.taken.iter().map(|(c, h)| {
        Aabb { min: Vec3::new(c.x - h.x, 0.0, c.y - h.y), max: Vec3::new(c.x + h.x, tallest + 0.02, c.y + h.y) }.transform(&frame)
    }));
    let all = boxes.iter().fold(Aabb::EMPTY, |a, b| a.union(*b));
    let h = room.size * Vec3::new(0.5, 1.0, 0.5) - Vec3::new(0.06, 0.001, 0.06);
    let eps = Vec3::new(WALKWAY, 0.0, WALKWAY);
    let walkway = Aabb {
        min: (all.min - eps).max(Vec3::new(-h.x, 0.0, -h.z)).min(all.min),
        max: (all.max + eps).min(Vec3::new(h.x, all.max.y, h.z)).max(all.max),
    };
    boxes.push(walkway);
    room.reserve("bin stage", boxes, false);
    room.focus = support.center;
    if !against {
        room.stage_zone = None;
    }
    mounts.extend(kit.take_mounts());
    Ok(Plan { blockers, support, fills, mounts, steep, lamp })
}

#[allow(clippy::too_many_arguments)]
fn place_lid(
    scene: &mut Scene,
    lid: &containers::Lid,
    shape: &Shape,
    frame: Affine3A,
    pos: Vec2,
    lift: f32,
    yaw: f32,
    layout: &mut Layout,
    rng: &mut Rng,
) -> Option<Aabb> {
    let target = at(Vec3::new(pos.x, lift, pos.y)) * Affine3A::from_rotation_y(yaw);
    let beta = rng.range(&(0.15..0.35f32));
    let w = lid.half.y;
    if lift == 0.0 && 2.0 * w * beta.cos() > shape.height + 0.03 && rng.chance(0.6) {
        let rotation = Affine3A::from_rotation_x(FRAC_PI_2 - beta);
        let ty = w * beta.cos();
        let contact = Vec2::new(shape.reach.y, shape.height);
        let z_star = (ty - contact.y) / beta.cos();
        let tz = contact.x - z_star * beta.sin();
        let side = if rng.chance(0.5) { 0.0 } else { PI };
        let local = Affine3A::from_rotation_y(side) * at(Vec3::new(rng.range(&(-0.03..0.03)), ty, tz)) * rotation;
        let out = tz + w * beta.sin() + lid.height * beta.cos();
        let mid = Vec2::new(0.0, (shape.reach.y + out) * 0.5);
        let mid = Vec2::from_angle(-(yaw + side)).rotate(mid);
        let half = turned(Vec2::new(lid.half.x, (out - shape.reach.y) * 0.5), yaw + side);
        let center = pos + mid;
        let others = Layout { area: layout.area, overhang: layout.overhang, taken: layout.taken[1..].to_vec() };
        if others.fits(center, half) {
            lid.place(scene, frame * target * local);
            layout.taken.push((center, half));
            let core = inscribed(Vec2::new(lid.half.x, (out - shape.reach.y) * 0.5), yaw_of(frame) + yaw + side);
            let c = frame.transform_point3(Vec3::new(center.x, 0.0, center.y));
            return Some(Aabb { min: c - Vec3::new(core.x, 0.0, core.y), max: c + Vec3::new(core.x, 2.0 * w * beta.cos(), core.y) });
        }
    }
    let flip = rng.chance(0.3);
    let turn = yaw + rng.range(&(-0.2..0.2));
    let half = turned(lid.half, turn) + Vec2::splat(0.01);
    if let Some(p) = layout.beside(half, rng.range(&(0.01..0.1)), false, rng) {
        let pose = if flip { at(Vec3::Y * lid.height) * Affine3A::from_rotation_x(PI) } else { Affine3A::IDENTITY };
        lid.place(scene, frame * at(Vec3::new(p.x, 0.0, p.y)) * Affine3A::from_rotation_y(turn) * pose);
        layout.taken.push((p, half));
    }
    None
}

impl Stage for Bin {
    fn name(&self) -> &str {
        "bin"
    }

    fn supports(&self) -> &[Support] {
        &self.supports
    }

    fn camera_space(&self) -> &CameraSpace {
        &self.space
    }

    fn bright_spots(&self) -> &[Vec3] {
        &self.room.bright
    }

    fn fills(&self) -> &[Fill] {
        &self.fills
    }

    fn mounts(&self) -> &[Mount] {
        &self.mounts
    }

    fn randomize(&mut self, scene: &mut Scene, assets: &mut StageAssets, rng: &mut Rng) -> Result<Lighting> {
        self.room.randomize_light(scene, assets, rng)?;
        if let Some(lamp) = &self.lamp {
            let e = if rng.chance(0.7) { rng.log_range(&(2.0..30.0)) } else { 0.0 };
            lamp.set(scene, e, rng.range(&(4500.0..6500.0)));
        }
        let low: f32 = if rng.chance(0.3) { 0.45 } else { 0.7 };
        self.supports[0].views.elevation = low.max(self.steep).min(1.3)..1.5;
        Ok(Lighting { exposure: None })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn builds_with_supports_inside_the_camera_space_and_furniture_around() {
        let mut assets = crate::stages::room::tests::no_assets();
        let intrinsics = rrender::Camera::look_at(Vec3::Z, Vec3::ZERO, Vec3::Y, 0.75, 64, 48);
        let mut missed = 0;
        for seed in 0..20 {
            let mut scene = Scene::new();
            let mut rng = Rng::new(seed);
            let start = std::time::Instant::now();
            let mut stage = build_bin(&mut scene, &mut assets, &mut rng).unwrap();
            eprintln!("seed {seed}: built in {:.2} s", start.elapsed().as_secs_f32());
            crate::stages::room::tests::check_room(&stage.room, seed);
            stage.randomize(&mut scene, &mut assets, &mut rng).unwrap();
            let triangles: usize = scene.meshes().map(|m| m.triangle_count()).sum::<usize>() - stage.room.triangles;
            assert!(triangles < 500_000, "seed {seed}: {triangles} triangles");
            let space = stage.camera_space();
            for s in stage.supports() {
                assert!(s.area() > 0.0, "seed {seed}: empty support");
                let inside = s.center.cmpge(space.bounds.min).all() && s.center.cmple(space.bounds.max).all();
                assert!(inside, "seed {seed}: support at {} outside {:?}", s.center, space.bounds);
                assert!(
                    space.blockers.iter().all(|b| !(s.center.cmpge(b.min).all() && s.center.cmple(b.max).all())),
                    "seed {seed}: support in a blocker"
                );
                let views = (0..10).filter(|_| crate::stage::sample_view(s, space, &intrinsics, &mut rng).is_some()).count();
                missed += 10 - views;
            }
        }
        assert!(missed <= 10, "{missed} of 200 views found no camera");
    }

    #[cfg(feature = "physics")]
    #[test]
    fn dropped_boxes_stay_inside_the_bin() {
        let drop = crate::stages::BoxDrop {
            size: Vec3::new(0.06, 0.04, 0.05),
            boxes: 6,
            seeds: &[3, 8, 13],
            min_kept: 3,
            randomize: false,
            every_support: false,
        };
        drop.check(build, |support, p| {
            let rim = support.surface + Vec2::splat(0.035);
            p.x.abs() < rim.x && p.z.abs() < rim.y && p.y > -0.01
        });
    }
}
