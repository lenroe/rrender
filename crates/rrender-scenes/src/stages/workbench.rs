use std::f32::consts::{FRAC_PI_2, TAU};

use crate::stage::{
    CablePort, Cabling, CameraSpace, Fill, FitKind, Lighting, Mount, Packing, PortKind, Role, Stage, StageAssets, Support, Views,
};
use glam::{Affine3A, Vec2, Vec3};
use rrender::Result;
use rrender::scene::{MaterialId, Scene};
use rrender_model::{Aabb, Material, Rng};

use super::fits;
use super::hall::{Hall, Look, Request};
use crate::parts::containers::{self, Container, Kind};
use crate::parts::desk;
use crate::parts::fixtures::Stock;
use crate::parts::place::{Boxes, at, obstacle, world_boxes, yaw_of};
use crate::parts::shapes::{At, Kit};
use crate::parts::workbench::{self as wb, Back, Bench, BenchLook, Frame};

const FRONT: f32 = 1.0;

pub struct Workbench {
    hall: Hall,
    space: CameraSpace,
    supports: Vec<Support>,
    spots: Vec<Spot>,
    fills: Vec<Fill>,
    mounts: Vec<Mount>,
    cabling: Cabling,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Spot {
    Top,
    Tray,
    Box,
    Cart,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Mode {
    Operator,
    Overhead,
    Close,
}

pub fn build(scene: &mut Scene, assets: &mut StageAssets, rng: &mut Rng) -> Result<Box<dyn Stage>> {
    Ok(Box::new(build_workbench(scene, assets, rng)?))
}

struct Row {
    benches: Vec<(f32, f32)>,
    main: usize,
    depth: f32,
    height: f32,
    cart: Option<(f32, Vec3)>,
    length: f32,
}

impl Row {
    fn new(rng: &mut Rng) -> Self {
        let n = rng.weighted(&[(1usize, 0.35), (2, 0.4), (3, 0.25)]);
        let widths: Vec<f32> = (0..n).map(|_| rng.range(&(1.2..2.0))).collect();
        let cart = rng.chance(0.5).then(|| Vec3::new(rng.range(&(0.6..0.9)), rng.range(&(0.8..1.0)), rng.range(&(0.45..0.6))));
        let (main, cart_left) = match cart {
            Some(_) if n == 1 => (0, rng.chance(0.5)),
            Some(_) => {
                let left = rng.chance(0.5);
                (if left { 0 } else { n - 1 }, left)
            }
            None => (rng.below(n), false),
        };
        let gap = if rng.chance(0.5) { 0.0 } else { rng.range(&(0.05..0.4)) };
        let cart_gap = rng.range(&(0.1..0.3));
        let mut x = 0.0;
        let mut cart_at = None;
        if let (Some(c), true) = (cart, cart_left) {
            cart_at = Some((x + c.x * 0.5 + 0.08, c));
            x += c.x + 0.16 + cart_gap;
        }
        let mut benches = Vec::new();
        for (k, &w) in widths.iter().enumerate() {
            benches.push((x + w * 0.5, w));
            x += w + if k + 1 < n { gap } else { 0.0 };
        }
        if let (Some(c), false) = (cart, cart_left) {
            x += cart_gap;
            cart_at = Some((x + c.x * 0.5 + 0.08, c));
            x += c.x + 0.16;
        }
        let mid = x * 0.5;
        for b in &mut benches {
            b.0 -= mid;
        }
        Self {
            benches,
            main,
            depth: rng.range(&(0.65..0.9)),
            height: rng.range(&(0.76..1.0)),
            cart: cart_at.map(|(cx, c)| (cx - mid, c)),
            length: x,
        }
    }
}

struct Plan {
    supports: Vec<(Support, Spot)>,
    fills: Vec<Fill>,
    mounts: Vec<Mount>,
    blockers: Vec<Aabb>,
    bounds: Aabb,
    ports: Vec<CablePort>,
    floor_boxes: Vec<Aabb>,
}

fn build_workbench(scene: &mut Scene, assets: &mut StageAssets, rng: &mut Rng) -> Result<Workbench> {
    let look = rng.weighted(&[(Look::Assembly, 0.55), (Look::MachineShop, 0.35), (Look::Logistics, 0.1)]);
    let row = Row::new(rng);
    let half = Vec2::new(row.length * 0.5 + 0.1, (row.depth + FRONT) * 0.5);
    let mut plan = None;
    let hall = Hall::build_with(scene, assets, rng, Request { half, wall: None, look: Some(look) }, |hall, scene, assets, rng| {
        plan = Some(lay_out(hall, scene, assets, &row, rng)?);
        Ok(())
    })?;
    let plan = plan.expect("laid out in the shell");
    let mut space = hall.space.clone();
    space.blockers.extend(plan.blockers);
    space.bounds = Aabb { min: space.bounds.min.max(plan.bounds.min), max: space.bounds.max.min(plan.bounds.max) };
    let (supports, spots) = plan.supports.into_iter().unzip();
    let mounts = plan.mounts.into_iter().chain(hall.mounts.iter().copied()).collect();
    let cabling = hall.cabling(plan.ports, plan.floor_boxes);
    Ok(Workbench { hall, space, supports, spots, fills: plan.fills, mounts, cabling })
}

fn lens(scene: &mut Scene) -> MaterialId {
    scene.add_material(Material { base_color: Vec3::splat(0.9), ..Material::emissive(Vec3::ONE, 0.0) })
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Anchor {
    Back,
    Edge,
    Any,
}

struct Top {
    x: (f32, f32),
    z: (f32, f32),
    y: f32,
    taken: Vec<(Vec2, Vec2)>,
    boxes: Boxes,
    wall: f32,
}

impl Top {
    fn find(&mut self, lo: Vec2, hi: Vec2, anchor: Anchor, rng: &mut Rng) -> Option<Vec2> {
        let (x0, x1) = (self.x.0 - lo.x, self.x.1 - hi.x);
        if x1 < x0 {
            return None;
        }
        for _ in 0..24 {
            let x = rng.range(&(x0..x1 + 1e-4));
            let z = match anchor {
                Anchor::Back => self.z.0 - lo.y + rng.range(&(0.0..0.03)),
                Anchor::Edge => self.z.1,
                Anchor::Any => rng.range(&(self.z.0 - lo.y..(self.z.1 - hi.y).max(self.z.0 - lo.y) + 1e-4)),
            };
            let (a, b) = (Vec2::new(x, z) + lo, Vec2::new(x, z) + hi);
            let inside = a.y >= self.z.0 - 1e-4 && (b.y <= self.z.1 + 1e-4 || anchor == Anchor::Edge);
            if inside && self.taken.iter().all(|(c, d)| b.x <= c.x || a.x >= d.x || b.y <= c.y || a.y >= d.y) {
                self.taken.push((a - Vec2::splat(0.015), b + Vec2::splat(0.015)));
                return Some(Vec2::new(x, z));
            }
        }
        None
    }

    fn put(
        &mut self,
        kit: &mut Kit,
        pose: Affine3A,
        anchor: Anchor,
        rng: &mut Rng,
        draw: impl FnOnce(&mut At, &mut Rng) -> Result<Boxes>,
    ) -> Result<Option<Vec3>> {
        let mut own = Kit::new();
        let boxes = draw(&mut own.at(Affine3A::IDENTITY), rng)?;
        let (lo, hi) = boxes.iter().fold((Vec3::MAX, Vec3::MIN), |(lo, hi), (a, b)| (lo.min(*a), hi.max(*b)));
        let Some(p) = self.find(Vec2::new(lo.x, lo.z), Vec2::new(hi.x, hi.z), anchor, rng) else { return Ok(None) };
        let p = Vec3::new(p.x, self.y, p.y);
        kit.absorb_at(own, pose * at(p));
        self.boxes.extend(boxes.iter().map(|&(a, b)| (a + p, b + p)));
        Ok(Some(p))
    }

    #[allow(clippy::too_many_arguments)]
    fn mount(
        &mut self,
        mounts: &mut Vec<Mount>,
        pose: Affine3A,
        role: Role,
        half: Vec2,
        height: f32,
        anchor: Anchor,
        rng: &mut Rng,
    ) -> bool {
        let (lo, hi) = match anchor {
            Anchor::Edge => (Vec2::new(-half.x, 0.02 - 2.0 * half.y), Vec2::new(half.x, 0.02)),
            _ => (-half, half),
        };
        let Some(p) = self.find(lo, hi, anchor, rng) else { return false };
        let c = Vec3::new(p.x, self.y, p.y + (lo.y + hi.y) * 0.5);
        mounts.push(Mount::new(pose * at(c), role, half, height, Some(0.0)));
        self.boxes.push((c - Vec3::new(half.x, 0.0, half.y), c + Vec3::new(half.x, height, half.y)));
        true
    }
}

fn hanging_box_size(rng: &mut Rng) -> Vec3 {
    loop {
        let s = containers::size(Kind::PartsBox, rng);
        if s.x < 0.4 {
            return s;
        }
    }
}

fn container_support(design: &Container, pose: Affine3A, floor: f32, extra: &Boxes) -> Support {
    let half = design.shape.floor_half();
    let mut obstacles = design.obstacles(pose);
    obstacles.extend(extra.iter().map(|&(lo, hi)| {
        let (p, h) = obstacle(lo, hi);
        (pose * p, h)
    }));
    Support {
        center: pose.transform_point3(Vec3::Y * floor),
        yaw: yaw_of(pose),
        half: half - Vec2::splat(0.004),
        surface: half,
        clearance: f32::INFINITY,
        obstacles,
        views: Views::default(),
    }
}

fn lay_out(hall: &mut Hall, scene: &mut Scene, assets: &mut StageAssets, row: &Row, rng: &mut Rng) -> Result<Plan> {
    let zone = hall.zone;
    let half = hall.zone_half;
    let shop = hall.shop.clone();
    let pal = hall.palette.clone();
    let frame = match hall.look {
        Look::Assembly => rng.weighted(&[(Frame::Profile, 0.6), (Frame::Steel, 0.3), (Frame::Wood, 0.1)]),
        Look::MachineShop => rng.weighted(&[(Frame::Profile, 0.25), (Frame::Steel, 0.5), (Frame::Wood, 0.25)]),
        Look::Logistics => rng.weighted(&[(Frame::Profile, 0.4), (Frame::Steel, 0.3), (Frame::Wood, 0.3)]),
    };
    let look = BenchLook::new(scene, assets, &mut hall.supplies, &shop, frame, rng)?;
    let mut kit = Kit::new();
    let mut stock = Stock::new(scene, &mut hall.supplies, rng)?;
    let mut plan = Plan {
        supports: Vec::new(),
        fills: Vec::new(),
        mounts: Vec::new(),
        blockers: Vec::new(),
        bounds: Aabb::EMPTY,
        ports: Vec::new(),
        floor_boxes: Vec::new(),
    };
    let designs: Vec<Container> = (0..2 + rng.below(2))
        .map(|_| {
            let size = hanging_box_size(rng);
            containers::make(scene, &mut hall.supplies, Kind::PartsBox, size, rng)
        })
        .collect::<Result<_>>()?;
    let mat = rng
        .chance(match frame {
            Frame::Profile => 0.6,
            Frame::Steel => 0.3,
            Frame::Wood => 0.1,
        })
        .then(|| wb::esd_material(scene, rng));
    let bz = -half.y + 0.02 + row.depth * 0.5;
    let mut focus = zone.transform_point3(Vec3::new(0.0, row.height, bz));
    let mut f =
        Furnish { hall: &mut *hall, scene: &mut *scene, kit: &mut kit, stock: &mut stock, designs: &designs, mat, mounts: Vec::new() };
    for (i, &(x, w)) in row.benches.iter().enumerate() {
        let pose = zone * at(Vec3::new(x, 0.0, bz));
        let size = Vec3::new(w, row.height, row.depth);
        let glow = lens(f.scene);
        let bench = wb::bench(&mut f.kit.at(pose), &shop, &f.hall.supplies, &look, glow, rng, size);
        plan.blockers.extend(world_boxes(pose, &bench.blockers));
        f.hall.lamps.extend(bench.lamp.clone().map(|l| l.moved(pose)));
        let back = |x: f32| pose.transform_point3(Vec3::new(x, size.y + 0.03, -size.z * 0.5 + 0.5 * bench.back_strip));
        plan.ports.push(CablePort::new(PortKind::Duct, back(-0.5 * w + 0.05), back(0.5 * w - 0.05), pose.transform_vector3(Vec3::NEG_Z)));
        plan.floor_boxes
            .extend(world_boxes(pose, &vec![(Vec3::new(-0.5 * w, 0.0, -0.5 * size.z), Vec3::new(0.5 * w, size.y, 0.5 * size.z))]));
        let main = i == row.main;
        let (hanging, reach) = hang_boxes(&mut f, &bench, pose, main, rng);
        if let (Some((y0, y1)), Back::Perforated | Back::Pegboard | Back::Board) = (bench.wall, look.back) {
            let low = bench.rows.iter().fold(y0.max(bench.top + 0.3), |m, &r| m.max(r + 0.04));
            if y1 - low > 0.25 {
                wb::tools_on_wall(&mut f.kit.at(pose), &shop, rng, bench.span, (low, y1), bench.face);
            }
        }
        if let Some((sy, depth)) = bench.shelf {
            let shelf = pose * at(Vec3::new(0.0, sy + 0.02, -size.z * 0.5 + depth * 0.5));
            wb::shelf_things(&mut f.kit.at(shelf), &shop, &pal, rng, (-w * 0.5 + 0.05, w * 0.5 - 0.05), 0.35, depth - 0.02);
        }
        let mut top = Top {
            x: (-w * 0.5 + 0.02, w * 0.5 - 0.02),
            z: (-size.z * 0.5 + bench.back_strip + 0.005, size.z * 0.5 - 0.01),
            y: size.y,
            taken: Vec::new(),
            boxes: Vec::new(),
            wall: reach.max(if bench.wall.is_some() { 0.04 } else { 0.0 }),
        };
        if main {
            focus = furnish_main(&mut f, &mut plan, &mut top, &look, &bench, hanging, pose, size, rng)?;
        } else {
            furnish_other(&mut f, &mut top, &look, &bench, pose, rng)?;
            plan.blockers.extend(world_boxes(pose, &top.boxes));
            if rng.chance(0.35) {
                let p = pose * at(Vec3::new(rng.range(&(-0.3..0.3)) * w, 0.0, size.z * 0.5 + rng.range(&(0.25..0.45))));
                let b = wb::stool(&mut f.kit.at(p), &shop, rng);
                plan.blockers.extend(world_boxes(p, &b));
            }
        }
    }
    if let Some((x, size)) = row.cart {
        cart(&mut f, &mut plan, &look, zone * at(Vec3::new(x, 0.0, -half.y + 0.02 + size.z * 0.5)), size, rng)?;
    }
    plan.mounts = std::mem::take(&mut f.mounts);
    if rng.chance(0.5) {
        let (x, w) = row.benches[row.main];
        let size = Vec2::new(w * rng.range(&(0.6..0.9)), rng.range(&(0.6..0.9)));
        let z = bz + row.depth * 0.5 + 0.05 + size.y * 0.5;
        wb::floor_mat(&mut f.kit.at(zone * at(Vec3::new(x + rng.range(&(-0.1..0.1)), 0.0, z))), &shop, size);
    }
    let (fills, triangles) = stock.finish(scene)?;
    hall.triangles += triangles;
    plan.fills = fills;
    hall.triangles += kit.build(scene, "workbench")?;
    let zone_box = Aabb { min: Vec3::new(-half.x, 0.0, -half.y), max: Vec3::new(half.x, 2.7, half.y) }.transform(&zone);
    hall.reserve("workbench", vec![zone_box], false);
    hall.focus = focus;
    plan.bounds =
        Aabb { min: Vec3::new(-half.x - 0.6, 0.25, -half.y + 0.05), max: Vec3::new(half.x + 0.6, 2.4, half.y + 1.2) }.transform(&zone);
    plan.blockers.retain(|b| plan.supports.iter().all(|(s, _)| !(s.center.cmpge(b.min).all() && s.center.cmple(b.max).all())));
    Ok(plan)
}

fn hang_boxes(f: &mut Furnish, bench: &Bench, pose: Affine3A, main: bool, rng: &mut Rng) -> (Vec<(usize, Affine3A)>, f32) {
    let designs = f.designs;
    let mut rows = bench.rows.clone();
    rows.sort_by(|a, b| b.total_cmp(a));
    let mut out = Vec::new();
    let (mut below, mut reach) = (f32::INFINITY, 0.0f32);
    for y in rows {
        if y > below || !rng.chance(0.65) {
            continue;
        }
        let d = rng.below(designs.len());
        let shape = designs[d].shape;
        let (depth, width, height) = (2.0 * shape.reach.x, 2.0 * shape.reach.y, shape.height);
        if y - height < bench.top + 0.3 {
            continue;
        }
        let gap = rng.range(&(0.004..0.03));
        reach = reach.max(depth + 0.012);
        let mut x = bench.span.0 + 0.01;
        while x + width < bench.span.1 - 0.01 {
            if rng.chance(0.9) {
                let local = at(Vec3::new(x + width * 0.5, y - height - 0.004, bench.face + 0.012 + depth * 0.5))
                    * Affine3A::from_rotation_y(-FRAC_PI_2);
                let p = pose * local;
                designs[d].place(f.scene, p);
                if main && rng.chance(0.7) {
                    out.push((d, p));
                } else if rng.chance(0.5) {
                    f.stock.container(&shape, p, rng);
                }
            }
            x += width + gap;
        }
        below = y - height - 0.01;
    }
    (out, reach)
}

struct Furnish<'a> {
    hall: &'a mut Hall,
    scene: &'a mut Scene,
    kit: &'a mut Kit,
    stock: &'a mut Stock,
    designs: &'a [Container],
    mat: Option<MaterialId>,
    mounts: Vec<Mount>,
}

const LARGE: [Vec2; 2] = [Vec2::new(0.36, 0.3), Vec2::new(0.28, 0.22)];
const LARGE_HEIGHT: f32 = 0.75;

fn large_at_back(f: &mut Furnish, top: &mut Top, bench: &Bench, pose: Affine3A, rng: &mut Rng) -> bool {
    let over = [bench.crossbar, bench.shelf.map(|s| s.0), bench.lamp.as_ref().map(|l| l.position.y)];
    let height = over.into_iter().flatten().fold(LARGE_HEIGHT, |h, y| h.min(y - top.y - 0.03));
    if height < 0.35 {
        return false;
    }
    let z0 = top.z.0;
    top.z.0 += top.wall;
    let found = LARGE.iter().any(|&half| top.mount(&mut f.mounts, pose, Role::Large, half, height, Anchor::Back, rng));
    top.z.0 = z0;
    found
}

fn things_on_top(f: &mut Furnish, top: &mut Top, look: &BenchLook, pose: Affine3A, rng: &mut Rng) -> Result<()> {
    let shop = f.hall.shop.clone();
    let pal = f.hall.palette.clone();
    let scene = &mut *f.scene;
    if rng.chance(if look.frame == Frame::Profile { 0.25 } else { 0.55 }) {
        top.mount(&mut f.mounts, pose, Role::Vise, Vec2::new(0.14, 0.26), 0.35, Anchor::Edge, rng);
    }
    if rng.chance(0.35) {
        let screen = Vec3::new(rng.range(&(-0.12..0.12)), rng.range(&(0.32..0.5)), top.wall + rng.range(&(0.06..0.12)));
        let width = rng.range(&(0.4..0.55));
        let placed = top.put(f.kit, pose, Anchor::Back, rng, |a, rng| wb::monitor_arm(a, scene, &shop, rng, screen, width))?;
        if placed.is_some() && rng.chance(0.6) {
            top.put(f.kit, pose, Anchor::Any, rng, |a, rng| Ok(desk::keyboard(a, &pal, rng)))?;
        }
    }
    if rng.chance(0.4) {
        top.put(f.kit, pose, Anchor::Back, rng, |a, rng| Ok(wb::screwdriver_stand(a, &shop, rng)))?;
    }
    if rng.chance(0.3) {
        let anchor = if rng.chance(0.6) { Anchor::Back } else { Anchor::Any };
        top.put(f.kit, pose, anchor, rng, |a, rng| Ok(wb::label_printer(a, &shop, rng)))?;
    }
    if rng.chance(0.45) {
        top.put(f.kit, pose, Anchor::Back, rng, |a, rng| wb::instruction_stand(a, scene, &pal, &shop, rng))?;
    }
    if rng.chance(0.4) {
        top.put(f.kit, pose, Anchor::Any, rng, |a, rng| desk::papers(a, scene, &pal, rng))?;
    }
    if rng.chance(0.15) {
        let m = *rng.choose(&[shop.red, shop.accent, shop.black, shop.blue]);
        let size = Vec3::new(rng.range(&(0.35..0.5)), rng.range(&(0.15..0.24)), rng.range(&(0.18..0.25)));
        top.put(f.kit, pose, Anchor::Any, rng, |a, _| {
            crate::parts::props::toolbox(a, m, shop.black, size);
            Ok(vec![(Vec3::new(-size.x * 0.5, 0.0, -size.z * 0.5), Vec3::new(size.x * 0.5, size.y + 0.04, size.z * 0.5))])
        })?;
    }
    if rng.chance(if look.back == Back::Louvre { 0.15 } else { 0.4 }) {
        let d = rng.below(f.designs.len());
        let design = &f.designs[d];
        let (depth, width) = (2.0 * design.shape.reach.x, 2.0 * design.shape.reach.y);
        let n = 2 + rng.below(4);
        let gap = rng.range(&(0.0..0.01));
        let len = n as f32 * (width + gap);
        if let Some(p) = top.find(Vec2::new(-len * 0.5, -depth * 0.5), Vec2::new(len * 0.5, depth * 0.5), Anchor::Back, rng) {
            for k in 0..n {
                let x = p.x - len * 0.5 + (k as f32 + 0.5) * (width + gap);
                let local = at(Vec3::new(x, top.y, p.y)) * Affine3A::from_rotation_y(-FRAC_PI_2);
                design.place(f.scene, pose * local);
                if rng.chance(0.5) {
                    f.stock.container(&design.shape, pose * local, rng);
                }
            }
            let lo = Vec3::new(p.x - len * 0.5, top.y, p.y - depth * 0.5);
            top.boxes.push((lo, lo + Vec3::new(len, design.shape.height, depth)));
        }
    }
    Ok(())
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Insert {
    Plain,
    Divided,
    Foam([u16; 4]),
    Drawn(bool),
}

fn kit_tray(f: &mut Furnish, insert: usize, fit: Vec2, rng: &mut Rng) -> Result<Option<(Container, Insert)>> {
    let within = |l: u16, w: u16| fits::mm(l) + 0.03 <= fit.x && fits::mm(w) + 0.03 <= fit.y;
    let catalog = !f.hall.supplies.fits(FitKind::PartsBin).is_empty();
    match insert {
        1 if catalog => {
            let trays: Vec<[u16; 4]> =
                f.hall.supplies.fits(FitKind::PartsBin).into_iter().filter(|&s| fits::is_tray(s) && within(s[0], s[2])).collect();
            if !trays.is_empty() {
                return Ok(Some((f.hall.supplies.catalog_bin(*rng.choose(&trays)), Insert::Divided)));
            }
        }
        2 if catalog => {
            let foams = f.hall.supplies.fits(FitKind::FoamInsert);
            let pairs: Vec<([u16; 3], [u16; 4])> = super::industrial::TRAYS
                .iter()
                .filter(|t| within(t[0], t[1]))
                .filter_map(|&t| {
                    let (size, height) = fits::foam_for_tray(t);
                    foams.iter().find(|s| s[..3] == [size[0], size[1], height]).map(|&s| (t, s))
                })
                .collect();
            if !pairs.is_empty() {
                let (t, foam) = *rng.choose(&pairs);
                let size = Vec3::new(fits::mm(t[0]), fits::mm(t[2]), fits::mm(t[1]));
                let tray = containers::make(f.scene, &mut f.hall.supplies, Kind::Tray, size, rng)?;
                if tray.mount.is_some() {
                    return Ok(Some((tray, Insert::Foam(foam))));
                }
            }
        }
        1 | 2 => return Ok(tray_that_fits(f, Kind::Tray, fit, rng)?.map(|t| (t, Insert::Drawn(insert == 2)))),
        _ => {}
    }
    Ok(tray_that_fits(f, Kind::Tray, fit, rng)?.map(|t| (t, Insert::Plain)))
}

fn tray_that_fits(f: &mut Furnish, kind: Kind, fit: Vec2, rng: &mut Rng) -> Result<Option<Container>> {
    for _ in 0..4 {
        let size = containers::size(kind, rng);
        if size.x + 0.03 <= fit.x && size.z + 0.03 <= fit.y {
            return containers::make(f.scene, &mut f.hall.supplies, kind, size, rng).map(Some);
        }
    }
    Ok(None)
}

fn furnish_other(f: &mut Furnish, top: &mut Top, look: &BenchLook, bench: &Bench, pose: Affine3A, rng: &mut Rng) -> Result<()> {
    if let Some(m) = f.mat.filter(|_| rng.chance(0.7)) {
        let t = rng.range(&(0.002..0.004));
        let (c, s) = (Vec2::new(top.x.0 + top.x.1, top.z.0 + top.z.1) * 0.5, Vec2::new(top.x.1 - top.x.0, top.z.1 - top.z.0));
        wb::esd_mat(&mut f.kit.at(pose * at(Vec3::new(c.x, top.y, c.y))), &f.hall.shop.clone(), m, s, t);
        top.y += t;
    }
    if rng.chance(0.6) {
        large_at_back(f, top, bench, pose, rng);
    }
    if rng.chance(0.5)
        && let Some(tray) = tray_that_fits(f, Kind::Tray, Vec2::new(top.x.1 - top.x.0, top.z.1 - top.z.0), rng)?
    {
        let reach = tray.shape.reach;
        if let Some(p) = top.find(-reach, reach, Anchor::Any, rng) {
            let local = at(Vec3::new(p.x, top.y, p.y)) * Affine3A::from_rotation_y(rng.range(&(-0.05..0.05)));
            tray.place(f.scene, pose * local);
            f.stock.container(&tray.shape, pose * local, rng);
            top.boxes
                .push((Vec3::new(p.x - reach.x, top.y, p.y - reach.y), Vec3::new(p.x + reach.x, top.y + tray.shape.height, p.y + reach.y)));
        }
    }
    things_on_top(f, top, look, pose, rng)
}

#[allow(clippy::too_many_arguments)]
fn furnish_main(
    f: &mut Furnish,
    plan: &mut Plan,
    top: &mut Top,
    look: &BenchLook,
    bench: &Bench,
    hanging: Vec<(usize, Affine3A)>,
    pose: Affine3A,
    size: Vec3,
    rng: &mut Rng,
) -> Result<Vec3> {
    let shop = f.hall.shop.clone();
    let (hx, hz) = (size.x * 0.5, size.z * 0.5);
    let free = top.z.1 - top.z.0;
    let ww = rng.range(&(0.35..0.65)).min(size.x - 0.45);
    let wd = rng.range(&(0.26..0.4)).min(free - 0.1);
    let wx = (rng.f32() + rng.f32() - 1.0) * (hx - ww * 0.5 - 0.05).max(0.0);
    let wz = top.z.1 - 0.02 - rng.range(&(0.0..0.06)).min((free - wd - 0.04).max(0.0)) - wd * 0.5;
    let mut area_y = top.y;
    if let Some(m) = f.mat {
        let t = rng.range(&(0.002..0.004));
        if rng.chance(0.5) {
            let (c, s) = (Vec2::new(top.x.0 + top.x.1, top.z.0 + top.z.1) * 0.5, Vec2::new(top.x.1 - top.x.0, top.z.1 - top.z.0));
            wb::esd_mat(&mut f.kit.at(pose * at(Vec3::new(c.x, top.y, c.y))), &shop, m, s, t);
            top.y += t;
        } else {
            let s = Vec2::new(ww + rng.range(&(0.06..0.2)), wd + rng.range(&(0.04..0.1))).min(Vec2::new(top.x.1 - top.x.0, free));
            let c = Vec2::new(wx.clamp(top.x.0 + s.x * 0.5, top.x.1 - s.x * 0.5), wz.clamp(top.z.0 + s.y * 0.5, top.z.1 - s.y * 0.5));
            wb::esd_mat(&mut f.kit.at(pose * at(Vec3::new(c.x, top.y, c.y))), &shop, m, s, t);
            top.taken.push((c - s * 0.5 - Vec2::splat(0.01), c + s * 0.5 + Vec2::splat(0.01)));
        }
        area_y += t;
    }
    top.taken.push((Vec2::new(wx - ww * 0.5 - 0.02, wz - wd * 0.5 - 0.02), Vec2::new(wx + ww * 0.5 + 0.02, top.z.1 + 0.02)));

    let in_area = rng.chance(0.3);
    let mut area_tray = None;
    if in_area || rng.chance(0.6) {
        let fit = if in_area { Vec2::new(ww + 0.12, wd + 0.12) } else { Vec2::new(0.62, free) };
        if let Some((tray, insert)) = kit_tray(f, rng.below(3), fit, rng)? {
            let reach = tray.shape.reach;
            let spot = if in_area { Some(Vec2::new(wx, wz)) } else { top.find(-reach, reach, Anchor::Any, rng) };
            if let Some(p) = spot {
                let y = if in_area { area_y } else { top.y };
                let local = at(Vec3::new(p.x, y, p.y)) * Affine3A::from_rotation_y(rng.range(&(-0.04..0.04)));
                let tray_pose = pose * local;
                tray.place(f.scene, tray_pose);
                let (walls, floor) = match insert {
                    Insert::Plain | Insert::Divided => (Vec::new(), tray.shape.floor),
                    Insert::Foam(foam) => {
                        let at_floor = Vec3::Y * tray.shape.floor;
                        let size = Vec2::new(fits::mm(foam[0]), fits::mm(foam[1]));
                        let height = fits::mm(foam[2]);
                        let half = size * 0.5 + Vec2::splat(0.002);
                        f.hall.supplies.place(FitKind::FoamInsert, foam, tray_pose * at(at_floor), half, height + 0.002, Some(0.0));
                        let walls = fits::foam_walls(foam).into_iter().map(|(lo, hi)| (lo + at_floor, hi + at_floor)).collect();
                        (walls, tray.shape.floor + fits::FOAM_FLOOR)
                    }
                    Insert::Drawn(foam) => {
                        let cells = (2 + rng.below(3), 1 + rng.below(3));
                        let (m, foam) = if !foam {
                            let plain = Vec3::splat(rng.range(&(0.1..0.5)));
                            let m =
                                tray.parts.first().map_or_else(|| f.hall.supplies.plastic_material(f.scene, plain, rng), |p| Ok(p.1))?;
                            (m, None)
                        } else {
                            let c = *rng.choose(&[
                                Vec3::splat(0.04),
                                Vec3::splat(0.15),
                                Vec3::new(0.03, 0.08, 0.3),
                                Vec3::new(0.7, 0.45, 0.02),
                                Vec3::new(0.45, 0.04, 0.03),
                            ]);
                            let m = f.scene.add_material(Material::plastic(c, rng.range(&(0.8..0.95))));
                            (m, Some(rng.range(&(0.0..0.015))))
                        };
                        wb::insert(&mut f.kit.at(tray_pose), m, &tray.shape, cells, foam)
                    }
                };
                if in_area {
                    area_tray = Some((plan.supports.len(), floor));
                } else if insert == Insert::Plain {
                    let fill = tray.shape.fill(tray_pose, rng.range(&(0.3..0.85)));
                    f.stock.fills.push(Fill { support: Some(plan.supports.len()), ..fill });
                }
                plan.supports.push((container_support(&tray, tray_pose, floor, &walls), Spot::Tray));
                top.boxes
                    .push((Vec3::new(p.x - reach.x, y, p.y - reach.y), Vec3::new(p.x + reach.x, y + tray.shape.height, p.y + reach.y)));
            }
        }
    }

    let mut hanging = hanging;
    rng.shuffle(&mut hanging);
    for (k, &(d, p)) in hanging.iter().enumerate() {
        let shape = &f.designs[d].shape;
        if k < 2 {
            let fill = shape.fill(p, rng.range(&(0.3..0.85)));
            f.stock.fills.push(Fill { support: Some(plan.supports.len()), ..fill });
            plan.supports.push((container_support(&f.designs[d], p, shape.floor, &Vec::new()), Spot::Box));
        } else if rng.chance(0.5) {
            f.stock.container(shape, p, rng);
        }
    }

    let area = Vec3::new(wx, area_y, wz);
    let mut clearance = f32::INFINITY;
    let over = |boxes: &Boxes, at_: Vec3, clearance: &mut f32| {
        for &(lo, hi) in boxes {
            let (lo, hi) = (lo + at_, hi + at_);
            if lo.x < wx + ww * 0.5 && hi.x > wx - ww * 0.5 && lo.z < wz + wd * 0.5 && hi.z > wz - wd * 0.5 && lo.y > area_y {
                *clearance = clearance.min(lo.y - area_y - 0.01);
            }
        }
    };
    let magnifier = rng.chance(if look.frame == Frame::Profile { 0.35 } else { 0.2 });
    if magnifier && let Some(p) = top.find(Vec2::splat(-0.035), Vec2::splat(0.035), Anchor::Back, rng) {
        let base = Vec3::new(p.x, top.y, p.y);
        let head = if rng.chance(0.6) {
            Vec3::new(wx + rng.range(&(-0.05..0.05)), area_y + rng.range(&(0.28..0.42)), wz + rng.range(&(-0.05..0.05))) - base
        } else {
            Vec3::new(rng.range(&(-0.2..0.2)), rng.range(&(0.35..0.5)), rng.range(&(0.05..0.12)))
        };
        let (glass, glow) = (f.scene.add_material(Material::thin_glass(Vec3::splat(0.95))), lens(f.scene));
        let (lamp, boxes) = wb::magnifier_lamp(&mut f.kit.at(pose * at(base)), &shop, glass, glow, rng, head);
        f.hall.lamps.push(lamp.moved(pose * at(base)));
        over(&boxes, base, &mut clearance);
        top.boxes.extend(boxes.iter().map(|&(a, b)| (a + base, b + base)));
    }
    if rng.chance(if magnifier { 0.1 } else { 0.3 })
        && let Some(p) = top.find(Vec2::splat(-0.1), Vec2::splat(0.1), Anchor::Back, rng)
    {
        let base = Vec3::new(p.x, top.y, p.y);
        let head = area + Vec3::new(rng.range(&(-0.04..0.04)), rng.range(&(0.45..0.7)), rng.range(&(-0.1..0.0))) - base;
        let glow = lens(f.scene);
        let (boxes, lamp) = wb::inspection_camera(&mut f.kit.at(pose * at(base)), &shop, &f.hall.supplies, glow, rng, head);
        f.hall.lamps.extend(lamp.map(|l| l.moved(pose * at(base))));
        over(&boxes, base, &mut clearance);
        top.boxes.extend(boxes.iter().map(|&(a, b)| (a + base, b + base)));
    }
    if let Some(bar) = bench.crossbar.filter(|_| rng.chance(0.35)) {
        let x = (wx + rng.range(&(-0.2..0.2))).clamp(bench.span.0 + 0.1, bench.span.1 - 0.1);
        let z = top.z.0 + rng.range(&(0.1..0.2));
        let hang = Vec3::new(x, bar - 0.04, z);
        let drop = hang.y - area_y - rng.range(&(0.5..0.75));
        if drop > 0.2 {
            f.kit.at(pose).block(shop.dark, Vec3::new(x - 0.02, bar - 0.04, bench.face), Vec3::new(x + 0.02, bar, z + 0.03));
            let boxes = wb::balancer(&mut f.kit.at(pose * at(hang)), &shop, rng, drop);
            plan.blockers.extend(world_boxes(pose * at(hang), &boxes));
        }
    }
    if rng.chance(0.35) {
        let gun = Vec3::new(rng.range(&(0.08..0.15)), 0.0, rng.range(&(0.1..0.18)));
        let low = rng.range(&(0.35..0.5));
        let from = 3.0 - top.y;
        let mut frame = Affine3A::IDENTITY;
        let placed = top.put(f.kit, pose, Anchor::Back, rng, |a, rng| {
            let (boxes, mount) = wb::air_drop(a, &shop, rng, from, low, gun);
            frame = mount;
            Ok(boxes)
        })?;
        if let Some(p) = placed {
            let (half, height) = wb::AIR_UNIT;
            f.mounts.push(Mount::new(pose * at(p) * frame, Role::ServiceUnit, half, height, Some(0.0)));
        }
    }
    if rng.chance(0.35) {
        large_at_back(f, top, bench, pose, rng);
    }
    things_on_top(f, top, look, pose, rng)?;

    if let Some((k, floor)) = area_tray {
        plan.supports[k].0.clearance = clearance - floor;
    } else {
        let half = Vec2::new(ww, wd) * 0.5;
        let obstacles = top
            .boxes
            .iter()
            .filter(|(lo, _)| lo.y < area_y + 0.2)
            .map(|&(lo, hi)| {
                let (p, h) = obstacle(lo, hi);
                (pose * p, h)
            })
            .collect();
        plan.supports.push((
            Support {
                center: pose.transform_point3(area),
                yaw: yaw_of(pose),
                half,
                surface: Vec2::new(hx - wx.abs(), hz - wz.abs()).max(half),
                clearance,
                obstacles,
                views: Views::default(),
            },
            Spot::Top,
        ));
    }
    plan.blockers.extend(world_boxes(pose, &top.boxes));
    Ok(pose.transform_point3(area))
}

fn cart(f: &mut Furnish, plan: &mut Plan, look: &BenchLook, pose: Affine3A, size: Vec3, rng: &mut Rng) -> Result<()> {
    let shop = f.hall.shop.clone();
    let post = *rng.choose(&[shop.galvanized, look.frame_mat, shop.dark]);
    let shelf = *rng.choose(&[shop.cabinet, shop.galvanized, look.top, shop.blue]);
    let cart = wb::kitting_cart(&mut f.kit.at(pose), &shop, &f.hall.supplies, post, shelf, rng, size);
    let top = *cart.shelves.last().expect("a cart has shelves");
    plan.blockers.push(
        Aabb {
            min: Vec3::new(-cart.half.x * 0.8, 0.0, -cart.half.y * 0.8),
            max: Vec3::new(cart.half.x * 0.8, top - 0.02, cart.half.y * 0.8),
        }
        .transform(&pose),
    );
    let fit = cart.half * 2.0;
    for w in cart.shelves.windows(2) {
        if !rng.chance(0.6) {
            continue;
        }
        let kind = if rng.chance(0.6) { Kind::Klt } else { Kind::Tray };
        if let Some(c) = tray_that_fits(f, kind, fit, rng)?
            && c.shape.height < w[1] - w[0] - 0.03
        {
            let p = pose * at(Vec3::new(rng.range(&(-0.02..0.02)), w[0], 0.0)) * Affine3A::from_rotation_y(rng.range(&(-0.04..0.04)));
            c.place(f.scene, p);
            if rng.chance(0.7) {
                f.stock.container(&c.shape, p, rng);
            }
        }
    }
    let kind = rng.weighted(&[(Some(Kind::Tray), 0.45), (Some(Kind::Klt), 0.25), (None, 0.3)]);
    let container = match kind {
        Some(kind) => tray_that_fits(f, kind, fit, rng)?,
        None => None,
    };
    let support = match container {
        Some(c) => {
            let p = pose * at(Vec3::new(0.0, top, 0.0)) * Affine3A::from_rotation_y(rng.range(&(-0.04..0.04)));
            c.place(f.scene, p);
            let fill = c.shape.fill(p, rng.range(&(0.3..0.85)));
            f.stock.fills.push(Fill { support: Some(plan.supports.len()), ..fill });
            container_support(&c, p, c.shape.floor, &Vec::new())
        }
        None => {
            let (h, l) = (cart.half, cart.lip);
            let lips = [
                (Vec3::new(-h.x, top, -h.y - 0.01), Vec3::new(h.x, top + l, -h.y)),
                (Vec3::new(-h.x, top, h.y), Vec3::new(h.x, top + l, h.y + 0.01)),
                (Vec3::new(-h.x - 0.01, top, -h.y), Vec3::new(-h.x, top + l, h.y)),
                (Vec3::new(h.x, top, -h.y), Vec3::new(h.x + 0.01, top + l, h.y)),
            ];
            f.stock.fills.push(Fill {
                pose: pose * at(Vec3::Y * top),
                half: h - Vec2::splat(0.01),
                height: rng.range(&(0.03..0.08)),
                clearance: f32::INFINITY,
                support: Some(plan.supports.len()),
                packing: Packing::Shelf,
            });
            Support {
                center: pose.transform_point3(Vec3::Y * top),
                yaw: yaw_of(pose),
                half: h - Vec2::splat(0.02),
                surface: h,
                clearance: f32::INFINITY,
                obstacles: lips
                    .iter()
                    .map(|&(lo, hi)| {
                        let (p, half) = obstacle(lo, hi);
                        (pose * p, half)
                    })
                    .collect(),
                views: Views::default(),
            }
        }
    };
    plan.supports.push((support, Spot::Cart));
    Ok(())
}

fn views(spot: Spot, mode: Mode, half: Vec2) -> Views {
    let l = half.max_element() * 2.0;
    let (front, around) = match spot {
        Spot::Box => (FRAC_PI_2, 0.6),
        Spot::Cart => (0.0, std::f32::consts::PI),
        Spot::Top | Spot::Tray => (0.0, 0.85),
    };
    let azimuth = front - around..front + around;
    match (spot, mode) {
        (Spot::Box, Mode::Operator) => Views { azimuth, elevation: 0.35..0.8, distance: 0.35..0.65, target_jitter: 0.03 },
        (Spot::Box, Mode::Overhead) => Views { azimuth, elevation: 0.8..1.25, distance: 0.35..0.6, target_jitter: 0.03 },
        (Spot::Box, Mode::Close) => Views { azimuth, elevation: 0.45..1.1, distance: 0.22..0.38, target_jitter: 0.02 },
        (_, Mode::Operator) => {
            Views { azimuth, elevation: 0.55..1.15, distance: (0.45 + 0.4 * l)..(0.7 + 0.6 * l).min(1.1), target_jitter: 0.05 }
        }
        (_, Mode::Overhead) => {
            Views { azimuth: 0.0..TAU, elevation: 1.2..1.55, distance: (0.4 + 0.3 * l)..(0.6 + 0.8 * l).min(1.0), target_jitter: 0.05 }
        }
        (_, Mode::Close) => Views {
            azimuth: front - around * 1.4..front + around * 1.4,
            elevation: 0.75..1.45,
            distance: 0.28..0.5,
            target_jitter: 0.15 * l,
        },
    }
}

impl Stage for Workbench {
    fn name(&self) -> &str {
        "workbench"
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
        let mode = rng.weighted(&[(Mode::Operator, 0.4), (Mode::Overhead, 0.35), (Mode::Close, 0.25)]);
        for (s, &spot) in self.supports.iter_mut().zip(&self.spots) {
            s.views = views(spot, mode, s.half);
        }
        Ok(Lighting { exposure: None })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn workbenches_build_with_views_of_every_support() {
        let mut assets = crate::stages::room::tests::no_assets();
        let intrinsics = rrender::Camera::look_at(Vec3::Z, Vec3::ZERO, Vec3::Y, 0.44, 64, 48);
        let (mut missed, mut tried) = (0, 0);
        let mut spots = std::collections::HashSet::new();
        for seed in 0..16 {
            let mut scene = Scene::new();
            let mut rng = Rng::new(seed);
            let start = std::time::Instant::now();
            let mut stage = build_workbench(&mut scene, &mut assets, &mut rng).unwrap();
            eprintln!("seed {seed}: {:?} {:?} built in {:.2} s", stage.hall.look, stage.spots, start.elapsed().as_secs_f32());
            stage.randomize(&mut scene, &mut assets, &mut rng).unwrap();
            let triangles: usize = scene.meshes().map(|m| m.triangle_count()).sum();
            assert!(triangles < 1_500_000, "seed {seed}: {triangles} triangles");
            assert!(!stage.supports.is_empty(), "seed {seed}: no support");
            let space = stage.camera_space();
            for (s, spot) in stage.supports().iter().zip(&stage.spots) {
                spots.insert(format!("{spot:?}"));
                assert!(
                    s.center.cmpge(space.bounds.min).all() && s.center.cmple(space.bounds.max).all(),
                    "seed {seed}: {spot:?} outside the camera space"
                );
                assert!(
                    space.blockers.iter().all(|b| !(s.center.cmpge(b.min).all() && s.center.cmple(b.max).all())),
                    "seed {seed}: {spot:?} in a blocker"
                );
                assert!(s.surface.cmpge(s.half).all(), "seed {seed}: {spot:?} drops beyond its surface");
                tried += 10;
                missed += 10 - (0..10).filter(|_| crate::stage::sample_view(s, space, &intrinsics, &mut rng).is_some()).count();
            }
        }
        assert!(spots.len() == 4, "{spots:?}");
        assert!(missed * 20 <= tried, "{missed} of {tried} views found no camera");
    }

    #[cfg(feature = "physics")]
    #[test]
    fn dropped_boxes_stay_on_their_support() {
        let drop = crate::stages::BoxDrop {
            size: Vec3::new(0.03, 0.015, 0.02),
            boxes: 8,
            seeds: &[1, 5, 8, 12],
            min_kept: 4,
            randomize: false,
            every_support: true,
        };
        drop.check(build, |support, p| {
            let edge = support.surface + Vec2::splat(0.03);
            p.x.abs() < edge.x && p.z.abs() < edge.y && p.y > -0.01 && p.y < 0.1
        });
    }
}
