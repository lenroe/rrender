use std::f32::consts::{FRAC_PI_2, PI, TAU};

use crate::random::color_temperature;
use crate::stage::{CablePort, Cabling, CameraSpace, Fill, Lighting, Mount, PortKind, Role, Stage, StageAssets, Support, Views};
use glam::{Affine3A, Vec2, Vec3};
use rrender::Result;
use rrender::scene::{MaterialId, Scene};
use rrender_model::{Aabb, Material, Rng};

use super::hall::{Hall, Request};
use crate::parts::containers::{self, Kind};
use crate::parts::factory;
use crate::parts::fixtures::{self, Stock, WorkLight};
use crate::parts::line::{self, Guide, Illumination, LineLook, Surface};
use crate::parts::place::{Boxes, at, at_yaw, keep, obstacle, on_wall, overlaps, world_boxes, yaw_of};
use crate::parts::shapes::Kit;

pub struct Line {
    hall: Hall,
    space: CameraSpace,
    supports: Vec<Support>,
    spots: Vec<Spot>,
    fills: Vec<Fill>,
    mounts: Vec<Mount>,
    lamps: Vec<WorkLight>,
    backlight: Option<MaterialId>,
    cabling: Cabling,
}

#[derive(Clone, Copy, Debug)]
struct Spot {
    over: f32,
    steep: f32,
    back: bool,
}

impl Spot {
    fn views(&self, rng: &mut Rng) -> Views {
        if rng.chance(0.55) {
            let far = (self.over - 0.04).min(1.0);
            let near = 0.3f32.min(far - 0.08);
            Views { azimuth: 0.0..TAU, elevation: 1.25f32.max(self.steep).min(1.4)..1.55, distance: near..far, target_jitter: 0.05 }
        } else {
            let a = if self.back && rng.chance(0.3) { PI } else { 0.0 };
            Views { azimuth: a - 1.1..a + 1.1, elevation: 0.5f32.max(self.steep).min(1.0)..1.1, distance: 0.6..1.1, target_jitter: 0.05 }
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Feed {
    Bowl,
    Flex,
    Hopper,
    Transfer,
    Nothing,
}

pub fn build(scene: &mut Scene, assets: &mut StageAssets, rng: &mut Rng) -> Result<Box<dyn Stage>> {
    Ok(Box::new(build_line(scene, assets, rng)?))
}

struct Plan {
    blockers: Vec<Aabb>,
    region: Aabb,
    supports: Vec<Support>,
    spots: Vec<Spot>,
    fills: Vec<Fill>,
    mounts: Vec<Mount>,
    lamps: Vec<WorkLight>,
    backlight: Option<MaterialId>,
    ports: Vec<CablePort>,
    floor_boxes: Vec<Aabb>,
}

fn build_line(scene: &mut Scene, assets: &mut StageAssets, rng: &mut Rng) -> Result<Line> {
    let half = Vec2::new(rng.range(&(2.0..3.2)), rng.range(&(1.3..1.8)));
    let mut plan = None;
    let hall = Hall::build_with(scene, assets, rng, Request::zone(half), |hall, scene, assets, rng| {
        plan = Some(lay_out(hall, scene, assets, rng)?);
        Ok(())
    })?;
    let plan = plan.expect("laid out in the shell");
    let mut space = hall.space.clone();
    space.blockers.extend(plan.blockers);
    space.bounds = Aabb { min: space.bounds.min.max(plan.region.min), max: space.bounds.max.min(plan.region.max) };
    let mounts = plan.mounts.into_iter().chain(hall.mounts.iter().copied()).collect();
    let cabling = hall.cabling(plan.ports, plan.floor_boxes);
    Ok(Line {
        cabling,
        hall,
        space,
        supports: plan.supports,
        spots: plan.spots,
        fills: plan.fills,
        mounts,
        lamps: plan.lamps,
        backlight: plan.backlight,
    })
}

fn cut(span: (f32, f32), cuts: &[(f32, f32)]) -> Vec<(f32, f32)> {
    let mut pieces = vec![span];
    for &(c0, c1) in cuts {
        pieces = pieces.into_iter().flat_map(|(a, b)| [(a, b.min(c0)), (a.max(c1), b)]).filter(|(a, b)| b - a > 0.05).collect();
    }
    pieces
}

fn lay_out(hall: &mut Hall, scene: &mut Scene, assets: &mut StageAssets, rng: &mut Rng) -> Result<Plan> {
    let zone = hall.zone;
    let half = hall.zone_half;
    let yaw = yaw_of(zone);
    let shop = hall.shop.clone();
    let pal = hall.palette.clone();
    let mut kit = Kit::new();
    let mut reserved: Vec<Aabb> = Vec::new();
    let mut blockers: Vec<Aabb> = Vec::new();
    let mut supports = Vec::new();
    let mut spots = Vec::new();
    let mut lamps = Vec::new();
    let mut backlight = None;
    let mut mounts = Vec::new();
    let mut ports = Vec::new();
    let back = hall.wall.is_none();
    let mut stock = Stock::new(scene, &mut hall.supplies, rng)?;

    let rollers = rng.chance(0.25);
    let surface = rng.weighted(&[(Surface::Belt, 0.55), (Surface::Modular, 0.27), (Surface::Slats, 0.18)]);
    let look = LineLook::new(scene, &mut hall.supplies, surface, rng)?;
    let feed = if rollers {
        rng.weighted(&[(Feed::Flex, 0.4), (Feed::Nothing, 0.6)])
    } else {
        rng.weighted(&[(Feed::Bowl, 0.25), (Feed::Flex, 0.25), (Feed::Hopper, 0.15), (Feed::Transfer, 0.15), (Feed::Nothing, 0.2)])
    };
    let height = rng.range(&(0.72..0.95));
    let zc = rng.range(&(-0.2..0.1));
    let tray = match rollers {
        true => {
            let size = containers::size(Kind::Tray, rng);
            Some(containers::make(scene, &mut hall.supplies, Kind::Tray, size, rng)?)
        }
        false => None,
    };
    let width = match (&tray, surface) {
        (Some(t), _) => 2.0 * t.shape.reach.y + rng.range(&(0.03..0.08)),
        (None, Surface::Belt) => rng.range(&(0.2..0.65)),
        (None, Surface::Modular) => rng.range(&(0.3..0.6)),
        (None, Surface::Slats) => rng.range(&(0.15..0.4)),
    };
    let catcher = match !rollers && rng.chance(0.5) {
        true => {
            let kind = *rng.choose(&[Kind::Klt, Kind::Klt, Kind::Tote, Kind::SteelBin]);
            let size = containers::size(kind, rng);
            Some(containers::make(scene, &mut hall.supplies, kind, size, rng)?).filter(|c| c.shape.height < height - 0.2)
        }
        false => None,
    };
    let end_room = catcher.as_ref().map_or(0.15, |c| 2.0 * c.shape.reach.x + 0.15);
    let (x0, x1) = (-half.x + 0.15, half.x - end_room);
    let len = x1 - x0;
    let line_pose = zone * at(Vec3::new(0.0, height, zc));
    let conveyor_pose = line_pose * at(Vec3::X * (x0 + x1) * 0.5);
    let (outer, side_frame) = if rollers {
        fixtures::conveyor(scene, &mut hall.supplies, conveyor_pose, len, width, height, rng.chance(0.5), rng)?;
        (width * 0.5 + 0.045, None)
    } else {
        let c = line::conveyor(&mut kit.at(conveyor_pose), &look, &shop, &hall.supplies, surface, len, width, height, false, rng);
        keep(&mut reserved, &mut blockers, world_boxes(conveyor_pose, &c.boxes), false);
        mounts.push(Mount::new(conveyor_pose * c.drive, Role::Gearmotor, line::DRIVE_HALF, line::DRIVE_OUT, Some(c.drive_yaw)));
        (c.outer, Some(c.frame))
    };
    let body = Aabb { min: Vec3::new(x0 - 0.1, 0.0, zc - outer), max: Vec3::new(x1 + 0.1, height - 0.03, zc + outer) }.transform(&zone);
    keep(&mut reserved, &mut blockers, vec![body], true);
    let guide = Guide::random(rng);
    let gap = (width - 2.0 * rng.range(&(0.0..0.03))).max(0.12);
    let in_line = |b: &Boxes, dx: f32| world_boxes(line_pose * at(Vec3::X * dx), b);

    let head_end = x0 + if feed == Feed::Nothing { 0.25 } else { 0.7 };
    let xi = {
        let (a, b) = (head_end + 0.35, x1 - 0.7);
        if b > a { a + (b - a) * rng.range(&(0.15..0.6)) } else { (a + b) * 0.5 }
    };
    let chute = (!rollers && rng.chance(0.5)).then(|| xi + rng.range(&(0.45..0.7))).filter(|&x| x < x1 - 0.35);
    let chute_side = if rng.chance(0.6) { -1.0 } else { 1.0 };
    let chute_width = rng.range(&(0.15..0.25));
    let robot_x = rng.chance(0.45).then(|| chute.unwrap_or(xi) + rng.range(&(0.6..1.0))).filter(|&x| x < x1 - 0.4);
    let mut busy = vec![(x0 - 1.0, head_end), (x1 - 0.2, x1 + 1.0)];
    busy.extend(chute.map(|x| (x - chute_width * 0.5 - 0.12, x + chute_width * 0.5 + 0.12)));
    busy.extend(robot_x.map(|x| (x - 0.45, x + 0.45)));

    let post = outer + rng.range(&(0.06..0.14));
    let mast = rng.chance(0.3).then(|| if rng.chance(0.7) { -1.0 } else { 1.0 });
    let light =
        rng.weighted(&[(Illumination::Ring, 0.4), (Illumination::Bars, 0.25), (Illumination::Line, 0.2), (Illumination::Ambient, 0.15)]);
    let glow = scene.add_material(Material { base_color: Vec3::splat(0.9), ..Material::emissive(Vec3::ONE, 0.0) });
    let station = line::inspection(&mut kit.at(line_pose * at(Vec3::X * xi)), &look, &shop, rng, glow, light, post, mast, height);
    keep(&mut reserved, &mut blockers, in_line(&station.boxes, xi), true);
    lamps.extend(station.lamp);
    let mut stack_light: Option<Affine3A> = None;
    if mast.is_none() && rng.chance(0.4) {
        stack_light = Some(line_pose * at(Vec3::new(xi, station.top, post)));
    }

    let mut cuts: [Vec<(f32, f32)>; 2] = Default::default();
    if let Some(x) = chute {
        for c in &mut cuts {
            c.push((x - chute_width * 0.5 - 0.01, x + chute_width * 0.5 + 0.01));
        }
    }
    let transfer = (feed == Feed::Transfer).then(|| {
        let w = rng.range(&(0.15..0.3));
        (x0 + 0.25 + w * 0.5 + rng.range(&(0.0..0.15)), w)
    });
    if let Some((x, w)) = transfer {
        cuts[0].push((x - w * 0.5 - 0.02, x + w * 0.5 + 0.02));
    }
    let runs: Vec<(f32, f32, f32)> = if rollers {
        Vec::new()
    } else {
        [-1.0f32, 1.0]
            .iter()
            .zip(&cuts)
            .flat_map(|(&s, c)| cut((x0 + 0.03, x1 - 0.03), c).into_iter().map(move |(a, b)| (s, a, b)))
            .collect()
    };
    for &(s, a, b) in &runs {
        line::guide(&mut kit.at(line_pose), &look, &shop, &guide, s, a, b, gap, outer, rng);
    }

    let guides_near = |x: f32, l: f32| -> Vec<(Affine3A, Vec3)> {
        runs.iter()
            .filter(|r| r.2 > x - l - 0.4 && r.1 < x + l + 0.4)
            .map(|&(s, a, b)| {
                let (a, b) = (a.max(x - l - 0.4), b.min(x + l + 0.4));
                let (z0, z1) = (s * gap * 0.5, s * (gap * 0.5 + 0.02));
                let (pose, size) = obstacle(Vec3::new(a, 0.0, z0.min(z1)), Vec3::new(b, guide.top, z0.max(z1)));
                (line_pose * pose, size)
            })
            .collect()
    };
    let gantry = |x: f32| (x - xi).abs() < 0.4;
    if let Some(tray) = &tray {
        let tl = 2.0 * tray.shape.reach.x;
        let pitch = tl + rng.range(&(0.005..0.15));
        let stop = xi + tl * 0.5 + 0.015;
        kit.at(line_pose).block(shop.yellow, Vec3::new(stop - 0.01, -0.03, -0.04), Vec3::new(stop + 0.01, 0.03, 0.04));
        let mut xs = vec![xi];
        let mut x = xi - pitch;
        while x - tl * 0.5 > x0 + 0.1 && xs.len() < 5 {
            xs.push(x);
            x -= pitch;
        }
        if rng.chance(0.4)
            && xi + pitch + tl * 0.5 < x1 - 0.1
            && busy.iter().all(|b| xi + pitch + tl * 0.5 < b.0 || xi + pitch - tl * 0.5 > b.1)
        {
            xs.push(xi + pitch);
        }
        let shape = tray.shape;
        for (k, &x) in xs.iter().enumerate() {
            let pose = line_pose * at(Vec3::X * x) * Affine3A::from_rotation_y(rng.range(&(-0.02..0.02)));
            tray.place(scene, pose);
            keep(
                &mut reserved,
                &mut blockers,
                vec![
                    Aabb {
                        min: Vec3::new(-shape.reach.x, 0.0, -shape.reach.y),
                        max: Vec3::new(shape.reach.x, shape.height, shape.reach.y),
                    }
                    .transform(&pose),
                ],
                false,
            );
            let clearance = if gantry(x) { station.low - shape.floor - 0.02 } else { f32::INFINITY };
            let fill = Fill { clearance, ..shape.fill(pose, rng.range(&(0.3..0.85))) };
            if k == 0 || (k == 1 && rng.chance(0.6)) {
                let floor = shape.floor_half();
                let inner = shape.inner_at(shape.height);
                let over = if gantry(x) { station.over - shape.floor } else { f32::INFINITY };
                stock.fills.push(Fill { support: Some(supports.len()), ..fill });
                supports.push(Support {
                    center: pose.transform_point3(Vec3::Y * shape.floor),
                    yaw: yaw_of(pose),
                    half: floor - Vec2::splat(0.004),
                    surface: floor,
                    clearance,
                    obstacles: tray.obstacles(pose),
                    views: Views::default(),
                });
                spots.push(Spot { over, steep: ((shape.height - shape.floor) / inner.min_element()).atan() * 0.85, back });
            } else if rng.chance(0.65) {
                stock.add(fill, rng);
            }
        }
    } else {
        let clear = |x: f32, l: f32| {
            busy.iter().fold(l, |l, b| {
                if b.1 < x {
                    l.min(x - b.1 - 0.05)
                } else if b.0 > x {
                    l.min(b.0 - x - 0.05)
                } else {
                    0.0
                }
            })
        };
        let li = clear(xi, rng.range(&(0.15..0.32))).max(0.1);
        let mut stretches = vec![(xi, li)];
        let mut taken = busy.clone();
        taken.push((xi - li - 0.1, xi + li + 0.1));
        taken.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut free = Vec::new();
        for w in taken.windows(2) {
            let (a, b) = (w[0].1.max(head_end), w[1].0.min(x1 - 0.2));
            if b - a > 0.35 {
                free.push((a, b));
            }
        }
        rng.shuffle(&mut free);
        for &(a, b) in free.iter().take(2) {
            if rng.chance(0.75) {
                let l = rng.range(&(0.15..0.35)).min((b - a) * 0.5 - 0.02);
                stretches.push((rng.range(&(a + l..b - l)), l));
            }
        }
        for &(x, l) in &stretches {
            let mut obstacles = guides_near(x, l);
            let xg = x + l + 0.012;
            if rng.chance(0.35) && busy.iter().all(|b| xg < b.0 || xg > b.1) {
                let side = if rng.chance(0.5) { 1.0 } else { -1.0 };
                let gate = line_pose * at(Vec3::X * xg);
                let ((lo, hi), hang, length) = line::stop_gate(&mut kit.at(gate), &look, rng, side, outer, gap);
                mounts.push(Mount::new(gate * hang, Role::Cylinder, line::CYLINDER_HALF, length, None));
                let (pose, size) = obstacle(lo + Vec3::X * xg - Vec3::Y * lo.y, hi + Vec3::X * xg);
                obstacles.push((line_pose * pose, size));
                let top = hang.translation.y + 0.02;
                let (p, q) = (Vec3::new(xg - 0.05, -0.1, side * outer), Vec3::new(xg + 0.07, top, side * (outer + 0.1)));
                keep(&mut reserved, &mut blockers, vec![Aabb { min: p.min(q), max: p.max(q) }.transform(&line_pose)], true);
            }
            let clearance = if gantry(x) { station.low - 0.02 } else { f32::INFINITY };
            supports.push(Support {
                center: line_pose.transform_point3(Vec3::X * x),
                yaw,
                half: Vec2::new(l, gap * 0.5 - 0.004),
                surface: Vec2::new((x - x0).min(x1 - x).max(l), width * 0.5),
                clearance,
                obstacles,
                views: Views::default(),
            });
            spots.push(Spot { over: if gantry(x) { station.over } else { f32::INFINITY }, steep: 0.0, back });
        }
        let xs = xi - li - 0.06;
        if rng.chance(0.6) && busy.iter().all(|b| xs < b.0 || xs > b.1) {
            let y = rng.range(&(0.4..0.8)) * guide.top;
            let at_sensors = line_pose * at(Vec3::X * xs);
            for pose in line::sensors(&mut kit.at(at_sensors), &look, &shop, rng, gap * 0.5 + guide.depth(), y).into_iter().flatten() {
                let m = Mount::new(at_sensors * pose, Role::PhotoSensor, line::SENSOR_HALF, line::SENSOR_HEIGHT, Some(0.0));
                keep(&mut reserved, &mut blockers, vec![m.envelope()], true);
                mounts.push(m);
            }
        }
    }
    hall.focus = supports[0].center;

    if let Some(xc) = chute {
        let at_chute = line_pose * at(Vec3::X * xc);
        let a = &mut kit.at(at_chute);
        let (b, end) = line::reject_chute(a, &look, rng, chute_side, outer, chute_width);
        if let Some((pose, length)) = line::ejector(a, &look, &shop, rng, -chute_side, outer, gap) {
            mounts.push(Mount::new(at_chute * pose, Role::Cylinder, line::CYLINDER_HALF, length, None));
            let p = pose.translation;
            let (lo, hi) = (Vec3::new(xc - 0.05, p.y - 0.06, -chute_side * outer), Vec3::new(xc + 0.05, p.y + 0.05, p.z));
            keep(&mut reserved, &mut blockers, vec![Aabb { min: lo.min(hi), max: lo.max(hi) }.transform(&line_pose)], true);
        }
        keep(&mut reserved, &mut blockers, in_line(&vec![b], xc), false);
        let kind = *rng.choose(&[Kind::Klt, Kind::Tote, Kind::Tray, Kind::SteelBin]);
        let size = containers::size(kind, rng);
        let bin = containers::make(scene, &mut hall.supplies, kind, size, rng)?;
        let ext = bin.shape.reach;
        if bin.shape.height < height + end.y - 0.04 {
            let z = (end.z.abs() + ext.y * 0.3).max(outer + ext.y + 0.03) * chute_side;
            let pose = zone * at(Vec3::new(xc, 0.0, zc + z)) * Affine3A::from_rotation_y(rng.range(&(-0.1..0.1)));
            bin.place(scene, pose);
            if rng.chance(0.5) {
                stock.container(&bin.shape, pose, rng);
            }
            let b = Aabb { min: Vec3::new(-ext.x, 0.0, -ext.y), max: Vec3::new(ext.x, bin.shape.height, ext.y) }.transform(&pose);
            keep(&mut reserved, &mut blockers, vec![b], false);
        }
    }

    if let Some(xr) = robot_x {
        let pedestal = height + guide.top + rng.range(&(0.02..0.12));
        let rz = (zc - outer - rng.range(&(0.2..0.32))).max(-half.y + 0.4);
        let base = Vec3::new(xr, pedestal, rz);
        {
            let mut a = kit.at(zone);
            a.block(shop.dark, Vec3::new(xr - 0.25, 0.0, rz - 0.25), Vec3::new(xr + 0.25, 0.02, rz + 0.25));
            let m = if rng.chance(0.5) { shop.dark } else { shop.accent };
            a.block(m, Vec3::new(xr - 0.18, 0.02, rz - 0.18), Vec3::new(xr + 0.18, pedestal, rz + 0.18));
        }
        keep(
            &mut reserved,
            &mut blockers,
            vec![Aabb { min: Vec3::new(xr - 0.25, 0.0, rz - 0.25), max: Vec3::new(xr + 0.25, pedestal, rz + 0.25) }.transform(&zone)],
            true,
        );
        blockers.push(Aabb { min: base - Vec3::new(0.15, 0.0, 0.15), max: base + Vec3::new(0.15, 0.45, 0.15) }.transform(&zone));
        let size = Vec2::new(rng.range(&(0.7..1.0)), rng.range(&(0.5..0.7)));
        let tz = rz - 0.35 - size.y * 0.5 - rng.range(&(0.05..0.2));
        let table = tz - size.y * 0.5 > -half.y + 0.05 && rng.chance(0.6);
        let front = zc + gap * 0.5 - rz;
        let behind = if table { rz - (tz + size.y * 0.5) - 0.03 } else { rz + half.y - 0.05 };
        let reach = front.min(behind).min(0.75);
        mounts.push(Mount::new(zone * at_yaw(base, 0.0), Role::Robot, Vec2::new(0.45, reach), 1.3, Some(0.0)));
        if table {
            let h = rng.range(&(0.75..0.9));
            let pose = zone * at(Vec3::new(xr, 0.0, tz));
            fixtures::table(scene, assets, &mut hall.supplies, &pal, pose, size, h, rng)?;
            let kind = *rng.choose(&[Kind::Klt, Kind::Tray, Kind::Tote]);
            let mut c_size = containers::size(kind, rng);
            c_size.x = c_size.x.min(size.x * 0.5 - 0.02);
            c_size.z = c_size.z.min(size.y - 0.05);
            let c = containers::make(scene, &mut hall.supplies, kind, c_size, rng)?;
            for side in [-1.0f32, 1.0] {
                if rng.chance(0.75) {
                    let cp = pose * at(Vec3::new(side * size.x * 0.25, h, 0.0)) * Affine3A::from_rotation_y(rng.range(&(-0.05..0.05)));
                    c.place(scene, cp);
                    if rng.chance(0.5) {
                        stock.container(&c.shape, cp, rng);
                    }
                }
            }
            let b =
                Aabb { min: Vec3::new(-size.x * 0.5, 0.0, -size.y * 0.5), max: Vec3::new(size.x * 0.5, h, size.y * 0.5) }.transform(&pose);
            keep(&mut reserved, &mut blockers, vec![b], true);
        }
    }

    match feed {
        Feed::Bowl => {
            let r = rng.range(&(0.18..0.3));
            let xb = x0 + 0.15 + r;
            let clear = rng.range(&(0.08..0.2));
            let zb = zc - outer - clear - r;
            let track_y = guide.top + 0.015;
            let rim = height + track_y + 0.01;
            let pose = zone * at(Vec3::new(xb, 0.0, zb));
            let boxes = line::bowl_feeder(&mut kit.at(pose), &look, &shop, rng, r, rim);
            keep(&mut reserved, &mut blockers, world_boxes(pose, &boxes), true);
            let start = zb + r - 0.01;
            let track = zone * at(Vec3::new(xb, height + track_y, start));
            let boxes =
                line::linear_track(&mut kit.at(track), &look, &shop, zc - start, rng.range(&(0.03..0.05)), clear - 0.02, height + track_y);
            keep(&mut reserved, &mut blockers, world_boxes(track, &boxes), false);
        }
        Feed::Flex => {
            let inner = Vec2::new(rng.range(&(0.12..0.25)), rng.range(&(0.1..0.18)));
            let ext = inner + Vec2::splat(0.06);
            let fy = rng.range(&(0.82..1.0));
            let xf = x0 + 0.1 + ext.x + rng.range(&(0.0..0.3));
            let zf = (zc - outer - rng.range(&(0.15..0.35)) - ext.y).max(-half.y + ext.y + 0.25);
            if zf + ext.y < zc - outer - 0.05 {
                let rim = rng.range(&(0.02..0.04));
                let floor = if rng.chance(0.55) {
                    let m = scene.add_material(Material {
                        base_color: Vec3::splat(0.85),
                        roughness: 0.35,
                        emission: Vec3::ONE,
                        emission_strength: 0.0,
                        ..Default::default()
                    });
                    backlight = Some(m);
                    m
                } else {
                    let c = *rng.choose(&[Vec3::splat(0.8), Vec3::splat(0.4), Vec3::splat(0.04), Vec3::new(0.5, 0.08, 0.04)]);
                    let m = scene.add_material(Material::plastic(c, rng.range(&(0.4..0.8))));
                    hall.supplies.worn(scene, m, rng)?;
                    m
                };
                let pose = zone * at(Vec3::new(xf, fy, zf));
                let (boxes, walls) = line::flex_feeder(&mut kit.at(pose), &look, &shop, rng, inner, rim, floor, fy);
                keep(&mut reserved, &mut blockers, world_boxes(pose, &boxes), false);
                blockers.push(Aabb { min: Vec3::new(-ext.x, -fy, -ext.y), max: Vec3::new(ext.x, -0.03, ext.y) }.transform(&pose));
                let ch = rng.range(&(0.4..0.7));
                let ring_glow = scene.add_material(Material { base_color: Vec3::splat(0.9), ..Material::emissive(Vec3::ONE, 0.0) });
                let foot = Vec3::new(xf + rng.range(&(-0.1..0.1)), 0.0, zf - ext.y - 0.08);
                let (boxes, lamp) =
                    line::camera_mast(&mut kit.at(zone), &look, &shop, rng, ring_glow, foot, Vec3::new(xf, fy + ch, zf), fy);
                keep(&mut reserved, &mut blockers, world_boxes(zone, &boxes), true);
                let over = if lamp.is_some() { ch - 0.03 } else { ch };
                lamps.extend(lamp);
                supports.push(Support {
                    center: pose.transform_point3(Vec3::ZERO),
                    yaw,
                    half: inner - Vec2::splat(0.004),
                    surface: inner,
                    clearance: over - 0.02,
                    obstacles: walls
                        .iter()
                        .map(|&(lo, hi)| {
                            let (p, size) = obstacle(lo, hi);
                            (pose * p, size)
                        })
                        .collect(),
                    views: Views::default(),
                });
                spots.push(Spot { over, steep: (rim / inner.min_element()).atan() * 0.85, back: false });
            }
        }
        Feed::Hopper => {
            let top = Vec2::new(rng.range(&(0.15..0.25)), (gap * 0.5 + rng.range(&(0.03..0.08))).max(0.12));
            let bottom = top * rng.range(&(0.3..0.5));
            let lift = guide.top + rng.range(&(0.03..0.08));
            let xh = x0 + 0.15 + top.x;
            let pose = line_pose * at(Vec3::new(xh, lift, 0.0));
            let boxes = line::hopper(
                &mut kit.at(pose),
                &look,
                &shop,
                top,
                bottom,
                rng.range(&(0.25..0.45)),
                height + lift,
                (outer + 0.04).max(top.y),
            );
            keep(&mut reserved, &mut blockers, world_boxes(pose, &boxes), false);
        }
        Feed::Transfer => {
            let (xt, wt) = transfer.expect("drawn with the guides");
            let room = zc - outer - 0.08 - (-half.y + 0.1);
            let lt = rng.range(&(0.8..1.4)).min(room);
            if lt > 0.5 {
                let dy = guide.top + rng.range(&(0.02..0.05));
                let z_end = zc - outer - 0.08;
                let pose = zone * at(Vec3::new(xt, height + dy, z_end - lt * 0.5)) * Affine3A::from_rotation_y(-FRAC_PI_2);
                let c = line::conveyor(&mut kit.at(pose), &look, &shop, &hall.supplies, surface, lt, wt, height + dy, true, rng);
                keep(&mut reserved, &mut blockers, world_boxes(pose, &c.boxes), false);
                mounts.push(Mount::new(pose * c.drive, Role::Gearmotor, line::DRIVE_HALF, line::DRIVE_OUT, Some(c.drive_yaw)));
                blockers.push(
                    Aabb { min: Vec3::new(-lt * 0.5, -height - dy, -wt * 0.5), max: Vec3::new(lt * 0.5, -0.03, wt * 0.5) }.transform(&pose),
                );
                line::slide(
                    &mut kit.at(line_pose),
                    &look,
                    Vec3::new(xt, dy - 0.005, -outer - 0.06),
                    Vec3::new(xt, 0.012, -gap * 0.5 + 0.04),
                    wt,
                );
            }
        }
        Feed::Nothing => {}
    }

    if let Some(c) = &catcher {
        let ext = c.shape.reach;
        let cx = x1 + 0.08 + ext.x;
        let pose = zone * at(Vec3::new(cx, 0.0, zc)) * Affine3A::from_rotation_y(rng.range(&(-0.05..0.05)));
        c.place(scene, pose);
        if rng.chance(0.7) {
            stock.container(&c.shape, pose, rng);
        }
        let to = Vec3::new(cx - ext.x * 0.3, c.shape.height - height + 0.04, 0.0);
        line::slide(&mut kit.at(line_pose), &look, Vec3::new(x1 + 0.06, -0.02, 0.0), to, width.min(2.0 * ext.y - 0.04));
        let b = Aabb { min: Vec3::new(-ext.x, 0.0, -ext.y), max: Vec3::new(ext.x, c.shape.height, ext.y) }.transform(&pose);
        keep(&mut reserved, &mut blockers, vec![b], false);
    }

    for _ in 0..6 {
        let asked = Vec3::new(*rng.choose(&[0.6, 0.8, 1.0]), rng.range(&(1.8..2.1)), rng.range(&(0.4..0.5)));
        let size = factory::catalog_cabinet(&hall.supplies, asked).map_or(asked, |c| c.1);
        let x = rng.range(&(-half.x + size.x * 0.5..half.x - size.x * 0.5));
        let pose = zone * at(Vec3::new(x, 0.0, -half.y + size.z * 0.5 + 0.05));
        let mut piece = Kit::new();
        let (local, catalog) = factory::cabinet(&mut piece.at(pose), &shop, &hall.supplies, rng, size);
        let boxes = world_boxes(pose, &local);
        if boxes.iter().all(|b| reserved.iter().all(|r| !overlaps(b, r, 0.0))) {
            kit.absorb(piece);
            if let Some(spec) = catalog {
                factory::place_cabinet(&hall.supplies, spec, pose);
            }
            let (hx, hz) = (size.x * 0.5 - 0.08, size.z * 0.5);
            let entry = |x: f32| pose.transform_point3(Vec3::new(x, 0.0, hz));
            ports.push(CablePort::new(PortKind::Cabinet, entry(-hx), entry(hx), pose.transform_vector3(Vec3::NEG_Z)));
            if stack_light.is_none() && rng.chance(0.5) {
                stack_light = Some(pose * at(Vec3::new(size.x * 0.5 - 0.1, size.y, 0.0)));
            }
            keep(&mut reserved, &mut blockers, boxes, true);
            break;
        }
    }
    if let Some(pose) = stack_light {
        mounts.push(Mount::new(pose, Role::StackLight, Vec2::splat(0.06), 0.6, None));
    }
    for _ in 0..6 {
        let x = rng.range(&(-half.x + 0.3..half.x - 0.3));
        let pose = zone * at(Vec3::new(x, 0.0, zc + outer + rng.range(&(0.35..0.6))));
        let mut piece = Kit::new();
        let (boxes, station) = line::operator_post(&mut piece.at(pose), &shop);
        let boxes = world_boxes(pose, &boxes);
        let clear_of_supports = supports.iter().all(|s| (pose.transform_point3(Vec3::ZERO) - s.center).length() > 0.9);
        if clear_of_supports && boxes.iter().all(|b| reserved.iter().all(|r| !overlaps(b, r, 0.0))) {
            kit.absorb(piece);
            keep(&mut reserved, &mut blockers, boxes, true);
            mounts.push(Mount::new(pose * station, Role::OperatorStation, line::STATION_HALF, line::STATION_HEIGHT, Some(0.0)));
            break;
        }
    }
    if let Some((frame_top, frame_bottom)) = side_frame {
        let (bx, by) = (0.13, 0.07);
        let y = (frame_top + frame_bottom) * 0.5 + (frame_bottom + by - (frame_top + frame_bottom) * 0.5).max(0.0);
        let clear = |x: f32| {
            let b = Aabb { min: Vec3::new(x - bx, y - by, outer + 0.022), max: Vec3::new(x + bx, y + by, outer + 0.1) };
            let b = b.transform(&line_pose);
            reserved.iter().all(|r| !overlaps(&b, r, 0.0))
        };
        let free = (0..8).map(|_| rng.range(&(x0 + 0.3..x1 - 0.4))).find(|&x| clear(x));
        if let Some(x) = free.filter(|_| rng.chance(0.6)) {
            let m = Mount::new(line_pose * on_wall(Vec3::new(x, y, outer), Vec3::Z), Role::ControlBox, Vec2::new(bx, by), 0.1, Some(0.0));
            keep(&mut reserved, &mut blockers, vec![m.envelope()], true);
            mounts.push(m);
        }
    }

    let (fills, triangles) = stock.finish(scene)?;
    hall.triangles += triangles;
    hall.triangles += kit.build(scene, "line")?;
    let duct_y = side_frame.map_or(-0.1, |(_, bottom)| bottom - 0.02);
    for side in [-1.0f32, 1.0] {
        let z = side * (outer + 0.015);
        let (from, to) =
            (line_pose.transform_point3(Vec3::new(x0 + 0.1, duct_y, z)), line_pose.transform_point3(Vec3::new(x1 - 0.1, duct_y, z)));
        ports.push(CablePort::new(PortKind::Duct, from, to, line_pose.transform_vector3(Vec3::Z * -side)));
    }
    let floor_boxes = reserved.clone();
    let zone_box = Aabb { min: Vec3::new(-half.x, 0.0, -half.y), max: Vec3::new(half.x, 2.0, half.y) }.transform(&zone);
    reserved.push(zone_box);
    hall.reserve("line", reserved, false);
    let region =
        Aabb { min: Vec3::new(-half.x - 0.6, 0.0, -half.y - 0.6), max: Vec3::new(half.x + 0.6, 2.3, half.y + 1.0) }.transform(&zone);
    Ok(Plan { blockers, region, supports, spots, fills, mounts, lamps, backlight, ports, floor_boxes })
}

impl Stage for Line {
    fn name(&self) -> &str {
        "line"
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
        for lamp in &self.lamps {
            let e = if rng.chance(0.65) { rng.log_range(&(3.0..30.0)) } else { 0.0 };
            lamp.set(scene, e, rng.range(&(5000.0..6500.0)));
        }
        if let Some(b) = self.backlight {
            let on = rng.chance(0.8);
            let m = scene.material_mut(b);
            m.emission = color_temperature(rng.range(&(5500.0..7000.0)));
            m.emission_strength = if on { rng.log_range(&(1.0..10.0)) } else { 0.0 };
        }
        for (support, spot) in self.supports.iter_mut().zip(&self.spots) {
            support.views = spot.views(rng);
        }
        Ok(Lighting { exposure: None })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lines_build_with_views_of_every_support() {
        let mut assets = crate::stages::room::tests::no_assets();
        let intrinsics = rrender::Camera::look_at(Vec3::Z, Vec3::ZERO, Vec3::Y, 0.44, 64, 48);
        let (mut missed, mut tried) = (0, 0);
        for seed in 0..16 {
            let mut scene = Scene::new();
            let mut rng = Rng::new(seed);
            let start = std::time::Instant::now();
            let mut stage = build_line(&mut scene, &mut assets, &mut rng).unwrap();
            eprintln!(
                "seed {seed}: {:?}, {} supports, built in {:.2} s",
                stage.hall.look,
                stage.supports.len(),
                start.elapsed().as_secs_f32()
            );
            stage.randomize(&mut scene, &mut assets, &mut rng).unwrap();
            let triangles: usize = scene.meshes().map(|m| m.triangle_count()).sum();
            assert!(triangles < 1_500_000, "seed {seed}: {triangles} triangles");
            let space = stage.camera_space().clone();
            for k in 0..stage.supports().len() {
                for _ in 0..5 {
                    stage.randomize(&mut scene, &mut assets, &mut rng).unwrap();
                    let s = &stage.supports()[k];
                    assert!(
                        s.center.cmpge(space.bounds.min).all() && s.center.cmple(space.bounds.max).all(),
                        "seed {seed}: support {k} outside the camera space"
                    );
                    assert!(
                        space.blockers.iter().all(|b| !(s.center.cmpge(b.min).all() && s.center.cmple(b.max).all())),
                        "seed {seed}: support {k} in a blocker"
                    );
                    tried += 1;
                    missed += usize::from(crate::stage::sample_view(s, &space, &intrinsics, &mut rng).is_none());
                }
            }
        }
        assert!(missed * 20 <= tried, "{missed} of {tried} views found no camera");
    }

    #[cfg(feature = "physics")]
    #[test]
    fn dropped_boxes_stay_between_the_guides() {
        let drop = crate::stages::BoxDrop {
            size: Vec3::new(0.04, 0.02, 0.03),
            boxes: 8,
            seeds: &[2, 5, 11],
            min_kept: 4,
            randomize: false,
            every_support: true,
        };
        drop.check(build, |support, p| p.z.abs() < support.half.y + 0.03 && p.y > -0.01);
    }
}
