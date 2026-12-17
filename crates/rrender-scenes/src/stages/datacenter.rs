use std::f32::consts::{FRAC_PI_2, PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender::Result;
use rrender::scene::{Light, MaterialId, Scene};
use rrender_industrial::assemblies::racks::ServerCabinet;
use rrender_industrial::families::networking::U;
use rrender_model::{Aabb, Material, Rng};

use super::fits::mm;
use crate::parts::containers::Supplies;
use crate::parts::factory::{self, Shop};
use crate::parts::images::texture;
use crate::parts::mesh::{rounded_box, world_box};
use crate::parts::place::{at, obstacle};
use crate::parts::shapes::{Kit, spline, wire_panel};
use crate::parts::workbench as wb;
use crate::random::color_temperature;
use crate::stage::{
    CablePort, Cabling, CameraSpace, Fill, Lighting, Mount, Packing, PortKind, RackDevice, Role, Sight, Stage, StageAssets, Support, Views,
};

const SHADED: f32 = 0.3;

const TILE: f32 = 0.6;

const NO_CABINET: [u16; 4] = [600, 1200, 42, 0];

const DEVICE_HALF: Vec2 = Vec2::new(0.25, 1.2);

const RACKED: &[(&str, f32, f32)] = &[("pull", 0.0, 0.0), ("latch", 0.0, 0.0)];
const PULLED: &[(&str, f32, f32)] = &[("pull", 0.6, 1.0)];
const SHUT: &[(&str, f32, f32)] = &[("door", 0.0, 0.0)];
const OPEN: &[(&str, f32, f32)] = &[("door", 0.66, 0.8)];

#[derive(Clone, Copy, Debug)]
struct Rack {
    pose: Affine3A,
    row: usize,
}

pub struct Datacenter {
    space: CameraSpace,
    supports: Vec<Support>,
    fills: Vec<Fill>,
    mounts: Vec<Mount>,
    sights: Vec<Sight>,
    bright: Vec<Vec3>,
    cabinet: ServerCabinet,
    spec: [u16; 4],
    doors: Vec<u16>,
    racks: Vec<Rack>,
    work: usize,
    rear: bool,
    servers: Vec<u8>,
    serviced: Vec<u8>,
    network: Vec<u8>,
    blanks: Vec<u8>,
    castors: Vec<Mount>,
    glow: Vec<MaterialId>,
    lenses: Vec<Vec3>,
    radiance: f32,
    focus: Vec3,
    cabling: Cabling,
}

pub fn build(scene: &mut Scene, assets: &mut StageAssets, rng: &mut Rng) -> Result<Box<dyn Stage>> {
    Ok(Box::new(build_hall(scene, assets, rng)?))
}

struct Look {
    shop: Shop,
    wall: MaterialId,
    floor: MaterialId,
    perforated: MaterialId,
    ceiling: MaterialId,
    housing: MaterialId,
    tray: MaterialId,
    crac: MaterialId,
    grille: MaterialId,
    glass: MaterialId,
    frame: MaterialId,
    mat: MaterialId,
    cables: Vec<MaterialId>,
}

impl Look {
    fn new(scene: &mut Scene, supplies: &mut Supplies, rng: &mut Rng) -> Result<Self> {
        let shop = Shop::new(scene, supplies, rng)?;
        let paint = *rng.choose(&[Vec3::splat(0.78), Vec3::new(0.75, 0.75, 0.72), Vec3::splat(0.6), Vec3::new(0.7, 0.72, 0.74)]);
        let wall = scene.add_material(Material::plastic(paint, rng.range(&(0.5..0.8))));
        let shade = rng.range(&(0.59..0.73));
        let seed = rng.below(1000) as u32;
        let speckle = move |u: f32, v: f32| crate::parts::noise::hash((u * 211.0) as i32, (v * 211.0) as i32, seed) * 0.06;
        let edge = |u: f32, v: f32| u.min(1.0 - u).min(v).min(1.0 - v) < 0.006;
        let solid = scene.add_texture(texture(256, 256, move |u, v| {
            let c = if edge(u, v) { 0.08 } else { shade - speckle(u, v) };
            [c, c, c * 1.02, 1.0]
        }))?;
        let holes = 22.0;
        let perf = scene.add_texture(texture(512, 512, move |u, v| {
            let inner = (0.07..0.93).contains(&u) && (0.07..0.93).contains(&v);
            let (fu, fv) = ((u * holes).fract() - 0.5, (v * holes).fract() - 0.5);
            let hole = inner && fu * fu + fv * fv < 0.09;
            let c = if edge(u, v) {
                0.08
            } else if hole {
                0.02
            } else {
                shade * 0.92 - speckle(u, v)
            };
            [c, c, c * 1.02, 1.0]
        }))?;
        let tiled = |scene: &mut Scene, tex| {
            scene.add_material(Material {
                base_color_texture: Some(tex),
                uv_scale: Vec2::splat(1.0 / TILE),
                ..Material::plastic(Vec3::ONE, 0.45)
            })
        };
        let (floor, perforated) = (tiled(scene, solid), tiled(scene, perf));
        let ceiling = if rng.chance(0.6) {
            let grid = scene.add_texture(texture(128, 128, |u, v| {
                let c = if u.min(1.0 - u).min(v).min(1.0 - v) < 0.012 { 0.55 } else { 0.82 };
                [c, c, c, 1.0]
            }))?;
            tiled(scene, grid)
        } else {
            scene.add_material(Material::plastic(Vec3::splat(rng.range(&(0.03..0.12))), 0.8))
        };
        let cable_colors = [
            Vec3::new(0.75, 0.55, 0.02),
            Vec3::new(0.02, 0.5, 0.6),
            Vec3::new(0.02, 0.12, 0.45),
            Vec3::splat(0.35),
            Vec3::splat(0.02),
            Vec3::new(0.5, 0.03, 0.03),
            Vec3::new(0.05, 0.3, 0.05),
        ];
        let mut cables: Vec<MaterialId> = cable_colors.iter().map(|&c| scene.add_material(Material::plastic(c, 0.45))).collect();
        rng.shuffle(&mut cables);
        let mat_color =
            *rng.choose(&[Vec3::new(0.08, 0.16, 0.3), Vec3::new(0.25, 0.27, 0.28), Vec3::new(0.05, 0.2, 0.12), Vec3::splat(0.03)]);
        Ok(Self {
            wall,
            floor,
            perforated,
            ceiling,
            housing: scene.add_material(Material::plastic(Vec3::splat(0.85), 0.4)),
            tray: if rng.chance(0.6) { shop.galvanized } else { shop.dark },
            crac: scene
                .add_material(Material::plastic(*rng.choose(&[Vec3::splat(0.8), Vec3::new(0.78, 0.78, 0.74), Vec3::splat(0.2)]), 0.45)),
            grille: scene.add_material(Material::plastic(Vec3::splat(0.04), 0.6)),
            glass: scene.add_material(Material::thin_glass(Vec3::new(0.92, 0.94, 0.95))),
            frame: scene.add_material(Material::metal(Vec3::splat(0.75), 0.35)),
            mat: scene.add_material(Material::plastic(mat_color, 0.85)),
            cables,
            shop,
        })
    }
}

struct Plan {
    cx: f32,
    aisle: f32,
    deep: f32,
    hot: f32,
    room: Aabb,
    rows: (f32, f32),
    top: f32,
}

impl Plan {
    fn front(&self, row: usize) -> (f32, f32) {
        if row == 0 { (self.cx - 0.5 * self.aisle, 1.0) } else { (self.cx + 0.5 * self.aisle, -1.0) }
    }

    fn back(&self, row: usize) -> f32 {
        let (x, out) = self.front(row);
        x - out * self.deep
    }
}

fn build_hall(scene: &mut Scene, assets: &mut StageAssets, rng: &mut Rng) -> Result<Datacenter> {
    let mut supplies = Supplies::new(assets);
    let look = Look::new(scene, &mut supplies, rng)?;
    let specs = assets.cabinets();
    let spec = specs.iter().find(|s| s[3] == 0).copied().unwrap_or(NO_CABINET);
    let doors: Vec<u16> = specs.iter().filter(|s| s[..3] == spec[..3]).map(|s| s[3]).collect();
    let cabinet = ServerCabinet { units: u32::from(spec[2]), width: mm(spec[0]), depth: mm(spec[1]) };
    let bounds = cabinet.bounds();
    let pitch = bounds.max.x - bounds.min.x + 0.004;
    let deep = bounds.max.z - bounds.min.z;
    let aisle = rng.weighted(&[(1.2, 0.3), (1.8, 0.5), (2.4, 0.2)]);
    let cx = if ((0.5 * aisle) / TILE).fract().abs() > 0.01 { 0.5 * TILE } else { 0.0 };
    let hot = rng.range(&(0.95..1.35));
    let n = rng.count(&(3..9)) as usize;
    let length = n as f32 * pitch;
    let ends = (rng.range(&(1.3..2.6)), rng.range(&(1.3..2.6)));
    let height = rng.range(&(3.0..3.8));
    let half_x = 0.5 * aisle + deep + hot;
    let z0 = -0.5 * length;
    let room = Aabb { min: Vec3::new(cx - half_x, 0.0, z0 - ends.0), max: Vec3::new(cx + half_x, height, z0 + length + ends.1) };
    let top = bounds.max.y;
    let plan = Plan { cx, aisle, deep, hot, room, rows: (z0, z0 + length), top };

    let mut racks = Vec::new();
    for row in 0..2 {
        let (x, out) = plan.front(row);
        let yaw = if out > 0.0 { FRAC_PI_2 } else { -FRAC_PI_2 };
        for i in 0..n {
            let z = z0 + (i as f32 + 0.5) * pitch;
            let pose = Affine3A::from_translation(Vec3::new(x - out * bounds.max.z, 0.0, z)) * Affine3A::from_rotation_y(yaw);
            racks.push(Rack { pose, row });
        }
    }
    let work = 1 + rng.below(n - 2);
    let rear = rng.chance(0.25);

    let mut kit = Kit::new();
    let mut blockers: Vec<Aabb> = racks.iter().map(|r| bounds.transform(&r.pose)).collect();
    shell(&mut kit, &look, &plan, rng);
    tiles(&mut kit, &look, &plan, rng);
    let contained = rng.chance(0.35);
    if contained {
        containment(&mut kit, &look, &plan);
    }
    let ports = trays(&mut kit, &look, &plan, &racks, &bounds, contained, rng);
    blockers.extend(cooling(&mut kit, &look, &plan, rng));
    let (glow, lenses, radiance) = fixtures(scene, &mut kit, &look, &plan, contained, rng);

    let cart_size = Vec3::new(rng.range(&(0.65..0.9)), rng.range(&(0.85..1.0)), rng.range(&(0.45..0.6)));
    let r = racks[work];
    let reach = 0.5 * pitch + 0.22 + cart_size.x;
    let z = r.pose.translation.z;
    let sides: Vec<f32> = [-1.0f32, 1.0].into_iter().filter(|s| (plan.rows.0..plan.rows.1).contains(&(z + s * reach))).collect();
    let side = if sides.is_empty() { 1.0 } else { *rng.choose(&sides) };
    let along = side * (0.5 * pitch + 0.22 + 0.5 * cart_size.x);
    let (face, out) = if rear { (plan.back(0), -1.0) } else { plan.front(0) };
    let off = 0.25 + 0.5 * cart_size.z;
    let center = Vec3::new(face + out * off, 0.0, r.pose.translation.z + along);
    let cart_pose = Affine3A::from_translation(center) * Affine3A::from_rotation_y(FRAC_PI_2);
    let post = *rng.choose(&[look.shop.galvanized, look.shop.dark, look.shop.cabinet]);
    let shelf = *rng.choose(&[look.shop.cabinet, look.shop.galvanized, look.shop.dark]);
    let cart = wb::kitting_cart(&mut kit.at(cart_pose), &look.shop, &supplies, post, shelf, rng, cart_size);
    let castors = supplies.take_mounts();
    let top_shelf = *cart.shelves.last().expect("a cart has shelves");
    let mat = rng.range(&(0.003..0.006));
    let mat_half = cart.half - Vec2::splat(rng.range(&(0.01..0.03)));
    kit.at(cart_pose).mesh(
        look.mat,
        &rounded_box(Vec3::new(2.0 * mat_half.x, mat, 2.0 * mat_half.y), 0.5 * mat, 1),
        at(Vec3::Y * (top_shelf + 0.5 * mat)),
    );
    let surface = top_shelf + mat;
    blockers.push(
        Aabb { min: Vec3::new(-cart.half.x, 0.0, -cart.half.y), max: Vec3::new(cart.half.x, surface - 0.02, cart.half.y) }
            .transform(&cart_pose),
    );
    let (h, l) = (cart.half, cart.lip);
    let lips = [
        (Vec3::new(-h.x, top_shelf, -h.y - 0.01), Vec3::new(h.x, top_shelf + l, -h.y)),
        (Vec3::new(-h.x, top_shelf, h.y), Vec3::new(h.x, top_shelf + l, h.y + 0.01)),
        (Vec3::new(-h.x - 0.01, top_shelf, -h.y), Vec3::new(-h.x, top_shelf + l, h.y)),
        (Vec3::new(h.x, top_shelf, -h.y), Vec3::new(h.x + 0.01, top_shelf + l, h.y)),
    ];
    let support = Support {
        center: cart_pose.transform_point3(Vec3::Y * surface),
        yaw: FRAC_PI_2,
        half: mat_half - Vec2::splat(0.01),
        surface: mat_half,
        clearance: f32::INFINITY,
        obstacles: lips
            .iter()
            .map(|&(lo, hi)| {
                let (p, half) = obstacle(lo, hi);
                (cart_pose * p, half)
            })
            .collect(),
        views: Views::default(),
    };
    let fills: Vec<Fill> = cart
        .shelves
        .windows(2)
        .map(|w| Fill {
            pose: cart_pose * at(Vec3::Y * w[0]),
            half: cart.half - Vec2::splat(0.01),
            height: rng.range(&(0.03..0.08)),
            clearance: w[1] - w[0] - 0.02,
            support: None,
            packing: Packing::Shelf,
        })
        .collect();

    kit.build(scene, "datacenter")?;
    let mut inner = Aabb { min: room.min + Vec3::new(0.2, 0.15, 0.2), max: room.max - Vec3::new(0.2, 0.3, 0.2) };
    if contained && !rear {
        let (a, b) = (plan.front(0).0, plan.front(1).0);
        inner.min = inner.min.max(Vec3::new(a + 0.05, 0.15, plan.rows.0 + 0.05));
        inner.max = inner.max.min(Vec3::new(b - 0.05, plan.top - 0.05, plan.rows.1 - 0.05));
    }
    let space = CameraSpace { bounds: inner, blockers };
    let take = |device: RackDevice| assets.racked(device);
    Ok(Datacenter {
        space,
        supports: vec![support],
        fills,
        mounts: Vec::new(),
        sights: Vec::new(),
        bright: Vec::new(),
        cabinet,
        spec,
        doors,
        racks,
        work,
        rear,
        servers: take(RackDevice::Server),
        serviced: take(RackDevice::Serviced),
        network: take(RackDevice::Network),
        blanks: take(RackDevice::Blank),
        castors,
        glow,
        lenses,
        radiance,
        focus: Vec3::ZERO,
        cabling: Cabling { floor: 0.0, ports, obstacles: Vec::new() },
    })
}

fn shell(kit: &mut Kit, look: &Look, plan: &Plan, rng: &mut Rng) {
    let (lo, hi) = (plan.room.min, plan.room.max);
    let t = 0.2;
    let mut a = kit.at(Affine3A::IDENTITY);
    for (min, max) in [
        (Vec3::new(lo.x - t, 0.0, lo.z - t), Vec3::new(lo.x, hi.y, hi.z + t)),
        (Vec3::new(hi.x, 0.0, lo.z - t), Vec3::new(hi.x + t, hi.y, hi.z + t)),
        (Vec3::new(lo.x, 0.0, lo.z - t), Vec3::new(hi.x, hi.y, lo.z)),
        (Vec3::new(lo.x, 0.0, hi.z), Vec3::new(hi.x, hi.y, hi.z + t)),
    ] {
        a.mesh(look.wall, &world_box(min, max), Affine3A::IDENTITY);
    }
    a.mesh(look.ceiling, &world_box(Vec3::new(lo.x, hi.y, lo.z), Vec3::new(hi.x, hi.y + 0.05, hi.z)), Affine3A::IDENTITY);
    for x in [lo.x, hi.x - 0.012] {
        a.block(look.shop.dark, Vec3::new(x, 0.0, lo.z), Vec3::new(x + 0.012, 0.08, hi.z));
    }
    let z = if rng.chance(0.5) { lo.z } else { hi.z };
    let out = if z < 0.0 { 1.0 } else { -1.0 };
    let x = plan.cx + rng.range(&(-0.4..0.4)) * plan.aisle;
    let pose = Affine3A::from_translation(Vec3::new(x, 0.0, z)) * Affine3A::from_rotation_y(if out > 0.0 { 0.0 } else { PI });
    factory::fire_point(&mut kit.at(pose), &look.shop, rng);
}

fn tiles(kit: &mut Kit, look: &Look, plan: &Plan, rng: &mut Rng) {
    let (lo, hi) = (plan.room.min, plan.room.max);
    kit.at(Affine3A::IDENTITY).mesh(look.floor, &world_box(Vec3::new(lo.x, -0.05, lo.z), Vec3::new(hi.x, 0.0, hi.z)), Affine3A::IDENTITY);
    let cells = (plan.aisle / TILE).round() as i32;
    let z_first = (plan.rows.0 / TILE).floor() as i32;
    let z_last = (plan.rows.1 / TILE).ceil() as i32;
    let (x0, _) = plan.front(0);
    let mut a = kit.at(Affine3A::IDENTITY);
    for c in 0..cells {
        let edge = c == 0 || c == cells - 1;
        if !edge && cells > 2 && !rng.chance(0.2) {
            continue;
        }
        let share = if edge { rng.range(&(0.5..0.9)) } else { 0.3 };
        for k in z_first..z_last {
            if !rng.chance(share) {
                continue;
            }
            let (xa, za) = (x0 + c as f32 * TILE, k as f32 * TILE);
            a.mesh(look.perforated, &world_box(Vec3::new(xa, 0.0, za), Vec3::new(xa + TILE, 0.0008, za + TILE)), Affine3A::IDENTITY);
        }
    }
}

fn containment(kit: &mut Kit, look: &Look, plan: &Plan) {
    let (xa, xb) = (plan.front(0).0, plan.front(1).0);
    let (z0, z1) = plan.rows;
    let y = plan.top;
    let mut a = kit.at(Affine3A::IDENTITY);
    let p = 0.05;
    for x in [xa, xb - p] {
        a.block(look.frame, Vec3::new(x, y, z0), Vec3::new(x + p, y + p, z1));
    }
    let n = ((z1 - z0) / 1.2).ceil().max(1.0) as usize;
    for k in 0..=n {
        let z = z0 + (z1 - z0) * k as f32 / n as f32;
        a.block(look.frame, Vec3::new(xa, y + 0.01, z - 0.02), Vec3::new(xb, y + p, z + 0.02));
    }
    a.block(look.glass, Vec3::new(xa + p, y + 0.03, z0), Vec3::new(xb - p, y + 0.035, z1));
    for (z, out) in [(z0, -1.0f32), (z1, 1.0)] {
        let zf = z + out * 0.03;
        let (lo, hi) = (zf.min(zf + out * 0.06), zf.max(zf + out * 0.06));
        for x in [xa, xb - p] {
            a.block(look.frame, Vec3::new(x, 0.0, lo), Vec3::new(x + p, y + p, hi));
        }
        a.block(look.frame, Vec3::new(xa, y - 0.12, lo), Vec3::new(xb, y + p, hi));
        let w = 0.5 * (xb - xa - 2.0 * p);
        for k in 0..2 {
            let x = xa + p + k as f32 * w;
            let f = 0.03;
            let (dz0, dz1) = (lo + 0.01 + 0.025 * k as f32, lo + 0.02 + 0.025 * k as f32);
            a.block(look.frame, Vec3::new(x, 0.01, dz0), Vec3::new(x + f, y - 0.13, dz1));
            a.block(look.frame, Vec3::new(x + w - f, 0.01, dz0), Vec3::new(x + w, y - 0.13, dz1));
            a.block(look.frame, Vec3::new(x, 0.01, dz0), Vec3::new(x + w, 0.09, dz1));
            a.block(look.frame, Vec3::new(x, y - 0.17, dz0), Vec3::new(x + w, y - 0.13, dz1));
            a.block(look.glass, Vec3::new(x + f, 0.09, dz0 + 0.004), Vec3::new(x + w - f, y - 0.17, dz0 + 0.006));
            a.block(look.shop.dark, Vec3::new(x + w - 0.08, 0.95, dz1), Vec3::new(x + w - 0.06, 1.25, dz1 + 0.03));
        }
    }
}

fn trays(kit: &mut Kit, look: &Look, plan: &Plan, racks: &[Rack], bounds: &Aabb, contained: bool, rng: &mut Rng) -> Vec<CablePort> {
    let mut ports = Vec::new();
    let y = plan.top + if contained { 0.3 } else { 0.0 } + rng.range(&(0.25..0.5));
    let width = *rng.choose(&[0.3, 0.45, 0.6]);
    let ladder = rng.chance(0.4);
    let (z0, z1) = (plan.room.min.z + 0.3, plan.rows.1 + 0.1);
    let len = z1 - z0;
    let ceiling = plan.room.max.y;
    for row in 0..2 {
        let x = 0.5 * (plan.front(row).0 + plan.back(row));
        let w = 0.5 * width;
        let mut a = kit.at(Affine3A::IDENTITY);
        if ladder {
            for sx in [-1.0f32, 1.0] {
                a.block(look.tray, Vec3::new(x + sx * w - 0.004, y, z0), Vec3::new(x + sx * w + 0.004, y + 0.08, z1));
            }
            let rungs = (len / 0.3) as usize;
            for k in 0..=rungs {
                let z = z0 + len * k as f32 / rungs as f32;
                a.block(look.tray, Vec3::new(x - w, y, z - 0.012), Vec3::new(x + w, y + 0.012, z + 0.012));
            }
        } else {
            let cell = Vec2::splat(0.05);
            let wire = 0.004;
            let bottom = Affine3A::from_translation(Vec3::new(x, y, 0.5 * (z0 + z1))) * Affine3A::from_rotation_x(FRAC_PI_2);
            a.mesh(look.tray, &wire_panel(Vec2::new(width, len), cell, wire), bottom);
            for sx in [-1.0f32, 1.0] {
                let side =
                    Affine3A::from_translation(Vec3::new(x + sx * w, y + 0.05, 0.5 * (z0 + z1))) * Affine3A::from_rotation_y(FRAC_PI_2);
                a.mesh(look.tray, &wire_panel(Vec2::new(len, 0.1), cell, wire), side);
            }
        }
        ports.push(CablePort::new(PortKind::Tray, Vec3::new(x, y, z0), Vec3::new(x, y, z1), Vec3::Y));
        let hangers = (len / 1.5).ceil() as usize;
        for k in 0..=hangers {
            let z = z0 + len * k as f32 / hangers as f32;
            a.block(look.tray, Vec3::new(x - w - 0.03, y - 0.04, z - 0.02), Vec3::new(x + w + 0.03, y - 0.005, z + 0.02));
            for sx in [-1.0f32, 1.0] {
                a.tube(look.tray, &[Vec3::new(x + sx * (w + 0.02), y - 0.04, z), Vec3::new(x + sx * (w + 0.02), ceiling, z)], 0.005, 6);
            }
        }
        let count = rng.count(&(6..24));
        for _ in 0..count {
            let r = rng.range(&(0.0025..0.0045));
            let m = look.cables[rng.below(look.cables.len().min(4))];
            let lane = x + rng.range(&(-0.85..0.85)) * (w - r - 0.01);
            let lift = y + 0.004 + r + rng.range(&(0.0..0.035));
            let knots = 8;
            let pts: Vec<Vec3> = (0..=knots)
                .map(|k| {
                    let z = z0 - 0.3 + (len + 0.3) * k as f32 / knots as f32;
                    Vec3::new(lane + rng.range(&(-0.01..0.01)), lift + rng.range(&(0.0..0.01)), z)
                })
                .collect();
            a.tube(m, &spline(&pts, 6), r, 6);
        }
        for rack in racks.iter().filter(|r| r.row == row) {
            if !rng.chance(0.7) {
                continue;
            }
            let zr = rack.pose.translation.z + rng.range(&(-0.15..0.15));
            let depth = rng.range(&(0.35..0.75)) * bounds.min.z;
            let entry = rack.pose.transform_point3(Vec3::new(0.0, plan.top - 0.01, depth));
            let m = look.cables[rng.below(look.cables.len())];
            for c in 0..rng.count(&(3..9)) {
                let r = rng.range(&(0.0025..0.0035));
                let d = Vec3::new(rng.range(&(-0.02..0.02)), 0.0, rng.range(&(-0.02..0.02))) + Vec3::Z * 0.008 * c as f32;
                let start = Vec3::new(x + rng.range(&(-0.5..0.5)) * w, y + 0.01 + r, zr - 0.25) + d;
                let over = Vec3::new(entry.x, y + 0.02 + r, zr) + d;
                let pts = [
                    start,
                    over,
                    Vec3::new(entry.x, y - 0.08, zr) + d,
                    Vec3::new(entry.x, 0.5 * (y + entry.y), zr) + d,
                    Vec3::new(entry.x, entry.y, entry.z) + d,
                ];
                a.tube(m, &spline(&pts, 8), r, 6);
            }
        }
    }
    ports
}

fn cooling(kit: &mut Kit, look: &Look, plan: &Plan, rng: &mut Rng) -> Vec<Aabb> {
    let mut boxes = Vec::new();
    for (wall, out) in [(plan.room.min.z, 1.0f32), (plan.room.max.z, -1.0)] {
        let room_to_rows = if out > 0.0 { plan.rows.0 - wall } else { wall - plan.rows.1 };
        if room_to_rows < 1.4 || !rng.chance(0.75) {
            continue;
        }
        for row in 0..2 {
            if !rng.chance(0.7) {
                continue;
            }
            let x = 0.5 * (plan.front(row).0 + plan.back(row));
            let size = Vec3::new(rng.range(&(0.9..1.25)).min(plan.deep - 0.05), rng.range(&(1.9..2.1)), rng.range(&(0.8..0.95)));
            let pose = Affine3A::from_translation(Vec3::new(x, 0.0, wall)) * Affine3A::from_rotation_y(if out > 0.0 { 0.0 } else { PI });
            let mut a = kit.at(pose);
            let (hx, d) = (0.5 * size.x, size.z);
            a.block(look.crac, Vec3::new(-hx, 0.02, 0.0), Vec3::new(hx, size.y, d));
            a.block(look.shop.dark, Vec3::new(-hx, 0.0, 0.02), Vec3::new(hx, 0.02, d - 0.02));
            let (g0, g1) = (size.y * 0.55, size.y - 0.08);
            a.block(look.grille, Vec3::new(-hx + 0.06, g0, d), Vec3::new(hx - 0.06, g1, d + 0.002));
            let slats = ((g1 - g0) / 0.03) as usize;
            for k in 0..slats {
                let y = g0 + (k as f32 + 0.5) * (g1 - g0) / slats as f32;
                a.block(look.crac, Vec3::new(-hx + 0.06, y - 0.004, d + 0.002), Vec3::new(hx - 0.06, y + 0.004, d + 0.018));
            }
            a.block(look.grille, Vec3::new(-0.003, 0.05, d), Vec3::new(0.003, g0 - 0.03, d + 0.002));
            a.block(look.shop.screen, Vec3::new(hx - 0.3, g0 - 0.25, d), Vec3::new(hx - 0.12, g0 - 0.14, d + 0.004));
            boxes.push(Aabb { min: Vec3::new(-hx, 0.0, 0.0), max: Vec3::new(hx, size.y, d + 0.02) }.transform(&pose));
        }
    }
    boxes
}

fn fixtures(
    scene: &mut Scene,
    kit: &mut Kit,
    look: &Look,
    plan: &Plan,
    contained: bool,
    rng: &mut Rng,
) -> (Vec<MaterialId>, Vec<Vec3>, f32) {
    let ceiling = plan.room.max.y;
    let width = rng.range(&(0.06..0.12));
    let (segment, gap) = (1.2, *rng.choose(&[0.0, 0.0, 0.3, 0.6]));
    let drop = if rng.chance(0.4) { 0.0 } else { rng.range(&(0.2..0.6)) };
    let mut lines: Vec<(f32, f32)> = vec![(plan.cx, if contained { plan.top - 0.01 } else { ceiling - drop })];
    for row in 0..2 {
        let (back, out) = (plan.back(row), plan.front(row).1);
        lines.push((back - out * 0.5 * plan.hot, ceiling - drop));
    }
    let (z0, z1) = (plan.room.min.z + 0.4, plan.room.max.z - 0.4);
    let mut glow = Vec::new();
    let mut lenses = Vec::new();
    let mut area = 0.0;
    for (x, y) in lines {
        let m = scene.add_material(Material { emission: Vec3::ONE, emission_strength: 0.0, ..Material::plastic(Vec3::splat(0.9), 0.3) });
        glow.push(m);
        let mut a = kit.at(Affine3A::IDENTITY);
        let mut z = z0;
        while z + segment <= z1 {
            let (lo, hi) = (Vec3::new(x - 0.5 * width - 0.01, y, z), Vec3::new(x + 0.5 * width + 0.01, y + 0.06, z + segment));
            a.block(look.housing, lo, hi);
            a.block(m, Vec3::new(x - 0.5 * width, y - 0.003, z + 0.01), Vec3::new(x + 0.5 * width, y, z + segment - 0.01));
            if y < ceiling - 0.01 {
                for zr in [z + 0.15, z + segment - 0.15] {
                    a.tube(look.housing, &[Vec3::new(x, y + 0.06, zr), Vec3::new(x, ceiling, zr)], 0.002, 4);
                }
            }
            lenses.push(Vec3::new(x, y - 0.003, z + 0.5 * segment));
            area += width * (segment - 0.02);
            z += segment + gap;
        }
    }
    let floor = (plan.room.max.x - plan.room.min.x) * (plan.room.max.z - plan.room.min.z);
    (glow, lenses, floor / (PI * area.max(1e-3)))
}

impl Datacenter {
    fn lay_out(&mut self, k: usize, rng: &mut Rng) -> Option<Mount> {
        let rack = self.racks[k];
        let work = k == self.work;
        let (door, set) = if work && !self.rear && self.doors.contains(&1) && rng.chance(0.6) {
            (1, SHUT)
        } else if work {
            (0, OPEN)
        } else {
            (0, SHUT)
        };
        let b = self.cabinet.bounds();
        let cabinet = Mount {
            joint_ranges: set,
            ..Mount::new(
                rack.pose,
                Role::Cabinet { spec: [self.spec[0], self.spec[1], self.spec[2], door] },
                Vec2::new(b.max.x + 0.03, 1.3),
                b.max.y + 0.2,
                Some(0.0),
            )
        };
        self.mounts.push(cabinet);
        let origin = rack.pose * self.cabinet.rack_origin();
        let unit = |u: u32| origin * at(Vec3::Y * (u - 1) as f32 * U);
        let device = |u: u32, units: u8, device: RackDevice| {
            Mount::new(unit(u), Role::Racked { units, device }, DEVICE_HALF, f32::from(units) * U, Some(0.0))
        };
        let blank = |u: u32, units: u8| device(u, units, RackDevice::Blank);
        let total = self.cabinet.units;
        let mut top = total;
        if !self.network.is_empty() && rng.chance(0.75) {
            if rng.chance(0.3) {
                top -= 1;
            }
            for _ in 0..rng.count(&(1..4)) {
                let h = *rng.choose(&self.network);
                if u32::from(h) > top {
                    break;
                }
                self.mounts.push(device(top + 1 - u32::from(h), h, RackDevice::Network));
                top -= u32::from(h);
            }
        }
        let mut serviced = None;
        let mut servers: Vec<(u32, u8)> = Vec::new();
        if !self.servers.is_empty() {
            let mut line = 1 + (top as f32 * rng.range(&(0.35..1.0))) as u32;
            if work {
                line = line.max((1.5 / U) as u32);
            }
            let mut u = 1 + rng.below(3) as u32;
            let mut h = *rng.choose(&self.servers);
            while u <= line {
                if rng.chance(0.25) {
                    h = *rng.choose(&self.servers);
                }
                if u + u32::from(h) - 1 > top {
                    break;
                }
                if rng.chance(0.08) {
                    if rng.chance(0.6) && self.blanks.contains(&1) {
                        self.mounts.push(blank(u, 1));
                    }
                    u += 1;
                    continue;
                }
                servers.push((u, h));
                u += u32::from(h);
            }
            if rng.chance(0.7) && self.blanks.contains(&1) {
                for v in u..=top {
                    self.mounts.push(blank(v, 1));
                }
            }
        }
        if work && !self.rear {
            let candidates: Vec<usize> = (0..servers.len())
                .filter(|&i| {
                    let (u, h) = servers[i];
                    let y = unit(u).translation.y;
                    self.serviced.contains(&h) && (0.45..1.45).contains(&y)
                })
                .collect();
            if !candidates.is_empty() {
                let i = *rng.choose(&candidates);
                let (u, h) = servers.remove(i);
                let m = Mount {
                    joint_ranges: PULLED,
                    fallback: Some(Role::Racked { units: h, device: RackDevice::Server }),
                    ..device(u, h, RackDevice::Serviced)
                };
                serviced = Some(m);
                self.mounts.push(m);
            }
        }
        for (u, h) in servers {
            let fallback = self.blanks.contains(&h).then_some(Role::Racked { units: h, device: RackDevice::Blank });
            self.mounts.push(Mount { joint_ranges: RACKED, fallback, ..device(u, h, RackDevice::Server) });
        }
        serviced
    }

    fn light(&mut self, scene: &mut Scene, rng: &mut Rng) -> f32 {
        let dim = rng.chance(0.15);
        let e = if dim { rng.log_range(&(0.3..1.0)) } else { rng.log_range(&(1.5..8.0)) };
        let color = color_temperature(rng.range(&(5500.0..7000.0)));
        let off = if rng.chance(0.2) { Some(1 + rng.below(self.glow.len() - 1)) } else { None };
        for (k, &m) in self.glow.iter().enumerate() {
            let mat = scene.material_mut(m);
            (mat.emission, mat.emission_strength) = (color, if off == Some(k) { 0.0 } else { e * self.radiance });
        }
        let mut lights = Vec::new();
        let mut work = 0.0;
        if dim || rng.chance(0.15) {
            let b = self.cabinet.bounds();
            let face = if self.rear { b.min.z - 0.2 } else { b.max.z + 0.2 };
            let target = self.racks[self.work].pose.transform_point3(Vec3::new(0.0, rng.range(&(0.5..1.5)), face));
            let a = rng.f32() * TAU;
            let position = target + Vec3::new(1.2 * a.cos(), rng.range(&(0.6..1.2)), 1.2 * a.sin());
            let (position, to) =
                if self.space.allows(position, target) { (position, target - position) } else { (target + Vec3::Y * 0.8, -Vec3::Y) };
            let outer = rng.range(&(0.6..0.9));
            work = rng.log_range(&(2.0..15.0));
            lights.push(Light::Spot {
                position,
                direction: to.normalize(),
                color: color_temperature(rng.range(&(4500.0..6500.0))),
                intensity: work * to.length_squared(),
                inner_angle: 0.6 * outer,
                outer_angle: outer,
                radius: 0.01,
            });
        }
        *scene.lights_mut() = lights;
        let focus = self.racks[self.work].pose.translation.into();
        self.bright = if e > 0.0 { self.lenses.iter().copied().filter(|l| l.distance(focus) < 6.0).collect() } else { Vec::new() };
        PI / (SHADED * e + 0.4 * work)
    }
}

impl Stage for Datacenter {
    fn name(&self) -> &str {
        "datacenter"
    }

    fn supports(&self) -> &[Support] {
        &self.supports
    }

    fn camera_space(&self) -> &CameraSpace {
        &self.space
    }

    fn bright_spots(&self) -> &[Vec3] {
        &self.bright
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

    fn sights(&self) -> &[Sight] {
        &self.sights
    }

    fn focus(&self) -> Option<Vec3> {
        Some(self.focus)
    }

    fn randomize(&mut self, scene: &mut Scene, _: &mut StageAssets, rng: &mut Rng) -> Result<Lighting> {
        let exposure = self.light(scene, rng);
        self.mounts = self.castors.clone();
        let mut serviced = None;
        for k in 0..self.racks.len() {
            if let Some(m) = self.lay_out(k, rng) {
                serviced = Some(m);
            }
        }
        let work = self.racks[self.work];
        let yaw = |pose: &Affine3A| {
            let z = pose.transform_vector3(Vec3::Z);
            z.x.atan2(z.z)
        };
        self.sights.clear();
        if let Some(m) = serviced {
            let Role::Racked { units, .. } = m.role else { unreachable!("a racked mount") };
            self.sights.push(Sight {
                center: m.pose.transform_point3(Vec3::new(0.0, f32::from(units) * U, 0.35)),
                yaw: yaw(&m.pose),
                views: Views { azimuth: -1.1..1.1, elevation: 0.25..1.25, distance: 0.35..1.3, target_jitter: 0.12 },
                share: 0.4,
            });
        }
        let k = (self.work as i64 + rng.below(3) as i64 - 1).clamp(0, self.racks.len() as i64 - 1) as usize;
        let rack = if rng.chance(0.7) || self.racks[k].row != work.row { work } else { self.racks[k] };
        let b = self.cabinet.bounds();
        let y = rng.range(&(0.3..(b.max.y - 0.2).min(1.9)));
        let (face, turn) = if self.rear { (b.min.z - 0.06, PI) } else { (b.max.z + 0.06, 0.0) };
        self.focus = match serviced {
            Some(m) => m.pose.translation.into(),
            None => work.pose.transform_point3(Vec3::new(0.0, 1.0, face)),
        };
        self.sights.push(Sight {
            center: rack.pose.transform_point3(Vec3::new(0.0, y, face)),
            yaw: yaw(&rack.pose) + turn,
            views: Views { azimuth: -0.9..0.9, elevation: -0.35..0.6, distance: 0.3..1.5, target_jitter: 0.2 },
            share: if serviced.is_some() { 0.35 } else { 0.65 },
        });
        let out = if self.rear { -1.0 } else { 1.0 };
        let toward = Vec3::new(out, 0.0, 0.0);
        let aisle_yaw = toward.x.atan2(toward.z) - self.supports[0].yaw;
        self.supports[0].views =
            Views { azimuth: aisle_yaw - 1.4..aisle_yaw + 1.4, elevation: 0.5..1.35, distance: 0.4..1.2, target_jitter: 0.08 };
        Ok(Lighting { exposure: Some(exposure) })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn halls_build_with_views_and_racks_on_mounts() {
        let intrinsics = rrender::Camera::look_at(Vec3::Z, Vec3::ZERO, Vec3::Y, 0.75, 64, 48);
        let mut missed = 0;
        for seed in 0..8 {
            let mut assets = crate::stages::room::tests::no_assets();
            assets.mounts.push(Role::Cabinet { spec: NO_CABINET });
            assets.mounts.push(Role::Racked { units: 1, device: RackDevice::Server });
            assets.mounts.push(Role::Racked { units: 2, device: RackDevice::Serviced });
            let mut scene = Scene::new();
            let mut rng = Rng::new(seed);
            let mut stage = build_hall(&mut scene, &mut assets, &mut rng).unwrap();
            stage.randomize(&mut scene, &mut assets, &mut rng).unwrap();
            let cabinets = stage.mounts().iter().filter(|m| matches!(m.role, Role::Cabinet { .. })).count();
            assert_eq!(cabinets, stage.racks.len(), "seed {seed}: a cabinet mount per rack");
            let servers = stage.mounts().iter().filter(|m| matches!(m.role, Role::Racked { .. })).count();
            assert!(servers > stage.racks.len(), "seed {seed}: {servers} devices in {} racks", stage.racks.len());
            let space = stage.camera_space();
            let s = &stage.supports()[0];
            missed += 10 - (0..10).filter(|_| crate::stage::sample_view(s, space, &intrinsics, &mut rng).is_some()).count();
            for sight in stage.sights() {
                missed += 10 - (0..10).filter(|_| crate::stage::sample_sight(sight, space, &intrinsics, &mut rng).is_some()).count();
            }
        }
        assert!(missed <= 12, "{missed} views found no camera");
    }
}
