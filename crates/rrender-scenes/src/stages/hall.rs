use std::f32::consts::{FRAC_PI_2, PI, TAU};

use crate::random::{WearRandomizer, color_temperature};
use crate::stage::{CablePort, Cabling, CameraSpace, Mount, PortKind, Role, StageAssets};
use glam::{Affine3A, Quat, Vec2, Vec3};
use rrender::Result;
use rrender::scene::{Light, MaterialId, Scene};
use rrender_model::{Aabb, AlphaMode, Material, Mesh, Rng};

use super::shell::{self, Item, Layout};
use crate::parts::containers::{self, Container, Supplies};
use crate::parts::factory::{self, Fixture, Shop};
use crate::parts::furniture::Lamp;
use crate::parts::images::{blotches, normal_map, texture};
use crate::parts::materials::Palette;
use crate::parts::mesh::world_box;
use crate::parts::place::{Boxes, at, at_yaw, on_wall, overlaps, world_boxes};
use crate::parts::shapes::{At, Kit};
use crate::parts::street::cut_rects;

const WALL: f32 = 0.25;

pub const WALKWAY: f32 = 1.2;

const CONCRETE: &[&str] = &["brushed_concrete", "concrete", "scuffed_cement", "painted_concrete_02"];
const BRICK: &[&str] = &["red_brick_03", "large_red_bricks"];

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Look {
    Assembly,
    MachineShop,
    Logistics,
}

#[derive(Clone, Copy, Debug)]
struct Opening {
    center: Vec3,
    inward: Vec3,
    half: Vec2,
    u: Vec3,
    v: Vec3,
}

pub struct Hall {
    pub size: Vec3,
    pub look: Look,
    pub zone: Affine3A,
    pub zone_half: Vec2,
    pub wall: Option<usize>,
    pub stage_zone: Option<Aabb>,
    pub space: CameraSpace,
    pub palette: Palette,
    pub shop: Shop,
    pub supplies: Supplies,
    pub items: Vec<Item>,
    pub lamps: Vec<Lamp>,
    pub focus: Vec3,
    pub columns: Vec<Vec2>,
    pub column_half: Vec2,
    pub triangles: usize,
    pub bright: Vec<Vec3>,
    pub mounts: Vec<Mount>,
    trays: Vec<CablePort>,
    mountable: Vec<Role>,
    wall_columns: Vec<Aabb>,
    roof: f32,
    fixture: Fixture,
    fixtures: Vec<(Vec3, f32, usize)>,
    fixture_spacing: Vec2,
    glow: [MaterialId; 2],
    openings: Vec<Opening>,
}

fn lens() -> Material {
    Material { base_color: Vec3::splat(0.9), ..Material::emissive(Vec3::ONE, 0.0) }
}

fn bench_size(rng: &mut Rng) -> Vec3 {
    Vec3::new(rng.range(&(1.5..2.5)), rng.range(&(0.85..0.95)), rng.range(&(0.7..0.9)))
}

fn shelving_size(rng: &mut Rng) -> Vec3 {
    Vec3::new(rng.range(&(1.0..2.0)), rng.range(&(1.8..2.5)), rng.range(&(0.4..0.6)))
}

fn cabinet_size(rng: &mut Rng) -> Vec3 {
    Vec3::new(*rng.choose(&[0.6, 0.8, 1.2]), rng.range(&(1.8..2.2)), rng.range(&(0.4..0.6)))
}

fn machine_size(rng: &mut Rng) -> Vec3 {
    Vec3::new(rng.range(&(1.8..3.5)), rng.range(&(2.0..2.8)), rng.range(&(1.5..2.4)))
}

#[derive(Clone, Copy, Debug)]
pub struct Request {
    pub half: Vec2,
    pub wall: Option<bool>,
    pub look: Option<Look>,
}

impl Request {
    pub fn zone(half: Vec2) -> Self {
        Self { half, wall: None, look: None }
    }
}

impl Hall {
    pub fn build_with(
        scene: &mut Scene,
        assets: &mut StageAssets,
        rng: &mut Rng,
        request: Request,
        plan: impl FnOnce(&mut Hall, &mut Scene, &mut StageAssets, &mut Rng) -> Result<()>,
    ) -> Result<Self> {
        let mut hall = Self::shell(scene, assets, rng, request)?;
        plan(&mut hall, scene, assets, rng)?;
        hall.furnish(scene, rng)?;
        let trays = hall.supplies.take_mounts();
        hall.mounts.extend(trays);
        Ok(hall)
    }

    pub fn shell(scene: &mut Scene, assets: &mut StageAssets, rng: &mut Rng, request: Request) -> Result<Self> {
        let zone_half = request.half;
        let look = request.look.unwrap_or_else(|| match rng.f32() {
            u if u < 0.35 => Look::Assembly,
            u if u < 0.7 => Look::MachineShop,
            _ => Look::Logistics,
        });
        let height = match look {
            Look::Assembly => rng.range(&(5.0..8.0)),
            Look::MachineShop => rng.range(&(4.5..8.5)),
            Look::Logistics => rng.range(&(8.0..11.0)),
        };
        let need = zone_half.max_element() * 2.0 + 2.0 * WALKWAY + 6.0;
        let size = Vec3::new(rng.range(&(14.0..30.0)).max(need), height, rng.range(&(16.0..34.0)).max(need));
        let mut supplies = Supplies::new(assets);
        let palette = Palette::new(scene, assets, rng)?;
        let shop = Shop::new(scene, &mut supplies, rng)?;
        let mut hall = Self {
            size,
            look,
            zone: Affine3A::IDENTITY,
            zone_half,
            wall: None,
            stage_zone: None,
            space: CameraSpace {
                bounds: Aabb {
                    min: Vec3::new(-size.x * 0.5 + 0.2, 0.1, -size.z * 0.5 + 0.2),
                    max: Vec3::new(size.x * 0.5 - 0.2, size.y - 0.3, size.z * 0.5 - 0.2),
                },
                blockers: Vec::new(),
            },
            palette,
            shop,
            supplies,
            items: Vec::new(),
            lamps: Vec::new(),
            focus: Vec3::ZERO,
            columns: Vec::new(),
            column_half: Vec2::ZERO,
            triangles: 0,
            bright: Vec::new(),
            mounts: Vec::new(),
            trays: Vec::new(),
            mountable: assets.mounts.clone(),
            wall_columns: Vec::new(),
            roof: size.y,
            fixture: Fixture::Round,
            fixtures: Vec::new(),
            fixture_spacing: Vec2::ONE,
            glow: [MaterialId(0); 2],
            openings: Vec::new(),
        };
        let wall = request.wall.unwrap_or_else(|| rng.chance(0.45));
        hall.place_zone(wall, rng);
        let mut kit = Kit::new();
        hall.add_structure(scene, &mut kit, rng)?;
        hall.add_walls(scene, &mut kit, assets, rng)?;
        hall.add_floor(scene, &mut kit, assets, rng)?;
        hall.add_fixtures(scene, &mut kit, rng)?;
        hall.add_services(&mut kit, rng);
        hall.triangles += kit.build(scene, "hall")?;
        Ok(hall)
    }

    pub fn wall_frame(&self, w: usize) -> Affine3A {
        shell::wall_frame(self.size, w)
    }

    pub fn wall_length(&self, w: usize) -> f32 {
        shell::wall_length(self.size, w)
    }

    pub fn cabling(&self, ports: Vec<CablePort>, obstacles: Vec<Aabb>) -> Cabling {
        let mut cabling = Cabling { floor: 0.0, ports, obstacles };
        cabling.ports.extend(self.trays.iter().copied());
        let furnished = self.items.iter().filter(|i| i.furnishing && i.name != "air drop");
        cabling.obstacles.extend(furnished.flat_map(|i| i.boxes.iter().copied()));
        cabling
    }

    pub fn reserve(&mut self, name: &'static str, boxes: Vec<Aabb>, solid: bool) {
        shell::reserve(&mut self.space, &mut self.items, name, boxes, solid);
    }

    fn place_zone(&mut self, wall: bool, rng: &mut Rng) {
        let h = self.zone_half;
        if wall {
            let w = rng.below(4);
            let free = (self.wall_length(w) * 0.5 - h.x - 2.0).max(0.0);
            let gap = rng.range(&(0.3..1.0));
            self.zone = self.wall_frame(w) * at(Vec3::new(rng.range(&(-free..free + 1e-3)), 0.0, h.y + gap));
            self.wall = Some(w);
        } else {
            let yaw = rng.below(4) as f32 * FRAC_PI_2;
            let ext = crate::parts::place::turned(h, yaw);
            let free = (Vec2::new(self.size.x, self.size.z) * 0.5 - ext - Vec2::splat(3.0)).max(Vec2::ZERO);
            let p = Vec2::new(rng.range(&(-free.x..free.x + 1e-3)), rng.range(&(-free.y..free.y + 1e-3)));
            self.zone = at_yaw(Vec3::new(p.x, 0.0, p.y), yaw);
        }
        let local = Aabb { min: Vec3::new(-h.x, 0.0, -h.y), max: Vec3::new(h.x, self.size.y, h.y) };
        self.stage_zone = Some(local.transform(&self.zone));
        self.focus = self.zone.transform_point3(Vec3::Y * 0.8);
    }

    fn add_structure(&mut self, scene: &mut Scene, kit: &mut Kit, rng: &mut Rng) -> Result<()> {
        let (w, d) = (self.size.x, self.size.z);
        let steel = scene.add_material(factory::structure(rng));
        self.supplies.worn(scene, steel, rng)?;
        let concrete_columns = self.look == Look::MachineShop && rng.chance(0.4);
        let column_mat =
            if concrete_columns { scene.add_material(Material::plastic(Vec3::splat(rng.range(&(0.35..0.55))), 0.85)) } else { steel };
        self.column_half = if concrete_columns { Vec2::splat(rng.range(&(0.2..0.25))) } else { Vec2::splat(0.15) };
        let (nx, nz) = ((w / rng.range(&(7.0..12.0))).round().max(1.0) as usize, (d / rng.range(&(6.0..10.0))).round().max(2.0) as usize);
        let (sx, sz) = (w / nx as f32, d / nz as f32);
        let truss = self.look != Look::Assembly || rng.chance(0.4);
        let depth = if truss { rng.range(&(1.2..2.0)) } else { rng.range(&(0.5..0.9)) };
        let h = self.size.y;
        self.roof = h + depth + 0.15;
        let keep = self.stage_zone.map(|z| Aabb { min: z.min - Vec3::splat(0.8), max: z.max + Vec3::splat(0.8) });
        let mut a = kit.at(Affine3A::IDENTITY);
        for i in 0..=nx {
            for k in 0..=nz {
                let p = Vec2::new(-w * 0.5 + i as f32 * sx, -d * 0.5 + k as f32 * sz);
                let edge = i == 0 || i == nx || k == 0 || k == nz;
                let c = self.column_half;
                let p =
                    Vec2::new(p.x.clamp(-w * 0.5 + c.x * 0.4, w * 0.5 - c.x * 0.4), p.y.clamp(-d * 0.5 + c.y * 0.4, d * 0.5 - c.y * 0.4));
                let b = Aabb { min: Vec3::new(p.x - c.x, 0.0, p.y - c.y), max: Vec3::new(p.x + c.x, h, p.y + c.y) };
                if !edge && keep.is_some_and(|z| overlaps(&b, &z, 0.0)) {
                    continue;
                }
                if concrete_columns {
                    a.block(column_mat, b.min, b.max + Vec3::Y * depth);
                } else {
                    let (f, t) = (c.x, 0.02);
                    a.block(column_mat, Vec3::new(p.x - f, 0.0, p.y - c.y), Vec3::new(p.x + f, h + depth, p.y - c.y + t));
                    a.block(column_mat, Vec3::new(p.x - f, 0.0, p.y + c.y - t), Vec3::new(p.x + f, h + depth, p.y + c.y));
                    a.block(column_mat, Vec3::new(p.x - 0.006, 0.0, p.y - c.y), Vec3::new(p.x + 0.006, h + depth, p.y + c.y));
                    a.block(
                        self.shop.galvanized,
                        Vec3::new(p.x - f - 0.05, 0.0, p.y - c.y - 0.05),
                        Vec3::new(p.x + f + 0.05, 0.02, p.y + c.y + 0.05),
                    );
                }
                if edge {
                    self.wall_columns.push(b);
                } else {
                    self.columns.push(p);
                    self.items.push(Item { name: "column", boxes: vec![b], solid: true, furnishing: false });
                    self.space.blockers.push(b);
                }
            }
        }
        for k in 0..=nz {
            let z = (-d * 0.5 + k as f32 * sz).clamp(-d * 0.5 + 0.15, d * 0.5 - 0.15);
            if truss {
                let chord = 0.12;
                a.block(steel, Vec3::new(-w * 0.5, h, z - 0.08), Vec3::new(w * 0.5, h + chord, z + 0.08));
                a.block(steel, Vec3::new(-w * 0.5, h + depth - chord, z - 0.08), Vec3::new(w * 0.5, h + depth, z + 0.08));
                let panels = (w / (depth * 1.2)).round().max(2.0) as usize;
                for p in 0..panels {
                    let (x0, x1) = (-w * 0.5 + w * p as f32 / panels as f32, -w * 0.5 + w * (p + 1) as f32 / panels as f32);
                    a.block(steel, Vec3::new(x0 - 0.03, h + chord, z - 0.04), Vec3::new(x0 + 0.03, h + depth - chord, z + 0.04));
                    let (ya, yb) = if p % 2 == 0 { (h + chord, h + depth - chord) } else { (h + depth - chord, h + chord) };
                    member(&mut a, steel, Vec3::new(x0, ya, z), Vec3::new(x1, yb, z), Vec2::new(0.06, 0.08));
                }
            } else {
                let f = 0.15;
                a.block(steel, Vec3::new(-w * 0.5, h, z - f), Vec3::new(w * 0.5, h + 0.025, z + f));
                a.block(steel, Vec3::new(-w * 0.5, h + depth - 0.025, z - f), Vec3::new(w * 0.5, h + depth, z + f));
                a.block(steel, Vec3::new(-w * 0.5, h, z - 0.008), Vec3::new(w * 0.5, h + depth, z + 0.008));
            }
        }
        let np = (w / rng.range(&(2.0..3.0))).round().max(2.0) as usize;
        for i in 1..np {
            let x = -w * 0.5 + w * i as f32 / np as f32;
            a.block(steel, Vec3::new(x - 0.04, h + depth, -d * 0.5), Vec3::new(x + 0.04, h + depth + 0.15, d * 0.5));
        }
        let mut holes: Vec<[f32; 4]> = Vec::new();
        if rng.chance(match self.look {
            Look::MachineShop => 0.4,
            _ => 0.65,
        }) {
            let strips = rng.chance(0.5);
            let width = rng.range(&(1.2..2.4));
            let every = 1 + rng.below(3);
            for i in (1..np).step_by(every) {
                let x = -w * 0.5 + w * (i as f32 - 0.5) / np as f32;
                for k in 0..nz {
                    let (z0, z1) = (-d * 0.5 + k as f32 * sz + 0.4, -d * 0.5 + (k + 1) as f32 * sz - 0.4);
                    let (z0, z1) = if strips { (z0, z1) } else { ((z0 + z1) * 0.5 - 1.2, (z0 + z1) * 0.5 + 1.2) };
                    holes.push([x - width * 0.5, z0, x + width * 0.5, z1]);
                }
            }
        }
        let roof_mat_normal = scene.add_texture(normal_map(64, 8, 0.03, |u, _| ribs(u, 0.2)))?;
        let roof_mat = scene.add_material(Material {
            normal_texture: Some(roof_mat_normal),
            uv_scale: Vec2::new(1.0 / 0.2, 1.0),
            ..Material::metal(Vec3::splat(rng.range(&(0.5..0.75))), 0.45)
        });
        let (hx, hz) = (w * 0.5 + WALL, d * 0.5 + WALL);
        for r in cut_rects([-hx, -hz, hx, hz], &holes) {
            a.block(roof_mat, Vec3::new(r[0], self.roof, r[1]), Vec3::new(r[2], self.roof + 0.2, r[3]));
        }
        for hole in &holes {
            let (x0, z0, x1, z1) = (hole[0], hole[1], hole[2], hole[3]);
            let y = self.roof;
            for (min, max) in [
                (Vec3::new(x0 - 0.05, y, z0 - 0.05), Vec3::new(x0, y + 0.5, z1 + 0.05)),
                (Vec3::new(x1, y, z0 - 0.05), Vec3::new(x1 + 0.05, y + 0.5, z1 + 0.05)),
                (Vec3::new(x0, y, z0 - 0.05), Vec3::new(x1, y + 0.5, z0)),
                (Vec3::new(x0, y, z1), Vec3::new(x1, y + 0.5, z1 + 0.05)),
            ] {
                a.block(self.shop.white, min, max);
            }
            let bars = ((z1 - z0) / 1.2).floor() as usize;
            for b in 1..=bars {
                let z = z0 + (z1 - z0) * b as f32 / (bars + 1) as f32;
                a.block(self.shop.galvanized, Vec3::new(x0, y + 0.4, z - 0.02), Vec3::new(x1, y + 0.45, z + 0.02));
            }
            let center = Vec3::new((x0 + x1) * 0.5, y + 0.3, (z0 + z1) * 0.5);
            self.openings.push(Opening {
                center,
                inward: Vec3::NEG_Y,
                half: Vec2::new((x1 - x0) * 0.5, (z1 - z0) * 0.5),
                u: Vec3::X,
                v: Vec3::Z,
            });
        }
        Ok(())
    }

    fn add_walls(&mut self, scene: &mut Scene, kit: &mut Kit, assets: &mut StageAssets, rng: &mut Rng) -> Result<()> {
        let top = self.roof + 0.2;
        let panel_normal = scene.add_texture(normal_map(8, 64, 0.02, |_, v| ribs(v, 0.25)))?;
        let panel = scene.add_material(Material {
            normal_texture: Some(panel_normal),
            uv_scale: Vec2::ONE,
            ..Material::plastic(
                *rng.choose(&[Vec3::splat(0.75), Vec3::new(0.72, 0.72, 0.68), Vec3::splat(0.5), Vec3::new(0.3, 0.38, 0.42)]),
                0.45,
            )
        });
        self.supplies.worn(scene, panel, rng)?;
        let base_kind = match self.look {
            Look::Assembly => rng.below(2),
            _ => rng.below(4),
        };
        let base_mat = match base_kind {
            0 => panel,
            1 => scene.add_material(Material::plastic(Vec3::splat(rng.range(&(0.45..0.65))), 0.85)),
            2 => {
                let tex = scene.add_texture(block_texture(rng.below(1000) as u32))?;
                let paint =
                    *rng.choose(&[Vec3::splat(0.75), Vec3::new(0.7, 0.68, 0.6), Vec3::new(0.35, 0.45, 0.5), Vec3::new(0.5, 0.52, 0.45)]);
                scene.add_material(Material {
                    base_color_texture: Some(tex),
                    uv_scale: Vec2::new(1.0 / 0.8, 1.0 / 0.4),
                    ..Material::plastic(paint, 0.8)
                })
            }
            _ => match assets.named_material(scene, BRICK, rng)? {
                Some(m) => m,
                None => {
                    let tex = scene.add_texture(block_texture(rng.below(1000) as u32))?;
                    scene.add_material(Material {
                        base_color_texture: Some(tex),
                        uv_scale: Vec2::new(1.0 / 0.8, 1.0 / 0.4),
                        ..Material::plastic(Vec3::new(0.45, 0.18, 0.1), 0.85)
                    })
                }
            },
        };
        self.supplies.worn(scene, base_mat, rng)?;
        let dado = if base_kind == 0 {
            0.0
        } else if rng.chance(0.25) {
            top
        } else {
            rng.range(&(1.5..4.0))
        };
        let door_mat_normal = scene.add_texture(normal_map(8, 64, 0.04, |_, v| ribs(v, 0.5)))?;
        let door_mat = scene.add_material(Material {
            normal_texture: Some(door_mat_normal),
            ..Material::plastic(
                *rng.choose(&[Vec3::splat(0.6), Vec3::new(0.05, 0.12, 0.3), Vec3::new(0.5, 0.05, 0.03), Vec3::splat(0.2)]),
                0.4,
            )
        });
        self.supplies.worn(scene, door_mat, rng)?;
        let mut holes: [Vec<[f32; 4]>; 4] = Default::default();
        let window_walls: Vec<usize> = (0..4).filter(|&w| Some(w) != self.wall && rng.chance(0.45)).collect();
        for &w in &window_walls {
            let len = self.wall_length(w);
            let y0 = rng.range(&(2.5..(self.size.y - 2.0).max(2.6)));
            let y1 = (y0 + rng.range(&(1.0..2.5))).min(self.size.y - 0.3);
            let (pane, gap) = (rng.range(&(1.5..3.5)), rng.range(&(0.3..2.5)));
            let mut x = -len * 0.5 + rng.range(&(1.0..3.0));
            while x + pane < len * 0.5 - 1.0 {
                holes[w].push([x, y0, x + pane, y1]);
                x += pane + gap;
            }
        }
        let mut doors = Vec::new();
        let dock = self.look == Look::Logistics && rng.chance(0.6);
        for _ in 0..if dock { 2 + rng.below(3) } else { 1 } {
            let w = (0..4).filter(|&w| Some(w) != self.wall).nth(rng.below(3)).unwrap_or(1);
            let len = self.wall_length(w);
            let (dw, dh) = if dock { (3.0, 3.2) } else { (rng.range(&(3.5..5.0)), rng.range(&(3.5..4.5)).min(self.size.y - 0.5)) };
            let x = rng.range(&(-len * 0.5 + 1.0..(len * 0.5 - dw - 1.0).max(-len * 0.5 + 1.1)));
            let hole = [x, 0.0, x + dw, dh];
            if holes[w].iter().all(|o| hole[2] + 0.5 < o[0] || hole[0] > o[2] + 0.5 || hole[3] + 0.3 < o[1]) {
                holes[w].push(hole);
                doors.push((w, hole));
            }
        }
        let mut a = kit.at(Affine3A::IDENTITY);
        for (w, holes) in holes.iter().enumerate() {
            let frame = self.wall_frame(w);
            let len = self.wall_length(w) + 2.0 * WALL;
            for r in cut_rects([-len * 0.5, 0.0, len * 0.5, top], holes) {
                for (y0, y1, m) in [(r[1], r[3].min(dado), base_mat), (r[1].max(dado), r[3], panel)] {
                    if y1 - y0 > 1e-3 {
                        let (p, q) = (frame.transform_point3(Vec3::new(r[0], y0, -WALL)), frame.transform_point3(Vec3::new(r[2], y1, 0.0)));
                        a.mesh(m, &world_box(p.min(q), p.max(q)), Affine3A::IDENTITY);
                    }
                }
            }
            if dado > 0.0 && dado < top {
                let (p, q) = (
                    frame.transform_point3(Vec3::new(-len * 0.5, dado - 0.03, 0.0)),
                    frame.transform_point3(Vec3::new(len * 0.5, dado, 0.04)),
                );
                a.block(self.shop.galvanized, p.min(q), p.max(q));
            }
            for o in holes {
                let door = o[1] == 0.0;
                let mut f = a.then(frame);
                for (min, max) in [
                    (Vec3::new(o[0] - 0.08, o[1], -WALL), Vec3::new(o[0], o[3], 0.03)),
                    (Vec3::new(o[2], o[1], -WALL), Vec3::new(o[2] + 0.08, o[3], 0.03)),
                    (Vec3::new(o[0] - 0.08, o[3], -WALL), Vec3::new(o[2] + 0.08, o[3] + 0.08, 0.03)),
                ] {
                    f.block(if door { self.shop.yellow } else { self.shop.galvanized }, min, max);
                }
                if door {
                    f.block(door_mat, Vec3::new(o[0], 0.0, -WALL * 0.6), Vec3::new(o[2], o[3], -WALL * 0.4));
                    let n = (o[3] / 0.5).floor() as usize;
                    for k in 1..n {
                        let y = k as f32 * o[3] / n as f32;
                        f.block(self.shop.black, Vec3::new(o[0], y - 0.006, -WALL * 0.4), Vec3::new(o[2], y + 0.006, -WALL * 0.4 + 0.004));
                    }
                    if rng.chance(0.5) {
                        let wx = (o[0] + o[2]) * 0.5;
                        f.block(
                            self.shop.glass,
                            Vec3::new(o[0] + 0.3, o[3] * 0.55, -WALL * 0.4),
                            Vec3::new(o[2] - 0.3, o[3] * 0.55 + 0.35, -WALL * 0.4 + 0.006),
                        );
                        f.block(self.shop.dark, Vec3::new(wx - 0.4, 0.0, -WALL * 0.4), Vec3::new(wx + 0.4, 0.08, -WALL * 0.4 + 0.01));
                    }
                } else {
                    f.block(self.shop.galvanized, Vec3::new(o[0], o[1] - 0.04, -WALL), Vec3::new(o[2], o[1], 0.06));
                    let bars = ((o[2] - o[0]) / 1.0).floor() as usize;
                    for b in 1..=bars {
                        let x = o[0] + (o[2] - o[0]) * b as f32 / (bars + 1) as f32;
                        f.block(
                            self.shop.galvanized,
                            Vec3::new(x - 0.025, o[1], -WALL * 0.5),
                            Vec3::new(x + 0.025, o[3], -WALL * 0.5 + 0.06),
                        );
                    }
                    let center = frame.transform_point3(Vec3::new((o[0] + o[2]) * 0.5, (o[1] + o[3]) * 0.5, 0.0));
                    let (u, v) = (frame.transform_vector3(Vec3::X), Vec3::Y);
                    self.openings.push(Opening {
                        center,
                        inward: frame.transform_vector3(Vec3::Z),
                        half: Vec2::new((o[2] - o[0]) * 0.5, (o[3] - o[1]) * 0.5),
                        u,
                        v,
                    });
                }
            }
        }
        for (w, o) in doors {
            let b = Aabb { min: Vec3::new(o[0] - 0.5, 0.0, 0.0), max: Vec3::new(o[2] + 0.5, o[3], 4.0) }.transform(&self.wall_frame(w));
            self.items.push(Item { name: "door", boxes: vec![b], solid: false, furnishing: false });
        }
        Ok(())
    }

    fn add_floor(&mut self, scene: &mut Scene, kit: &mut Kit, assets: &mut StageAssets, rng: &mut Rng) -> Result<()> {
        let epoxy = self.look == Look::Assembly && rng.chance(0.7) || rng.chance(0.15);
        let floor_mat = if epoxy {
            let c = *rng.choose(&[
                Vec3::splat(0.4),
                Vec3::new(0.25, 0.3, 0.25),
                Vec3::new(0.3, 0.33, 0.36),
                Vec3::new(0.5, 0.48, 0.42),
                Vec3::new(0.12, 0.25, 0.15),
            ]);
            scene.add_material(Material::plastic(c * rng.range(&(0.8..1.2)), rng.range(&(0.12..0.35))).clearcoat(0.4, 0.1))
        } else {
            match assets.named_material(scene, CONCRETE, rng)? {
                Some(m) => m,
                None => scene.add_material(Material::plastic(Vec3::splat(rng.range(&(0.3..0.5))), rng.range(&(0.4..0.8)))),
            }
        };
        let mut wear = WearRandomizer {
            clearcoat_probability: 0.0,
            library: assets.finishes.clone(),
            dust_probability: 0.6,
            grime_probability: 0.7,
            ..Default::default()
        };
        wear.apply(scene, floor_mat, rng)?;
        let (hx, hz) = (self.size.x * 0.5 + WALL, self.size.z * 0.5 + WALL);
        let slab = world_box(Vec3::new(-hx, -0.3, -hz), Vec3::new(hx, 0.0, hz));
        self.triangles += slab.triangle_count();
        let id = scene.add_mesh(slab)?;
        let i = scene.add_instance(id, floor_mat, Affine3A::IDENTITY);
        scene.instance_mut(i).name = "floor".into();

        let line_color = *rng.choose(&[Vec3::new(0.75, 0.5, 0.01), Vec3::new(0.75, 0.5, 0.01), Vec3::splat(0.8)]);
        let line = scene.add_material(Material::plastic(line_color, 0.45));
        self.supplies.worn(scene, line, rng)?;
        let mut a = kit.at(Affine3A::IDENTITY);
        let z = self.zone_half + Vec2::splat(rng.range(&(0.3..WALKWAY)));
        let lw = rng.range(&(0.05..0.12));
        let mut f = a.then(self.zone);
        for (min, max) in [
            (Vec2::new(-z.x, -z.y), Vec2::new(z.x, -z.y + lw)),
            (Vec2::new(-z.x, z.y - lw), Vec2::new(z.x, z.y)),
            (Vec2::new(-z.x, -z.y + lw), Vec2::new(-z.x + lw, z.y - lw)),
            (Vec2::new(z.x - lw, -z.y + lw), Vec2::new(z.x, z.y - lw)),
        ] {
            f.block(line, Vec3::new(min.x, 0.0, min.y), Vec3::new(max.x, 0.0015, max.y));
        }
        if rng.chance(0.5) {
            let stripes = ((2.0 * z.x) / 0.3).floor() as usize;
            for s in 0..stripes {
                let x = -z.x + 0.15 + s as f32 * 0.3;
                f.mesh(
                    line,
                    &Mesh::cuboid(Vec3::new(0.08, 0.0015, 0.5)),
                    at(Vec3::new(x, 0.00075, z.y + 0.35)) * Affine3A::from_rotation_y(0.6),
                );
            }
        }
        let along_z = rng.chance(0.5);
        let (width, at_) = (rng.range(&(3.0..4.5)), rng.range(&(-0.3..0.3)));
        let (len, across) = if along_z { (self.size.z, self.size.x) } else { (self.size.x, self.size.z) };
        let c = at_ * across;
        for s in [-1.0f32, 1.0] {
            let o = c + s * width * 0.5;
            let (min, max) = if along_z {
                (Vec3::new(o - lw * 0.5, 0.0, -len * 0.5), Vec3::new(o + lw * 0.5, 0.0012, len * 0.5))
            } else {
                (Vec3::new(-len * 0.5, 0.0, o - lw * 0.5), Vec3::new(len * 0.5, 0.0012, o + lw * 0.5))
            };
            let gap = self.stage_zone.map(|b| Aabb { min: b.min - Vec3::splat(WALKWAY), max: b.max + Vec3::splat(WALKWAY) });
            let (axis, lo, hi) = if along_z { (2, min.z, max.z) } else { (0, min.x, max.x) };
            let mut pieces = vec![(lo, hi)];
            if let Some(g) = gap.filter(|g| overlaps(g, &Aabb { min, max: max + Vec3::Y * 0.01 }, 0.0)) {
                pieces = vec![(lo, g.min[axis]), (g.max[axis], hi)];
            }
            for (p0, p1) in pieces {
                if p1 - p0 > 0.1 {
                    let (mut mn, mut mx) = (min, max);
                    mn[axis] = p0;
                    mx[axis] = p1;
                    a.block(line, mn, mx);
                }
            }
        }
        if self.look != Look::Logistics && rng.chance(0.35) {
            let green = scene.add_material(Material::plastic(Vec3::new(0.06, 0.22, 0.08), 0.4));
            self.supplies.worn(scene, green, rng)?;
            let o = c + width * 0.5 + 0.2;
            let (min, max) = if along_z {
                (Vec3::new(o, 0.0, -self.size.z * 0.5), Vec3::new(o + 1.2, 0.001, self.size.z * 0.5))
            } else {
                (Vec3::new(-self.size.x * 0.5, 0.0, o), Vec3::new(self.size.x * 0.5, 0.001, o + 1.2))
            };
            let clear = self.stage_zone.is_none_or(|z| !overlaps(&z, &Aabb { min, max: max + Vec3::Y }, 0.0));
            if clear {
                a.block(green, min, max);
            }
        }
        let stains = match self.look {
            Look::MachineShop => 8 + rng.below(12),
            _ => rng.below(6),
        };
        if stains > 0 {
            let tex = scene.add_texture(blotches(rng.below(1000) as u32, 9.0, 0.9, 0.75))?;
            let oil = scene.add_material(Material {
                alpha_mode: AlphaMode::Mask(0.5),
                base_color_texture: Some(tex),
                ..Material::plastic(Vec3::new(0.11, 0.1, 0.085) * rng.range(&(0.6..1.3)), rng.range(&(0.15..0.35)))
            });
            for _ in 0..stains {
                let near = rng.chance(0.6);
                let p = if near {
                    self.focus + Vec3::new(rng.range(&(-6.0..6.0)), 0.0, rng.range(&(-6.0..6.0)))
                } else {
                    Vec3::new(rng.range(&(-0.45..0.45)) * self.size.x, 0.0, rng.range(&(-0.45..0.45)) * self.size.z)
                };
                let s = rng.range(&(0.15..0.8));
                let cell = Vec2::new(rng.below(2) as f32, rng.below(2) as f32) * 0.5;
                let mut quad = Mesh::plane(1.0, 1.0);
                for uv in &mut quad.uvs {
                    *uv = cell + *uv * 0.5;
                }
                let pose = at(Vec3::new(p.x, 0.0008 + rng.f32() * 0.0004, p.z))
                    * Affine3A::from_rotation_y(rng.f32() * TAU)
                    * Affine3A::from_scale(Vec3::new(s, 1.0, s * rng.range(&(0.6..1.0))));
                a.mesh(oil, &quad, pose);
            }
        }
        Ok(())
    }

    fn add_fixtures(&mut self, scene: &mut Scene, kit: &mut Kit, rng: &mut Rng) -> Result<()> {
        self.fixture = match self.look {
            Look::Assembly => *rng.choose(&[Fixture::Linear, Fixture::Linear, Fixture::Round]),
            Look::MachineShop if self.size.y < 7.0 && rng.chance(0.6) => Fixture::Batten,
            Look::MachineShop => *rng.choose(&[Fixture::Round, Fixture::Batten, Fixture::Linear]),
            Look::Logistics => *rng.choose(&[Fixture::Round, Fixture::Round, Fixture::Linear]),
        };
        let spacing = match self.fixture {
            Fixture::Batten => Vec2::new(rng.range(&(2.5..4.0)), rng.range(&(3.0..5.0))),
            _ => Vec2::splat(rng.range(&(4.0..7.0))),
        };
        let glow = || Material { base_color: Vec3::splat(0.9), ..Material::emissive(Vec3::ONE, 0.0) };
        self.glow = [scene.add_material(glow()), scene.add_material(glow())];
        let (nx, nz) = ((self.size.x / spacing.x).round().max(1.0) as usize, (self.size.z / spacing.y).round().max(1.0) as usize);
        self.fixture_spacing = Vec2::new(self.size.x / nx as f32, self.size.z / nz as f32);
        let drop = match self.fixture {
            Fixture::Batten => rng.range(&(0.5..1.5)).min(self.size.y - 3.2),
            _ => rng.range(&(0.4..1.2)),
        };
        let mount = self.roof;
        let hang = mount - self.size.y + drop;
        let mut a = kit.at(Affine3A::IDENTITY);
        for i in 0..nx {
            for k in 0..nz {
                let p = Vec3::new(
                    (i as f32 + 0.5) * self.fixture_spacing.x - self.size.x * 0.5,
                    mount,
                    (k as f32 + 0.5) * self.fixture_spacing.y - self.size.z * 0.5,
                );
                let (lens, area) = factory::fixture(&mut a.then(at(p)), &self.shop, self.glow[k % 2], self.fixture, hang);
                self.fixtures.push((p + lens, area, k));
            }
        }
        self.space.bounds.max.y = self.space.bounds.max.y.min(self.size.y - drop - 0.3);
        Ok(())
    }

    fn add_services(&mut self, kit: &mut Kit, rng: &mut Rng) {
        let h = self.size.y;
        let mut a = kit.at(Affine3A::IDENTITY);
        for _ in 0..1 + rng.below(2) {
            let x = rng.range(&(-0.4..0.4)) * self.size.x;
            let y = h - rng.range(&(0.3..0.8));
            let pose = at(Vec3::new(x, y, self.size.z * 0.5)) * Affine3A::from_rotation_y(FRAC_PI_2);
            let width = rng.range(&(0.3..0.6));
            factory::cable_tray(&mut a.then(pose), &self.shop, rng, self.size.z, width, self.roof - y);
            let (from, to) = (Vec3::new(x, y, -self.size.z * 0.5), Vec3::new(x, y, self.size.z * 0.5));
            self.trays.push(CablePort::new(PortKind::Tray, from, to, Vec3::Y));
        }
        if self.look != Look::Assembly || rng.chance(0.4) {
            let y = self.roof - 0.25;
            let x = rng.range(&(-0.3..0.3)) * self.size.x;
            let red = self.shop.red;
            a.tube(red, &[Vec3::new(x, y, -self.size.z * 0.5), Vec3::new(x, y, self.size.z * 0.5)], 0.05, 10);
            let n = (self.size.z / 3.0) as usize;
            for k in 1..n {
                let z = -self.size.z * 0.5 + k as f32 * 3.0;
                a.tube(red, &[Vec3::new(-self.size.x * 0.5, y, z), Vec3::new(self.size.x * 0.5, y, z)], 0.02, 6);
            }
        }
        let w = rng.below(4);
        let len = self.wall_length(w);
        let drops: Vec<f32> = (0..2 + rng.below(4)).map(|_| rng.range(&(0.5..len - 0.5))).collect();
        let pose = self.wall_frame(w) * at(Vec3::new(-len * 0.5, 3.0, 0.12));
        let units = factory::air_line(&mut a.then(pose), &self.shop, len, 0.12, &drops, 1.4);
        let (half, depth) = crate::parts::workbench::AIR_UNIT;
        for (&x, unit) in drops.iter().zip(units) {
            let b = Aabb { min: Vec3::new(x - 0.32, -2.2, -0.12), max: Vec3::new(x + 0.32, 0.0, 0.12) }.transform(&pose);
            self.items.push(Item { name: "air drop", boxes: vec![b], solid: false, furnishing: false });
            if self.mountable.contains(&Role::ServiceUnit) {
                self.mounts.push(Mount::new(pose * unit, Role::ServiceUnit, half, depth, Some(0.0)));
            }
        }
    }

    pub fn furnish(&mut self, scene: &mut Scene, rng: &mut Rng) -> Result<()> {
        let mut layout = Layout::new(Kit::new(), std::mem::take(&mut self.items), self.size, 0.0);
        if let Some(z) = self.stage_zone {
            layout.keep_out.push(Aabb { min: z.min - Vec3::new(WALKWAY, 0.0, WALKWAY), max: z.max + Vec3::new(WALKWAY, 0.0, WALKWAY) });
        }
        let gitterbox = containers::mesh_box(scene, &mut self.supplies, rng)?;
        let columns = self.columns.clone();
        for p in columns {
            let d = Vec2::new(p.x - self.focus.x, p.y - self.focus.z).length();
            if d > 20.0 {
                continue;
            }
            if self.look != Look::Assembly || rng.chance(0.5) {
                let pose = at(Vec3::new(p.x, 0.0, p.y));
                let mut kit = Kit::new();
                let boxes = factory::column_guard(&mut kit.at(pose), &self.shop, self.column_half, rng.range(&(0.6..1.2)));
                layout.force(kit, "column guard", pose, &boxes);
            }
            if rng.chance(0.3) {
                let face = rng.below(4) as f32 * FRAC_PI_2;
                let out = self.column_half.x + 0.07;
                let pose = at(Vec3::new(p.x, 0.0, p.y)) * Affine3A::from_rotation_y(face) * at(Vec3::Z * out);
                layout.place(
                    &mut |a, rng| {
                        if rng.chance(0.5) {
                            factory::fire_point(a, &self.shop, rng)
                        } else {
                            {
                                let y = rng.range(&(1.6..2.4));
                                factory::sign(a, &self.shop, rng, y)
                            }
                        }
                    },
                    "column sign",
                    pose,
                    false,
                    rng,
                );
            }
        }
        self.furnish_mounts(&mut layout, rng);
        self.furnish_walls(scene, &mut layout, &gitterbox, rng)?;
        self.furnish_floor(scene, &mut layout, &gitterbox, rng)?;
        let (items, triangles) = layout.finish(scene, "equipment", &mut self.space)?;
        self.items = items;
        self.triangles += triangles;
        self.palette.print_textures(scene)
    }

    fn stack_light(&mut self, spot: Option<Vec3>) {
        if let Some(p) = spot.filter(|_| self.mountable.contains(&Role::StackLight)) {
            self.mounts.push(Mount::new(at(p), Role::StackLight, Vec2::splat(0.06), 0.6, None));
        }
    }

    fn furnish_mounts(&mut self, layout: &mut Layout, rng: &mut Rng) {
        let boxes = [
            (Role::ControlBox, 0.7, Vec2::new(0.3, 0.4), 0.26, 1.5..1.75),
            (Role::ServiceUnit, 0.5, Vec2::new(0.45, 0.25), 0.25, 1.2..1.6),
        ];
        for (role, chance, half, depth, height) in boxes {
            if !self.mountable.contains(&role) || !rng.chance(chance) {
                continue;
            }
            for _ in 0..30 {
                let Some((point, out)) = self.wall_spot(rng) else { break };
                let mount = Mount::new(on_wall(point + Vec3::Y * rng.range(&height), out), role, half, depth, Some(0.0));
                let world = mount.envelope();
                let clear = self.wall_columns.iter().chain(&self.stage_zone).all(|b| !overlaps(&world, b, 0.0));
                if clear && layout.fits(&[world], false) {
                    layout.keep("mount", vec![world], true);
                    self.mounts.push(mount);
                    break;
                }
            }
        }
        if !self.mountable.contains(&Role::Large) {
            return;
        }
        let mut kit = Kit::new();
        for _ in 0..30 {
            let zone = self.stage_zone.unwrap_or(Aabb { min: self.focus, max: self.focus });
            let reach = (zone.max - zone.min) * 0.5;
            let r = Vec2::new(reach.x, reach.z).length() + WALKWAY + rng.range(&(0.8..4.0));
            let a = rng.f32() * TAU;
            let p = self.focus + Vec3::new(a.cos() * r, 0.0, a.sin() * r);
            let to = self.focus - p;
            let yaw = (to.x.atan2(to.z) / FRAC_PI_2).round() * FRAC_PI_2;
            let pose = at(Vec3::new(p.x, 0.0, p.z)) * Affine3A::from_rotation_y(yaw);
            let on_pallet = rng.chance(0.5);
            let (half, base) = if on_pallet { (Vec2::new(0.6, 0.4), 0.144) } else { (Vec2::new(0.55, 0.45), 0.0) };
            let height = 1.0;
            let local = (Vec3::new(-half.x, 0.0, -half.y), Vec3::new(half.x, base + height, half.y));
            let world = world_boxes(pose, &vec![local]);
            if !layout.fits(&world, true) {
                continue;
            }
            if on_pallet {
                factory::pallet(&mut kit.at(pose), &self.shop);
            }
            layout.kit.absorb(kit);
            layout.add("mount", pose, &vec![local], true);
            self.mounts.push(Mount::new(pose * at(Vec3::Y * base), Role::Large, half - Vec2::splat(0.02), height, Some(0.0)));
            break;
        }
    }

    fn wall_spot(&self, rng: &mut Rng) -> Option<(Vec3, Vec3)> {
        let half = self.zone_half;
        if let Some(w) = self.wall.filter(|_| rng.chance(0.5)) {
            let frame = self.wall_frame(w);
            let center = frame.inverse().transform_point3(self.zone.translation.into());
            let x = center.x + rng.range(&(-half.x - 3.0..half.x + 3.0));
            return Some((frame.transform_point3(Vec3::new(x, 0.0, 0.005)), frame.transform_vector3(Vec3::Z)));
        }
        let mut faces: Vec<(Vec3, Vec3)> = Vec::new();
        for w in 0..4 {
            let frame = self.wall_frame(w);
            let near = frame.inverse().transform_point3(self.focus);
            let len = self.wall_length(w);
            if near.z < 6.0 {
                let x = (near.x + rng.range(&(-3.0..3.0))).clamp(-len * 0.5 + 0.5, len * 0.5 - 0.5);
                faces.push((frame.transform_point3(Vec3::new(x, 0.0, 0.005)), frame.transform_vector3(Vec3::Z)));
            }
        }
        for c in &self.columns {
            let d = Vec2::new(self.focus.x - c.x, self.focus.z - c.y);
            if d.length() > 7.0 {
                continue;
            }
            let (out, off) = if d.x.abs() > d.y.abs() {
                (Vec3::X * d.x.signum(), self.column_half.x)
            } else {
                (Vec3::Z * d.y.signum(), self.column_half.y)
            };
            faces.push((Vec3::new(c.x, 0.0, c.y) + out * (off + 0.005), out));
        }
        (!faces.is_empty()).then(|| *rng.choose(&faces))
    }

    fn furnish_walls(&mut self, scene: &mut Scene, layout: &mut Layout, gitterbox: &Container, rng: &mut Rng) -> Result<()> {
        for w in 0..4 {
            let frame = self.wall_frame(w);
            let len = self.wall_length(w);
            let near = frame.inverse().transform_point3(self.focus);
            if near.z > 14.0 {
                continue;
            }
            let mut x = -len * 0.5 + rng.range(&(0.3..1.5));
            let end = len * 0.5 - 0.3;
            while x < end {
                if (x - near.x).abs() > 14.0 {
                    x += 1.0;
                    continue;
                }
                let kind = self.wall_piece(rng);
                let bench_glow = (kind == Piece::Bench).then(|| scene.add_material(lens()));
                let mut kit = Kit::new();
                let mut lamp = None;
                let (mut light, mut cabinet) = (None, None);
                let piece = &mut |a: &mut At, rng: &mut Rng| -> Boxes {
                    match kind {
                        Piece::Rack => {
                            let bays = 1 + rng.below(4);
                            let h = rng.range(&(4.0..(self.size.y - 0.5).min(9.0)));
                            factory::pallet_rack(a, &self.shop, &self.palette, rng, bays, 1.1, h)
                        }
                        Piece::Shelving => {
                            let size = shelving_size(rng);
                            factory::shelving(a, &self.shop, &self.palette, rng, size)
                        }
                        Piece::Cabinet => {
                            let size = cabinet_size(rng);
                            let (boxes, spec) = factory::cabinet(a, &self.shop, &self.supplies, rng, size);
                            cabinet = spec;
                            boxes
                        }
                        Piece::Bench => {
                            let glow = bench_glow.expect("made for benches");
                            let size = bench_size(rng);
                            let (boxes, l) = factory::workbench(a, &self.shop, glow, rng, size);
                            lamp = Some(l);
                            boxes
                        }
                        Piece::Machine => {
                            let size = machine_size(rng);
                            let (boxes, corner) = factory::machine_tool(a, &self.shop, rng, size);
                            light = Some(corner);
                            boxes
                        }
                        Piece::Pallet => {
                            let max = rng.range(&(0.6..1.8));
                            let top = factory::loaded_pallet(a, &self.shop, &self.palette, rng, max);
                            vec![(Vec3::new(-0.6, 0.0, -0.4), Vec3::new(0.6, top, 0.4))]
                        }
                        Piece::Gitterbox => vec![(Vec3::new(-0.64, 0.0, -0.44), Vec3::new(0.64, 0.97 * (1 + rng.below(3)) as f32, 0.44))],
                    }
                };
                let boxes = piece(&mut kit.at(Affine3A::IDENTITY), rng);
                let (lo, hi) = boxes.iter().fold((Vec3::MAX, Vec3::MIN), |(lo, hi), (a, b)| (lo.min(*a), hi.max(*b)));
                let width = hi.x - lo.x;
                let pose = frame * at(Vec3::new(x + width * 0.5 - (hi.x + lo.x) * 0.5, 0.0, 0.05 - lo.z));
                let world = world_boxes(pose, &boxes);
                if layout.fits(&world, true) {
                    if kind == Piece::Gitterbox {
                        let levels = ((hi.y / 0.95).round() as usize).max(1);
                        for k in 0..levels {
                            gitterbox
                                .place(scene, pose * at(Vec3::Y * k as f32 * 0.95) * Affine3A::from_rotation_y(rng.range(&(-0.02..0.02))));
                        }
                    }
                    layout.kit.absorb_at(kit, pose);
                    layout.add(kind.name(), pose, &boxes, true);
                    self.lamps.extend(lamp.map(|l| l.moved(pose)));
                    self.stack_light(light.map(|c| pose.transform_point3(c)));
                    if let Some(spec) = cabinet {
                        factory::place_cabinet(&self.supplies, spec, pose);
                    }
                    x += width + rng.range(&(0.1..1.5));
                } else {
                    x += rng.range(&(0.5..1.5));
                }
                if rng.chance(0.15) {
                    let pose = frame * at(Vec3::new(x - 0.3, 0.0, 0.0));
                    layout.place(
                        &mut |a, rng| {
                            if rng.chance(0.5) {
                                factory::fire_point(a, &self.shop, rng)
                            } else {
                                {
                                    let y = rng.range(&(1.5..2.5));
                                    factory::sign(a, &self.shop, rng, y)
                                }
                            }
                        },
                        "wall sign",
                        pose,
                        false,
                        rng,
                    );
                }
            }
        }
        Ok(())
    }

    fn wall_piece(&self, rng: &mut Rng) -> Piece {
        let weights: [(Piece, f32); 7] = match self.look {
            Look::Assembly => [
                (Piece::Rack, 0.05),
                (Piece::Shelving, 0.3),
                (Piece::Cabinet, 0.15),
                (Piece::Bench, 0.3),
                (Piece::Machine, 0.05),
                (Piece::Pallet, 0.05),
                (Piece::Gitterbox, 0.1),
            ],
            Look::MachineShop => [
                (Piece::Rack, 0.05),
                (Piece::Shelving, 0.2),
                (Piece::Cabinet, 0.15),
                (Piece::Bench, 0.2),
                (Piece::Machine, 0.2),
                (Piece::Pallet, 0.05),
                (Piece::Gitterbox, 0.15),
            ],
            Look::Logistics => [
                (Piece::Rack, 0.55),
                (Piece::Shelving, 0.1),
                (Piece::Cabinet, 0.05),
                (Piece::Bench, 0.03),
                (Piece::Machine, 0.0),
                (Piece::Pallet, 0.15),
                (Piece::Gitterbox, 0.12),
            ],
        };
        rng.weighted(&weights)
    }

    fn furnish_floor(&mut self, scene: &mut Scene, layout: &mut Layout, gitterbox: &Container, rng: &mut Rng) -> Result<()> {
        let tries = match self.look {
            Look::Logistics => 14,
            _ => 18,
        };
        for _ in 0..tries {
            let kind = match (self.look, rng.below(10)) {
                (Look::Logistics, 0..=3) => Piece::Rack,
                (Look::MachineShop, 0..=4) => Piece::Machine,
                (Look::Assembly, 0..=3) => Piece::Bench,
                (_, 5 | 6) => Piece::Pallet,
                (_, 7 | 8) => Piece::Gitterbox,
                (Look::Assembly, _) => Piece::Shelving,
                _ => Piece::Cabinet,
            };
            let r = rng.range(&(2.5..11.0));
            let a = rng.f32() * TAU;
            let p = self.focus + Vec3::new(a.cos() * r, 0.0, a.sin() * r);
            let to = self.focus - p;
            let yaw = (to.x.atan2(to.z) / FRAC_PI_2).round() * FRAC_PI_2;
            let pose = at(Vec3::new(p.x, 0.0, p.z)) * Affine3A::from_rotation_y(yaw);
            let bench_glow = (kind == Piece::Bench).then(|| scene.add_material(lens()));
            let mut lamp = None;
            let (mut light, mut cabinet) = (None, None);
            let draw = &mut |a: &mut At, rng: &mut Rng| -> Boxes {
                match kind {
                    Piece::Rack => {
                        let bays = 1 + rng.below(3);
                        let h = rng.range(&(3.0..(self.size.y - 0.5).min(8.0)));
                        let mut boxes = factory::pallet_rack(&mut a.then(at(Vec3::Z * 0.6)), &self.shop, &self.palette, rng, bays, 1.1, h);
                        boxes.extend(factory::pallet_rack(
                            &mut a.then(at(Vec3::Z * -0.6) * Affine3A::from_rotation_y(PI)),
                            &self.shop,
                            &self.palette,
                            rng,
                            bays,
                            1.1,
                            h,
                        ));
                        let (lo, hi) = boxes.iter().fold((Vec3::MAX, Vec3::MIN), |(lo, hi), (x, y)| (lo.min(*x), hi.max(*y)));
                        let rail = at(Vec3::new(lo.x - 0.4, 0.0, hi.z)) * Affine3A::from_rotation_y(FRAC_PI_2);
                        let rails = factory::guard_rail(&mut a.then(rail), &self.shop, rng, hi.z - lo.z);
                        let mut out = vec![(lo, hi)];
                        out.extend(world_boxes(rail, &rails).iter().map(|w| (w.min, w.max)));
                        out
                    }
                    Piece::Machine => {
                        let size = machine_size(rng);
                        let (mut boxes, corner) = factory::machine_tool(a, &self.shop, rng, size);
                        light = Some(corner);
                        if rng.chance(0.4) {
                            let b = boxes[0];
                            for x in [b.0.x - 0.25, b.1.x + 0.25] {
                                let pose = at(Vec3::new(x, 0.0, b.1.z + 0.2));
                                let bb = factory::bollard(&mut a.then(pose), &self.shop, 1.0, 0.06);
                                boxes.extend(world_boxes(pose, &bb).iter().map(|w| (w.min, w.max)));
                            }
                        }
                        boxes
                    }
                    Piece::Bench => {
                        let glow = bench_glow.expect("made for benches");
                        let size = bench_size(rng);
                        let (boxes, l) = factory::workbench(a, &self.shop, glow, rng, size);
                        lamp = Some(l);
                        boxes
                    }
                    Piece::Shelving => {
                        let size = shelving_size(rng);
                        factory::shelving(a, &self.shop, &self.palette, rng, size)
                    }
                    Piece::Cabinet => {
                        let size = cabinet_size(rng);
                        let (boxes, spec) = factory::cabinet(a, &self.shop, &self.supplies, rng, size);
                        cabinet = spec;
                        boxes
                    }
                    Piece::Pallet => {
                        let max = rng.range(&(0.4..1.8));
                        let top = factory::loaded_pallet(a, &self.shop, &self.palette, rng, max);
                        vec![(Vec3::new(-0.6, 0.0, -0.4), Vec3::new(0.6, top, 0.4))]
                    }
                    Piece::Gitterbox => vec![(Vec3::new(-0.64, 0.0, -0.44), Vec3::new(0.64, 0.97 * (1 + rng.below(3)) as f32, 0.44))],
                }
            };
            let mut kit = Kit::new();
            let boxes = draw(&mut kit.at(Affine3A::IDENTITY), rng);
            let world = world_boxes(pose, &boxes);
            if !layout.fits(&world, true) {
                continue;
            }
            if kind == Piece::Gitterbox {
                let levels = ((boxes[0].1.y / 0.95).round() as usize).max(1);
                for k in 0..levels {
                    gitterbox.place(scene, pose * at(Vec3::Y * k as f32 * 0.95) * Affine3A::from_rotation_y(rng.range(&(-0.03..0.03))));
                }
            }
            layout.kit.absorb_at(kit, pose);
            layout.add(kind.name(), pose, &boxes, true);
            self.lamps.extend(lamp.map(|l| l.moved(pose)));
            self.stack_light(light.map(|c| pose.transform_point3(c)));
            if let Some(spec) = cabinet {
                factory::place_cabinet(&self.supplies, spec, pose);
            }
        }
        Ok(())
    }

    pub fn randomize_light(&mut self, scene: &mut Scene, assets: &mut StageAssets, rng: &mut Rng) -> Result<()> {
        #[derive(PartialEq)]
        enum Mood {
            Day,
            Overcast,
            Night,
        }
        let daylight = !self.openings.is_empty();
        let key = rng.chance(0.3);
        let mood = match rng.f32() {
            u if u < 0.45 && daylight => Mood::Day,
            u if u < 0.75 && daylight => Mood::Overcast,
            _ => Mood::Night,
        };
        let range = match mood {
            Mood::Day => 2.0..20.0,
            Mood::Overcast => 0.3..3.0,
            Mood::Night => 0.002..0.03,
        };
        match &mut assets.hdris {
            Some(lib) => {
                lib.apply(scene, &range, rng)?;
            }
            None => scene.set_environment(rrender::demo::default_sky()),
        }
        let sky = scene.environment().upward_irradiance();
        let mut e = match mood {
            Mood::Day if rng.chance(0.3) => 0.0,
            _ => rng.log_range(&(0.5..6.0)),
        };
        if key {
            e *= if rng.chance(0.5) { 0.0 } else { 0.05 };
        }
        let rows_off = rng.chance(0.2);
        let kelvin = match (self.fixture, rng.f32()) {
            (_, u) if u < 0.04 => rng.range(&(2000.0..2400.0)),
            (Fixture::Batten, _) => rng.range(&(3500.0..5000.0)),
            _ => rng.range(&(4000.0..6000.0)),
        };
        let color = color_temperature(kelvin);
        let area = self.fixtures.first().map_or(0.1, |f| f.1);
        let radiance = e * self.fixture_spacing.x * self.fixture_spacing.y / (PI * area);
        for (k, &m) in self.glow.iter().enumerate() {
            let mat = scene.material_mut(m);
            (mat.emission, mat.emission_strength) = (color, if rows_off && k == 1 { 0.0 } else { radiance });
        }
        let mut lights = Vec::new();
        for lamp in &self.lamps {
            let on = !key && rng.chance(if mood == Mood::Night { 0.6 } else { 0.35 });
            let intensity = if on { rng.log_range(&lamp.intensity) } else { 0.0 };
            let color = color_temperature(rng.range(&(3000.0..5500.0)));
            lights.extend(lamp.switch(scene, intensity, color));
        }
        let mut keyed = false;
        if mood == Mood::Day && (key || rng.chance(0.5)) {
            for _ in 0..if key { 16 } else { 4 } {
                let o = self.openings[rng.below(self.openings.len())];
                let through = o.center + o.u * rng.range(&(-0.8..0.8)) * o.half.x + o.v * rng.range(&(-0.8..0.8)) * o.half.y;
                let target = if key || rng.chance(0.4) {
                    self.focus
                } else {
                    self.focus + Vec3::new(rng.range(&(-6.0..6.0)), -self.focus.y, rng.range(&(-6.0..6.0)))
                };
                let d = (target - through).normalize_or(Vec3::NEG_Y);
                if d.y < -0.25 && d.dot(o.inward) > 0.25 {
                    lights.push(Light::Directional {
                        direction: d,
                        color: color_temperature(rng.range(&(4500.0..5800.0))),
                        irradiance: sky * if key { rng.range(&(3.0..10.0)) } else { rng.range(&(0.5..2.0)) },
                        angular_radius: 0.0047,
                    });
                    keyed = true;
                    break;
                }
            }
        }
        if key && !keyed {
            let a = rng.f32() * TAU;
            let d = rng.range(&(1.0..3.0));
            let position = self.focus + Vec3::new(d * a.cos(), rng.range(&(1.5..3.5)), d * a.sin());
            let to = self.focus + Vec3::new(rng.range(&(-0.2..0.2)), -0.5, rng.range(&(-0.2..0.2))) - position;
            let outer = rng.range(&(0.25..0.5));
            lights.push(Light::Spot {
                position,
                direction: to.normalize(),
                color: color_temperature(rng.range(&(3000.0..5500.0))),
                intensity: rng.log_range(&(10.0..80.0)) * to.length_squared(),
                inner_angle: 0.6 * outer,
                outer_angle: outer,
                radius: rng.range(&(0.01..0.03)),
            });
        }
        if mood == Mood::Night && e == 0.0 && lights.is_empty() {
            let r = rng.log_range(&(0.5..3.0)) * self.fixture_spacing.x * self.fixture_spacing.y / (PI * area);
            for &m in &self.glow {
                let mat = scene.material_mut(m);
                (mat.emission, mat.emission_strength) = (color, r);
            }
            e = 1.0;
        }
        *scene.lights_mut() = lights;
        self.bright.clear();
        if mood != Mood::Night {
            self.bright.extend(self.openings.iter().map(|o| o.center).filter(|c| c.distance(self.focus) < 16.0));
        }
        if e > 0.0 {
            let lit = |row: usize| !(rows_off && row % 2 == 1);
            self.bright.extend(self.fixtures.iter().filter(|f| lit(f.2) && f.0.distance(self.focus) < 14.0).map(|f| f.0));
        }
        Ok(())
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Piece {
    Rack,
    Shelving,
    Cabinet,
    Bench,
    Machine,
    Pallet,
    Gitterbox,
}

impl Piece {
    fn name(self) -> &'static str {
        match self {
            Piece::Rack => "pallet rack",
            Piece::Shelving => "shelving",
            Piece::Cabinet => "control cabinet",
            Piece::Bench => "workbench",
            Piece::Machine => "machine tool",
            Piece::Pallet => "loaded pallet",
            Piece::Gitterbox => "gitterbox",
        }
    }
}

fn member(a: &mut At, m: MaterialId, p: Vec3, q: Vec3, section: Vec2) {
    let d = q - p;
    let rot = Quat::from_rotation_arc(Vec3::Y, d.normalize());
    a.mesh(m, &Mesh::cuboid(Vec3::new(section.x, d.length(), section.y)), Affine3A::from_rotation_translation(rot, (p + q) * 0.5));
}

fn ribs(t: f32, pitch: f32) -> f32 {
    let f = (t / pitch).fract();
    ((f - 0.5).abs() * 4.0 - 0.6).clamp(0.0, 1.0)
}

fn block_texture(seed: u32) -> rrender_model::Texture {
    texture(256, 128, move |u, v| {
        let (x, y) = (u * 0.8, v * 0.4);
        let row = (y / 0.2).floor();
        let xs = x + if row as i32 % 2 == 1 { 0.2 } else { 0.0 };
        let joint = (xs % 0.4).min(0.4 - xs % 0.4) < 0.006 || (y % 0.2).min(0.2 - y % 0.2) < 0.006;
        let n = crate::parts::noise::fbm2(Vec2::new(u * 24.0, v * 12.0), 3, seed);
        let c = if joint { 0.55 } else { 0.85 + 0.15 * n };
        [c, c, c, 1.0]
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::stages::room::tests::no_assets;

    #[test]
    fn halls_furnish_around_the_zone() {
        let mut assets = no_assets();
        assets.mounts = vec![Role::ControlBox, Role::ServiceUnit, Role::Large];
        let mut looks = std::collections::HashSet::new();
        let mut mounts = 0;
        for seed in 0..12 {
            let mut scene = Scene::new();
            let mut rng = Rng::new(seed);
            let start = std::time::Instant::now();
            let wall = [Some(true), Some(false), None][seed as usize % 3];
            let request = Request { wall, ..Request::zone(Vec2::new(2.0, 1.5)) };
            let mut hall = Hall::build_with(&mut scene, &mut assets, &mut rng, request, |_, _, _, _| Ok(())).unwrap();
            eprintln!("seed {seed}: {:?} built in {:.2} s, {} triangles", hall.look, start.elapsed().as_secs_f32(), hall.triangles);
            looks.insert(format!("{:?}", hall.look));
            if let Some(wall) = wall {
                assert_eq!(hall.wall.is_some(), wall, "seed {seed}");
            }
            let zone = hall.stage_zone.unwrap();
            let h = hall.size * Vec3::new(0.5, 1.0, 0.5);
            for item in hall.items.iter().filter(|i| i.furnishing) {
                for b in &item.boxes {
                    assert!(!overlaps(b, &zone, 1e-3), "seed {seed}: {} in the zone", item.name);
                    assert!(
                        b.min.x >= -h.x - 1e-3 && b.max.x <= h.x + 1e-3 && b.min.z >= -h.z - 1e-3 && b.max.z <= h.z + 1e-3,
                        "seed {seed}: {} outside",
                        item.name
                    );
                }
            }
            assert!(hall.triangles < 800_000, "seed {seed}: {} triangles", hall.triangles);
            mounts += hall.mounts.len();
            let focus = hall.focus;
            assert!(
                focus.cmpge(hall.space.bounds.min).all() && focus.cmple(hall.space.bounds.max).all(),
                "seed {seed}: focus outside the camera space"
            );
            for _ in 0..3 {
                hall.randomize_light(&mut scene, &mut assets, &mut rng).unwrap();
                let lit = !scene.lights().is_empty() || hall.glow.iter().any(|&m| scene.material(m).emission_strength > 0.0);
                assert!(lit || !hall.openings.is_empty(), "seed {seed}: no light");
            }
        }
        assert!(looks.len() == 3, "{looks:?}");
        assert!(mounts >= 18, "{mounts} mounts in 12 halls");
    }
}
