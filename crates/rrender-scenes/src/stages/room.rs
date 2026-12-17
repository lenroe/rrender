use std::f32::consts::{FRAC_PI_2, PI, TAU};

use crate::random::{WearRandomizer, color_temperature};
use crate::stage::{CameraSpace, Mount, StageAssets};
use glam::{Affine3A, Quat, Vec2, Vec3};
use rrender::Result;
use rrender::scene::{Light, MaterialId, Scene};
use rrender_model::{Aabb, Material, Mesh, Rng};

use super::shell::{self, Item, Layout};
use crate::parts::furniture::{self, ChairLook, Lamp, LampKind};
use crate::parts::materials::{Palette, paint, trim_color, wax};
use crate::parts::mesh::{MeshBuilder, world_box};
use crate::parts::place::{Boxes, askew, at, at_yaw, overlaps, world_boxes};
use crate::parts::shapes::{At, Kit, disc};
use crate::parts::{decor, desk, props};

const WALL: f32 = 0.15;

pub const STAGE_ZONE_DEPTH: f32 = 1.0;
pub const STAGE_ZONE_HEIGHT: f32 = 2.2;

const FLOORS: &[&str] = &[
    "plank_flooring",
    "embedded_plank_flooring",
    "brushed_concrete",
    "scuffed_cement",
    "dirty_tiles",
    "monastery_stone_floor",
    "rock_tile_floor",
    "stained_pine",
];
const WALLS: &[&str] =
    &["white_plaster_02", "yellow_plaster", "painted_concrete_02", "plaster_brick_pattern", "red_brick_03", "rough_plaster_brick"];

#[derive(Clone, Copy, Debug)]
struct Opening {
    x0: f32,
    x1: f32,
    y0: f32,
    y1: f32,
    door: bool,
    inset: f32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Fixture {
    Panel,
    Batten,
    Pendant,
    Downlight,
    Track,
}

pub struct Room {
    pub size: Vec3,
    pub space: CameraSpace,
    pub wear: WearRandomizer,
    pub palette: Palette,
    pub items: Vec<Item>,
    pub lamps: Vec<Lamp>,
    pub focus: Vec3,
    pub stage_zone: Option<Aabb>,
    pub triangles: usize,
    openings: [Vec<Opening>; 4],
    fixture: Fixture,
    windows: bool,
    glow: Option<MaterialId>,
    fixture_points: Vec<Vec3>,
    beams: Vec<(Vec3, Vec3, f32)>,
    bulbs: Option<MaterialId>,
    pub bright: Vec<Vec3>,
    pub mounts: Vec<Mount>,
}

impl Room {
    pub fn build_with(
        scene: &mut Scene,
        assets: &mut StageAssets,
        rng: &mut Rng,
        plan: impl FnOnce(&mut Room, &mut Scene, &mut StageAssets, &mut Rng) -> Result<()>,
    ) -> Result<Self> {
        let mut room = Self::shell(scene, assets, rng)?;
        plan(&mut room, scene, assets, rng)?;
        room.furnish(scene, assets, rng)?;
        Ok(room)
    }

    pub fn shell(scene: &mut Scene, assets: &mut StageAssets, rng: &mut Rng) -> Result<Self> {
        let size = Vec3::new(rng.range(&(3.0..6.5)), rng.range(&(2.4..3.2)), rng.range(&(3.0..6.5)));
        let wear = WearRandomizer { clearcoat_probability: 0.0, library: assets.finishes.clone(), ..Default::default() };
        let zone = Aabb {
            min: Vec3::new(-size.x * 0.5, 0.0, -size.z * 0.5),
            max: Vec3::new(size.x * 0.5, STAGE_ZONE_HEIGHT, -size.z * 0.5 + STAGE_ZONE_DEPTH),
        };
        let palette = Palette::new(scene, assets, rng)?;
        let mut room = Self {
            size,
            space: CameraSpace {
                bounds: Aabb { min: Vec3::new(-size.x * 0.5 + 0.2, 0.2, -size.z * 0.5 + 0.2), max: size * Vec3::new(0.5, 1.0, 0.5) - 0.2 },
                blockers: Vec::new(),
            },
            wear,
            palette,
            items: Vec::new(),
            lamps: Vec::new(),
            focus: Vec3::new(0.0, 0.9, -size.z * 0.5 + 0.4),
            stage_zone: Some(zone),
            triangles: 0,
            openings: Default::default(),
            fixture: Fixture::Panel,
            windows: false,
            glow: None,
            fixture_points: Vec::new(),
            beams: Vec::new(),
            bulbs: None,
            bright: Vec::new(),
            mounts: Vec::new(),
        };

        let paint = paint(rng);
        let wall_mat = match rng.chance(0.25) {
            true => assets.named_material(scene, WALLS, rng)?,
            false => None,
        }
        .unwrap_or_else(|| scene.add_material(paint));
        let floor_mat = match assets.named_material(scene, FLOORS, rng)? {
            Some(m) => m,
            None => scene.add_material(Material::plastic(Vec3::new(0.35, 0.3, 0.25) * rng.range(&(0.5..1.4)), 0.5)),
        };
        let ceiling_mat = scene.add_material(Material::plastic(Vec3::splat(rng.range(&(0.75..0.9))), 0.9));
        let trim = scene.add_material(Material::plastic(trim_color(rng), rng.range(&(0.3..0.6))));
        for m in [wall_mat, floor_mat] {
            room.wear.apply(scene, m, rng)?;
        }

        let mut openings: [Vec<Opening>; 4] = Default::default();
        let windows = rng.count(&(0..3));
        for _ in 0..windows {
            let w = 1 + rng.below(3);
            let len = room.wall_length(w);
            let width = rng.range(&(0.7..1.8)).min(len - 0.8);
            let y0 = rng.range(&(0.75..1.0));
            let y1 = rng.range(&(1.9..2.25)).min(size.y - 0.25);
            if let Some(x0) = free_spot(&openings[w], len, width, room.zone_margin(w), rng) {
                openings[w].push(Opening { x0, x1: x0 + width, y0, y1, door: false, inset: -WALL * rng.range(&(0.3..0.7)) });
                room.windows = true;
            }
        }
        let w = 1 + rng.below(3);
        let len = room.wall_length(w);
        if let Some(x0) = free_spot(&openings[w], len, 0.9, room.zone_margin(w), rng) {
            openings[w].push(Opening { x0, x1: x0 + 0.9, y0: 0.0, y1: 2.05, door: true, inset: 0.0 });
        }

        let mut walls = MeshBuilder::new();
        let mut frames = MeshBuilder::new();
        let mut doors = MeshBuilder::new();
        for (w, holes) in openings.iter().enumerate() {
            let frame = room.wall_frame(w);
            let len = room.wall_length(w);
            for (min, max) in wall_pieces(len, size.y, holes) {
                let a = frame.transform_point3(Vec3::new(min.x - len * 0.5, min.y, -WALL));
                let b = frame.transform_point3(Vec3::new(max.x - len * 0.5, max.y, 0.0));
                walls.add(&world_box(a.min(b), a.max(b)), Affine3A::IDENTITY);
            }
            let mut x = 0.0;
            let mut stops: Vec<(f32, f32)> = holes.iter().filter(|o| o.door).map(|o| (o.x0, o.x1)).collect();
            stops.sort_by(|a, b| a.0.total_cmp(&b.0));
            stops.push((len, len));
            let board = Vec2::new(rng.range(&(0.06..0.12)), 0.012);
            for (s0, s1) in stops {
                if s0 - x > 0.05 {
                    frames.add(
                        &Mesh::cuboid(Vec3::new(s0 - x, board.x, board.y)),
                        frame * at(Vec3::new((x + s0) * 0.5 - len * 0.5, board.x * 0.5, board.y * 0.5)),
                    );
                }
                x = s1;
            }
            for o in holes {
                room.add_opening_trim(&mut frames, &mut doors, frame, len, o, rng);
            }
        }
        room.openings = openings;
        let (hx, hz) = (size.x * 0.5 + WALL, size.z * 0.5 + WALL);
        let floor = world_box(Vec3::new(-hx, -0.2, -hz), Vec3::new(hx, 0.0, hz));
        let ceiling = world_box(Vec3::new(-hx, size.y, -hz), Vec3::new(hx, size.y + 0.2, hz));
        let door_mat = scene.add_material(Material::plastic(trim_color(rng) * rng.range(&(0.4..1.0)), 0.4));
        for (mesh, m, name) in [
            (walls.build(), wall_mat, "walls"),
            (frames.build(), trim, "trim"),
            (doors.build(), door_mat, "door"),
            (floor, floor_mat, "floor"),
            (ceiling, ceiling_mat, "ceiling"),
        ] {
            if !mesh.indices.is_empty() {
                room.triangles += mesh.triangle_count();
                let id = scene.add_mesh(mesh)?;
                let i = scene.add_instance(id, m, Affine3A::IDENTITY);
                scene.instance_mut(i).name = name.into();
            }
        }
        Ok(room)
    }

    pub fn wall_frame(&self, w: usize) -> Affine3A {
        shell::wall_frame(self.size, w)
    }

    pub fn wall_length(&self, w: usize) -> f32 {
        shell::wall_length(self.size, w)
    }

    pub fn wall_box(&self, w: usize) -> (Affine3A, Vec3) {
        let half = Vec3::new(self.wall_length(w) * 0.5, self.size.y * 0.5, WALL * 0.5);
        (self.wall_frame(w) * at(Vec3::new(0.0, half.y, -WALL * 0.5)), half)
    }

    pub fn reserve(&mut self, name: &'static str, boxes: Vec<Aabb>, solid: bool) {
        shell::reserve(&mut self.space, &mut self.items, name, boxes, solid);
    }

    fn zone_margin(&self, w: usize) -> (f32, f32) {
        match w {
            1 => (STAGE_ZONE_DEPTH, 0.0),
            3 => (0.0, STAGE_ZONE_DEPTH),
            _ => (0.0, 0.0),
        }
    }

    fn add_opening_trim(&self, frames: &mut MeshBuilder, doors: &mut MeshBuilder, frame: Affine3A, len: f32, o: &Opening, rng: &mut Rng) {
        let (x0, x1) = (o.x0 - len * 0.5, o.x1 - len * 0.5);
        let t = 0.05;
        let reveal = |b: &mut MeshBuilder, min: Vec3, max: Vec3| {
            b.add(&Mesh::cuboid(max - min), frame * at((min + max) * 0.5));
        };
        reveal(frames, Vec3::new(x0 - t, o.y0, -WALL), Vec3::new(x0, o.y1 + t, 0.02));
        reveal(frames, Vec3::new(x1, o.y0, -WALL), Vec3::new(x1 + t, o.y1 + t, 0.02));
        reveal(frames, Vec3::new(x0 - t, o.y1, -WALL), Vec3::new(x1 + t, o.y1 + t, 0.02));
        if o.door {
            reveal(doors, Vec3::new(x0, 0.0, -WALL * 0.5 - 0.02), Vec3::new(x1, o.y1, -WALL * 0.5 + 0.02));
            let side = if rng.chance(0.5) { x0 + 0.07 } else { x1 - 0.07 };
            reveal(frames, Vec3::new(side - 0.06, 1.0, -WALL * 0.5 + 0.02), Vec3::new(side + 0.06, 1.02, -WALL * 0.5 + 0.06));
        } else {
            reveal(frames, Vec3::new(x0 - 0.08, o.y0 - 0.03, -WALL), Vec3::new(x1 + 0.08, o.y0, 0.05));
            let depth = o.inset;
            let bar = 0.035;
            reveal(frames, Vec3::new(x0, o.y0, depth - 0.03), Vec3::new(x0 + bar, o.y1, depth));
            reveal(frames, Vec3::new(x1 - bar, o.y0, depth - 0.03), Vec3::new(x1, o.y1, depth));
            reveal(frames, Vec3::new(x0, o.y1 - bar, depth - 0.03), Vec3::new(x1, o.y1, depth));
            reveal(frames, Vec3::new(x0, o.y0, depth - 0.03), Vec3::new(x1, o.y0 + bar, depth));
            let bars = if x1 - x0 > 1.1 { 2 } else { 1 };
            for k in 1..=bars {
                let x = x0 + (x1 - x0) * k as f32 / (bars + 1) as f32;
                reveal(frames, Vec3::new(x - bar * 0.5, o.y0, depth - 0.03), Vec3::new(x + bar * 0.5, o.y1, depth));
            }
            if rng.chance(0.5) {
                let y = o.y0 + (o.y1 - o.y0) * rng.range(&(0.55..0.7));
                reveal(frames, Vec3::new(x0, y - bar * 0.5, depth - 0.03), Vec3::new(x1, y + bar * 0.5, depth));
            }
        }
    }

    pub fn furnish(&mut self, scene: &mut Scene, assets: &mut StageAssets, rng: &mut Rng) -> Result<()> {
        let mut wear =
            WearRandomizer { clearcoat_probability: 0.0, scratch_probability: 0.0, library: assets.finishes.clone(), ..Default::default() };
        let own = scene.material(self.palette.upholstery).finish.clone();
        wear.apply(scene, self.palette.upholstery, rng)?;
        let m = scene.material_mut(self.palette.upholstery);
        m.finish = own.into_iter().chain(std::mem::take(&mut m.finish)).take(rrender_model::MAX_FINISH_LAYERS).collect();
        let mut kit = Kit::new();
        self.add_fixtures(scene, &mut kit, rng)?;
        let mut layout = Layout::new(kit, std::mem::take(&mut self.items), self.size, 0.02);
        let mut lamps = Vec::new();
        layout.keep_out.extend(self.stage_zone);
        let mut windows = Vec::new();
        for (w, holes) in self.openings.iter().enumerate() {
            let len = self.wall_length(w);
            for o in holes {
                let (x0, x1) = (o.x0 - len * 0.5, o.x1 - len * 0.5);
                let (min, max) = if o.door {
                    (Vec3::new(x0 - 0.12, 0.0, 0.0), Vec3::new(x1 + 0.12, 2.2, 0.95))
                } else {
                    (Vec3::new(x0 - 0.3, o.y0 - 0.02, 0.0), Vec3::new(x1 + 0.3, self.size.y, 0.6))
                };
                let b = Aabb { min, max }.transform(&self.wall_frame(w));
                if o.door { layout.keep_out.push(b) } else { windows.push(b) }
            }
        }
        self.dress_windows(scene, &mut layout, rng)?;
        layout.keep_out.extend(windows);
        let scans = props::Scans::new(assets);
        self.mounts = self.add_furniture(scene, &mut layout, &mut lamps, &scans, rng)?;
        self.add_wall_decor(scene, &mut layout, rng)?;
        self.add_outlets(&mut layout, &lamps, rng);
        if rng.chance(0.45) {
            self.add_rug(scene, &mut layout, rng)?;
        }
        let (items, triangles) = layout.finish(scene, "furnishing", &mut self.space)?;
        self.items = items;
        self.lamps.extend(lamps);
        self.triangles += triangles;
        self.palette.print_textures(scene)
    }

    fn add_fixtures(&mut self, scene: &mut Scene, kit: &mut Kit, rng: &mut Rng) -> Result<()> {
        self.fixture = match rng.f32() {
            u if u < 0.3 => Fixture::Panel,
            u if u < 0.45 => Fixture::Batten,
            u if u < 0.65 => Fixture::Pendant,
            u if u < 0.88 => Fixture::Downlight,
            _ => Fixture::Track,
        };
        let h = self.size.y;
        let housing = scene.add_material(Material::plastic(Vec3::splat(0.85), 0.5));
        let bulbs =
            scene.add_material(Material { emission: Vec3::ONE, emission_strength: 0.0, ..Material::plastic(Vec3::splat(0.9), 0.3) });
        self.bulbs = Some(bulbs);
        let spacing = match self.fixture {
            Fixture::Downlight => rng.range(&(1.1..1.7)),
            _ => 2.4,
        };
        let (nx, nz) = ((self.size.x / spacing).round().max(1.0) as usize, (self.size.z / spacing).round().max(1.0) as usize);
        let mut lit = MeshBuilder::new();
        let mut a = kit.at(Affine3A::IDENTITY);
        if self.fixture == Fixture::Track {
            let along_x = rng.chance(0.5);
            let tracks = 1 + rng.below(2);
            for t in 0..tracks {
                let off = if tracks == 1 { rng.range(&(-0.2..0.2)) } else { (t as f32 - 0.5) * 0.45 };
                let len = (if along_x { self.size.x } else { self.size.z } * rng.range(&(0.4..0.7))).min(3.0);
                let c = if along_x {
                    Vec3::new(rng.range(&(-0.2..0.2)) * self.size.x, h, off * self.size.z)
                } else {
                    Vec3::new(off * self.size.x, h, rng.range(&(-0.2..0.2)) * self.size.z)
                };
                let d = if along_x { Vec3::X } else { Vec3::Z };
                let side = d.cross(Vec3::Y) * 0.018;
                a.block(housing, c - d * len * 0.5 - side - Vec3::Y * 0.035, c + d * len * 0.5 + side);
                let heads = 3 + rng.below(3);
                for k in 0..heads {
                    let p = c + d * len * ((k as f32 + 0.5) / heads as f32 - 0.5) - Vec3::Y * 0.035;
                    let target = if k == 0 || rng.chance(0.35) {
                        self.focus + Vec3::new(rng.range(&(-0.3..0.3)), 0.0, rng.range(&(-0.3..0.3)))
                    } else {
                        let w = rng.below(4);
                        let along = rng.range(&(-0.4..0.4)) * self.wall_length(w);
                        self.wall_frame(w).transform_point3(Vec3::new(along, rng.range(&(0.8..1.8)), 0.0))
                    };
                    let dir = (target - p).normalize_or(Vec3::NEG_Y);
                    let dir = if dir.y > -0.25 { (dir + Vec3::NEG_Y * 0.4).normalize() } else { dir };
                    let head = p + Vec3::NEG_Y * 0.07 + dir * 0.06;
                    a.tube(housing, &[p, p + Vec3::NEG_Y * 0.07], 0.006, 6);
                    let rot = Quat::from_rotation_arc(Vec3::Y, dir);
                    a.mesh(housing, &Mesh::cylinder(0.035, 0.12, 16), Affine3A::from_rotation_translation(rot, head));
                    let lens = head + dir * 0.0605;
                    lit.add(&disc(0.03, 16), Affine3A::from_rotation_translation(Quat::from_rotation_arc(Vec3::Z, dir), lens));
                    self.beams.push((lens + dir * 0.01, dir, rng.range(&(0.3..0.55))));
                    self.fixture_points.push(lens);
                }
            }
        } else {
            for i in 0..nx {
                for k in 0..nz {
                    let p = Vec3::new((i as f32 + 0.5) / nx as f32 - 0.5, 0.0, (k as f32 + 0.5) / nz as f32 - 0.5) * self.size;
                    match self.fixture {
                        Fixture::Panel => {
                            let s = rng.range(&(0.55..0.62));
                            a.block(
                                housing,
                                Vec3::new(p.x - s * 0.5 - 0.02, h - 0.012, p.z - s * 0.5 - 0.02),
                                Vec3::new(p.x + s * 0.5 + 0.02, h, p.z + s * 0.5 + 0.02),
                            );
                            lit.add(&Mesh::plane(s, 1.0), at(Vec3::new(p.x, h - 0.013, p.z)) * Affine3A::from_rotation_x(PI));
                            self.fixture_points.push(Vec3::new(p.x, h - 0.02, p.z));
                        }
                        Fixture::Batten => {
                            let (len, w) = (rng.range(&(1.2..1.5)), 0.07);
                            a.block(
                                housing,
                                Vec3::new(p.x - len * 0.5, h - 0.05, p.z - w * 0.5),
                                Vec3::new(p.x + len * 0.5, h, p.z + w * 0.5),
                            );
                            lit.add(
                                &Mesh::plane(1.0, 1.0),
                                at(Vec3::new(p.x, h - 0.051, p.z))
                                    * Affine3A::from_scale(Vec3::new(len - 0.06, 1.0, w - 0.02))
                                    * Affine3A::from_rotation_x(PI),
                            );
                            self.fixture_points.push(Vec3::new(p.x, h - 0.06, p.z));
                        }
                        Fixture::Pendant => {
                            let drop = rng.range(&(0.5..0.9)).min(h - 1.9);
                            let y = h - drop;
                            a.tube(housing, &[Vec3::new(p.x, h, p.z), Vec3::new(p.x, y + 0.12, p.z)], 0.004, 6);
                            let r = rng.range(&(0.15..0.25));
                            let profile =
                                [Vec2::new(0.03, 0.14), Vec2::new(r, -0.02), Vec2::new(r - 0.006, -0.02), Vec2::new(0.024, 0.135)];
                            a.lathe(housing, &profile, 32, Vec3::new(p.x, y, p.z));
                            let bulb = Vec3::new(p.x, y + 0.03, p.z);
                            a.mesh(bulbs, &Mesh::uv_sphere(0.026, 12, 8), at(bulb));
                            self.fixture_points.push(bulb);
                            self.space
                                .blockers
                                .push(Aabb { min: Vec3::new(p.x - r, y - 0.05, p.z - r), max: Vec3::new(p.x + r, h, p.z + r) });
                        }
                        Fixture::Downlight => {
                            let p = p + Vec3::new(rng.range(&(-0.05..0.05)), 0.0, rng.range(&(-0.05..0.05)));
                            let r = rng.range(&(0.04..0.06));
                            let ring = [Vec2::new(r + 0.015, 0.0), Vec2::new(r + 0.012, -0.004), Vec2::new(r, -0.004), Vec2::new(r, 0.0)];
                            a.lathe(housing, &ring, 24, Vec3::new(p.x, h, p.z));
                            lit.add(&disc(r, 20), at(Vec3::new(p.x, h - 0.003, p.z)) * Affine3A::from_rotation_x(FRAC_PI_2));
                            self.beams.push((Vec3::new(p.x, h - 0.04, p.z), Vec3::NEG_Y, rng.range(&(0.8..1.1))));
                            self.fixture_points.push(Vec3::new(p.x, h - 0.04, p.z));
                        }
                        Fixture::Track => unreachable!(),
                    }
                }
            }
        }
        if rng.chance(0.7) {
            for _ in 0..10 {
                let p = Vec3::new(rng.range(&(-0.35..0.35)) * self.size.x, h, rng.range(&(-0.35..0.35)) * self.size.z);
                if self.fixture_points.iter().all(|f| Vec2::new(f.x - p.x, f.z - p.z).length() > 0.5) {
                    let profile = [
                        Vec2::new(0.0, 0.0),
                        Vec2::new(0.06, 0.0),
                        Vec2::new(0.06, -0.025),
                        Vec2::new(0.045, -0.04),
                        Vec2::new(0.0, -0.042),
                    ];
                    a.lathe(housing, &profile, 24, p);
                    break;
                }
            }
        }
        if !lit.is_empty() {
            let panel_like = matches!(self.fixture, Fixture::Panel | Fixture::Batten);
            let m = if panel_like {
                scene.add_material(Material { base_color: Vec3::splat(0.8), ..Material::emissive(Vec3::ONE, 1.0) })
            } else {
                bulbs
            };
            let mesh = lit.build();
            self.triangles += mesh.triangle_count();
            let id = scene.add_mesh(mesh)?;
            scene.add_instance(id, m, Affine3A::IDENTITY);
            if panel_like {
                self.glow = Some(m);
            }
        }
        Ok(())
    }

    fn furniture_wall(&self, rng: &mut Rng) -> usize {
        if self.stage_zone.is_some() { 1 + rng.below(3) } else { rng.below(4) }
    }

    #[allow(clippy::too_many_arguments)]
    fn place_on_wall(
        &self,
        layout: &mut Layout,
        rng: &mut Rng,
        tries: usize,
        gap: f32,
        yaw: f32,
        near: Option<(usize, f32)>,
        name: &'static str,
        draw: &mut dyn FnMut(&mut At, &mut Rng) -> Boxes,
    ) -> Option<(usize, f32, Affine3A)> {
        let mut kit = Kit::new();
        let boxes = draw(&mut kit.at(Affine3A::IDENTITY), rng);
        let (lo, hi) = boxes.iter().fold((Vec3::MAX, Vec3::MIN), |(lo, hi), (a, b)| (lo.min(*a), hi.max(*b)));
        let (width, mid) = (hi.x - lo.x, (hi.x + lo.x) * 0.5);
        let back = gap + width * 0.5 * yaw.sin().abs() - lo.z;
        for t in 0..tries {
            let (w, x) = match near {
                Some((w, x)) if t < tries / 2 => (w, x + rng.range(&(-0.15..0.15))),
                _ => {
                    let w = self.furniture_wall(rng);
                    let room_left = (self.wall_length(w) - width) * 0.5 - 0.02;
                    if room_left <= 0.0 {
                        continue;
                    }
                    (w, rng.range(&(-room_left..room_left)))
                }
            };
            let pose = self.on_wall(w, x, back, 0.0) * at_yaw(Vec3::X * -mid, yaw);
            if layout.fits(&world_boxes(pose, &boxes), true) {
                layout.kit.absorb_at(kit, pose);
                layout.add(name, pose, &boxes, true);
                return Some((w, x, pose));
            }
        }
        None
    }

    fn on_wall(&self, w: usize, x: f32, z: f32, yaw: f32) -> Affine3A {
        self.wall_frame(w) * at_yaw(Vec3::new(x, 0.0, z), yaw)
    }

    fn windows(&self) -> Vec<(usize, Opening)> {
        let mut out = Vec::new();
        for (w, holes) in self.openings.iter().enumerate() {
            let len = self.wall_length(w);
            for o in holes.iter().filter(|o| !o.door) {
                out.push((w, Opening { x0: o.x0 - len * 0.5, x1: o.x1 - len * 0.5, ..*o }));
            }
        }
        out
    }

    fn dress_windows(&self, scene: &mut Scene, layout: &mut Layout, rng: &mut Rng) -> Result<()> {
        let pal = &self.palette;
        for (w, o) in self.windows() {
            let (cx, width) = ((o.x0 + o.x1) * 0.5, o.x1 - o.x0);
            let mut radiator = false;
            if rng.chance(0.45) {
                let lift = rng.range(&(0.1..0.16));
                let size =
                    Vec3::new((width * rng.range(&(0.6..1.0))).max(0.5), (o.y0 - 0.12 - lift).clamp(0.3, 0.6), rng.range(&(0.08..0.11)));
                let pose = self.on_wall(w, cx, 0.03, 0.0);
                let mut kit = Kit::new();
                let boxes = furniture::radiator(&mut kit.at(pose), pal, rng, size, lift);
                if layout.fits(&world_boxes(pose, &boxes), true) {
                    layout.kit.absorb(kit);
                    layout.add("radiator", pose, &boxes, true);
                    radiator = true;
                }
            }
            let pose = self.on_wall(w, cx, 0.0, 0.0);
            let u = rng.f32();
            for curtain in [u < 0.4, false] {
                let mut kit = Kit::new();
                let mut a = kit.at(pose);
                let boxes = if curtain {
                    let bottom = if radiator || rng.chance(0.4) { o.y0 - 0.04 } else { 0.015 };
                    decor::curtains(&mut a, scene, pal, rng, width, o.y1 + 0.05, bottom)
                } else if u < 0.6 || u < 0.4 {
                    decor::venetian_blind(&mut a, pal, rng, width, o.y0 + 0.01, o.y1)
                } else if u < 0.75 {
                    decor::roller_blind(&mut a, scene, pal, rng, width, o.y0 + 0.01, o.y1)
                } else {
                    break;
                };
                if layout.fits(&world_boxes(pose, &boxes), true) {
                    layout.kit.absorb(kit);
                    layout.add("window dressing", pose, &boxes, false);
                    break;
                }
            }
            if rng.chance(0.35) {
                let z = (o.inset + 0.05) * 0.5;
                for _ in 0..1 + rng.below(3) {
                    let local = at(Vec3::new(rng.range(&(o.x0 + 0.1..o.x1 - 0.1)), o.y0, z));
                    let pose = self.on_wall(w, 0.0, 0.0, 0.0) * local;
                    let mut kit = Kit::new();
                    let mut a = kit.at(pose);
                    let boxes = if rng.chance(0.6) {
                        let h = rng.range(&(0.12..0.3));
                        furniture::plant(&mut a, pal, rng, h)
                    } else {
                        decor::vessel(&mut a, pal, rng)
                    };
                    let on_sill = boxes.iter().all(|(min, max)| min.z + z > o.inset + 0.005 && max.z + z < 0.12);
                    let inside: Boxes = boxes.iter().map(|&(min, max)| (min.max(Vec3::new(f32::MIN, f32::MIN, -z)), max)).collect();
                    let world = world_boxes(pose, &inside);
                    let clear = world.iter().all(|b| layout.items.iter().flat_map(|i| &i.boxes).all(|o| !overlaps(b, o, 0.0)));
                    if on_sill && clear {
                        layout.kit.absorb(kit);
                        layout.add("on the sill", pose, &inside, false);
                    }
                }
            }
        }
        Ok(())
    }

    fn add_furniture(
        &self,
        scene: &mut Scene,
        layout: &mut Layout,
        lamps: &mut Vec<Lamp>,
        scans: &props::Scans,
        rng: &mut Rng,
    ) -> Result<Vec<Mount>> {
        let pal = &self.palette;
        let mut seats: Vec<(usize, f32, f32)> = Vec::new();
        let mut tops: Vec<(Affine3A, Vec2)> = Vec::new();
        let mut seating = Vec::new();
        match rng.f32() {
            u if u < 0.4 => seating.push(Vec3::new(rng.range(&(1.5..2.2)), rng.range(&(0.78..0.9)), rng.range(&(0.82..0.95)))),
            u if u < 0.7 => seating.push(Vec3::new(rng.range(&(0.75..0.95)), rng.range(&(0.75..0.95)), rng.range(&(0.75..0.9)))),
            _ => {}
        }
        if rng.chance(0.25) {
            seating.push(Vec3::new(rng.range(&(0.75..0.95)), rng.range(&(0.75..0.95)), rng.range(&(0.75..0.9))));
        }
        for size in seating {
            let gap = rng.range(&(0.02..0.08));
            let yaw = askew(rng, 0.04);
            let Some((w, x, pose)) =
                self.place_on_wall(layout, rng, 20, gap, yaw, None, "sofa", &mut |a, rng| furniture::sofa(a, pal, rng, size))
            else {
                continue;
            };
            seats.push((w, x, size.x));
            let sofa = size.x > 1.2;
            if rng.chance(if sofa { 0.6 } else { 0.4 }) {
                let round = rng.chance(0.3);
                let t = if sofa {
                    let l = (size.x * rng.range(&(0.45..0.7))).max(0.7);
                    if round { Vec3::new(0.8, 0.42, 0.8) } else { Vec3::new(l, rng.range(&(0.35..0.46)), rng.range(&(0.45..0.65))) }
                } else {
                    let s = rng.range(&(0.4..0.55));
                    Vec3::new(s, rng.range(&(0.45..0.6)), s)
                };
                let local = if sofa {
                    at_yaw(Vec3::new(rng.range(&(-0.1..0.1)), 0.0, size.z * 0.5 + rng.range(&(0.3..0.45)) + t.z * 0.5), askew(rng, 0.08))
                } else {
                    let side = if rng.chance(0.5) { 1.0 } else { -1.0 };
                    at(Vec3::new(side * (size.x * 0.5 + 0.06 + t.x * 0.5), 0.0, -size.z * 0.5 + t.z * 0.5 + 0.02))
                };
                let table = pose * local;
                let mut kit = Kit::new();
                let boxes = furniture::low_table(&mut kit.at(table), scene, pal, rng, t, round);
                if layout.fits(&world_boxes(table, &boxes), true) {
                    layout.kit.absorb(kit);
                    layout.add(if sofa { "coffee table" } else { "side table" }, table, &boxes, true);
                    let half = if round { Vec2::splat(t.x * 0.3) } else { Vec2::new(t.x, t.z) * 0.5 - Vec2::splat(0.04) };
                    tops.push((table * at(Vec3::Y * t.y), half));
                }
            }
        }
        let cabinets = if rng.chance(0.65) { 1 + rng.chance(0.35) as usize } else { 0 };
        for _ in 0..cabinets {
            let drawers = rng.chance(0.4);
            let size = if drawers {
                Vec3::new(rng.range(&(0.7..1.0)), rng.range(&(0.8..1.15)), rng.range(&(0.42..0.5)))
            } else {
                Vec3::new(rng.range(&(1.0..1.8)), rng.range(&(0.65..0.85)), rng.range(&(0.4..0.5)))
            };
            let yaw = askew(rng, 0.02);
            let gap = rng.range(&(0.01..0.04));
            let draw = &mut |a: &mut At, rng: &mut Rng| furniture::cabinet(a, pal, rng, size, drawers);
            if let Some((_, _, pose)) = self.place_on_wall(layout, rng, 20, gap, yaw, None, "cabinet", draw) {
                tops.push((pose * at(Vec3::Y * size.y), Vec2::new(size.x, size.z) * 0.5 - Vec2::splat(0.03)));
            }
        }
        for _ in 0..rng.chance(0.45) as usize + rng.chance(0.15) as usize {
            let tall = rng.chance(0.6);
            let size = Vec3::new(
                rng.range(&(0.6..1.2)),
                if tall { rng.range(&(1.6..2.1)) } else { rng.range(&(0.75..1.1)) },
                rng.range(&(0.25..0.36)),
            );
            let gap = rng.range(&(0.0..0.03));
            self.place_on_wall(layout, rng, 20, gap, 0.0, None, "bookcase", &mut |a, rng| furniture::bookcase(a, pal, rng, size));
        }
        if rng.chance(0.5) {
            let mut lamp = None;
            let near = seats.first().map(|&(w, x, width)| (w, x + if rng.chance(0.5) { 1.0 } else { -1.0 } * (width * 0.5 + 0.3)));
            let gap = rng.range(&(0.0..0.15));
            let placed = self.place_on_wall(layout, rng, 20, gap, 0.0, near, "floor lamp", &mut |a, rng| {
                let (l, boxes) = furniture::floor_lamp(a, scene, pal, rng);
                lamp = Some(l);
                boxes
            });
            if let (Some((_, _, pose)), Some(lamp)) = (placed, lamp) {
                lamps.push(lamp.moved(pose));
            }
        }
        let plants = if rng.chance(0.6) { 1 + rng.chance(0.4) as usize } else { 0 };
        for _ in 0..plants {
            let height = rng.range(&(0.6..1.5));
            let w = self.furniture_wall(rng);
            let corner = Some((w, if rng.chance(0.5) { 1.0 } else { -1.0 } * (self.wall_length(w) * 0.5 - height * 0.35 - 0.05)));
            self.place_on_wall(layout, rng, 20, 0.03, 0.0, corner, "plant", &mut |a, rng| furniture::plant(a, pal, rng, height));
        }
        for (p, name) in [(0.5, "waste bin"), (0.35, "cardboard boxes"), (0.4, "bag")] {
            if !rng.chance(p) {
                continue;
            }
            let yaw = askew(rng, 0.3);
            let footprint = Vec2::new(rng.range(&(0.3..0.55)), rng.range(&(0.3..0.45)));
            self.place_on_wall(layout, rng, 20, 0.02, yaw, None, name, &mut |a, rng| match name {
                "waste bin" => furniture::waste_bin(a, pal, rng),
                "bag" => furniture::bag(a, pal, rng),
                _ => furniture::cardboard_boxes(a, pal, rng, footprint),
            });
        }
        if rng.chance(0.35) {
            let look = ChairLook::random(furniture::random_chair_style(rng), pal, rng);
            let yaw = askew(rng, 0.25);
            self.place_on_wall(layout, rng, 20, 0.05, yaw, None, "chair", &mut |a, _| furniture::chair(a, &look, pal));
        }
        if rng.chance(0.5)
            && let Some((w, door)) = self.openings.iter().enumerate().find_map(|(w, h)| h.iter().find(|o| o.door).map(|o| (w, *o)))
        {
            let len = self.wall_length(w);
            let width = rng.range(&(0.45..0.9));
            let y = rng.range(&(1.65..1.8));
            for _ in 0..6 {
                let side =
                    if rng.chance(0.5) { door.x1 - len * 0.5 + 0.15 + width * 0.5 } else { door.x0 - len * 0.5 - 0.15 - width * 0.5 };
                let pose = self.on_wall(w, side + rng.range(&(0.0..0.3)) * side.signum(), 0.0, 0.0);
                let mut kit = Kit::new();
                let boxes = furniture::coat_rail(&mut kit.at(pose), pal, rng, width, y);
                if layout.fits(&world_boxes(pose, &boxes), true) {
                    layout.kit.absorb(kit);
                    layout.add("coat rail", pose, &boxes, true);
                    break;
                }
            }
        }
        let (mut wax_mat, mut candles) = (None, false);
        let mut mounts = Vec::new();
        for (top, half) in tops {
            for _ in 0..5 {
                if !rng.chance(0.65) {
                    continue;
                }
                let kind = rng.below(6);
                for _ in 0..6 {
                    let c = Vec2::new(rng.range(&(-0.8..0.8)) * half.x, rng.range(&(-0.6..0.2)) * half.y);
                    let yaw = if kind == 2 { rng.range(&(-0.4..0.4)) } else { 0.0 };
                    let pose = top * at_yaw(Vec3::new(c.x, 0.0, c.y), yaw);
                    let mut kit = Kit::new();
                    let mut a = kit.at(pose);
                    let (mut lamp, mut candle) = (None, false);
                    let boxes = match kind {
                        0 if !lamps.iter().any(|l| l.kind == LampKind::Table) => {
                            let (l, b) = furniture::table_lamp(&mut a, scene, pal, rng);
                            lamp = Some(l);
                            b
                        }
                        1 => {
                            let h = rng.range(&(0.2..0.45));
                            furniture::plant(&mut a, pal, rng, h)
                        }
                        0 | 2 => {
                            let size = props::book_stack(&mut a, pal, rng, Vec3::new(0.3, 0.2, 0.3)).unwrap_or(Vec3::ZERO);
                            vec![(Vec3::new(-size.x * 0.5, 0.0, -size.z * 0.5), Vec3::new(size.x * 0.5, size.y.max(0.01), size.z * 0.5))]
                        }
                        4 => match rng.below(3) {
                            0 => desk::mug(&mut a, scene, scans, rng),
                            1 => desk::notebook(&mut a, scene, pal, rng),
                            _ => {
                                let size = props::paper_pile(&mut a, pal, rng, Vec3::new(0.35, 0.05, 0.35)).unwrap_or(Vec3::ZERO);
                                vec![(
                                    Vec3::new(-size.x * 0.5, 0.0, -size.z * 0.5),
                                    Vec3::new(size.x * 0.5, size.y.max(0.005), size.z * 0.5),
                                )]
                            }
                        },
                        3 if rng.chance(0.4) => {
                            let colors =
                                [Vec3::new(0.85, 0.82, 0.74), Vec3::new(0.8, 0.74, 0.6), Vec3::new(0.55, 0.12, 0.08), Vec3::splat(0.82)];
                            let color = *rng.choose(&colors);
                            let m = *wax_mat.get_or_insert_with(|| scene.add_material(wax(color)));
                            candle = true;
                            props::candles(&mut a, m, pal.black_plastic, pal.brass, rng)
                        }
                        _ => decor::vessel(&mut a, pal, rng),
                    };
                    let world = world_boxes(pose, &boxes);
                    let on_top = world.iter().all(|b| {
                        let local = Aabb { min: b.min, max: b.max }.transform(&top.inverse());
                        local.min.x > -half.x - 0.1 && local.max.x < half.x + 0.1 && local.min.z > -half.y - 0.1
                    });
                    let scanned = scans.take();
                    if on_top && layout.fits(&world, true) {
                        layout.kit.absorb(kit);
                        layout.add("on furniture", pose, &boxes, false);
                        lamps.extend(lamp);
                        candles |= candle;
                        mounts.extend(scanned);
                        break;
                    }
                }
            }
        }
        if let Some(m) = wax_mat.filter(|_| !candles) {
            scene.material_mut(m).subsurface = 0.0;
        }
        Ok(mounts)
    }

    fn add_wall_decor(&self, scene: &mut Scene, layout: &mut Layout, rng: &mut Rng) -> Result<()> {
        let pal = &self.palette;
        let mut pieces: Vec<u32> = Vec::new();
        if rng.chance(0.85) {
            pieces.extend(std::iter::repeat_n(0, 1 + rng.below(4)));
        }
        for (kind, p) in [(1, 0.3), (2, 0.35), (3, 0.25), (4, 0.35)] {
            if rng.chance(p) {
                pieces.push(kind);
            }
        }
        for kind in pieces {
            let size = match kind {
                0 => {
                    let w = rng.range(&(0.25..0.9));
                    Vec2::new(w, w * rng.range(&(0.65..1.4)))
                }
                1 => {
                    let w = rng.range(&(0.4..0.6));
                    Vec2::new(w, w * 1.41)
                }
                2 => Vec2::splat(rng.range(&(0.24..0.4))),
                3 => Vec2::new(rng.range(&(0.4..0.7)), rng.range(&(0.6..1.1))),
                _ => Vec2::new(rng.range(&(0.6..1.2)), 0.4),
            };
            for _ in 0..12 {
                let w = self.furniture_wall(rng);
                let len = self.wall_length(w);
                if len < size.x + 0.3 {
                    continue;
                }
                let x = rng.range(&(-0.5..0.5)) * (len - size.x - 0.2);
                let y = match kind {
                    2 => rng.range(&(1.75..2.1)),
                    3 => rng.range(&(1.35..1.55)),
                    4 => rng.range(&(1.2..1.6)),
                    _ => rng.range(&(1.3..1.7)),
                }
                .min(self.size.y - size.y * 0.5 - 0.1);
                let pose = self.on_wall(w, x, 0.0, 0.0);
                let footprint = if kind == 4 {
                    Aabb { min: Vec3::new(-size.x * 0.5 - 0.15, y - 0.03, 0.0), max: Vec3::new(size.x * 0.5 + 0.15, y + 0.4, 0.4) }
                } else {
                    Aabb { min: Vec3::new(-size.x * 0.5, y - size.y * 0.5, 0.0), max: Vec3::new(size.x * 0.5, y + size.y * 0.5, 0.06) }
                }
                .transform(&pose);
                let raised = |b: Aabb| Aabb { min: b.min - Vec3::Y * 0.25, max: b.max };
                if !layout.fits(&[raised(footprint)], true) {
                    continue;
                }
                let mut kit = Kit::new();
                let mut a = kit.at(pose);
                let boxes = match kind {
                    0 => decor::framed_art(&mut a, scene, pal, rng, size, y)?,
                    1 => decor::poster(&mut a, scene, pal, rng, size.x, y)?,
                    2 => decor::clock(&mut a, scene, pal, rng, size.x * 0.5, y)?,
                    3 => decor::mirror(&mut a, scene, pal, rng, size, y),
                    _ => furniture::wall_shelf(&mut a, pal, rng, size.x, y),
                };
                let drawn: Vec<Aabb> = world_boxes(pose, &boxes).into_iter().map(raised).collect();
                if !layout.fits(&drawn, true) {
                    continue;
                }
                layout.kit.absorb(kit);
                layout.add("wall decor", pose, &boxes, false);
                break;
            }
        }
        Ok(())
    }

    fn add_outlets(&self, layout: &mut Layout, lamps: &[Lamp], rng: &mut Rng) {
        let pal = &self.palette;
        let y = rng.range(&(0.22..0.35));
        let double = rng.chance(0.6);
        let mut spots: Vec<(usize, f32)> = Vec::new();
        for _ in 0..2 + rng.below(4) {
            let w = rng.below(4);
            spots.push((w, rng.range(&(-0.45..0.45)) * self.wall_length(w)));
        }
        let outlet_box = |pose: Affine3A| Aabb { min: Vec3::new(-0.08, -0.045, 0.0), max: Vec3::new(0.08, 0.045, 0.012) }.transform(&pose);
        for lamp in lamps.iter().filter(|l| l.kind == LampKind::Floor) {
            let base = Vec3::new(lamp.position.x, 0.0, lamp.position.z);
            let (w, local) = (0..4)
                .map(|w| (w, self.wall_frame(w).inverse().transform_point3(base)))
                .min_by(|a, b| a.1.z.total_cmp(&b.1.z))
                .expect("four walls");
            let len = self.wall_length(w);
            let Some(x) = (0..8).find_map(|_| {
                let x =
                    (local.x + rng.range(&(0.3..0.9)) * if rng.chance(0.5) { 1.0 } else { -1.0 }).clamp(-len * 0.5 + 0.2, len * 0.5 - 0.2);
                layout.fits(&[outlet_box(self.on_wall(w, x, 0.0, 0.0) * at(Vec3::Y * y))], false).then_some(x)
            }) else {
                continue;
            };
            spots.push((w, x));
            let foot = local + Vec3::new(0.0, 0.004, -0.05);
            let path = [
                foot,
                Vec3::new(local.x * 0.7 + x * 0.3, 0.004, foot.z * 0.5 + 0.02),
                Vec3::new(x, 0.004, 0.03),
                Vec3::new(x, y * 0.5, 0.025),
                Vec3::new(x, y - 0.02, 0.012),
            ];
            furniture::cable(&mut layout.kit.at(self.wall_frame(w)), pal.rubber, &path, 0.0028);
        }
        for (w, x) in spots {
            let pose = self.on_wall(w, x, 0.0, 0.0) * at(Vec3::Y * y);
            let b = outlet_box(pose);
            if layout.fits(&[b], false) {
                furniture::outlet(&mut layout.kit.at(pose), pal, false, double);
                layout.keep("outlet", vec![b], false);
            }
        }
        for (w, holes) in self.openings.iter().enumerate() {
            let len = self.wall_length(w);
            for o in holes.iter().filter(|o| o.door) {
                let x = (if o.x1 + 0.2 < len - 0.1 { o.x1 + 0.15 } else { o.x0 - 0.15 }) - len * 0.5;
                let pose = self.on_wall(w, x, 0.0, 0.0) * at(Vec3::Y * rng.range(&(1.0..1.15)));
                let b = Aabb { min: Vec3::new(-0.045, -0.045, 0.0), max: Vec3::new(0.045, 0.045, 0.016) }.transform(&pose);
                if layout.fits(&[b], false) {
                    furniture::outlet(&mut layout.kit.at(pose), pal, true, false);
                    layout.keep("switch", vec![b], false);
                }
            }
        }
    }

    fn add_rug(&self, scene: &mut Scene, layout: &mut Layout, rng: &mut Rng) -> Result<()> {
        let pal = &self.palette;
        let free = self.size - Vec3::splat(0.6);
        for _ in 0..20 {
            let size = Vec2::new(rng.range(&(1.2..2.6)), rng.range(&(0.8..1.8))).min(Vec2::new(free.x, free.z));
            let size = if rng.chance(0.5) { size } else { Vec2::new(size.y, size.x) };
            let c = Vec3::new(rng.range(&(-0.5..0.5)) * (self.size.x - size.x), 0.0, rng.range(&(-0.5..0.5)) * (self.size.z - size.y));
            let pose = at_yaw(c, askew(rng, 0.06));
            let reach = (size.x + size.y) * 0.5 * 0.06;
            let b = Aabb {
                min: Vec3::new(-size.x * 0.5 - reach, 0.0, -size.y * 0.5 - reach),
                max: Vec3::new(size.x * 0.5 + reach, 0.03, size.y * 0.5 + reach),
            };
            let clear = Aabb { min: b.min - Vec3::new(0.05, 0.0, 0.05), max: b.max + Vec3::splat(0.05) }.transform(&pose);
            if layout.fits(&[clear], true) {
                let boxes = furniture::rug(&mut layout.kit.at(pose), scene, pal, rng, size)?;
                layout.add("rug", pose, &boxes, false);
                break;
            }
        }
        Ok(())
    }

    pub fn randomize_light(&mut self, scene: &mut Scene, assets: &mut StageAssets, rng: &mut Rng) -> Result<()> {
        #[derive(PartialEq)]
        enum Mood {
            Day,
            Overcast,
            Evening,
        }
        let key = rng.chance(0.35);
        let mood = match rng.f32() {
            u if key => {
                if u < 0.5 && self.windows {
                    Mood::Day
                } else {
                    Mood::Evening
                }
            }
            u if u < 0.5 && self.windows => Mood::Day,
            u if u < 0.75 => Mood::Overcast,
            _ => Mood::Evening,
        };
        let daylight = match mood {
            Mood::Day => 1.5..15.0,
            Mood::Overcast => 0.15..2.0,
            Mood::Evening => 0.003..0.05,
        };
        let sky = match &mut assets.hdris {
            Some(lib) => lib.apply(scene, &daylight, rng)?,
            None => {
                scene.set_environment(rrender::demo::default_sky());
                scene.environment().upward_irradiance()
            }
        };
        let near = |p: Vec3| p.distance(self.focus) < 2.2;
        let window_near = self.windows().iter().any(|(w, o)| {
            let c = self.wall_frame(*w).transform_point3(Vec3::new((o.x0 + o.x1) * 0.5, (o.y0 + o.y1) * 0.5, 0.0));
            c.distance(self.focus) < 2.8
        });
        let mut ceiling = match mood {
            _ if key => false,
            Mood::Day => !self.windows || rng.chance(if window_near { 0.35 } else { 0.75 }),
            Mood::Overcast => rng.chance(0.8),
            Mood::Evening => rng.chance(0.5),
        };
        let mut lamp_on: Vec<bool> = self
            .lamps
            .iter()
            .map(|_| {
                !key && rng.chance(match mood {
                    Mood::Day => 0.15,
                    Mood::Overcast => 0.4,
                    Mood::Evening => 0.75,
                })
            })
            .collect();
        if !key && mood != Mood::Day && !ceiling && !self.lamps.iter().zip(&lamp_on).any(|(l, &on)| on && near(l.position)) {
            match self.lamps.iter().position(|l| near(l.position)) {
                Some(i) if rng.chance(0.7) => lamp_on[i] = true,
                _ => ceiling = true,
            }
        }
        if !key && !self.windows && !ceiling && !lamp_on.iter().any(|&on| on) {
            ceiling = true;
        }

        let mut lights = Vec::new();
        let e = if !ceiling {
            0.0
        } else if mood == Mood::Evening {
            rng.log_range(&(0.05..0.8))
        } else {
            rng.log_range(&(0.2..3.0))
        };
        let kelvin = match rng.f32() {
            u if u < 0.3 => rng.range(&(2700.0..3200.0)),
            u if u < 0.7 => rng.range(&(3500.0..4500.0)),
            _ => rng.range(&(5000.0..6500.0)),
        };
        let color = color_temperature(kelvin);
        if let Some(glow) = self.glow {
            let area = match self.fixture {
                Fixture::Panel => 0.35,
                _ => 0.08,
            };
            let m = scene.material_mut(glow);
            (m.emission, m.emission_strength) = (color, e * 4.0 / area);
        }
        let share = match self.fixture {
            Fixture::Downlight => (self.size.x * self.size.z / (5.76 * self.fixture_points.len().max(1) as f32)).min(1.0) * 1.6,
            Fixture::Track => 0.8,
            _ => 1.0,
        };
        let mut bulb_radiance = 0.0;
        match self.fixture {
            Fixture::Pendant => {
                for &p in &self.fixture_points {
                    lights.push(Light::Point { position: p, color, intensity: e * 4.0, radius: 0.03 });
                }
                bulb_radiance = e * 4.0 * 0.03 / (PI * 0.026 * 0.026);
            }
            Fixture::Downlight | Fixture::Track => {
                for &(p, d, outer) in &self.beams {
                    let focus = (1.0 - 1.0f32.cos()) / (1.0 - outer.cos()).max(0.05);
                    let intensity = e * 4.0 * share * focus.sqrt();
                    lights.push(Light::Spot {
                        position: p,
                        direction: d,
                        color,
                        intensity,
                        inner_angle: outer * 0.6,
                        outer_angle: outer,
                        radius: 0.025,
                    });
                    bulb_radiance = intensity * 0.03 / (PI * 0.03 * 0.03);
                }
            }
            _ => {}
        }
        if let Some(b) = self.bulbs {
            let m = scene.material_mut(b);
            (m.emission, m.emission_strength) = (color, bulb_radiance);
        }
        for (lamp, &on) in self.lamps.iter().zip(&lamp_on) {
            let intensity = if on { rng.log_range(&lamp.intensity) } else { 0.0 };
            let lamp_color = color_temperature(rng.range(&(2600.0..3400.0)));
            lights.extend(lamp.switch(scene, intensity, lamp_color));
        }
        let windows = self.windows();
        let mut keyed = false;
        if mood == Mood::Day && !windows.is_empty() && (key || rng.chance(0.4)) {
            for _ in 0..if key { 12 } else { 1 } {
                let (w, o) = windows[rng.below(windows.len())];
                let frame = self.wall_frame(w);
                let through =
                    frame.transform_point3(Vec3::new(rng.range(&(o.x0 + 0.1..o.x1 - 0.1)), rng.range(&(o.y0 + 0.1..o.y1 - 0.1)), 0.0));
                let target = if key || rng.chance(0.4) {
                    self.focus
                } else {
                    frame.transform_point3(Vec3::new(
                        rng.range(&(-0.4..0.4)) * self.wall_length(w),
                        rng.range(&(0.0..0.9)),
                        rng.range(&(0.8..2.5)),
                    ))
                };
                let d = (target - through).normalize_or(Vec3::NEG_Y);
                let inward = frame.transform_vector3(Vec3::Z).dot(d);
                if d.y < -0.15 && d.y > -0.85 && inward > 0.3 {
                    lights.push(Light::Directional {
                        direction: d,
                        color: color_temperature(rng.range(&(4500.0..5800.0))),
                        irradiance: sky * if key { rng.range(&(3.0..12.0)) } else { rng.range(&(0.3..1.2)) },
                        angular_radius: 0.0047,
                    });
                    keyed = true;
                    break;
                }
            }
        }
        if key && !keyed {
            let (h, a) = (self.size * 0.5 - Vec3::splat(0.2), rng.f32() * TAU);
            let d = rng.range(&(0.4..1.6));
            let position =
                Vec3::new((self.focus.x + d * a.cos()).clamp(-h.x, h.x), self.size.y - 0.06, (self.focus.z + d * a.sin()).clamp(-h.z, h.z));
            let jitter = Vec3::new(rng.range(&(-0.15..0.15)), 0.0, rng.range(&(-0.15..0.15)));
            let to = self.focus + jitter - position;
            let outer = rng.range(&(0.2..0.45));
            lights.push(Light::Spot {
                position,
                direction: to.normalize(),
                color: color_temperature(rng.range(&(2700.0..4500.0))),
                intensity: rng.log_range(&(20.0..150.0)) * to.length_squared(),
                inner_angle: 0.6 * outer,
                outer_angle: outer,
                radius: rng.range(&(0.01..0.025)),
            });
        }
        *scene.lights_mut() = lights;
        self.bright.clear();
        if mood != Mood::Evening {
            for (w, o) in &windows {
                self.bright.push(self.wall_frame(*w).transform_point3(Vec3::new((o.x0 + o.x1) * 0.5, (o.y0 + o.y1) * 0.5, 0.0)));
            }
        }
        if e > 0.0 {
            self.bright.extend(self.fixture_points.iter().copied());
        }
        Ok(())
    }
}

fn wall_pieces(len: f32, height: f32, holes: &[Opening]) -> Vec<(Vec2, Vec2)> {
    let mut holes = holes.to_vec();
    holes.sort_by(|a, b| a.x0.total_cmp(&b.x0));
    let mut pieces = Vec::new();
    let mut x = 0.0;
    for o in &holes {
        if o.x0 > x {
            pieces.push((Vec2::new(x, 0.0), Vec2::new(o.x0, height)));
        }
        if o.y0 > 0.0 {
            pieces.push((Vec2::new(o.x0, 0.0), Vec2::new(o.x1, o.y0)));
        }
        pieces.push((Vec2::new(o.x0, o.y1), Vec2::new(o.x1, height)));
        x = o.x1;
    }
    if len > x {
        pieces.push((Vec2::new(x, 0.0), Vec2::new(len, height)));
    }
    pieces
}

fn free_spot(holes: &[Opening], len: f32, width: f32, margin: (f32, f32), rng: &mut Rng) -> Option<f32> {
    let (lo, hi) = (0.35 + margin.0, len - width - 0.35 - margin.1);
    (0..20).find_map(|_| {
        let x0 = rng.range(&(lo..hi.max(lo + 0.01)));
        let fits = x0 + width <= len - 0.35 - margin.1 && holes.iter().all(|o| x0 + width + 0.35 < o.x0 || x0 > o.x1 + 0.35);
        fits.then_some(x0)
    })
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    pub(crate) fn no_assets() -> StageAssets {
        StageAssets::open("/nonexistent/rrender-assets")
    }

    pub(crate) fn scanned_assets() -> StageAssets {
        use crate::parts::props::{YCB_BOWL, YCB_CANS, YCB_DRILL, YCB_MUG};
        use crate::stage::Role;
        let mut assets = no_assets();
        let sizes = [[102, 140, 102], [68, 102, 68], [86, 33, 86], [102, 83, 60]];
        assets.mounts = YCB_CANS.iter().zip(sizes).map(|(&obj_id, size)| Role::Scanned { obj_id, size }).collect();
        assets.mounts.extend([
            Role::Scanned { obj_id: YCB_BOWL, size: [162, 55, 161] },
            Role::Scanned { obj_id: YCB_MUG, size: [117, 82, 93] },
            Role::Scanned { obj_id: YCB_DRILL, size: [184, 57, 187] },
        ]);
        assets
    }

    pub(crate) fn catalog_assets(seed: u64) -> StageAssets {
        use crate::stage::Role;
        let mut assets = no_assets();
        assets.mounts = crate::stages::industrial::TRAYS.iter().map(|&size| Role::Tray { size }).collect();
        assets.mounts.extend(crate::stages::fits::stock(&mut Rng::new(seed)).into_iter().map(Role::Fitted));
        assets
    }

    pub(crate) fn check_room(room: &Room, seed: u64) {
        let (h, eps) = (room.size * Vec3::new(0.5, 1.0, 0.5), 1e-3);
        for item in &room.items {
            for b in &item.boxes {
                let inside = b.min.x >= -h.x - eps && b.max.x <= h.x + eps && b.min.z >= -h.z - eps && b.max.z <= h.z + eps;
                assert!(inside && b.min.y >= -eps && b.max.y <= h.y + eps, "seed {seed}: {} outside the room: {b:?}", item.name);
                if let Some(zone) = room.stage_zone
                    && item.furnishing
                    && item.name != "outlet"
                {
                    assert!(!overlaps(b, &zone, eps), "seed {seed}: {} in the stage zone: {b:?}", item.name);
                }
            }
        }
        for (i, a) in room.items.iter().enumerate() {
            for b in &room.items[i + 1..] {
                for (ba, bb) in a.boxes.iter().flat_map(|x| b.boxes.iter().map(move |y| (x, y))) {
                    assert!(!overlaps(ba, bb, eps), "seed {seed}: {} overlaps {}: {ba:?} {bb:?}", a.name, b.name);
                }
            }
        }
        let bounds = room.space.bounds;
        assert!(bounds.min.cmpge(Vec3::new(-h.x, 0.0, -h.z)).all() && bounds.max.cmple(h).all(), "seed {seed}: camera bounds {bounds:?}");
        assert!(room.triangles < 600_000, "seed {seed}: {} triangles", room.triangles);
    }

    #[test]
    fn rooms_furnish_around_what_a_stage_reserved() {
        let mut assets = no_assets();
        for seed in 0..10 {
            let mut scene = Scene::new();
            let island = Aabb { min: Vec3::new(-0.6, 0.0, -0.4), max: Vec3::new(0.6, 0.9, 0.4) };
            let room = Room::build_with(&mut scene, &mut assets, &mut Rng::new(seed), |room, _, _, _| {
                room.stage_zone = None;
                room.focus = Vec3::new(0.0, 0.9, 0.0);
                room.reserve("island", vec![island], true);
                Ok(())
            })
            .unwrap();
            check_room(&room, seed);
            assert!(room.space.blockers.contains(&island));
        }
    }

    #[test]
    fn rooms_are_furnished_tidily() {
        let mut assets = no_assets();
        let mut seen = std::collections::HashSet::new();
        for seed in 0..200 {
            let mut scene = Scene::new();
            let mut rng = Rng::new(seed);
            let mut room = Room::build_with(&mut scene, &mut assets, &mut rng, |_, _, _, _| Ok(())).unwrap();
            check_room(&room, seed);
            seen.extend(room.items.iter().map(|i| i.name));
            for _ in 0..3 {
                room.randomize_light(&mut scene, &mut assets, &mut rng).unwrap();
                let lit = scene.lights().iter().any(|l| match l {
                    Light::Point { intensity, .. } | Light::Spot { intensity, .. } => *intensity > 0.0,
                    Light::Directional { irradiance, .. } => *irradiance > 0.0,
                });
                let glowing = room.glow.is_some_and(|m| scene.material(m).emission_strength > 0.0);
                assert!(lit || glowing || room.windows, "seed {seed}: no light");
            }
        }
        for name in ["sofa", "cabinet", "plant", "wall decor", "outlet", "rug", "window dressing"] {
            assert!(seen.contains(name), "no {name} in 20 rooms");
        }
    }

    #[test]
    fn wall_pieces_cover_the_wall_except_the_openings() {
        let holes = [
            Opening { x0: 1.0, x1: 2.0, y0: 0.9, y1: 2.0, door: false, inset: -0.05 },
            Opening { x0: 3.0, x1: 3.9, y0: 0.0, y1: 2.05, door: true, inset: 0.0 },
        ];
        let pieces = wall_pieces(5.0, 2.6, &holes);
        let area: f32 = pieces.iter().map(|(a, b)| (b.x - a.x) * (b.y - a.y)).sum();
        let holes_area = 1.0 * 1.1 + 0.9 * 2.05;
        assert!((area - (5.0 * 2.6 - holes_area)).abs() < 1e-4, "{area}");
        for (a, b) in &pieces {
            for o in &holes {
                let overlap = a.x < o.x1 && b.x > o.x0 && a.y < o.y1 && b.y > o.y0;
                assert!(!overlap, "{a} {b} overlaps an opening");
            }
        }
    }
}
