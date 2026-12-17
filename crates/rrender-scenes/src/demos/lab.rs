use std::f32::consts::{FRAC_PI_2, PI, TAU};
use std::path::Path;
use std::sync::Arc;

use glam::{Affine3A, Quat, Vec2, Vec3};

use crate::parts::images::{normal_map, texture};
use crate::parts::lettering;
use crate::parts::mesh::wind_to_normals;
use crate::parts::mesh::{MeshBuilder, heightfield, rounded_box, tube};
use crate::parts::noise::{fbm2, hash};
use crate::parts::place::at_yaw;
use crate::parts::sdf;
use crate::parts::shapes::{band, spline};
use rrender::scene::{Camera, Environment, HdrImage, MaterialId, MeshId, Scene};
use rrender_model::{AlphaMode, FinishLayer, Material, Mesh, Rng, Texture};

const BORO: f32 = 1.473;
const GAP: f32 = 0.0003;
const PAPER: f32 = 0.0003;
const EYE: Vec3 = Vec3::new(0.07, 0.115, 0.44);
const TARGET: Vec3 = Vec3::new(0.0, 0.08, -0.08);
const WALL_Z: f32 = -0.48;
const WIN_X: f32 = -0.8;
const WIN_Z0: f32 = -0.42;
const WIN_Z1: f32 = 0.12;
const WIN_Y0: f32 = 0.14;
const WIN_Y1: f32 = 0.74;
const WIN_YM: f32 = 0.44;

fn facing(pos: Vec3, yaw: f32) -> f32 {
    let d = EYE - pos;
    (-d.z).atan2(d.x) - yaw
}

pub fn build(assets: &Path, width: u32, height: u32) -> rrender::Result<(Scene, Camera)> {
    let lab = build_lab(assets)?;

    let focus = EYE.distance(Vec3::new(0.012, 0.055, 0.035));
    let camera = Camera::look_at(EYE, TARGET, Vec3::Y, 0.68, width, height).with_depth_of_field(0.0045, focus);
    Ok((lab.scene, camera))
}

fn build_lab(assets: &Path) -> rrender::Result<Lab> {
    let mut lab = Lab::new(assets)?;
    lab.room()?;
    lab.lights(assets)?;
    lab.glassware()?;
    lab.clutter()?;
    lab.pegboard()?;
    Ok(lab)
}

#[derive(Clone, Copy, Debug)]
enum Shape {
    Circle(Vec2, f32),
    Capsule(Vec2, Vec2, f32),
    Rect(Vec2, Vec2, f32),
}

impl Shape {
    fn sdf(&self, p: Vec2) -> f32 {
        match *self {
            Shape::Circle(c, r) => p.distance(c) - r,
            Shape::Capsule(a, b, r) => sdf::capsule(p, a, b, r),
            Shape::Rect(c, h, yaw) => {
                let (d, (s, co)) = (p - c, yaw.sin_cos());
                sdf::round_box(Vec2::new(d.x * co - d.y * s, d.x * s + d.y * co), Vec2::ZERO, h, 0.0)
            }
        }
    }
}

#[derive(Clone, Debug)]
#[cfg_attr(not(test), allow(dead_code))]
struct Footprint {
    name: String,
    layer: u8,
    support: bool,
    shape: Shape,
}

struct Lab {
    scene: Scene,
    rng: Rng,
    glass: MaterialId,
    used_glass: MaterialId,
    enamel: MaterialId,
    blue_enamel: MaterialId,
    chrome: MaterialId,
    rubber: MaterialId,
    grime: Option<rrender_model::TextureId>,
    shared: Vec<(&'static str, MeshId)>,
    footprints: Vec<Footprint>,
    surfaces: Vec<(&'static str, [rrender_model::TextureId; 3], f32)>,
    assets: std::path::PathBuf,
}

impl Lab {
    fn new(assets: &Path) -> rrender::Result<Self> {
        let mut scene = Scene::new();
        let prints =
            Texture::load(assets.join("ambientcg/Fingerprints002/mask.jpg")).ok().and_then(|t| scene.add_texture(t.downscaled(1024)).ok());
        let smear = Texture::load(assets.join("ambientcg/Smear003/mask.jpg")).ok().and_then(|t| scene.add_texture(t.downscaled(1024)).ok());
        let film = |amount: f32, scale: f32| match prints {
            Some(t) => FinishLayer::prints(t, amount).scale(scale),
            None => FinishLayer::smudges(amount * 0.6),
        };
        let spots = |amount: f32| FinishLayer {
            threshold: 0.7,
            softness: 0.06,
            strength: amount,
            roughness: Some(0.15),
            ..FinishLayer::new(rrender_model::Mask::Noise, 0.004)
        };
        let mut glass = Material::glass(BORO).with_finish(film(0.1, 0.14));
        glass.finish.push(FinishLayer::smudges(0.06));
        glass.finish.push(FinishLayer { threshold: 0.8, ..spots(0.2) });
        let mut used = Material::glass(BORO).with_finish(film(0.45, 0.07)).with_finish(spots(0.7));
        if let Some(s) = smear {
            used.finish.push(FinishLayer::prints(s, 0.35).scale(0.12));
        }
        let glass = scene.add_material(glass);
        let used_glass = scene.add_material(used);
        let enamel = print_material(&mut scene, Vec3::splat(0.86), None);
        let blue_enamel = print_material(&mut scene, Vec3::new(0.05, 0.22, 0.7), None);
        let chrome = scene.add_material(Material::metal(Vec3::splat(0.9), 0.12).worn(0.3, 0.2, 0.0));
        let rubber = MaterialId(0);
        let grime = Texture::load(assets.join("ambientcg/SurfaceImperfections003/mask.jpg"))
            .ok()
            .and_then(|t| scene.add_texture(t.downscaled(1024)).ok());
        Ok(Self {
            scene,
            rng: Rng::new(0x1ab),
            glass,
            used_glass,
            enamel,
            blue_enamel,
            chrome,
            rubber,
            grime,
            shared: Vec::new(),
            footprints: Vec::new(),
            surfaces: Vec::new(),
            assets: assets.to_path_buf(),
        })
        .and_then(|mut lab: Self| {
            lab.rubber = lab.textured(Material::plastic(Vec3::new(0.62, 0.2, 0.09), 1.0), "rubber")?;
            Ok(lab)
        })
    }

    fn textured(&mut self, mut m: Material, kind: &'static str) -> rrender::Result<MaterialId> {
        let (ids, tile) = match self.surfaces.iter().find(|s| s.0 == kind) {
            Some(s) => (s.1, s.2),
            None => {
                let surf = match kind {
                    "cork" => cork_surface(),
                    "rubber" => rubber_surface(),
                    "cardboard" => cardboard_surface(),
                    "cloth" => cloth_surface(),
                    "hammertone" => hammertone_surface(),
                    _ => molded_surface(),
                };
                let ids = [self.scene.add_texture(surf.color)?, self.scene.add_texture(surf.rough)?, self.scene.add_texture(surf.normal)?];
                self.surfaces.push((kind, ids, surf.tile));
                (ids, surf.tile)
            }
        };
        m.base_color_texture = Some(ids[0]);
        m.metallic_roughness_texture = Some(ids[1]);
        m.normal_texture = Some(ids[2]);
        m.roughness = 1.0;
        m.uv_scale = Vec2::splat(1.0 / tile);
        Ok(self.scene.add_material(m))
    }

    fn grimy(&self, m: Material, dust: f32, grime: f32) -> Material {
        let m = m.with_finish(FinishLayer::dust(dust));
        match self.grime {
            Some(t) if grime > 0.0 => m.with_finish(FinishLayer::grime(t, grime)),
            _ => m.worn(0.0, grime, 0.0),
        }
    }

    fn claim(&mut self, name: &str, layer: u8, shape: Shape) {
        self.footprints.push(Footprint { name: name.to_string(), layer, support: false, shape });
    }

    fn claim_support(&mut self, name: &str, shape: Shape) {
        self.footprints.push(Footprint { name: name.to_string(), layer: 0, support: true, shape });
    }

    fn shared(&self, name: &str) -> MeshId {
        self.shared.iter().find(|s| s.0 == name).expect("shared mesh is added before use").1
    }

    fn put(&mut self, mesh: MeshId, material: MaterialId, transform: Affine3A, name: &str) {
        let id = self.scene.add_instance(mesh, material, transform);
        self.scene.instance_mut(id).name = name.to_string();
    }

    fn add(&mut self, mesh: Mesh) -> rrender::Result<MeshId> {
        self.scene.add_mesh(mesh)
    }

    fn liquid(&mut self, color: Vec3, distance: f32) -> MaterialId {
        self.scene.add_material(Material::glass(1.333).absorption(color, distance))
    }

    fn room(&mut self) -> rrender::Result<()> {
        let (ec, er, en) = epoxy_textures(Vec2::new(1.6, 0.74));
        let mut epoxy = Material::plastic(Vec3::new(0.02, 0.021, 0.023), 1.0)
            .base_texture(self.scene.add_texture(ec)?)
            .normal_map(self.scene.add_texture(en)?)
            .uv_scale(Vec2::new(1.0 / 1.6, 1.0 / 0.74))
            .with_finish(FinishLayer::scratches(0.45).scale(0.006))
            .with_finish(FinishLayer::dust(0.15));
        epoxy.metallic_roughness_texture = Some(self.scene.add_texture(er)?);
        let epoxy = self.scene.add_material(epoxy);
        let top = self.add(rounded_box(Vec3::new(1.6, 0.03, 0.74), 0.005, 3))?;
        self.put(top, epoxy, Affine3A::from_translation(Vec3::new(0.0, -0.015, -0.11)), "bench top");
        let upstand = self.add(rounded_box(Vec3::new(1.6, 0.1, 0.016), 0.004, 3))?;
        self.put(upstand, epoxy, Affine3A::from_translation(Vec3::new(0.0, 0.05, WALL_Z + 0.008)), "bench upstand");
        let bead =
            self.add(tube(&[Vec3::new(-0.8, 0.0012, WALL_Z + 0.0165), Vec3::new(0.8, 0.0012, WALL_Z + 0.0165)], 0.0022, 12, false))?;
        let silicone = self.scene.add_material(Material::plastic(Vec3::new(0.62, 0.62, 0.6), 0.35).worn(0.0, 0.0, 0.5));
        self.put(bead, silicone, Affine3A::IDENTITY, "silicone bead");

        let (x0, x1, y0, y1, z) = (-0.8, 0.8, 0.1, 0.9, WALL_Z);
        let (color, normals) = wall_tiles(2048, 1024, Vec2::new(x0, y1), Vec2::new(x1 - x0, y1 - y0));
        let (color, normals) = (self.scene.add_texture(color)?, self.scene.add_texture(normals)?);
        let tile_mat = self.scene.add_material(Material::plastic(Vec3::ONE, 0.07).base_texture(color).normal_map(normals));
        let quad_uv =
            |a: Vec3, b: Vec3, c: Vec3, d: Vec3, uv: [Vec2; 4]| Mesh::new(vec![a, b, c, d], vec![0, 1, 2, 0, 2, 3]).with_uvs(uv.to_vec());
        let wall = quad_uv(
            Vec3::new(x0, y0, z),
            Vec3::new(x1, y0, z),
            Vec3::new(x1, y1, z),
            Vec3::new(x0, y1, z),
            [Vec2::new(0.0, 1.0), Vec2::new(1.0, 1.0), Vec2::new(1.0, 0.0), Vec2::new(0.0, 0.0)],
        );
        let wall = self.add(wall)?;
        self.put(wall, tile_mat, Affine3A::IDENTITY, "tiled wall");
        let plain_tex = self.scene.add_texture(tiles(1024, 4))?;
        let plain_nor = self.scene.add_texture(normal_map(1024, 1024, 0.6, |u, v| tile_height(u, v, 4)))?;
        let plain = self.scene.add_material(
            Material::plastic(Vec3::ONE, 0.07).base_texture(plain_tex).normal_map(plain_nor).uv_scale(Vec2::splat(1.0 / 0.4)),
        );
        let upper = quad_uv(
            Vec3::new(x0, y1, z),
            Vec3::new(x1, y1, z),
            Vec3::new(x1, 1.6, z),
            Vec3::new(x0, 1.6, z),
            [Vec2::new(x0, -y1 + 0.1), Vec2::new(x1, -y1 + 0.1), Vec2::new(x1, -1.5), Vec2::new(x0, -1.5)],
        );
        let upper = self.add(upper)?;
        self.put(upper, plain, Affine3A::IDENTITY, "tiled wall above");

        let assets = self.assets.clone();
        let plaster = polyhaven(&mut self.scene, &assets, "white_plaster_02").map(|m| m.tint(Vec3::splat(0.85)));
        let plaster = match plaster {
            Some(m) => self.scene.add_material(m),
            None => self.textured(Material::plastic(Vec3::new(0.72, 0.71, 0.67), 1.0), "molded")?,
        };
        self.left_wall(plaster)?;
        let right = self.add(quad_uv(
            Vec3::new(0.8, -0.9, z),
            Vec3::new(0.8, -0.9, 1.2),
            Vec3::new(0.8, 1.6, 1.2),
            Vec3::new(0.8, 1.6, z),
            [Vec2::new(-z, 0.9), Vec2::new(-1.2, 0.9), Vec2::new(-1.2, -1.6), Vec2::new(-z, -1.6)],
        ))?;
        self.put(right, plaster, Affine3A::IDENTITY, "right wall");
        let floor = self.add(quad_uv(
            Vec3::new(-0.8, -0.9, 1.2),
            Vec3::new(0.8, -0.9, 1.2),
            Vec3::new(0.8, -0.9, z),
            Vec3::new(-0.8, -0.9, z),
            [Vec2::new(-0.8, 1.2), Vec2::new(0.8, 1.2), Vec2::new(0.8, z), Vec2::new(-0.8, z)],
        ))?;
        let vinyl = match polyhaven(&mut self.scene, &assets, "painted_concrete_02") {
            Some(m) => self.scene.add_material(m.tint(Vec3::new(0.5, 0.55, 0.55))),
            None => self.scene.add_material(Material::plastic(Vec3::new(0.18, 0.2, 0.2), 0.5).worn(0.3, 0.4, 0.4)),
        };
        self.put(floor, vinyl, Affine3A::IDENTITY, "floor");
        let laminate = self.textured(Material::plastic(Vec3::new(0.62, 0.64, 0.64), 1.0).worn(0.2, 0.4, 0.1), "molded")?;
        let mut doors = MeshBuilder::new();
        let mut handles = MeshBuilder::new();
        for k in 0..4 {
            let cx = -0.6 + 0.4 * k as f32;
            doors.rounded_box(Vec3::new(0.394, 0.76, 0.018), 0.003, 2, Affine3A::from_translation(Vec3::new(cx, -0.43, 0.226)));
            let hx = cx + if k % 2 == 0 { 0.15 } else { -0.15 };
            handles.rounded_box(Vec3::new(0.012, 0.12, 0.01), 0.004, 2, Affine3A::from_translation(Vec3::new(hx, -0.14, 0.24)));
        }
        let carcass = Affine3A::from_translation(Vec3::new(0.0, -0.45, -0.12));
        doors.rounded_box(Vec3::new(1.6, 0.84, 0.68), 0.002, 1, carcass);
        let doors = self.add(doors.build())?;
        self.put(doors, laminate, Affine3A::IDENTITY, "bench cabinets");
        let handles = self.add(handles.build())?;
        self.put(handles, self.chrome, Affine3A::IDENTITY, "cabinet handles");
        let kick = self.add(rounded_box(Vec3::new(1.6, 0.07, 0.02), 0.002, 1))?;
        let black = self.scene.add_material(Material::plastic(Vec3::splat(0.025), 0.6).worn(0.4, 0.3, 0.5));
        self.put(kick, black, Affine3A::from_translation(Vec3::new(0.0, -0.865, 0.18)), "kick plate");

        let (pw, ph) = (0.5, 0.33);
        let poster =
            sheet(Vec2::new(pw, ph), [40, 4], |x, z| 0.0004 + 0.006 * (2.0 * x / pw).powi(8) + 0.003 * (2.0 * z / ph).max(0.0).powi(6));
        let poster = self.add(poster)?;
        let tex = self.scene.add_texture(periodic_table(1024, 676))?;
        let paper = self.scene.add_material(Material::plastic(Vec3::ONE, 0.3).base_texture(tex));
        let t = Affine3A::from_translation(Vec3::new(0.5, 0.5, z + 0.0006))
            * Affine3A::from_rotation_x(FRAC_PI_2)
            * Affine3A::from_rotation_z(0.012);
        self.put(poster, paper, t, "periodic table poster");
        let mut mb = MeshBuilder::new();
        mb.rounded_box(Vec3::new(0.13, 0.068, 0.011), 0.005, 3, Affine3A::from_translation(Vec3::new(0.0, 0.0, 0.0055)));
        let socket = self.add(mb.build())?;
        let white = self.scene.add_material(Material::plastic(Vec3::new(0.85, 0.85, 0.82), 0.3).worn(0.0, 0.3, 0.2));
        let at = Vec3::new(-0.42, 0.19, z);
        self.put(socket, white, Affine3A::from_translation(at), "wall socket");
        let mut mb = MeshBuilder::new();
        for dx in [-0.032f32, 0.032] {
            let recess = [Vec2::new(0.0, 0.0), Vec2::new(0.017, 0.0), Vec2::new(0.0175, 0.0015), Vec2::new(0.0, 0.0015)];
            let face = Affine3A::from_rotation_translation(Quat::from_rotation_x(FRAC_PI_2), Vec3::new(dx, 0.0, 0.0095));
            mb.add(&revolve(&recess, 32, &|_, p| p), face);
            for hx in [-0.0095f32, 0.0095] {
                mb.rounded_box(Vec3::new(0.0045, 0.0045, 0.0004), 0.002, 2, Affine3A::from_translation(Vec3::new(dx + hx, 0.0, 0.0112)));
            }
        }
        let wells = self.add(mb.build())?;
        let grey = self.scene.add_material(Material::plastic(Vec3::new(0.55, 0.55, 0.53), 0.4));
        self.put(wells, grey, Affine3A::from_translation(at), "socket faces");
        self.sop_sheet()?;
        Ok(())
    }

    fn left_wall(&mut self, plaster: MaterialId) -> rrender::Result<()> {
        let x = WIN_X;
        let (z0, z1, y0, y1, ym) = (WIN_Z0, WIN_Z1, WIN_Y0, WIN_Y1, WIN_YM);
        let face = |a: Vec2, b: Vec2| {
            Mesh::new(
                vec![Vec3::new(x, a.y, a.x), Vec3::new(x, a.y, b.x), Vec3::new(x, b.y, b.x), Vec3::new(x, b.y, a.x)],
                vec![0, 2, 1, 0, 3, 2],
            )
            .with_uvs(vec![Vec2::new(a.x, -a.y), Vec2::new(b.x, -a.y), Vec2::new(b.x, -b.y), Vec2::new(a.x, -b.y)])
        };
        let mut mb = MeshBuilder::new();
        let (zb, ze, yb, ye) = (WALL_Z, 1.2, -0.9, 1.6);
        mb.add(&face(Vec2::new(zb, yb), Vec2::new(ze, y0)), Affine3A::IDENTITY);
        mb.add(&face(Vec2::new(zb, y1), Vec2::new(ze, ye)), Affine3A::IDENTITY);
        mb.add(&face(Vec2::new(zb, y0), Vec2::new(z0, y1)), Affine3A::IDENTITY);
        mb.add(&face(Vec2::new(z1, y0), Vec2::new(ze, y1)), Affine3A::IDENTITY);
        let d = 0.12;
        mb.cuboid(Vec3::new(x - d, y0 - 0.02, z0), Vec3::new(x, y0, z1));
        mb.cuboid(Vec3::new(x - d, y1, z0), Vec3::new(x, y1 + 0.02, z1));
        mb.cuboid(Vec3::new(x - d, y0, z0 - 0.02), Vec3::new(x, y1, z0));
        mb.cuboid(Vec3::new(x - d, y0, z1), Vec3::new(x, y1, z1 + 0.02));
        let wall = self.add(mb.build())?;
        self.put(wall, plaster, Affine3A::IDENTITY, "left wall");
        let mut mb = MeshBuilder::new();
        let fx = x - 0.07;
        let w = 0.035;
        mb.rounded_box(Vec3::new(0.05, w, z1 - z0), 0.004, 2, Affine3A::from_translation(Vec3::new(fx, y0 + w * 0.5, (z0 + z1) * 0.5)));
        mb.rounded_box(Vec3::new(0.05, w, z1 - z0), 0.004, 2, Affine3A::from_translation(Vec3::new(fx, y1 - w * 0.5, (z0 + z1) * 0.5)));
        mb.rounded_box(Vec3::new(0.05, w, z1 - z0), 0.004, 2, Affine3A::from_translation(Vec3::new(fx, ym, (z0 + z1) * 0.5)));
        for zz in [z0 + w * 0.5, z1 - w * 0.5] {
            mb.rounded_box(Vec3::new(0.05, y1 - y0, w), 0.004, 2, Affine3A::from_translation(Vec3::new(fx, (y0 + y1) * 0.5, zz)));
        }
        mb.rounded_box(
            Vec3::new(0.16, 0.02, z1 - z0 + 0.1),
            0.004,
            2,
            Affine3A::from_translation(Vec3::new(x - 0.04, y0 - 0.01, (z0 + z1) * 0.5)),
        );
        let frame = self.add(mb.build())?;
        let paint = self.scene.add_material(Material::plastic(Vec3::splat(0.82), 0.4).worn(0.0, 0.2, 0.5));
        self.put(frame, paint, Affine3A::IDENTITY, "window frame");
        Ok(())
    }

    fn sop_sheet(&mut self) -> rrender::Result<()> {
        let (w, h) = (0.148, 0.21);
        let sheet = sheet(Vec2::new(w, h), [12, 16], |x, z| 0.0006 + 0.004 * (2.0 * z / h).max(0.0).powi(4) * (0.6 + x / w));
        let sheet = self.add(sheet)?;
        let tex = self.scene.add_texture(sop_texture(512, 726))?;
        let paper = self.scene.add_material(Material::plastic(Vec3::ONE, 0.6).base_texture(tex));
        let center = Vec3::new(-0.245, 0.245, WALL_Z);
        let t = Affine3A::from_translation(center) * Affine3A::from_rotation_x(FRAC_PI_2) * Affine3A::from_rotation_y(0.025);
        self.put(sheet, paper, t, "SOP sheet");
        let tape = self.add(rounded_box(Vec3::new(0.03, 0.012, 0.0004), 0.0001, 1))?;
        let tape_m = self.scene.add_material(Material::glass(1.5).thin().roughness(0.35).tint(Vec3::new(0.95, 0.9, 0.75)));
        for (sx, sy, a) in [(-1.0f32, 1.0f32, 0.6f32), (1.0, 1.0, -0.5), (-1.0, -1.0, -0.7)] {
            let p = center + Vec3::new(sx * w * 0.47, sy * h * 0.48, 0.0013);
            self.put(tape, tape_m, Affine3A::from_rotation_translation(Quat::from_rotation_z(a), p), "tape");
        }
        Ok(())
    }

    fn lights(&mut self, assets: &Path) -> rrender::Result<()> {
        let quad = |c: Vec3, u: Vec3, v: Vec3| {
            Mesh::new(vec![c - u - v, c + u - v, c + u + v, c - u + v], vec![0, 1, 2, 0, 2, 3])
                .with_normals(vec![u.cross(v).normalize(); 4])
        };
        let x = WIN_X - 0.075;
        let (z0, z1, y0, ym) = (WIN_Z0 + 0.035, WIN_Z1 - 0.035, WIN_Y0 + 0.035, WIN_YM - 0.0175);
        let pane = self.scene.add_material(Material::emissive(Vec3::new(0.95, 0.97, 1.0), 10.0));
        let c = Vec3::new(x, (y0 + ym) * 0.5, (z0 + z1) * 0.5);
        let m = self.add(quad(c, Vec3::Y * ((ym - y0) * 0.5), Vec3::Z * ((z1 - z0) * 0.5)))?;
        self.put(m, pane, Affine3A::IDENTITY, "frosted window pane");
        let sun = self.scene.add_material(Material::emissive(Vec3::new(1.0, 0.95, 0.86), 2100.0));
        let at = Vec3::new(-1.55, 1.1, -0.28);
        let n = (Vec3::new(0.0, 0.0, 0.0) - at).normalize();
        let u = n.cross(Vec3::Y).normalize() * 0.1;
        let v = u.cross(n).normalize() * 0.08;
        let m = self.add(quad(at, v, u))?;
        self.put(m, sun, Affine3A::IDENTITY, "sky patch");
        let strip = self.scene.add_material(Material::emissive(Vec3::new(0.92, 0.96, 1.0), 1.8));
        let n = Vec3::new(0.0, -1.0, 0.45).normalize();
        let u = Vec3::X * 0.55;
        let v = n.cross(u).normalize() * 0.14;
        let s = self.add(quad(Vec3::new(0.05, 0.85, -0.2), v, u))?;
        self.put(s, strip, Affine3A::IDENTITY, "overhead softbox");

        let env = HdrImage::load(assets.join("polyhaven/hdris/vintage_measuring_lab.hdr"))
            .unwrap_or_else(|_| rrender::demo::sky(512, Vec3::new(-0.6, 0.5, 0.3), 0.0));
        let irradiance = env.upward_irradiance().max(1e-3);
        self.scene.set_environment(Environment::Hdri { image: Arc::new(env), intensity: 0.18 / irradiance, rotation: 2.2 });
        Ok(())
    }

    fn glassware(&mut self) -> rrender::Result<()> {
        self.beaker_250()?;
        self.beaker_100()?;
        self.erlenmeyer()?;
        self.round_flask_on_stand()?;
        self.volumetric_flask()?;
        self.graduated_cylinder()?;
        self.test_tubes()?;
        self.petri_dish()?;
        self.squeeze_bottle(
            Vec3::new(0.3, 0.0, -0.29),
            -1.2,
            Vec3::new(0.62, 0.06, 0.05),
            &["DISTILLED", "WATER"],
            Vec3::new(0.06, 0.25, 0.65),
            "wash bottle",
        )?;
        self.squeeze_bottle(
            Vec3::new(0.39, 0.0, -0.278),
            -2.0,
            Vec3::new(0.85, 0.42, 0.05),
            &["ETHANOL", "70%"],
            Vec3::new(0.75, 0.12, 0.06),
            "ethanol bottle",
        )?;
        Ok(())
    }

    fn beaker_250(&mut self) -> rrender::Result<()> {
        let (r, h) = (0.0352, 0.095);
        let v = beaker_vessel(r, h, 0.0016);
        let glass = self.add(v.mesh(160, &spout(h, 0.0055)))?;
        let level = v.level(172.0);
        let liquid = self.add(v.liquid(level, 0.0022, 160))?;
        let blue = self.liquid(Vec3::new(0.24, 0.62, 0.95), 0.035);
        let (yaw, at) = (2.3, Vec3::new(0.012, PAPER, 0.035));
        let pose = at_yaw(at, yaw);
        self.put(glass, self.glass, pose, "beaker 250 ml");
        self.shared.push(("beaker 250", glass));
        self.claim("beaker 250 ml", 1, Shape::Circle(Vec2::new(at.x, at.z), r + 0.0008));
        self.put(liquid, blue, pose, "copper sulfate solution");
        let art = beaker_art(&v, &[50, 100, 150, 200, 250], 25, "250");
        let face = facing(at, yaw);
        self.print(&v, &art, face + 0.25, self.enamel, pose, "beaker 250 ml print")?;
        let label = Label {
            y: 0.064,
            width: 0.038,
            height: 0.016,
            face: face - 0.62,
            tilt: 0.05,
            peel: true,
            ..Label::new(&["CuSO4 0.5M", "LR 14/10"], 7)
        };
        self.tape_label(&v, pose, &label, "beaker 250 ml label")?;
        Ok(())
    }

    fn beaker_100(&mut self) -> rrender::Result<()> {
        let (r, h) = (0.0255, 0.07);
        let v = beaker_vessel(r, h, 0.0013);
        let glass = self.add(v.mesh(128, &spout(h, 0.0045)))?;
        let yaw = -0.6;
        let base = Vec3::new(-0.21, PAPER, -0.03);
        let pose = at_yaw(base, yaw);
        self.put(glass, self.used_glass, pose, "beaker 100 ml (used)");
        self.shared.push(("beaker 100", glass));
        self.claim("beaker 100 ml", 1, Shape::Circle(Vec2::new(base.x, base.z), r + 0.0008));
        let label = Label {
            y: 0.052,
            width: 0.04,
            height: 0.013,
            face: facing(base, yaw) + 0.7,
            tilt: -0.06,
            tape: TAPE_YELLOW,
            ..Label::new(&["RINSE ME"], 5)
        };
        self.tape_label(&v, pose, &label, "beaker 100 ml label")?;
        let art = beaker_art(&v, &[20, 40, 60, 80, 100], 10, "100");
        self.print(&v, &art, facing(base, yaw) - 0.2, self.enamel, pose, "beaker 100 ml print")?;
        let level = v.level(55.0);
        let residue_tex = self.scene.add_texture(residue_band(512, 256, 3))?;
        let residue = print_material(&mut self.scene, Vec3::new(0.28, 0.15, 0.06), Some(residue_tex));
        let ri = |y: f32| radius_at(&v.inner, y) - 0.00015;
        let band = band(&ri, level - 0.012, level + 0.003, 0.0, TAU, 8, 96, true);
        let band = self.add(band)?;
        self.put(band, residue, pose, "dried residue");
        let rod_r = 0.0028;
        let rod = self.add(revolve(&capsule(rod_r, 0.17), 24, &|_, p| p))?;
        let bottom = Vec3::new(-(r - 0.0013) + rod_r + 0.0004, 0.0013 + rod_r + 0.0003, 0.0);
        let rim = Vec3::new(r + 0.0002, h + 0.001 + rod_r, 0.0);
        let dir = (rim - bottom).normalize();
        let rot = Quat::from_rotation_arc(Vec3::Y, dir);
        let local = Affine3A::from_rotation_translation(rot, bottom - rot * Vec3::new(0.0, rod_r, 0.0));
        let local = Affine3A::from_rotation_y(0.9 - yaw) * local;
        self.put(rod, self.glass, pose * local, "glass stirring rod");
        let glass_outer = [Vec2::new(0.0007, 0.0), Vec2::new(0.0008, 0.06), Vec2::new(0.0034, 0.082), Vec2::new(0.0034, 0.145)];
        let pipette = self.add(revolve(&shell(&glass_outer, 0.0005), 32, &|_, p| p))?;
        let mut bulb = fillet(&[(0.0, 0.128, 0.0), (0.0047, 0.128, 0.001), (0.0049, 0.148, 0.0)]);
        bulb.extend(arc(Vec2::new(0.0, 0.162), 0.0084, -1.0, FRAC_PI_2, 20));
        bulb.last_mut().unwrap().x = 0.0;
        let bulb = self.add(revolve(&bulb, 32, &|_, p| p))?;
        let red = self.textured(Material::plastic(Vec3::new(0.5, 0.05, 0.04), 1.0), "rubber")?;
        let mid = 0.9 - yaw + FRAC_PI_2;
        let at_angle = |a: f32, rr: f32, y: f32| Vec3::new(rr * a.cos(), y, -rr * a.sin());
        let bottom = at_angle(mid - 1.2, r - 0.0013 - 0.0012, 0.0013 + 0.0008);
        let top = at_angle(mid + 1.2, r - 0.0004, h + 0.001 + 0.0034);
        let rot = Quat::from_rotation_arc(Vec3::Y, (top - bottom).normalize());
        let local = Affine3A::from_rotation_translation(rot, bottom);
        self.put(pipette, self.glass, pose * local, "pasteur pipette");
        self.put(bulb, red, pose * local, "pipette bulb");
        Ok(())
    }

    fn erlenmeyer(&mut self) -> rrender::Result<()> {
        let (r, h, neck) = (0.041, 0.142, 0.0165);
        let outer = fillet(&[(0.0, 0.0, 0.0), (r, 0.0, 0.006), (neck, 0.104, 0.014), (neck, h - 0.003, 0.002), (neck + 0.0011, h, 0.0)]);
        let v = Vessel::new(outer, 0.0016);
        let glass = self.add(v.mesh(160, &|_, p| p))?;
        let level = v.level(95.0);
        let liquid = self.add(v.liquid(level, 0.0022, 160))?;
        let orange = self.liquid(Vec3::new(0.97, 0.42, 0.03), 0.03);
        let (yaw, at) = (0.4, Vec3::new(-0.105, PAPER, -0.105));
        let pose = at_yaw(at, yaw);
        self.put(glass, self.glass, pose, "erlenmeyer flask 250 ml");
        self.shared.push(("erlenmeyer", glass));
        self.claim("erlenmeyer flask", 1, Shape::Circle(Vec2::new(at.x, at.z), r + 0.0008));
        self.put(liquid, orange, pose, "potassium dichromate solution");
        let mut art = Artwork::new(0.034, 0.012, 0.085);
        let mut y = 0.0;
        for ml in [50, 100, 150, 200] {
            y = v.level(ml as f32);
            art.rect(Vec2::new(0.012, y - 0.0003), Vec2::new(0.022, y + 0.0003));
            art.text(&ml.to_string(), Vec2::new(0.024, y - 0.0012), 0.0024);
        }
        art.text("250mL", Vec2::new(0.008, y + 0.009), 0.0035);
        art.text("~", Vec2::new(0.008, y + 0.004), 0.002);
        self.print(&v, &art, facing(at, yaw) - 0.35, self.enamel, pose, "erlenmeyer print")?;
        let label = Label {
            y: 0.034,
            width: 0.042,
            height: 0.017,
            face: facing(at, yaw) + 0.5,
            tilt: -0.04,
            tape: TAPE_MASKING,
            ink: INK_BLUE,
            ..Label::new(&["K2Cr2O7", "0.1M 12/10"], 11)
        };
        self.tape_label(&v, pose, &label, "erlenmeyer label")?;
        let cone = [Vec2::new(0.0046, 0.058), Vec2::new(0.0335, 0.108), Vec2::new(0.0345, 0.11)];
        let mut outer = vec![Vec2::new(0.0, 0.019), Vec2::new(0.0028, 0.0192), Vec2::new(0.0034, 0.0215), Vec2::new(0.0034, 0.052)];
        outer.extend(cone);
        let mut inner = offset(&cone, -0.0009);
        inner.insert(0, Vec2::new(0.0, inner[0].y));
        let funnel = Vessel { outer, inner };
        let funnel = self.add(funnel.mesh(96, &|_, p| p))?;
        let contact = 0.058 + (0.0172 - 0.0046) / (0.0335 - 0.0046) * 0.05;
        let funnel_pose = pose * Affine3A::from_translation(Vec3::new(0.0, h + 0.0009 - contact + 0.0006, 0.0));
        self.put(funnel, self.glass, funnel_pose, "funnel");
        Ok(())
    }

    fn round_flask_on_stand(&mut self) -> rrender::Result<()> {
        let (base_x, base_z) = (-0.3, -0.27);
        let plate_top = 0.012;
        let paint = self.grimy(Material::plastic(Vec3::new(0.03, 0.05, 0.085), 1.0).clearcoat(0.4, 0.15).worn(0.5, 0.0, 0.0), 0.3, 0.4);
        let paint = self.textured(paint, "hammertone")?;
        let plate = self.add(rounded_box(Vec3::new(0.13, plate_top, 0.2), 0.004, 3))?;
        let stand_yaw = 0.12;
        let stand = at_yaw(Vec3::new(base_x, 0.0, base_z), stand_yaw);
        self.claim_support("retort stand base", Shape::Rect(Vec2::new(base_x, base_z), Vec2::new(0.065, 0.1), stand_yaw));
        self.put(plate, paint, stand * Affine3A::from_translation(Vec3::new(0.0, plate_top * 0.5, 0.0)), "retort stand base");
        let rod_h = 0.62;
        let rod =
            self.add(revolve(&fillet(&[(0.0, 0.0, 0.0), (0.0062, 0.0, 0.0), (0.0062, rod_h, 0.002), (0.0, rod_h, 0.0)]), 32, &|_, p| p))?;
        let rod_pos = Vec3::new(0.0, plate_top, -0.075);
        self.put(rod, self.chrome, stand * Affine3A::from_translation(rod_pos), "retort stand rod");

        let burner_at = Vec3::new(0.0, plate_top, 0.035);
        let burner_world = stand.transform_point3(burner_at);
        self.bunsen_burner(at_yaw(burner_world, 0.0))?;

        let (big_r, neck_r, neck_top) = (0.042, 0.012, 0.13);
        let outer = round_flask_outer(big_r, neck_r, 0.008, neck_top);
        let v = Vessel::new(outer, 0.0015);
        let glass = self.add(v.mesh(160, &|_, p| p))?;
        let level = v.level(118.0);
        let liquid = self.add(v.liquid(level, 0.002, 160))?;
        let green = self.liquid(Vec3::new(0.22, 0.72, 0.36), 0.035);
        let flask_y = 0.012 + 0.148 + 0.052;
        let flask_local = Vec3::new(0.0, flask_y, 0.035);
        let pose = stand * Affine3A::from_translation(flask_local);
        self.put(glass, self.glass, pose, "round-bottom flask 250 ml");
        self.shared.push(("round flask", glass));
        self.put(liquid, green, pose, "nickel chloride solution");

        let grip_y = flask_y + 0.112;
        let boss = self.add(rounded_box(Vec3::splat(0.024), 0.003, 2))?;
        let zinc = self.scene.add_material(Material::metal(Vec3::new(0.42, 0.42, 0.44), 0.38).worn(0.4, 0.3, 0.2));
        self.put(boss, zinc, stand * Affine3A::from_translation(rod_pos + Vec3::new(0.0, grip_y - plate_top, 0.0)), "boss head");
        let mut mb = MeshBuilder::new();
        let k = rod_pos + Vec3::new(0.0, grip_y - plate_top, 0.0);
        for (axis, off) in [(Vec3::X, 0.012), (Vec3::NEG_X, 0.012)] {
            let screw = Affine3A::from_rotation_translation(Quat::from_rotation_arc(Vec3::Y, axis), k + axis * off);
            mb.lathe(&[Vec2::new(0.0, 0.0), Vec2::new(0.003, 0.0), Vec2::new(0.003, 0.012), Vec2::new(0.0, 0.012)], 16, screw);
            mb.lathe(&[Vec2::new(0.0, 0.012), Vec2::new(0.008, 0.012), Vec2::new(0.008, 0.016), Vec2::new(0.0, 0.016)], 24, screw);
        }
        let neck_c = flask_local + Vec3::new(0.0, grip_y - flask_y, 0.0);
        let jaw_r = neck_r + 0.0055;
        let arm_end = neck_c - Vec3::Z * (jaw_r + 0.006);
        mb.tube(&[k + Vec3::Z * 0.011, arm_end], 0.004, 16, false);
        for side in [-1.0f32, 1.0] {
            let path: Vec<Vec3> = (0..=16)
                .map(|i| {
                    let a = -FRAC_PI_2 + side * (0.25 + 1.3 * i as f32 / 16.0);
                    neck_c + Vec3::new(a.cos() * jaw_r, 0.0, a.sin() * jaw_r)
                })
                .collect();
            mb.tube(&[arm_end, path[0]], 0.0025, 12, false);
            mb.tube(&path, 0.0025, 12, false);
        }
        let clamp = self.add(mb.build())?;
        self.put(clamp, self.chrome, stand, "clamp");
        let cork = self.textured(Material::plastic(Vec3::new(0.5, 0.33, 0.18), 1.0), "cork")?;
        let pad = self.add(rounded_box(Vec3::new(0.0038, 0.014, 0.012), 0.0012, 2))?;
        for a in [-FRAC_PI_2 - 0.9, -FRAC_PI_2 + 0.9, FRAC_PI_2] {
            let d = Vec3::new(a.cos(), 0.0, a.sin());
            let at = neck_c + d * (neck_r + 0.0019 + 0.0002);
            let t = Affine3A::from_rotation_translation(Quat::from_rotation_arc(Vec3::X, d), at);
            self.put(pad, cork, stand * t, "clamp pad");
        }
        Ok(())
    }

    fn bunsen_burner(&mut self, pose: Affine3A) -> rrender::Result<()> {
        let base = fillet(&[
            (0.0, 0.0, 0.0),
            (0.04, 0.0, 0.0015),
            (0.04, 0.006, 0.002),
            (0.03, 0.012, 0.006),
            (0.009, 0.016, 0.003),
            (0.009, 0.02, 0.0),
            (0.0, 0.02, 0.0),
        ]);
        let black = self.scene.add_material(Material::plastic(Vec3::splat(0.025), 0.35).worn(0.4, 0.3, 0.3));
        let base = self.add(revolve(&base, 64, &|_, p| p))?;
        self.put(base, black, pose, "bunsen burner base");
        let barrel = fillet(&[
            (0.0, 0.015, 0.0),
            (0.0062, 0.015, 0.0),
            (0.0062, 0.146, 0.0006),
            (0.0071, 0.148, 0.0006),
            (0.0052, 0.148, 0.0),
            (0.0052, 0.13, 0.0),
            (0.0, 0.13, 0.0),
        ]);
        let mut mb = MeshBuilder::new();
        mb.add(&revolve(&barrel, 40, &|_, p| p), Affine3A::IDENTITY);
        mb.add(
            &revolve(&fillet(&[(0.0, 0.03, 0.0), (0.0085, 0.03, 0.001), (0.0085, 0.05, 0.001), (0.0, 0.05, 0.0)]), 40, &|_, p| p),
            Affine3A::IDENTITY,
        );
        let inlet = fillet(&[
            (0.0, 0.0, 0.0),
            (0.004, 0.0, 0.0),
            (0.004, 0.012, 0.0),
            (0.0045, 0.016, 0.0),
            (0.003, 0.02, 0.0),
            (0.0045, 0.024, 0.0),
            (0.003, 0.03, 0.0),
            (0.0, 0.03, 0.0),
        ]);
        mb.add(
            &revolve(&inlet, 24, &|_, p| p),
            Affine3A::from_rotation_translation(Quat::from_rotation_z(FRAC_PI_2), Vec3::new(0.0, 0.024, 0.0)),
        );
        let brass = self.scene.add_material(Material::metal(Vec3::new(0.95, 0.72, 0.4), 0.22).worn(0.4, 0.3, 0.1));
        let barrel = self.add(mb.build())?;
        self.put(barrel, brass, pose, "bunsen burner barrel");
        let tip = pose.transform_point3(Vec3::new(-0.026, 0.024, 0.0));
        let dir = pose.transform_vector3(Vec3::NEG_X);
        let tap = Vec3::new(-0.43, 0.05, -0.447);
        let ctrl = [
            tip - dir * 0.012,
            tip + dir * 0.012,
            Vec3::new(tip.x - 0.035, 0.0185, tip.z - 0.004),
            Vec3::new(-0.395, 0.0052, tip.z - 0.02),
            Vec3::new(-0.44, 0.0052, -0.33),
            Vec3::new(-0.45, 0.0052, -0.4),
            Vec3::new(-0.44, 0.03, -0.44),
            tap + Vec3::new(0.0, -0.004, 0.0),
        ];
        let path = spline(&ctrl, 10);
        let hose = self.add(tube(&path[8..], 0.0052, 20, false))?;
        for w in path[8..].windows(2) {
            if w[0].y < 0.0065 && w[1].y < 0.0065 {
                self.claim("gas hose", 0, Shape::Capsule(Vec2::new(w[0].x, w[0].z), Vec2::new(w[1].x, w[1].z), 0.005));
            }
        }
        self.put(hose, self.rubber, Affine3A::IDENTITY, "gas hose");
        let mut mb = MeshBuilder::new();
        mb.rounded_box(Vec3::new(0.02, 0.026, 0.018), 0.004, 3, Affine3A::from_translation(Vec3::new(-0.43, 0.06, -0.455)));
        mb.add(
            &revolve(&inlet, 24, &|_, p| p),
            Affine3A::from_rotation_translation(Quat::from_rotation_x(FRAC_PI_2 + 0.3), Vec3::new(-0.43, 0.052, -0.448)),
        );
        mb.rounded_box(Vec3::new(0.006, 0.004, 0.04), 0.0015, 2, Affine3A::from_translation(Vec3::new(-0.43, 0.076, -0.44)));
        let tap = self.add(mb.build())?;
        self.put(tap, brass, Affine3A::IDENTITY, "gas tap");
        Ok(())
    }

    fn volumetric_flask(&mut self) -> rrender::Result<()> {
        let neck = 0.0068;
        let outer = fillet(&[
            (0.0, 0.0, 0.0),
            (0.03, 0.0, 0.005),
            (0.034, 0.028, 0.022),
            (neck, 0.083, 0.012),
            (neck, 0.178, 0.0),
            (neck + 0.0009, 0.18, 0.0),
        ]);
        let v = Vessel::new(outer, 0.0013);
        let glass = self.add(v.mesh(128, &|_, p| p))?;
        let mark = v.level(100.0);
        let liquid = self.add(v.liquid(mark - 0.0012, 0.0016, 128))?;
        let yellow = self.liquid(Vec3::new(0.62, 0.9, 0.05), 0.022);
        let (yaw, at) = (-0.3, Vec3::new(0.06, 0.0, -0.2));
        let pose = at_yaw(at, yaw);
        self.put(glass, self.glass, pose, "volumetric flask 100 ml");
        self.claim("volumetric flask", 0, Shape::Circle(Vec2::new(at.x, at.z), 0.0345));
        self.put(liquid, yellow, pose, "fluorescein solution");
        let ring_r = |_: f32| neck + 0.00025;
        let ring = self.add(band(&ring_r, mark - 0.0003, mark + 0.0003, 0.0, TAU, 1, 48, false))?;
        self.put(ring, self.enamel, pose, "volumetric flask mark");
        let mut art = Artwork::new(0.04, 0.03, 0.06);
        art.text("100mL", Vec2::new(0.008, 0.046), 0.005);
        art.text("20", Vec2::new(0.012, 0.038), 0.003);
        art.rect(Vec2::new(0.008, 0.035), Vec2::new(0.032, 0.0355));
        art.text("A", Vec2::new(0.026, 0.038), 0.003);
        self.print(&v, &art, facing(at, yaw) + 0.2, self.enamel, pose, "volumetric flask print")?;
        let plug_r = neck - 0.0013 - 0.0002;
        let stopper = fillet(&[
            (0.0, 0.165, 0.0),
            (plug_r - 0.0005, 0.165, 0.0005),
            (plug_r, 0.18, 0.0),
            (0.0095, 0.1812, 0.001),
            (0.0095, 0.193, 0.002),
            (0.0, 0.195, 0.0),
        ]);
        let stopper = self.add(revolve(&stopper, 8, &|_, p| p))?;
        let pp = self.scene.add_material(Material::plastic(Vec3::new(0.06, 0.22, 0.62), 0.4));
        self.put(stopper, pp, pose * Affine3A::from_rotation_y(0.2), "stopper");
        Ok(())
    }

    fn graduated_cylinder(&mut self) -> rrender::Result<()> {
        let (r, h, t) = (0.0145, 0.255, 0.0013);
        let outer = fillet(&[(0.0, 0.0, 0.0), (0.034, 0.0, 0.0015), (0.034, 0.006, 0.002), (r, 0.0095, 0.003), (r, h, 0.0)]);
        let inner = fillet(&[(0.0, 0.014, 0.0), (r - t, 0.014, 0.0025), (r - t, h, 0.0)]);
        let v = Vessel { outer, inner };
        let glass = self.add(v.mesh(128, &spout(h, 0.004)))?;
        let liquid = self.add(v.liquid(v.level(64.0), 0.002, 128))?;
        let pink = self.liquid(Vec3::new(0.93, 0.28, 0.42), 0.03);
        let yaw = 0.9;
        let at = Vec3::new(0.125, 0.0, -0.355);
        let pose = at_yaw(at, yaw);
        self.put(glass, self.glass, pose, "graduated cylinder 100 ml");
        self.claim("graduated cylinder", 0, Shape::Circle(Vec2::new(at.x, at.z), 0.0345));
        self.put(liquid, pink, pose, "cobalt chloride solution");
        let mut art = Artwork::new(0.024, 0.02, 0.225);
        for ml in 5..=100 {
            let y = v.level(ml as f32);
            let len = if ml % 10 == 0 {
                0.009
            } else if ml % 5 == 0 {
                0.0065
            } else {
                0.004
            };
            art.rect(Vec2::new(0.004, y - 0.00022), Vec2::new(0.004 + len, y + 0.00022));
            if ml % 10 == 0 {
                art.text(&ml.to_string(), Vec2::new(0.015, y - 0.0009), 0.0019);
            }
        }
        art.text("100mL", Vec2::new(0.004, 0.215), 0.003);
        self.print(&v, &art, facing(at, yaw) - 0.3, self.blue_enamel, pose, "graduated cylinder print")?;
        Ok(())
    }

    fn test_tubes(&mut self) -> rrender::Result<()> {
        let tube_vessel = |r: f32, len: f32| {
            let mut p = arc(Vec2::new(0.0, r), r, -FRAC_PI_2, 0.0, 16);
            p[0].x = 0.0;
            p.extend([Vec2::new(r, len - 0.003), Vec2::new(r + 0.0007, len)]);
            Vessel::new(p, if r < 0.007 { 0.0007 } else { 0.0008 })
        };
        let (cells, cell, depth, hole) = (6, 0.03, 0.036, 0.0125);
        let rack_w = cells as f32 * cell;
        let pp = self.grimy(Material::plastic(Vec3::new(0.78, 0.79, 0.76), 1.0).worn(0.2, 0.3, 0.0), 0.5, 0.5);
        let pp = self.textured(pp, "molded")?;
        let mut mb = MeshBuilder::new();
        mb.add(&holed_plate(cells, cell, depth, 0.004, hole), Affine3A::from_translation(Vec3::new(0.0, 0.062, 0.0)));
        mb.rounded_box(Vec3::new(rack_w, 0.004, depth + 0.012), 0.0015, 2, Affine3A::from_translation(Vec3::new(0.0, 0.002, 0.0)));
        for s in [-1.0, 1.0] {
            let t = Affine3A::from_translation(Vec3::new(s * (rack_w * 0.5 + 0.002), 0.033, 0.0));
            mb.rounded_box(Vec3::new(0.004, 0.066, depth + 0.012), 0.0015, 2, t);
        }
        let rack = self.add(mb.build())?;
        let (rack_at, rack_yaw) = (Vec3::new(0.2, 0.0, -0.17), -0.18);
        let rack_pose = at_yaw(rack_at, rack_yaw);
        self.put(rack, pp, rack_pose, "test tube rack");
        self.claim(
            "test tube rack",
            0,
            Shape::Rect(Vec2::new(rack_at.x, rack_at.z), Vec2::new(rack_w * 0.5 + 0.004, depth * 0.5 + 0.006), rack_yaw),
        );
        let crust = self.scene.add_material(Material::plastic(Vec3::new(0.25, 0.04, 0.22), 0.35));
        let drip = self.add(puddle(0.0028, 0.00025, 77, 1.5, 0.5))?;
        let drip_at = Vec3::new(-cell * 2.0, 0.066, depth * 0.5 - 0.0028);
        self.put(
            drip,
            crust,
            rack_pose * Affine3A::from_scale_rotation_translation(Vec3::new(1.4, 1.0, 0.7), Quat::IDENTITY, drip_at),
            "dried drip",
        );

        type Tube = (f32, f32, Option<(Vec3, f32)>, f32, u8, &'static [&'static str]);
        let tubes: [Tube; 6] = [
            (0.008, 0.15, Some((Vec3::new(0.45, 0.03, 0.55), 0.006)), 0.062, 0, &[]),
            (0.008, 0.13, Some((Vec3::new(0.12, 0.5, 0.92), 0.012)), 0.045, 0, &["CuSO4", "0.5M"]),
            (0.008, 0.16, Some((Vec3::new(0.97, 0.66, 0.08), 0.014)), 0.083, 1, &[]),
            (0.0, 0.0, None, 0.0, 0, &[]),
            (0.006, 0.12, Some((Vec3::new(0.25, 0.75, 0.3), 0.012)), 0.04, 0, &["NI 2+"]),
            (0.008, 0.15, Some((Vec3::new(0.95, 0.25, 0.5), 0.01)), 0.07, 2, &["CoCl2", "LR"]),
        ];
        let names = ["potassium permanganate", "copper sulfate", "iron(III) chloride", "", "nickel chloride", "cobalt chloride"];
        let tapes = [TAPE_WHITE, TAPE_WHITE, TAPE_MASKING, TAPE_WHITE, TAPE_GREEN, TAPE_YELLOW];
        for (i, &(r, len, sol, level, closure, lines)) in tubes.iter().enumerate() {
            let Some((color, dist)) = sol else { continue };
            let v = tube_vessel(r, len);
            let glass = self.add(v.mesh(64, &|_, p| p))?;
            if i == 0 {
                self.shared.push(("test tube", glass));
            }
            let x = (i as f32 - (cells - 1) as f32 * 0.5) * cell;
            let pivot_y = 0.0042 + r;
            let clearance = hole - (r + 0.0007) - 0.0004;
            let tilt = (clearance / (0.064 - pivot_y)).asin() * self.rng.range(&(0.7..1.0));
            let lean = self.rng.range(&(0.0..TAU));
            let axis = Vec3::Y.cross(Vec3::new(lean.cos(), 0.0, lean.sin())).normalize();
            let spin = self.rng.range(&(0.0..TAU));
            let rot = Quat::from_axis_angle(axis, tilt) * Quat::from_rotation_y(spin);
            let local = Affine3A::from_translation(Vec3::new(x, pivot_y, 0.0))
                * Affine3A::from_quat(rot)
                * Affine3A::from_translation(Vec3::new(0.0, -r, 0.0));
            let pose = rack_pose * local;
            self.put(glass, self.glass, pose, &format!("test tube {}", i + 1));
            let liquid = self.add(v.liquid(level, 0.0016, 64))?;
            let m = self.liquid(color, dist);
            self.put(liquid, m, pose, &format!("{} solution", names[i]));
            let at = pose.transform_point3(Vec3::ZERO);
            let face = facing(at, spin + rack_yaw);
            if !lines.is_empty() {
                let y = len - 0.035 + 0.008 * self.rng.f32();
                let label = Label {
                    y,
                    width: if r < 0.007 { 0.016 } else { 0.022 },
                    height: 0.012,
                    face: face + self.rng.range(&(-0.4..0.4)),
                    tilt: self.rng.range(&(-0.08..0.08)),
                    tape: tapes[i],
                    peel: i == 5,
                    ..Label::new(lines, 20 + i as u32)
                };
                self.tape_label(&v, pose, &label, &format!("{} label", names[i]))?;
            }
            match closure {
                1 => {
                    let ri = r + 0.0007 - 0.0008;
                    let plug = fillet(&[
                        (0.0, len - 0.012, 0.0),
                        (ri - 0.0008, len - 0.012, 0.001),
                        (ri - 0.0002, len, 0.0),
                        (ri + 0.0016, len + 0.0012, 0.001),
                        (ri + 0.0018, len + 0.009, 0.0015),
                        (0.0, len + 0.0095, 0.0),
                    ]);
                    let plug = self.add(revolve(&plug, 32, &|_, p| p))?;
                    let rubber = self.textured(Material::plastic(Vec3::new(0.18, 0.17, 0.17), 1.0).worn(0.0, 0.3, 0.3), "rubber")?;
                    self.put(plug, rubber, pose, "rubber stopper");
                }
                2 => {
                    let rc = r + 0.0007 + 0.0012;
                    let cap =
                        fillet(&[(0.0, len - 0.013, 0.0), (rc, len - 0.013, 0.0005), (rc, len + 0.004, 0.001), (0.0, len + 0.0045, 0.0)]);
                    let cap = self.add(revolve(&cap, 96, &|a, p| {
                        if p.x > 0.0 && p.y > len - 0.012 { Vec2::new(p.x + 0.00025 * (a * 48.0).sin(), p.y) } else { p }
                    }))?;
                    let blue = self.scene.add_material(Material::plastic(Vec3::new(0.08, 0.2, 0.62), 0.4));
                    self.put(cap, blue, pose, "screw cap");
                    let tex = self.scene.add_texture(texture(32, 256, |u, v| {
                        let w = 0.35 * (1.0 - v * 0.6) + 0.1 * (v * 20.0).sin();
                        let a = if (u - 0.5).abs() < w * 0.5 && v < 0.85 + 0.1 * hash(0, 0, 3) { 1.0 } else { 0.0 };
                        [1.0, 1.0, 1.0, a]
                    }))?;
                    let run = print_material(&mut self.scene, Vec3::new(0.7, 0.2, 0.35), Some(tex));
                    let rr = |_: f32| r + 0.0007 + 0.0002;
                    let mesh = self.add(band(&rr, len - 0.065, len - 0.014, face + 0.25, face + 0.45, 16, 2, false))?;
                    self.put(mesh, run, pose, "dried run");
                }
                _ => {}
            }
        }
        Ok(())
    }

    fn petri_dish(&mut self) -> rrender::Result<()> {
        let (r, h, t) = (0.045, 0.0135, 0.0012);
        let base_v = Vessel::new(fillet(&[(0.0, 0.0, 0.0), (r, 0.0, 0.0012), (r, h, 0.0)]), t);
        let base = self.add(base_v.mesh(128, &|_, p| p))?;
        let lid_r = r + 0.0022;
        let lid_v = Vessel::new(fillet(&[(0.0, 0.0, 0.0), (lid_r, 0.0, 0.0012), (lid_r, 0.0095, 0.0)]), t);
        let lid = self.add(lid_v.mesh(128, &|_, p| p))?;
        let agar = self.add(base_v.liquid(0.0062, 0.0006, 128))?;
        let agar_m = self.scene.add_material(Material::plastic(Vec3::new(0.82, 0.7, 0.42), 0.15).clearcoat(1.0, 0.02));
        let at = Vec3::new(0.205, 0.0, 0.01);
        let pose = Affine3A::from_translation(at);
        self.put(base, self.glass, pose, "petri dish");
        self.put(agar, agar_m, pose, "nutrient agar");
        self.claim("petri dish", 0, Shape::Circle(Vec2::new(at.x, at.z), r + 0.0006));
        let tilt: f32 = 0.01;
        let lift = h + 0.0006 + t + 0.0001 + lid_r * tilt.sin();
        let lid_pose = Affine3A::from_translation(at + Vec3::new(0.0012, lift, -0.0008))
            * Affine3A::from_rotation_z(tilt)
            * Affine3A::from_rotation_x(PI);
        self.put(lid, self.glass, lid_pose, "petri dish lid");
        let dome = self.add(revolve(&arc(Vec2::ZERO, 1.0, 0.0, FRAC_PI_2, 8).into_iter().rev().collect::<Vec<_>>(), 16, &|_, p| p))?;
        let kinds = [
            self.scene.add_material(Material::plastic(Vec3::new(0.85, 0.78, 0.55), 0.3)),
            self.scene.add_material(Material::plastic(Vec3::new(0.9, 0.9, 0.86), 0.45)),
            self.scene.add_material(Material::plastic(Vec3::new(0.88, 0.7, 0.15), 0.25)),
        ];
        let surface = 0.0062 + 0.00005;
        for k in 0..70 {
            let a = self.rng.range(&(0.0..TAU));
            let d = (r - t - 0.004) * self.rng.f32().sqrt();
            let size = if k < 22 { self.rng.log_range(&(0.0008..0.0028)) } else { self.rng.log_range(&(0.00025..0.0006)) };
            let p = at + Vec3::new(a.cos() * d, surface, a.sin() * d);
            let m = kinds[if k % 7 == 0 { 2 } else { k % 2 }];
            self.put(dome, m, Affine3A::from_scale_rotation_translation(Vec3::new(size, size * 0.45, size), Quat::IDENTITY, p), "colony");
        }
        let spread = self.add(puddle(0.008, 0.0004, 31, 2.5, 0.6))?;
        let film = self.scene.add_material(Material::plastic(Vec3::new(0.86, 0.84, 0.74), 0.35));
        self.put(spread, film, Affine3A::from_translation(at + Vec3::new(-0.012, surface - 0.00004, 0.014)), "spreading colony");
        Ok(())
    }

    #[allow(clippy::too_many_arguments)]
    fn squeeze_bottle(&mut self, at: Vec3, yaw: f32, cap_color: Vec3, print: &[&str], ink: Vec3, name: &str) -> rrender::Result<()> {
        let outer = fillet(&[(0.0, 0.0, 0.0), (0.036, 0.0, 0.006), (0.037, 0.115, 0.022), (0.0135, 0.15, 0.004), (0.0135, 0.165, 0.0)]);
        let v = Vessel::new(outer, 0.0011);
        let body = self.add(v.mesh(96, &|_, p| p))?;
        let ldpe = self.grimy(Material::glass(1.51).roughness(0.24).tint(Vec3::splat(0.97)).absorption(Vec3::splat(0.8), 0.004), 0.3, 0.0);
        let ldpe = self.scene.add_material(ldpe);
        let water = self.liquid(Vec3::splat(0.995), 1.0);
        let level = v.level(220.0);
        let liquid = self.add(v.liquid(level, 0.002, 96))?;
        let pose = at_yaw(at, yaw);
        self.put(body, ldpe, pose, name);
        self.put(liquid, water, pose, &format!("{name} contents"));
        self.claim(name, 0, Shape::Circle(Vec2::new(at.x, at.z), 0.0375));
        let cap = fillet(&[(0.0, 0.156, 0.0), (0.0165, 0.156, 0.001), (0.0165, 0.178, 0.002), (0.0, 0.178, 0.0)]);
        let cap = self
            .add(revolve(&cap, 96, &|a, p| if p.x > 0.0 && p.y < 0.176 { Vec2::new(p.x + 0.0003 * (a * 40.0).sin(), p.y) } else { p }))?;
        let cap_m = self.scene.add_material(Material::plastic(cap_color, 0.4));
        self.put(cap, cap_m, pose, &format!("{name} cap"));
        let ctrl = [
            Vec3::new(0.0, 0.17, 0.0),
            Vec3::new(0.0, 0.2, 0.0),
            Vec3::new(0.003, 0.225, 0.0),
            Vec3::new(0.02, 0.236, 0.0),
            Vec3::new(0.05, 0.228, 0.0),
            Vec3::new(0.068, 0.212, 0.0),
        ];
        let path = spline(&ctrl, 8);
        let mut mb = MeshBuilder::new();
        mb.tube(&path, 0.0026, 16, false);
        let (end, prev) = (path[path.len() - 1], path[path.len() - 2]);
        let dir = (end - prev).normalize();
        let nozzle = [Vec2::new(0.0026, 0.0), Vec2::new(0.0024, 0.004), Vec2::new(0.0011, 0.016), Vec2::new(0.0, 0.0165)];
        mb.lathe(&nozzle, 16, Affine3A::from_rotation_translation(Quat::from_rotation_arc(Vec3::Y, dir), end));
        let spout = self.add(mb.build())?;
        let pe = self.scene.add_material(Material::plastic(Vec3::new(0.86, 0.86, 0.83), 0.3));
        self.put(spout, pe, pose, &format!("{name} spout"));
        let size = Vec2::new(0.06, 0.032);
        let mut l = Lettering::new();
        for (k, line) in print.iter().enumerate() {
            l.text(line, Vec2::new(0.003, size.y * (0.58 - 0.45 * k as f32)), size.y * 0.3, size.y * 0.055, 0.0, 0.0, 1);
        }
        let tex = self.scene.add_texture(texture(384, 205, |u, vv| {
            let a = l.coverage(Vec2::new(u * size.x, (1.0 - vv) * size.y), size.x / 384.0);
            [1.0, 1.0, 1.0, if a > 0.5 { 1.0 } else { 0.0 }]
        }))?;
        let m = print_material(&mut self.scene, ink, Some(tex));
        let face = facing(at, yaw);
        let span = size.x / 0.037;
        let rr = |_: f32| 0.037 + 0.0004;
        let mesh = self.add(band(&rr, 0.06, 0.06 + size.y, face - span * 0.5, face + span * 0.5, 2, 32, false))?;
        self.put(mesh, m, pose, &format!("{name} print"));
        Ok(())
    }

    #[allow(clippy::too_many_arguments)]
    fn print(&mut self, v: &Vessel, art: &Artwork, face: f32, material: MaterialId, pose: Affine3A, name: &str) -> rrender::Result<()> {
        let outer = &v.outer;
        let r_mid = radius_at(outer, (art.y0 + art.y1) * 0.5);
        let span = art.width / r_mid;
        let (w, h) = art.texture_size();
        let tex = self.scene.add_texture(art.texture(w, h))?;
        let mut m = self.scene.material(material).clone();
        m.base_color_texture = Some(tex);
        let m = self.scene.add_material(m);
        let r = |y: f32| radius_at(outer, y) + 0.00025;
        let mesh = band(&r, art.y0, art.y1, face - span * 0.5, face + span * 0.5, 64, 48, false);
        let mesh = self.add(mesh)?;
        self.put(mesh, m, pose, name);
        Ok(())
    }

    fn tape_label(&mut self, v: &Vessel, pose: Affine3A, l: &Label, name: &str) -> rrender::Result<()> {
        let (tw, th) = (((l.width / 0.0001) as u32).clamp(128, 512), ((l.height / 0.0001) as u32).clamp(64, 256));
        let tex = self.scene.add_texture(label_texture(tw, th, Vec2::new(l.width, l.height), l.lines, l.tape, l.ink, l.seed))?;
        let m =
            self.scene.add_material(Material { alpha_mode: AlphaMode::Mask(0.5), ..Material::plastic(Vec3::ONE, 0.55).base_texture(tex) });
        let r_mid = radius_at(&v.outer, l.y);
        let span = l.width / r_mid;
        let r = |yy: f32| radius_at(&v.outer, yy) + 0.0004;
        let mut mesh = band(&r, l.y - l.height * 0.5, l.y + l.height * 0.5, l.face - span * 0.5, l.face + span * 0.5, 8, 32, false);
        for (p, uv) in mesh.positions.iter_mut().zip(&mesh.uvs) {
            let y = p.y + (uv.x - 0.5) * l.width * l.tilt;
            let radial = Vec2::new(p.x, p.z).normalize_or(Vec2::X);
            let mut rr = r(y);
            if l.peel {
                let s = ((uv.x - 0.75) / 0.25).max(0.0) * ((0.45 - uv.y) / 0.45).max(0.0);
                rr += 0.005 * s.powf(1.5);
            }
            *p = Vec3::new(radial.x * rr, y, radial.y * rr);
        }
        mesh.compute_normals();
        let mesh = self.add(mesh)?;
        self.put(mesh, m, pose, name);
        Ok(())
    }

    fn clutter(&mut self) -> rrender::Result<()> {
        self.notebook()?;
        self.glove()?;
        self.paper_towel()?;
        self.spills()?;
        self.amber_bottle()?;
        self.watch_glass()?;
        self.stirrer()?;
        self.tissue_box()?;
        self.tape_roll()?;
        self.weighing_boats()?;
        self.thermometer()?;
        self.tubing()?;
        self.bench_paper()?;
        self.pipette_tips()?;
        self.debris()?;
        Ok(())
    }

    fn notebook(&mut self) -> rrender::Result<()> {
        let (w, d) = (NOTEBOOK_SIZE.x, NOTEBOOK_SIZE.y);
        let pose = notebook_pose();
        self.claim_support(
            "notebook",
            Shape::Rect(Vec2::new(NOTEBOOK_AT.x, NOTEBOOK_AT.z), (NOTEBOOK_SIZE + Vec2::splat(0.012)) * 0.5, NOTEBOOK_YAW),
        );
        let cover = self.add(rounded_box(Vec3::new(w + 0.012, 0.003, d + 0.01), 0.0012, 2))?;
        let cloth = self.textured(Material::plastic(Vec3::new(0.05, 0.08, 0.06), 1.0).worn(0.0, 0.3, 0.2), "cloth")?;
        self.put(cover, cloth, pose * Affine3A::from_translation(Vec3::new(0.0, 0.0015, 0.0)), "notebook cover");
        let mut pages = heightfield(Vec2::new(w, d), [120, 40], |x, _| page_height(x));
        for (uv, p) in pages.uvs.iter_mut().zip(&pages.positions) {
            *uv = Vec2::new(p.x / w + 0.5, p.z / d + 0.5);
        }
        let pages = self.add(pages)?;
        let tex = self.scene.add_texture(notebook_texture(2048, 1434, w, d))?;
        let nor = self.scene.add_texture(paper_normals(1024, 717, Vec2::new(w, d), 41))?;
        let paper = self.scene.add_material(Material::plastic(Vec3::ONE, 0.75).base_texture(tex).normal_map(nor));
        self.put(pages, paper, pose, "notebook pages");
        let pen = fillet(&[
            (0.0, 0.0, 0.0),
            (0.0006, 0.0, 0.0),
            (0.0022, 0.012, 0.0),
            (0.0042, 0.02, 0.002),
            (0.0045, 0.13, 0.002),
            (0.0, 0.138, 0.0),
        ]);
        let pen = self.add(revolve(&pen, 24, &|_, p| p))?;
        let body = self.scene.add_material(Material::plastic(Vec3::new(0.03, 0.06, 0.25), 0.25).clearcoat(0.6, 0.05));
        let pen_pose = pose * on_page(Vec2::new(0.02, 0.012), Vec2::new(0.135, 0.035), 0.0045);
        self.put(pen, body, pen_pose, "pen");
        let clip = self.add(rounded_box(Vec3::new(0.0025, 0.04, 0.0012), 0.0005, 2))?;
        self.put(clip, self.chrome, pen_pose * Affine3A::from_translation(Vec3::new(0.0, 0.11, 0.0052)), "pen clip");
        let r = 0.0072;
        let barrel = fillet(&[(0.0, 0.0, 0.0), (r - 0.0006, 0.0, 0.001), (r, 0.085, 0.0005), (0.0, 0.085, 0.0)]);
        let cap = fillet(&[(0.0, 0.08, 0.0), (r + 0.0006, 0.08, 0.0006), (r + 0.0006, 0.128, 0.003), (0.0, 0.13, 0.0)]);
        let barrel = self.add(revolve(&barrel, 32, &|_, p| p))?;
        let cap = self.add(revolve(&cap, 32, &|_, p| p))?;
        let mut l = Lettering::new();
        l.text("PERMANENT", Vec2::new(0.006, 0.006), 0.0042, 0.0008, 0.0, 0.0, 3);
        let (bl, bc) = (0.05, TAU * (r + 0.0002));
        let tex = self.scene.add_texture(texture(512, 256, |u, v| {
            let p = Vec2::new(v * bl, u * bc);
            let mut c = Vec3::new(0.85, 0.85, 0.83);
            if (0.0..0.004).contains(&(p.y - bc * 0.2)) || (v > 0.92) {
                c = Vec3::splat(0.03);
            }
            c = c.lerp(Vec3::splat(0.03), l.coverage(p, bl / 256.0));
            [c.x, c.y, c.z, 1.0]
        }))?;
        let printed = self.scene.add_material(Material::plastic(Vec3::ONE, 0.35).base_texture(tex));
        let black = self.scene.add_material(Material::plastic(Vec3::splat(0.015), 0.3));
        let marker_pose = pose * on_page(Vec2::new(0.012, -0.082), Vec2::new(0.135, -0.052), r + 0.0006);
        let grey = self.scene.add_material(Material::plastic(Vec3::new(0.85, 0.85, 0.83), 0.35));
        self.put(barrel, grey, marker_pose * Affine3A::from_translation(Vec3::new(0.0006, 0.0, 0.0)), "marker");
        let rr = |_: f32| r + 0.0002;
        let label = self.add(band(&rr, 0.02, 0.02 + bl, 0.0, TAU, 2, 48, false))?;
        self.put(label, printed, marker_pose * Affine3A::from_translation(Vec3::new(0.0006, 0.0, 0.0)), "marker print");
        self.put(cap, black, marker_pose, "marker cap");
        let clip = self.add(rounded_box(Vec3::new(0.003, 0.032, 0.0016), 0.0006, 2))?;
        self.put(clip, black, marker_pose * Affine3A::from_translation(Vec3::new(0.0, 0.11, r + 0.0012)), "marker clip");
        Ok(())
    }

    fn glove(&mut self) -> rrender::Result<()> {
        let size = Vec2::new(0.17, 0.28);
        let mut mesh = heightfield(size, [170, 280], |x, z| {
            let d = glove_sdf(Vec2::new(x, z));
            if d > 0.0 {
                return 0.0002;
            }
            let rad = 0.0095;
            let dd = (-d).min(rad);
            let round = (dd * (2.0 * rad - dd)).sqrt();
            let palm = 1.0 - 0.4 * ((-d - rad) / (1.5 * rad)).clamp(0.0, 1.0);
            let wrinkle = fbm2(Vec2::new(x, z) * 45.0, 5, 21) - 0.5;
            let crease = (1.0 - (fbm2(Vec2::new(x * 0.6, z) * 30.0, 3, 9) * 2.0 - 1.0).abs()).powi(6);
            let cuff = (1.0 - ((z - 0.125) / 0.006).powi(2)).max(0.0) * 0.003;
            let fade = (dd / rad).sqrt();
            0.0002 + 0.55 * round * palm + fade * (0.0045 * wrinkle + 0.003 * crease + cuff)
        });
        for (uv, p) in mesh.uvs.iter_mut().zip(&mesh.positions) {
            *uv = Vec2::new(p.x / size.x + 0.5, p.z / size.y + 0.5);
        }
        let mesh = self.add(mesh)?;
        let tex = self.scene.add_texture(texture(512, 844, |u, v| {
            let p = Vec2::new((u - 0.5) * size.x, (v - 0.5) * size.y);
            let a = if glove_sdf(p) < 0.0 { 1.0 } else { 0.0 };
            let t = 0.92 + 0.12 * fbm2(p * 200.0, 3, 2);
            [0.07 * t, 0.12 * t, 0.42 * t, a]
        }))?;
        let grip = |p: Vec2| {
            0.00003 * fbm2(p * 900.0, 2, 3)
                + if p.y < -0.06 { 0.00003 * hash((p.x * 2500.0) as i32, (p.y * 2500.0) as i32, 4) } else { 0.0 }
        };
        let at = |u: f32, v: f32| Vec2::new((u - 0.5) * size.x, (v - 0.5) * size.y);
        let nor = self.scene.add_texture(height_normals(512, 844, size.x / 512.0, at, grip))?;
        let rough = self.scene.add_texture(texture(256, 422, |u, v| {
            let p = Vec2::new((u - 0.5) * size.x, (v - 0.5) * size.y);
            let r = if p.y < -0.06 { 0.62 } else { 0.36 + 0.12 * fbm2(p * 40.0, 3, 5) };
            [1.0, r, 0.0, 1.0]
        }))?;
        let mut nitrile =
            Material { alpha_mode: AlphaMode::Mask(0.5), ..Material::plastic(Vec3::ONE, 1.0).base_texture(tex).normal_map(nor) };
        nitrile.metallic_roughness_texture = Some(rough);
        let nitrile = self.scene.add_material(nitrile);
        let (at, yaw) = (Vec2::new(0.27, 0.125), 1.67);
        let pose = at_yaw(Vec3::new(at.x, 0.0004, at.y), yaw);
        self.put(mesh, nitrile, pose, "nitrile glove");
        let to_world = |q: Vec2| {
            let w = pose.transform_point3(Vec3::new(q.x, 0.0, q.y));
            Vec2::new(w.x, w.z)
        };
        self.claim("glove", 0, Shape::Capsule(to_world(Vec2::new(0.0, 0.11)), to_world(Vec2::new(0.0, -0.01)), 0.05));
        self.claim("glove", 0, Shape::Capsule(to_world(Vec2::new(0.0, -0.04)), to_world(Vec2::new(0.0, -0.1)), 0.045));
        self.claim("glove", 0, Shape::Capsule(to_world(Vec2::new(-0.035, 0.012)), to_world(Vec2::new(-0.077, -0.018)), 0.012));
        Ok(())
    }

    fn paper_towel(&mut self) -> rrender::Result<()> {
        let size = 0.2;
        let edge = |p: Vec2| {
            let n = 0.012 * (fbm2(p * 30.0, 3, 8) - 0.5);
            (p.abs() - Vec2::splat(size * 0.42)).max_element() + n
        };
        let mut mesh = heightfield(Vec2::splat(size), [160, 160], |x, z| {
            let p = Vec2::new(x, z);
            let d = edge(p);
            if d > 0.0 {
                return 0.0002;
            }
            let fall = (-d / 0.025).min(1.0);
            let crumple = fbm2(p * 18.0, 5, 31);
            let fold = (1.0 - ((x + 0.4 * z) * 40.0).sin().abs()).powi(3) * 0.3;
            0.0004 + fall * (0.03 * crumple.powi(2) + 0.004 * fold)
        });
        for (uv, p) in mesh.uvs.iter_mut().zip(&mesh.positions) {
            *uv = Vec2::new(p.x / size + 0.5, p.z / size + 0.5);
        }
        let mesh = self.add(mesh)?;
        let tex = self.scene.add_texture(texture(1024, 1024, |u, v| {
            let p = Vec2::new(u - 0.5, v - 0.5) * size;
            let a = if edge(p) < 0.0 { 1.0 } else { 0.0 };
            let damp = fbm2(p * 25.0 + Vec2::splat(3.0), 3, 5);
            let c = if damp > 0.62 { Vec3::new(0.72, 0.78, 0.86) } else { Vec3::splat(0.9) };
            let emboss = if (u * 160.0).sin() * (v * 160.0).sin() > 0.3 { 1.0 } else { 0.96 };
            [c.x * emboss, c.y * emboss, c.z * emboss, a]
        }))?;
        let nor = self.scene.add_texture(paper_normals(512, 512, Vec2::splat(size), 43))?;
        let m = self
            .scene
            .add_material(Material { alpha_mode: AlphaMode::Mask(0.5), ..Material::diffuse(Vec3::ONE).base_texture(tex).normal_map(nor) });
        let at = Vec2::new(0.55, -0.03);
        let pose = at_yaw(Vec3::new(at.x, 0.0, at.y), 0.5);
        self.put(mesh, m, pose, "crumpled paper towel");
        self.claim("paper towel", 0, Shape::Rect(at, Vec2::splat(size * 0.42), 0.5));
        Ok(())
    }

    fn spills(&mut self) -> rrender::Result<()> {
        let blue = self.liquid(Vec3::new(0.3, 0.66, 0.95), 0.004);
        let edge = paper2_to_world(Vec2::new(PAPER2_SIZE.x * 0.5 + 0.007, -0.04));
        let bead = self.add(puddle(0.005, 0.0016, 5, 1.2, 0.35))?;
        self.put(
            bead,
            blue,
            Affine3A::from_scale_rotation_translation(
                Vec3::new(1.0, 1.0, 1.4),
                Quat::from_rotation_y(-0.1),
                Vec3::new(edge.x, 0.0, edge.y),
            ),
            "spilled drop",
        );
        self.claim("spilled drop", 0, Shape::Circle(edge, 0.0075));
        let quad = Mesh::new(
            vec![Vec3::new(-0.5, 0.0, -0.5), Vec3::new(0.5, 0.0, -0.5), Vec3::new(0.5, 0.0, 0.5), Vec3::new(-0.5, 0.0, 0.5)],
            vec![0, 2, 1, 0, 3, 2],
        )
        .with_uvs(vec![Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0), Vec2::new(1.0, 1.0), Vec2::new(0.0, 1.0)]);
        let quad = self.add(quad)?;
        let ring_tex = self.scene.add_texture(ring_texture(512, 11))?;
        let crust = self.scene.add_material(Material {
            alpha_mode: AlphaMode::Mask(0.5),
            ..Material::plastic(Vec3::new(0.09, 0.1, 0.11), 0.7).base_texture(ring_tex)
        });
        for (x, z, s) in [(0.15, -0.02, 0.07), (-0.02, -0.25, 0.09), (0.25, -0.05, 0.06), (0.16, 0.16, 0.05), (0.14, -0.27, 0.075)] {
            let yaw = self.rng.range(&(0.0..TAU));
            let t = Affine3A::from_scale_rotation_translation(Vec3::new(s, 1.0, s), Quat::from_rotation_y(yaw), Vec3::new(x, 0.00012, z));
            self.put(quad, crust, t, "dried ring");
        }
        let etch_tex = self.scene.add_texture(texture(512, 512, |u, v| {
            let p = Vec2::new(u - 0.5, v - 0.5) * 2.0;
            let blot = fbm2(p * 2.2, 4, 51) - 0.25 * p.length_squared();
            let a = if blot > 0.42 || (blot > 0.36 && hash((u * 200.0) as i32, (v * 200.0) as i32, 52) > 0.6) { 1.0 } else { 0.0 };
            [1.0, 1.0, 1.0, a]
        }))?;
        let etch = self.scene.add_material(Material {
            alpha_mode: AlphaMode::Mask(0.5),
            ..Material::plastic(Vec3::new(0.32, 0.33, 0.33), 0.85).base_texture(etch_tex)
        });
        for (x, z, s) in [(-0.02, 0.17, 0.05), (0.27, 0.03, 0.04), (0.01, -0.16, 0.06), (0.17, 0.2, 0.035)] {
            let yaw = self.rng.range(&(0.0..TAU));
            let t =
                Affine3A::from_scale_rotation_translation(Vec3::new(s, 1.0, s * 0.7), Quat::from_rotation_y(yaw), Vec3::new(x, 0.00015, z));
            self.put(quad, etch, t, "etch mark");
        }
        Ok(())
    }

    fn pipette_tips(&mut self) -> rrender::Result<()> {
        let small = [Vec2::new(0.00045, 0.0), Vec2::new(0.0019, 0.036), Vec2::new(0.0027, 0.041), Vec2::new(0.0032, 0.051)];
        let large = [Vec2::new(0.0006, 0.0), Vec2::new(0.0032, 0.055), Vec2::new(0.0042, 0.062), Vec2::new(0.0046, 0.071)];
        let yellow_tip = self.add(revolve(&shell(&small, 0.0004), 24, &|_, p| p))?;
        let blue_tip = self.add(revolve(&shell(&large, 0.00045), 24, &|_, p| p))?;
        let yellow = self.scene.add_material(Material::glass(1.49).roughness(0.3).absorption(Vec3::new(1.0, 0.82, 0.1), 0.0013));
        let blue = self.scene.add_material(Material::glass(1.49).roughness(0.3).absorption(Vec3::new(0.3, 0.6, 1.0), 0.0013));
        let mut placed = 0;
        for k in 0..400 {
            if placed == 11 {
                break;
            }
            let big = placed % 4 == 0;
            let (mesh, m, outline) = if big { (blue_tip, blue, &large) } else { (yellow_tip, yellow, &small) };
            let len = outline[3].y;
            let (at, yaw) = if k == 0 {
                (Vec2::new(0.09, -0.042), 0.4)
            } else {
                (Vec2::new(self.rng.range(&(0.03..0.21)), self.rng.range(&(-0.135..-0.02))), self.rng.range(&(0.0..TAU)))
            };
            let end = at + Vec2::new(yaw.cos(), -yaw.sin()) * len;
            if !self.free(Shape::Capsule(at, end, outline[3].x + 0.0005), 0) {
                continue;
            }
            self.put(mesh, m, lying(at, yaw, outline[0].x, outline[3].x, len), "pipette tip");
            self.claim("pipette tip", 0, Shape::Capsule(at, end, outline[3].x));
            placed += 1;
        }
        let (at, yaw) = (Vec2::new(0.385, -0.165), 0.35);
        let pose = at_yaw(Vec3::new(at.x, 0.0, at.y), yaw);
        let (bw, bd, bh) = (0.122, 0.082, 0.045);
        let base = self.add(rounded_box(Vec3::new(bw, bh, bd), 0.004, 2))?;
        let pp = self.grimy(Material::plastic(Vec3::new(0.08, 0.25, 0.6), 1.0), 0.4, 0.0);
        let pp = self.textured(pp, "molded")?;
        self.put(base, pp, pose * Affine3A::from_translation(Vec3::new(0.0, bh * 0.5, 0.0)), "tip box");
        let plate = self.add(rounded_box(Vec3::new(bw - 0.006, 0.003, bd - 0.006), 0.001, 1))?;
        let grey = self.scene.add_material(Material::plastic(Vec3::new(0.7, 0.71, 0.72), 0.4));
        self.put(plate, grey, pose * Affine3A::from_translation(Vec3::new(0.0, bh + 0.0015, 0.0)), "tip rack plate");
        for i in 0..10 {
            for j in 0..6 {
                if (i * 7 + j * 3) % 11 == 0 || (i < 3 && j < 4) {
                    continue;
                }
                let p = Vec3::new((i as f32 - 4.5) * 0.009, bh + 0.003 - 0.041, (j as f32 - 2.5) * 0.009 * 1.25);
                self.put(yellow_tip, yellow, pose * Affine3A::from_translation(p), "tip in box");
            }
        }
        let lid = self.add(rounded_box(Vec3::new(bw, bd, 0.003), 0.0015, 1))?;
        let lid_m = self.scene.add_material(Material::glass(1.49).roughness(0.25).absorption(Vec3::new(0.5, 0.7, 0.95), 0.02));
        let hinge = Vec3::new(0.0, bh, -bd * 0.5);
        let lid_pose = pose
            * Affine3A::from_translation(hinge)
            * Affine3A::from_rotation_x(-0.2)
            * Affine3A::from_translation(Vec3::new(0.0, bd * 0.5, -0.0016));
        self.put(lid, lid_m, lid_pose, "tip box lid");
        self.claim("tip box", 0, Shape::Rect(at, Vec2::new(bw * 0.5, bd * 0.5 + 0.004), yaw));
        Ok(())
    }

    fn free(&self, shape: Shape, layer: u8) -> bool {
        let samples: Vec<Vec2> = match shape {
            Shape::Circle(c, r) => (0..12).map(|k| c + Vec2::from_angle(k as f32 / 12.0 * TAU) * r).chain([c]).collect(),
            Shape::Capsule(a, b, r) => {
                let along = (b - a).normalize_or(Vec2::X) * r;
                (0..=8)
                    .flat_map(|k| {
                        let p = a.lerp(b, k as f32 / 8.0);
                        [p, p + along.perp(), p - along.perp()]
                    })
                    .chain([a - along, b + along])
                    .collect()
            }
            Shape::Rect(c, h, yaw) => {
                let (s, co) = yaw.sin_cos();
                (0..25)
                    .map(|k| {
                        let l = Vec2::new((k % 5) as f32 / 2.0 - 1.0, (k / 5) as f32 / 2.0 - 1.0) * h;
                        c + Vec2::new(l.x * co + l.y * s, -l.x * s + l.y * co)
                    })
                    .collect()
            }
        };
        self.footprints.iter().filter(|f| f.layer == layer).all(|f| samples.iter().all(|&p| f.shape.sdf(p) > 0.001))
    }

    fn amber_bottle(&mut self) -> rrender::Result<()> {
        let outer = fillet(&[(0.0, 0.0, 0.0), (0.026, 0.0, 0.004), (0.026, 0.075, 0.012), (0.011, 0.092, 0.003), (0.011, 0.105, 0.0)]);
        let v = Vessel::new(outer, 0.0022);
        let glass = self.add(v.mesh(96, &|_, p| p))?;
        let amber = self
            .scene
            .add_material(Material::glass(1.52).absorption(Vec3::new(0.55, 0.25, 0.06), 0.0015).with_finish(FinishLayer::dust(0.6)));
        let (yaw, at) = (1.1, Vec3::new(-0.215, PAPER, -0.125));
        let pose = at_yaw(at, yaw);
        self.put(glass, amber, pose, "amber reagent bottle");
        self.claim("amber bottle", 1, Shape::Circle(Vec2::new(at.x, at.z), 0.027));
        let contents = self.add(v.liquid(0.04, 0.0015, 64))?;
        let crystals = self.scene.add_material(Material::plastic(Vec3::new(0.05, 0.015, 0.06), 0.35));
        self.put(contents, crystals, pose, "potassium permanganate crystals");
        let cap = fillet(&[(0.0, 0.094, 0.0), (0.0135, 0.094, 0.001), (0.0135, 0.115, 0.002), (0.0, 0.115, 0.0)]);
        let cap = self
            .add(revolve(&cap, 64, &|a, p| if p.x > 0.0 && p.y < 0.113 { Vec2::new(p.x + 0.0003 * (a * 32.0).sin(), p.y) } else { p }))?;
        let phenolic = self.scene.add_material(Material::plastic(Vec3::splat(0.02), 0.35).with_finish(FinishLayer::dust(0.5)));
        self.put(cap, phenolic, pose, "bottle cap");
        let size = Vec2::new(0.11, 0.038);
        let tex =
            self.scene.add_texture(reagent_label(1024, 354, size, &["POTASSIUM", "PERMANGANATE"], "KMnO4", Vec3::new(0.7, 0.08, 0.06)))?;
        let label = self.scene.add_material(Material::plastic(Vec3::ONE, 0.6).base_texture(tex).with_finish(FinishLayer::dust(0.3)));
        let r = |_: f32| 0.026 + 0.0003;
        let face = facing(at, yaw) + 0.25;
        let span = size.x / 0.026;
        let mesh = self.add(band(&r, 0.02, 0.02 + size.y, face - span * 0.5, face + span * 0.5, 4, 64, false))?;
        self.put(mesh, label, pose, "bottle label");
        Ok(())
    }

    fn watch_glass(&mut self) -> rrender::Result<()> {
        let (span, depth, t): (f32, f32, f32) = (0.0375, 0.01, 0.0015);
        let big = (span * span + depth * depth) / (2.0 * depth);
        let top = (span / big).asin();
        let mut outer: Vec<Vec2> = arc(Vec2::new(0.0, big), big, -FRAC_PI_2, -FRAC_PI_2 + top, 24);
        outer[0].x = 0.0;
        let v = Vessel::new(outer, t);
        let dish = self.add(v.mesh(96, &|_, p| p))?;
        let at = Vec3::new(0.0, PAPER, 0.122);
        self.put(dish, self.glass, Affine3A::from_translation(at), "watch glass");
        self.claim("watch glass", 1, Shape::Circle(Vec2::new(at.x, at.z), span + 0.001));
        let inner_y = |r: f32| big + t - (big * big - r * r).max(0.0).sqrt();
        let heap: Vec<Vec2> = (0..=16)
            .map(|k| {
                let r = 0.016 * (1.0 - k as f32 / 16.0);
                Vec2::new(r, inner_y(r) + 0.0001 + 0.003 * (1.0 - (r / 0.016).powi(2)).max(0.0).powf(1.5))
            })
            .collect();
        let mut heap = heap;
        heap.insert(0, Vec2::new(0.0, inner_y(0.0) + 0.0001));
        heap.insert(1, Vec2::new(0.016, inner_y(0.016) + 0.0001));
        let heap = self.add(revolve(&heap, 64, &|a, p| Vec2::new(p.x * (0.8 + 0.4 * fbm2(Vec2::from_angle(a) * 2.0, 3, 4)), p.y)))?;
        let powder = self.scene.add_material(Material::plastic(Vec3::new(0.42, 0.62, 0.88), 0.9));
        self.put(heap, powder, Affine3A::from_translation(at), "copper sulfate powder");
        let blue = self.scene.add_material(Material::glass(1.52).absorption(Vec3::new(0.1, 0.38, 0.9), 0.0025));
        let cube = Mesh::cuboid(Vec3::ONE);
        let crystal = |rng: &mut Rng, size: f32, p: Vec3| {
            let dims = Vec3::new(1.0, rng.range(&(0.4..0.7)), rng.range(&(0.6..0.9))) * size;
            let rot = Quat::from_rotation_y(rng.range(&(0.0..TAU))) * Quat::from_rotation_x(rng.range(&(-0.5..0.5)));
            let shear = glam::Mat3::from_cols(Vec3::X, Vec3::new(0.35, 1.0, 0.0), Vec3::new(0.0, 0.2, 1.0));
            Affine3A::from_mat3_translation(
                glam::Mat3::from_quat(rot) * shear * glam::Mat3::from_diagonal(dims),
                p + Vec3::Y * dims.y * 0.4,
            )
        };
        let mut mb = MeshBuilder::new();
        for _ in 0..28 {
            let r = 0.019 * self.rng.f32().sqrt();
            let a = self.rng.range(&(0.0..TAU));
            let size = self.rng.log_range(&(0.002..0.006));
            let heap_h = 0.003 * (1.0 - (r / 0.016).powi(2)).max(0.0).powf(1.5) * 0.7;
            let t = crystal(&mut self.rng, size, Vec3::new(a.cos() * r, inner_y(r) + heap_h, a.sin() * r));
            mb.add(&cube, t);
        }
        let crystals = self.add(mb.build())?;
        self.put(crystals, blue, Affine3A::from_translation(at), "copper sulfate crystals");
        let mut mb = MeshBuilder::new();
        for _ in 0..14 {
            let a = self.rng.range(&(-1.2..1.4));
            let d = span + self.rng.range(&(0.003..0.03));
            let p = Vec2::new(at.x, at.z) + Vec2::new(a.cos(), a.sin()) * d;
            let size = self.rng.log_range(&(0.0006..0.0018));
            let t = crystal(&mut self.rng, size, Vec3::new(p.x, PAPER, p.y));
            mb.add(&cube, t);
        }
        let grains = self.add(mb.build())?;
        self.put(grains, blue, Affine3A::IDENTITY, "spilled crystals");
        let mut mb = MeshBuilder::new();
        mb.rounded_box(Vec3::new(0.15, 0.0007, 0.0062), 0.0003, 2, Affine3A::from_translation(Vec3::new(0.0, 0.00035, 0.0)));
        let spoon = Vessel::new(arc(Vec2::new(0.0, 0.006), 0.006, -FRAC_PI_2, -FRAC_PI_2 + 0.9, 8), 0.0005);
        let mut spoon_mesh = spoon.mesh(32, &|_, p| p);
        for p in &mut spoon_mesh.positions {
            p.x *= 1.7;
        }
        mb.add(&spoon_mesh, Affine3A::from_translation(Vec3::new(0.075 + 0.006, -0.0008, 0.0)));
        let spatula = self.add(mb.build())?;
        let steel = self.scene.add_material(Material::metal(Vec3::splat(0.72), 0.15).worn(0.6, 0.3, 0.0));
        let toward = Vec3::new(0.95, 0.0, -0.3).normalize();
        let rim = at + toward * span + Vec3::Y * (depth + 0.001);
        let foot = at + toward * 0.125 + Vec3::Y * (PAPER + 0.0003);
        let dir = (rim - foot).normalize();
        let rot = Quat::from_rotation_arc(Vec3::X, dir);
        let pose = Affine3A::from_rotation_translation(rot, foot + dir * 0.075);
        self.put(spatula, steel, pose, "spatula");
        let (f, r) = (Vec2::new(foot.x, foot.z), Vec2::new(rim.x, rim.z));
        self.claim("spatula", 1, Shape::Capsule(f, f.lerp(r, 0.85), 0.003));
        Ok(())
    }

    fn bench_paper(&mut self) -> rrender::Result<()> {
        let standing: Vec<Shape> = self.footprints.iter().filter(|f| f.layer == 1).map(|f| f.shape).collect();
        for (k, (center, size, yaw)) in [(PAPER1_AT, PAPER1_SIZE, PAPER1_YAW), (PAPER2_AT, PAPER2_SIZE, PAPER2_YAW)].into_iter().enumerate()
        {
            let pose = at_yaw(Vec3::new(center.x, 0.0, center.y), yaw);
            let half = size * 0.5;
            let seed = 61 + k as u32;
            let free = |l: Vec2| {
                let w = pose.transform_point3(Vec3::new(l.x, 0.0, l.y));
                let d = standing.iter().map(|s| s.sdf(Vec2::new(w.x, w.z))).fold(f32::INFINITY, f32::min);
                ((d - 0.004) / 0.015).clamp(0.0, 1.0)
            };
            let fold_dir = Vec2::from_angle(if k == 0 { 1.2 } else { 0.35 });
            let lift = |l: Vec2| {
                let e = half - l.abs();
                let near = |d: f32| (1.0 - d / 0.03).clamp(0.0, 1.0).powi(2);
                let corner = near(e.x) * near(e.y) * (0.5 + hash((l.x > 0.0) as i32, (l.y > 0.0) as i32, seed));
                let curl = 0.0012 * near(e.x.min(e.y)) + 0.003 * corner;
                let fold = 0.0006 * (-(((l - Vec2::new(0.02, -0.01)).dot(fold_dir.perp()) / 0.005).powi(2))).exp();
                let cockle = if k == 1 { 0.0008 * ((soak(l) - 1.0) / 0.25).clamp(0.0, 1.0) * fbm2(l * 110.0, 2, 7) } else { 0.0 };
                (curl + fold + cockle) * free(l)
            };
            let sheet = sheet(size, [48, 40], |x, z| PAPER + lift(Vec2::new(x, z)));
            let sheet = self.add(sheet)?;
            let mut pencil = Lettering::new();
            if k == 0 {
                pencil.text("TARE 4.21 G", Vec2::new(0.03, -0.075), 0.0045, 0.0006, 0.08, 0.7, 5);
                pencil.text("LR", Vec2::new(0.072, -0.083), 0.004, 0.0006, -0.1, 0.7, 6);
            }
            pencil.index(0.004);
            let (tw, th) = (1024, (1024.0 * size.y / size.x) as u32);
            let tex = self.scene.add_texture(texture(tw, th, |u, v| {
                let l = Vec2::new((u - 0.5) * size.x, (v - 0.5) * size.y);
                let fiber = fbm2(l * 600.0, 3, seed);
                let mut c = Vec3::splat(0.78 + 0.05 * fiber + 0.02 * fbm2(l * 30.0, 2, seed + 3));
                let blot = |at: Vec2, r: f32, s: u32| {
                    let warp = Vec2::new(fbm2(l * 50.0, 2, s), fbm2(l * 50.0 + Vec2::splat(4.0), 2, s)) - Vec2::splat(0.5);
                    1.0 - (l + warp * r * 0.8 - at).length() / r
                };
                let tide = |b: f32, inner: Vec3, line: Vec3, c: Vec3| {
                    if b > 0.06 {
                        c.lerp(inner, 0.55)
                    } else if b > 0.0 {
                        c.lerp(line, 0.8)
                    } else {
                        c
                    }
                };
                if k == 0 {
                    c = tide(blot(Vec2::new(0.05, -0.02), 0.022, 3), Vec3::new(0.85, 0.6, 0.32), Vec3::new(0.7, 0.4, 0.16), c);
                    c = tide(blot(Vec2::new(0.088, 0.032), 0.005, 8), Vec3::new(0.9, 0.55, 0.2), Vec3::new(0.75, 0.38, 0.1), c);
                    c = tide(blot(Vec2::new(0.097, 0.047), 0.0035, 9), Vec3::new(0.9, 0.55, 0.2), Vec3::new(0.75, 0.38, 0.1), c);
                    c = tide(blot(Vec2::new(-0.06, 0.05), 0.015, 4), Vec3::new(0.62, 0.72, 0.84), Vec3::new(0.45, 0.58, 0.78), c);
                    c = c.lerp(Vec3::new(0.32, 0.32, 0.34), pencil.coverage(Vec2::new(l.x, -l.y), size.x / tw as f32) * 0.8);
                } else {
                    let s = soak(l);
                    if s > 1.0 {
                        let line = ((1.06 - s) / 0.06).clamp(0.0, 1.0);
                        let inner = Vec3::new(0.5, 0.66, 0.86).lerp(Vec3::new(0.4, 0.58, 0.82), fbm2(l * 200.0, 2, 74));
                        c = c.lerp(inner * 0.92, 0.85).lerp(Vec3::new(0.2, 0.36, 0.66), line * 0.9);
                    }
                    let r = (l - Vec2::new(0.06, -0.06)).length();
                    if (r - 0.035).abs() < 0.0008 + 0.0006 * fbm2(l * 300.0, 2, 75) {
                        c = c.lerp(Vec3::new(0.55, 0.62, 0.7), 0.5);
                    }
                }
                for (at, a) in [(Vec2::new(half.x - 0.02, -half.y + 0.025), 0.4f32), (Vec2::new(half.x - 0.035, -half.y + 0.04), 1.1)] {
                    let q = Vec2::from_angle(-a).rotate(l - at) / Vec2::new(0.008, 0.011);
                    let rr = q.length();
                    if rr < 1.0 {
                        let ridges = (rr * 22.0 + 0.6 * fbm2(q * 3.0, 2, 76)).sin() * 0.5 + 0.5;
                        c *= 1.0 - 0.12 * ridges * (1.0 - rr * rr);
                    }
                }
                let tear = if k == 0 { 0.004 + 0.012 * fbm2(Vec2::new(0.0, l.y * 60.0), 3, 77) } else { 0.0 };
                let alpha = if l.x < -half.x + tear { 0.0 } else { 1.0 };
                [c.x, c.y, c.z, alpha]
            }))?;
            let nor = self.scene.add_texture(paper_normals(1024, th, size, seed + 10))?;
            let m = self.scene.add_material(Material {
                alpha_mode: AlphaMode::Mask(0.5),
                ..Material::diffuse(Vec3::ONE).base_texture(tex).normal_map(nor)
            });
            self.put(sheet, m, pose, "bench paper");
            self.claim_support("bench paper", Shape::Rect(center, half, yaw));
        }
        Ok(())
    }

    fn stirrer(&mut self) -> rrender::Result<()> {
        let (at, yaw) = (Vec2::new(-0.075, -0.315), 0.08);
        let pose = at_yaw(Vec3::new(at.x, 0.0, at.y), yaw);
        let (w, h, d) = (0.16, 0.07, 0.2);
        let enamel = self.grimy(Material::plastic(Vec3::new(0.8, 0.81, 0.8), 0.35).worn(0.3, 0.3, 0.0), 0.5, 0.4);
        let enamel = self.scene.add_material(enamel);
        let body = self.add(rounded_box(Vec3::new(w, h, d), 0.008, 3))?;
        self.put(body, enamel, pose * Affine3A::from_translation(Vec3::new(0.0, h * 0.5, 0.0)), "hot plate stirrer");
        let plate = self.add(rounded_box(Vec3::new(0.145, 0.006, 0.145), 0.003, 2))?;
        let ceramic = self.scene.add_material(Material::plastic(Vec3::new(0.88, 0.88, 0.86), 0.25).with_finish(FinishLayer::smudges(0.5)));
        let plate_c = Vec3::new(0.0, h + 0.003, -0.022);
        self.put(plate, ceramic, pose * Affine3A::from_translation(plate_c), "ceramic top plate");
        self.claim_support("hot plate", Shape::Rect(at, Vec2::new(w * 0.5, d * 0.5), yaw));
        let knob = fillet(&[(0.0, 0.0, 0.0), (0.011, 0.0, 0.001), (0.011, 0.012, 0.002), (0.0, 0.013, 0.0)]);
        let knob = self.add(revolve(&knob, 48, &|a, p| if p.x > 0.0 { Vec2::new(p.x + 0.0004 * (a * 24.0).sin(), p.y) } else { p }))?;
        let black = self.scene.add_material(Material::plastic(Vec3::splat(0.03), 0.4));
        for x in [-0.045, 0.045] {
            let t = Affine3A::from_rotation_translation(Quat::from_rotation_x(FRAC_PI_2), Vec3::new(x, 0.03, d * 0.5));
            self.put(knob, black, pose * t, "stirrer knob");
        }
        let window = self.add(rounded_box(Vec3::new(0.034, 0.014, 0.002), 0.001, 1))?;
        self.put(window, black, pose * Affine3A::from_translation(Vec3::new(0.0, 0.03, d * 0.5 + 0.001)), "display");
        let mut art = Artwork::new(0.03, 0.0, 0.012);
        art.text("350", Vec2::new(0.006, 0.002), 0.008);
        let tex = self.scene.add_texture(art.texture(256, 102))?;
        let led = self.scene.add_material(Material {
            alpha_mode: AlphaMode::Mask(0.5),
            base_color_texture: Some(tex),
            ..Material::emissive(Vec3::new(1.0, 0.12, 0.05), 12.0)
        });
        let digits = Mesh::new(
            vec![Vec3::new(-0.015, 0.024, 0.0), Vec3::new(0.015, 0.024, 0.0), Vec3::new(0.015, 0.036, 0.0), Vec3::new(-0.015, 0.036, 0.0)],
            vec![0, 1, 2, 0, 2, 3],
        )
        .with_uvs(vec![Vec2::new(0.0, 1.0), Vec2::new(1.0, 1.0), Vec2::new(1.0, 0.0), Vec2::new(0.0, 0.0)]);
        let digits = self.add(digits)?;
        self.put(digits, led, pose * Affine3A::from_translation(Vec3::new(0.0, 0.0, d * 0.5 + 0.0022)), "display digits");
        let v = beaker_vessel(0.0352, 0.095, 0.0016);
        let top = h + 0.006;
        let beaker_pose = pose * at_yaw(plate_c + Vec3::new(-0.01, 0.003, 0.0), -1.0);
        self.put(self.shared("beaker 250"), self.used_glass, beaker_pose, "beaker on hot plate");
        let liquid = self.add(v.liquid(v.level(140.0), 0.0022, 128))?;
        let purple = self.liquid(Vec3::new(0.7, 0.3, 0.75), 0.03);
        self.put(liquid, purple, beaker_pose, "dilute permanganate");
        let _ = top;
        let bar = self.add(revolve(&capsule(0.004, 0.025), 32, &|_, p| p))?;
        let ptfe = self.scene.add_material(Material::plastic(Vec3::splat(0.86), 0.5));
        let bar_pose = pose
            * Affine3A::from_rotation_translation(
                Quat::from_rotation_y(0.7) * Quat::from_rotation_z(FRAC_PI_2),
                plate_c + Vec3::new(0.05, 0.003 + 0.0047, 0.05),
            );
        self.put(bar, ptfe, bar_pose * Affine3A::from_translation(Vec3::new(0.0, -0.0125, 0.0)), "stir bar");
        let ring = self.add(revolve(&arc(Vec2::new(0.004, 0.0), 0.0008, -FRAC_PI_2, 1.5 * PI, 12), 32, &|_, p| p))?;
        self.put(ring, ptfe, bar_pose, "stir bar pivot ring");
        let cord: Vec<Vec3> = spline(
            &[
                Vec3::new(0.05, 0.02, -d * 0.5),
                Vec3::new(0.06, 0.008, -d * 0.5 - 0.02),
                Vec3::new(0.1, 0.0035, -d * 0.5 - 0.04),
                Vec3::new(0.16, 0.0035, -d * 0.5 - 0.045),
            ],
            8,
        )
        .into_iter()
        .map(|p| pose.transform_point3(p))
        .collect();
        let cord = self.add(tube(&cord, 0.0035, 12, false))?;
        self.put(cord, black, Affine3A::IDENTITY, "power cord");
        Ok(())
    }

    fn tissue_box(&mut self) -> rrender::Result<()> {
        let (at, yaw) = (Vec2::new(0.43, -0.39), 0.08);
        let (w, h, d) = (0.21, 0.065, 0.11);
        let pose = at_yaw(Vec3::new(at.x, 0.0, at.y), yaw);
        let card = self.grimy(Material::plastic(Vec3::new(0.86, 0.86, 0.84), 1.0), 0.4, 0.0);
        let card = self.textured(card, "cardboard")?;
        let body = self.add(rounded_box(Vec3::new(w, h, d), 0.002, 1))?;
        self.put(body, card, pose * Affine3A::from_translation(Vec3::new(0.0, h * 0.5, 0.0)), "wipes box");
        self.claim("wipes box", 0, Shape::Rect(at, Vec2::new(w * 0.5, d * 0.5), yaw));
        let size = Vec2::new(w - 0.01, h - 0.01);
        let mut l = Lettering::new();
        l.text("LAB WIPES", Vec2::new(0.012, 0.026), 0.012, 0.0024, 0.0, 0.0, 1);
        l.text("280 SHEETS", Vec2::new(0.012, 0.01), 0.006, 0.0012, 0.0, 0.0, 2);
        let tex = self.scene.add_texture(texture(1024, 307, |u, v| {
            let p = Vec2::new(u * size.x, (1.0 - v) * size.y);
            let mut c = Vec3::new(0.9, 0.9, 0.88);
            if p.y > size.y * 0.78 || p.x > size.x * 0.78 {
                c = Vec3::new(0.12, 0.5, 0.3);
            }
            c = c.lerp(Vec3::new(0.1, 0.3, 0.2), l.coverage(p, size.x / 1024.0));
            [c.x, c.y, c.z, 1.0]
        }))?;
        let print = self.scene.add_material(Material::plastic(Vec3::ONE, 0.55).base_texture(tex));
        let front = Mesh::new(
            vec![
                Vec3::new(-size.x * 0.5, 0.005, 0.0),
                Vec3::new(size.x * 0.5, 0.005, 0.0),
                Vec3::new(size.x * 0.5, h - 0.005, 0.0),
                Vec3::new(-size.x * 0.5, h - 0.005, 0.0),
            ],
            vec![0, 1, 2, 0, 2, 3],
        )
        .with_uvs(vec![Vec2::new(0.0, 1.0), Vec2::new(1.0, 1.0), Vec2::new(1.0, 0.0), Vec2::new(0.0, 0.0)]);
        let front = self.add(front)?;
        self.put(front, print, pose * Affine3A::from_translation(Vec3::new(0.0, 0.0, d * 0.5 + 0.0003)), "wipes box print");
        let slot = self.add(rounded_box(Vec3::new(0.09, 0.0006, 0.022), 0.0003, 1))?;
        let dark = self.scene.add_material(Material::plastic(Vec3::splat(0.12), 0.8));
        self.put(slot, dark, pose * Affine3A::from_translation(Vec3::new(0.0, h + 0.0003, 0.0)), "wipes slot");
        let sheet_size = Vec2::new(0.09, 0.075);
        let edge = |p: Vec2| (p.abs() - sheet_size * 0.5 + Vec2::splat(0.004)).max_element() + 0.003 * (fbm2(p * 80.0, 2, 3) - 0.5);
        let wipe = sheet(sheet_size, [48, 40], |x, z| {
            let p = Vec2::new(x, z);
            0.012 * (fbm2(p * 30.0, 4, 13) - 0.5) + 0.01 * (x / sheet_size.x * PI).cos() * (z / sheet_size.y + 0.5)
        });
        let wipe = self.add(wipe)?;
        let tex = self.scene.add_texture(texture(256, 214, |u, v| {
            let p = (Vec2::new(u, v) - Vec2::splat(0.5)) * sheet_size;
            [1.0, 1.0, 1.0, if edge(p) < 0.0 { 1.0 } else { 0.0 }]
        }))?;
        let tissue =
            self.scene.add_material(Material { alpha_mode: AlphaMode::Mask(0.5), ..Material::diffuse(Vec3::splat(0.9)).base_texture(tex) });
        let t =
            Affine3A::from_translation(Vec3::new(0.0, h + sheet_size.y * 0.5 - 0.004, 0.0)) * Affine3A::from_rotation_x(-FRAC_PI_2 + 0.25);
        self.put(wipe, tissue, pose * t, "wipe");
        Ok(())
    }

    fn tape_roll(&mut self) -> rrender::Result<()> {
        let at = Vec2::new(0.26, -0.06);
        let tape = fillet(&[(0.0175, 0.0, 0.0), (0.038, 0.0, 0.0005), (0.038, 0.019, 0.0005), (0.0175, 0.019, 0.0), (0.0175, 0.0, 0.0)]);
        let core = fillet(&[(0.0142, 0.0, 0.0), (0.0175, 0.0, 0.0), (0.0175, 0.0192, 0.0), (0.0142, 0.0192, 0.0), (0.0142, 0.0, 0.0)]);
        let tape = self.add(revolve(&tape, 96, &|_, p| p))?;
        let core = self.add(revolve(&core, 64, &|_, p| p))?;
        let yellow = self.scene.add_material(Material::plastic(Vec3::new(0.9, 0.72, 0.1), 0.35).with_finish(FinishLayer::dust(0.5)));
        let cardboard = self.textured(Material::plastic(Vec3::new(0.5, 0.38, 0.24), 1.0), "cardboard")?;
        let pose = Affine3A::from_translation(Vec3::new(at.x, 0.00005, at.y));
        self.put(tape, yellow, pose, "tape roll");
        self.put(core, cardboard, pose, "tape core");
        self.claim("tape roll", 0, Shape::Circle(at, 0.039));
        Ok(())
    }

    fn weighing_boats(&mut self) -> rrender::Result<()> {
        let boat = Vessel::new(fillet(&[(0.0, 0.0, 0.0), (0.021, 0.0, 0.003), (0.03, 0.009, 0.0)]), 0.0007);
        let square = |a: f32, p: Vec2| {
            let (c, s) = (a.cos().abs(), a.sin().abs());
            Vec2::new(p.x / (c.powi(5) + s.powi(5)).powf(0.2), p.y)
        };
        let boat_mesh = self.add(boat.mesh(96, &square))?;
        let ps = self.scene.add_material(Material::plastic(Vec3::new(0.86, 0.87, 0.88), 0.3).worn(0.3, 0.3, 0.0));
        for (k, (at, yaw, layer, color)) in
            [(Vec2::new(-0.14, -0.025), 0.1f32, 1u8, Vec3::new(0.85, 0.72, 0.12)), (Vec2::new(0.57, -0.235), -0.4, 0, Vec3::splat(0.9))]
                .into_iter()
                .enumerate()
        {
            let y = if layer == 1 { PAPER } else { 0.0 };
            let pose = at_yaw(Vec3::new(at.x, y, at.y), yaw);
            self.put(boat_mesh, ps, pose, "weighing boat");
            self.claim("weighing boat", layer, Shape::Rect(at, Vec2::splat(0.031), yaw));
            let heap: Vec<Vec2> = [Vec2::new(0.0, 0.0008), Vec2::new(0.014, 0.0008)]
                .into_iter()
                .chain((0..=12).map(|i| {
                    let r = 0.014 * (1.0 - i as f32 / 12.0);
                    Vec2::new(r, 0.0008 + 0.005 * (1.0 - (r / 0.014).powi(2)).powf(1.3))
                }))
                .collect();
            let seed = 90 + k as u32;
            let heap =
                self.add(revolve(&heap, 48, &|a, p| Vec2::new(p.x * (0.75 + 0.5 * fbm2(Vec2::from_angle(a) * 1.8, 3, seed)), p.y)))?;
            let m = self.scene.add_material(Material::plastic(color, 0.95));
            self.put(heap, m, pose, "powder");
            let mut mb = MeshBuilder::new();
            for _ in 0..12 {
                let a = self.rng.range(&(0.0..TAU));
                let d = self.rng.range(&(0.036..0.05));
                let s = self.rng.log_range(&(0.0004..0.001));
                mb.cuboid(Vec3::new(a.cos() * d - s, 0.0, a.sin() * d - s), Vec3::new(a.cos() * d + s, s * 1.2, a.sin() * d + s));
            }
            let grains = self.add(mb.build())?;
            self.put(grains, m, pose, "spilled powder");
        }
        Ok(())
    }

    fn thermometer(&mut self) -> rrender::Result<()> {
        let len = 0.25;
        let mut outer = arc(Vec2::new(0.0, 0.0055), 0.0045, -FRAC_PI_2, 0.6, 10);
        outer[0].x = 0.0;
        outer.extend([Vec2::new(0.0032, 0.016), Vec2::new(0.0035, 0.02)]);
        outer.extend(arc(Vec2::new(0.0, len - 0.0035), 0.0035, 0.0, FRAC_PI_2, 8));
        outer.last_mut().unwrap().x = 0.0;
        let rod = self.add(revolve(&outer, 32, &|_, p| p))?;
        let (at, yaw) = (Vec2::new(-0.01, -0.045), 0.25);
        let pose = lying(at, yaw, 0.0045, 0.0035, 0.2);
        self.put(rod, self.glass, pose, "thermometer");
        let mut mb = MeshBuilder::new();
        mb.add(
            &Mesh::uv_sphere(0.0032, 16, 8),
            Affine3A::from_scale_rotation_translation(Vec3::new(1.0, 1.2, 1.0), Quat::IDENTITY, Vec3::new(0.0, 0.0058, 0.0)),
        );
        mb.add(&revolve(&capsule(0.0006, 0.105), 12, &|_, p| p), Affine3A::from_translation(Vec3::new(0.0, 0.006, 0.0)));
        let column = self.add(mb.build())?;
        let red = self.scene.add_material(Material::plastic(Vec3::new(0.7, 0.04, 0.03), 0.3));
        self.put(column, red, pose, "thermometer spirit");
        let mut art = Artwork::new(0.0026, 0.02, 0.24);
        for k in 0..=110 {
            let y = 0.025 + k as f32 * 0.0019;
            let w = if k % 10 == 0 {
                0.0026
            } else if k % 5 == 0 {
                0.0018
            } else {
                0.0011
            };
            art.rect(Vec2::new(0.0, y - 0.00012), Vec2::new(w, y + 0.00012));
        }
        let tex = self.scene.add_texture(texture(64, 2048, |u, v| {
            let p = Vec2::new(u * art.width, art.y1 - v * (art.y1 - art.y0));
            let tick = art.rects.iter().any(|(a, b)| p.cmpge(*a).all() && p.cmple(*b).all());
            let c = if tick { 0.1 } else { 0.92 };
            [c, c, c, 1.0]
        }))?;
        let scale = self.scene.add_material(Material::plastic(Vec3::ONE, 0.4).base_texture(tex));
        let strip = Mesh::new(
            vec![
                Vec3::new(-0.0013, 0.02, -0.0012),
                Vec3::new(0.0013, 0.02, -0.0012),
                Vec3::new(0.0013, 0.24, -0.0012),
                Vec3::new(-0.0013, 0.24, -0.0012),
            ],
            vec![0, 1, 2, 0, 2, 3],
        )
        .with_uvs(vec![Vec2::new(0.0, 1.0), Vec2::new(1.0, 1.0), Vec2::new(1.0, 0.0), Vec2::new(0.0, 0.0)]);
        let strip = self.add(strip)?;
        let up = pose * Affine3A::from_rotation_y(-FRAC_PI_2);
        self.put(strip, scale, up, "thermometer scale");
        let end = at + Vec2::new(yaw.cos(), -yaw.sin()) * len;
        self.claim("thermometer", 0, Shape::Capsule(at, end, 0.0046));
        Ok(())
    }

    fn tubing(&mut self) -> rrender::Result<()> {
        let r = 0.0042;
        let ctrl: Vec<Vec3> =
            [(0.13, -0.215), (0.17, -0.205), (0.215, -0.22), (0.24, -0.255), (0.225, -0.29), (0.185, -0.3), (0.165, -0.27), (0.19, -0.245)]
                .iter()
                .map(|&(x, z)| Vec3::new(x, r, z))
                .collect();
        let path = spline(&ctrl, 12);
        let mesh = self.add(tube(&path, r, 20, false))?;
        let m = self.textured(Material::plastic(Vec3::new(0.82, 0.76, 0.6), 1.0).with_finish(FinishLayer::dust(0.4)), "rubber")?;
        self.put(mesh, m, Affine3A::IDENTITY, "silicone tubing");
        for w in path.windows(2) {
            self.claim("silicone tubing", 0, Shape::Capsule(Vec2::new(w[0].x, w[0].z), Vec2::new(w[1].x, w[1].z), r));
        }
        Ok(())
    }

    fn debris(&mut self) -> rrender::Result<()> {
        let paper = self.scene.add_material(Material::diffuse(Vec3::splat(0.86)));
        let lint = self.scene.add_material(Material::diffuse(Vec3::new(0.7, 0.72, 0.78)));
        let mut bits = MeshBuilder::new();
        let mut fibres = MeshBuilder::new();
        let mut placed = 0;
        for _ in 0..400 {
            if placed == 26 {
                break;
            }
            let p = Vec2::new(self.rng.range(&(-0.2..0.4)), self.rng.range(&(-0.3..0.22)));
            if !self.free(Shape::Circle(p, 0.006), 0)
                || !self.free(Shape::Circle(p, 0.006), 1)
                || self.footprints.iter().any(|f| f.support && f.shape.sdf(p) < 0.006)
            {
                continue;
            }
            let yaw = self.rng.range(&(0.0..TAU));
            if placed % 2 == 0 {
                let s = Vec3::new(self.rng.range(&(0.002..0.007)), 0.00015, self.rng.range(&(0.0015..0.005)));
                bits.add(&Mesh::cuboid(s), at_yaw(Vec3::new(p.x, s.y * 0.5, p.y), yaw));
            } else {
                let path: Vec<Vec3> = (0..8)
                    .map(|k| {
                        let t = k as f32 * 0.0012;
                        let a = yaw + 0.9 * (k as f32 * 0.9 + placed as f32).sin();
                        Vec3::new(p.x + t * a.cos(), 0.00012, p.y + t * a.sin())
                    })
                    .collect();
                fibres.tube(&path, 0.00009, 4, false);
            }
            placed += 1;
        }
        let bits = self.add(bits.build())?;
        self.put(bits, paper, Affine3A::IDENTITY, "paper bits");
        let fibres = self.add(fibres.build())?;
        self.put(fibres, lint, Affine3A::IDENTITY, "lint");
        Ok(())
    }

    fn pegboard(&mut self) -> rrender::Result<()> {
        let (x0, x1, y0, y1) = (0.0, 0.36, 0.25, 0.66);
        let z = WALL_Z + 0.008;
        let board = self.add(rounded_box(Vec3::new(x1 - x0, y1 - y0, 0.01), 0.003, 2))?;
        let dots = self.scene.add_texture(texture(64, 64, |u, v| {
            let d = Vec2::new(u - 0.5, v - 0.5).length();
            let c = if d < 0.14 { 0.25 } else { 0.84 };
            [c, c, c * 0.98, 1.0]
        }))?;
        let pp = self.grimy(Material::plastic(Vec3::ONE, 0.45).base_texture(dots).uv_scale(Vec2::splat(1.0 / 0.025)), 0.3, 0.3);
        let pp = self.scene.add_material(pp);
        let center = Vec3::new((x0 + x1) * 0.5, (y0 + y1) * 0.5, z + 0.005);
        self.put(board, pp, Affine3A::from_translation(center), "pegboard");
        let tray = self.add(rounded_box(Vec3::new(x1 - x0, 0.012, 0.055), 0.003, 2))?;
        self.put(tray, pp, Affine3A::from_translation(Vec3::new(center.x, y0 - 0.004, z + 0.0275)), "drip tray");
        let front = z + 0.01;
        let up = 0.35f32;
        let dir = Vec3::new(0.0, up.sin(), up.cos());
        let white = self.scene.add_material(Material::plastic(Vec3::splat(0.85), 0.4));
        let mut pegs = MeshBuilder::new();
        let water = self.liquid(Vec3::splat(0.99), 1.0);
        let drop = self.add(Mesh::uv_sphere(0.0017, 16, 8))?;
        let items: [(f32, f32, f32, &str, f32, f32); 5] = [
            (0.035, 0.3, 0.09, "test tube", 0.0072, 0.15),
            (0.1, 0.29, 0.05, "beaker 100", 0.024, 0.07),
            (0.2, 0.3, 0.09, "erlenmeyer", 0.0149, 0.142),
            (0.3, 0.29, 0.09, "round flask", 0.0105, 0.13),
            (0.04, 0.47, 0.09, "test tube", 0.0072, 0.15),
        ];
        for (x, y, len, name, inner, length) in items {
            let base = Vec3::new(x, y, front);
            pegs.tube(&[base, base + dir * len], 0.0035, 12, false);
            pegs.add(&Mesh::uv_sphere(0.0035, 12, 6), Affine3A::from_translation(base + dir * len));
            let perp = (Vec3::NEG_Y - dir * Vec3::NEG_Y.dot(dir)).normalize();
            let mouth = base + dir * 0.012 + perp * (inner - 0.0035 - 0.0004);
            let bottom = mouth + dir * length;
            let rot = Quat::from_rotation_arc(Vec3::Y, -dir);
            let mesh = self.shared(name);
            self.put(mesh, self.used_glass, Affine3A::from_rotation_translation(rot, bottom), &format!("{name} drying"));
            let rim = mouth + perp * (inner + 0.0008) + Vec3::NEG_Y * 0.0022;
            self.put(drop, water, Affine3A::from_translation(rim), "water drop");
        }
        let base = Vec3::new(0.09, 0.49, front);
        pegs.tube(&[base, base + dir * 0.06], 0.0035, 12, false);
        let peg = self.add(pegs.build())?;
        self.put(peg, white, Affine3A::IDENTITY, "pegs");
        self.goggles(base + dir * 0.02)?;
        Ok(())
    }

    fn goggles(&mut self, hook: Vec3) -> rrender::Result<()> {
        let rad = 0.085;
        let (a0, a1) = (FRAC_PI_2 - 1.05, FRAC_PI_2 + 1.05);
        let (vh, top) = (0.048, hook.y - 0.075);
        let center = Vec3::new(hook.x, top - vh, hook.z - rad + 0.035);
        let r = |_: f32| rad;
        let visor = self.add(band(&r, 0.0, vh, a0, a1, 2, 48, false))?;
        let clear = self.scene.add_material(Material::glass(1.49).thin().roughness(0.04).with_finish(FinishLayer::smudges(0.6)));
        let pose = Affine3A::from_translation(center) * Affine3A::from_rotation_y(PI);
        self.put(visor, clear, pose, "goggles visor");
        let mut frame = MeshBuilder::new();
        for y in [0.002, vh - 0.002] {
            let path: Vec<Vec3> = (0..=32)
                .map(|k| {
                    let a = a0 + (a1 - a0) * k as f32 / 32.0;
                    Vec3::new(rad * a.cos(), y, -rad * a.sin())
                })
                .collect();
            frame.tube(&path, 0.003, 10, false);
        }
        for a in [a0, a1] {
            frame.tube(&[Vec3::new(rad * a.cos(), 0.0, -rad * a.sin()), Vec3::new(rad * a.cos(), vh, -rad * a.sin())], 0.004, 10, false);
        }
        let frame = self.add(frame.build())?;
        let rubber = self.textured(Material::plastic(Vec3::new(0.08, 0.25, 0.15), 1.0).with_finish(FinishLayer::dust(0.4)), "rubber")?;
        self.put(frame, rubber, pose, "goggles frame");
        let mut strap = MeshBuilder::new();
        for a in [a0, a1] {
            let end = pose.transform_point3(Vec3::new(rad * a.cos(), vh * 0.5, -rad * a.sin()));
            let mid = (end + hook) * 0.5 + Vec3::new(0.0, 0.0, -0.01);
            strap.tube(&spline(&[end, mid, hook + Vec3::new(0.0, 0.0035 + 0.002, 0.0)], 8), 0.002, 8, false);
        }
        let strap = self.add(strap.build())?;
        let elastic = self.textured(Material::plastic(Vec3::new(0.05, 0.06, 0.08), 1.0), "cloth")?;
        self.put(strap, elastic, Affine3A::IDENTITY, "goggles strap");
        Ok(())
    }
}

const TAPE_WHITE: Vec3 = Vec3::new(0.9, 0.89, 0.85);
const TAPE_MASKING: Vec3 = Vec3::new(0.86, 0.8, 0.64);
const TAPE_YELLOW: Vec3 = Vec3::new(0.93, 0.8, 0.3);
const TAPE_GREEN: Vec3 = Vec3::new(0.55, 0.78, 0.45);
const INK_BLACK: Vec3 = Vec3::new(0.03, 0.03, 0.05);
const INK_BLUE: Vec3 = Vec3::new(0.05, 0.1, 0.42);

const NOTEBOOK_AT: Vec3 = Vec3::new(-0.235, PAPER, 0.125);
const NOTEBOOK_YAW: f32 = -0.1;
const NOTEBOOK_SIZE: Vec2 = Vec2::new(0.3, 0.21);
const PAPER2_AT: Vec2 = Vec2::new(0.04, 0.085);
const PAPER2_SIZE: Vec2 = Vec2::new(0.19, 0.19);
const PAPER2_YAW: f32 = -0.1;
const PAPER1_AT: Vec2 = Vec2::new(-0.17, -0.075);
const PAPER1_SIZE: Vec2 = Vec2::new(0.22, 0.19);
const PAPER1_YAW: f32 = 0.12;

fn notebook_pose() -> Affine3A {
    at_yaw(NOTEBOOK_AT, NOTEBOOK_YAW)
}

fn page_height(x: f32) -> f32 {
    let s = (x.abs() / (NOTEBOOK_SIZE.x * 0.5)).min(1.0);
    0.0032 + 0.011 * s.sqrt() * (1.0 - s).powf(0.7)
}

fn on_page(a: Vec2, b: Vec2, radius: f32) -> Affine3A {
    let lift = |q: Vec2| page_height(q.x) + radius;
    let ya = lift(a).max(lift(a.lerp(b, 0.25)));
    let yb = lift(b).max(lift(a.lerp(b, 0.75)));
    let (pa, pb) = (Vec3::new(a.x, ya, a.y), Vec3::new(b.x, yb, b.y));
    Affine3A::from_rotation_translation(Quat::from_rotation_arc(Vec3::Y, (pb - pa).normalize()), pa)
}

struct Label<'a> {
    y: f32,
    width: f32,
    height: f32,
    face: f32,
    tilt: f32,
    lines: &'a [&'a str],
    tape: Vec3,
    ink: Vec3,
    seed: u32,
    peel: bool,
}

impl<'a> Label<'a> {
    fn new(lines: &'a [&'a str], seed: u32) -> Self {
        Self { y: 0.05, width: 0.03, height: 0.014, face: 0.0, tilt: 0.0, lines, tape: TAPE_WHITE, ink: INK_BLACK, seed, peel: false }
    }
}

struct Surface {
    color: Texture,
    rough: Texture,
    normal: Texture,
    tile: f32,
}

fn tileable(p: Vec2, f: &impl Fn(Vec2) -> f32) -> f32 {
    let (x, y) = (p.x.rem_euclid(1.0), p.y.rem_euclid(1.0));
    let q = Vec2::new(x, y);
    f(q) * (1.0 - x) * (1.0 - y) + f(q - Vec2::X) * x * (1.0 - y) + f(q - Vec2::Y) * (1.0 - x) * y + f(q - Vec2::ONE) * x * y
}

fn surface(size: u32, tile: f32, metal: f32, f: impl Fn(Vec2) -> [f32; 3] + Sync) -> Surface {
    let at = |u: f32, v: f32| f(Vec2::new(u.rem_euclid(1.0), v.rem_euclid(1.0)));
    let color = texture(size, size, |u, v| {
        let t = at(u, v)[1].max(0.0).powf(1.0 / 2.2);
        [t, t, t, 1.0]
    });
    let rough = texture(size, size, |u, v| [1.0, at(u, v)[2], metal, 1.0]);
    let d = 1.0 / size as f32;
    let normal = texture(size, size, |u, v| {
        let dx = (at(u + d, v)[0] - at(u - d, v)[0]) / (2.0 * d * tile);
        let dy = (at(u, v + d)[0] - at(u, v - d)[0]) / (2.0 * d * tile);
        normal_texel(Vec3::new(-dx, dy, 1.0))
    });
    Surface { color, rough, normal, tile }
}

fn cork_surface() -> Surface {
    surface(256, 0.03, 0.0, |p| {
        let g = tileable(p, &|q| fbm2(q * 40.0, 3, 5));
        let pores = tileable(p, &|q| fbm2(q * 90.0, 2, 6));
        let dark = if pores < 0.32 { 0.6 } else { 1.0 };
        [0.0003 * g - if pores < 0.32 { 0.0002 } else { 0.0 }, (0.75 + 0.5 * g) * dark, 0.85 + 0.1 * g]
    })
}

fn rubber_surface() -> Surface {
    surface(256, 0.02, 0.0, |p| {
        let g = tileable(p, &|q| fbm2(q * 30.0, 3, 7));
        let w = tileable(p, &|q| fbm2(q * 4.0, 2, 8));
        [0.00004 * g, 0.92 + 0.16 * g, 0.62 - 0.2 * w]
    })
}

fn cardboard_surface() -> Surface {
    surface(512, 0.05, 0.0, |p| {
        let fib = tileable(p, &|q| fbm2(Vec2::new(q.x * 160.0, q.y * 12.0), 3, 9));
        let blot = tileable(p, &|q| fbm2(q * 6.0, 3, 10));
        [0.00006 * fib, 0.82 + 0.25 * fib * (0.7 + 0.6 * blot), 0.82 + 0.1 * fib]
    })
}

fn cloth_surface() -> Surface {
    surface(256, 0.008, 0.0, |p| {
        let (wx, wy) = ((p.x * TAU * 16.0).sin(), (p.y * TAU * 16.0).sin());
        let over = if (p.x * 16.0).floor() as i32 % 2 == (p.y * 16.0).floor() as i32 % 2 { wx } else { wy };
        let slub = tileable(p, &|q| fbm2(Vec2::new(q.x * 3.0, q.y * 40.0), 2, 11));
        [0.00008 * over.abs() + 0.00003 * slub, 0.85 + 0.2 * slub + 0.06 * over, 0.75 + 0.1 * over.abs()]
    })
}

fn hammertone_surface() -> Surface {
    surface(512, 0.05, 0.0, |p| {
        let d = tileable(p, &|q| fbm2(q * 14.0, 3, 12));
        [0.00025 * d * d, 0.9 + 0.2 * d, 0.24 + 0.18 * (1.0 - d)]
    })
}

fn molded_surface() -> Surface {
    surface(256, 0.02, 0.0, |p| {
        let g = tileable(p, &|q| fbm2(q * 70.0, 2, 13));
        let blot = tileable(p, &|q| fbm2(q * 5.0, 2, 14));
        [0.000025 * g, 0.96 + 0.06 * blot, 0.36 + 0.14 * g]
    })
}

fn epoxy_textures(size: Vec2) -> (Texture, Texture, Texture) {
    let at = |u: f32, v: f32| Vec2::new(if u < 0.5 { u } else { u - 1.0 } * size.x, if v < 0.5 { v } else { v - 1.0 } * size.y);
    let color = texture(2048, 1024, |u, v| {
        let p = at(u, v);
        let m = fbm2(p * 6.0, 4, 81);
        let t = (0.9 + 0.2 * m).powf(1.0 / 2.2);
        [t, t, t, 1.0]
    });
    let rough = texture(2048, 1024, |u, v| {
        let p = at(u, v);
        let mut wipe = 0.0f32;
        for (k, c) in [Vec2::new(-0.15, 0.05), Vec2::new(0.2, -0.05), Vec2::new(0.05, 0.15), Vec2::new(-0.35, -0.1)].iter().enumerate() {
            let r = (p - *c).length();
            let band = (r * 140.0 + 3.0 * fbm2(p * 20.0, 2, 90 + k as u32)).sin() * 0.5 + 0.5;
            wipe = wipe.max(band.powi(6) * (1.0 - ((r - 0.12) / 0.08).abs()).clamp(0.0, 1.0));
        }
        let smear = fbm2(p * 9.0, 4, 83);
        let fine = fbm2(p * 400.0, 2, 84);
        let r = 0.12 + 0.12 * wipe + 0.12 * ((smear - 0.5) * 3.0).clamp(0.0, 1.0) + 0.04 * fine;
        [1.0, r, 0.0, 1.0]
    });
    let h = |p: Vec2| 0.00002 * fbm2(p * 300.0, 2, 85) + 0.00004 * fbm2(p * 40.0, 2, 86);
    let normal = height_normals(1024, 512, size.x / 1024.0, at, h);
    (color, rough, normal)
}

fn paper_normals(w: u32, h: u32, size: Vec2, seed: u32) -> Texture {
    let height = |p: Vec2| {
        0.000012 * fbm2(p * 2500.0, 2, seed)
            + 0.00002 * fbm2(Vec2::new(p.x * 600.0, p.y * 300.0), 2, seed + 1)
            + 0.0002 * fbm2(p * 12.0, 2, seed + 2)
    };
    height_normals(w, h, size.x / w as f32, |u, v| Vec2::new(u * size.x, v * size.y), height)
}

fn height_normals(w: u32, h: u32, step: f32, at: impl Fn(f32, f32) -> Vec2 + Sync, height: impl Fn(Vec2) -> f32 + Sync) -> Texture {
    texture(w, h, |u, v| {
        let p = at(u, v);
        let dx = (height(p + Vec2::X * step) - height(p - Vec2::X * step)) / (2.0 * step);
        let dy = (height(p + Vec2::Y * step) - height(p - Vec2::Y * step)) / (2.0 * step);
        normal_texel(Vec3::new(-dx, dy, 1.0))
    })
}

fn normal_texel(n: Vec3) -> [f32; 4] {
    let n = n.normalize();
    [n.x * 0.5 + 0.5, n.y * 0.5 + 0.5, n.z * 0.5 + 0.5, 1.0]
}

fn sheet(size: Vec2, cells: [u32; 2], height: impl Fn(f32, f32) -> f32) -> Mesh {
    let mut m = heightfield(size, cells, height);
    for (uv, q) in m.uvs.iter_mut().zip(&m.positions) {
        *uv = Vec2::new(q.x / size.x + 0.5, q.z / size.y + 0.5);
    }
    m
}

fn polyhaven(scene: &mut Scene, assets: &Path, set: &str) -> Option<Material> {
    let dir = assets.join("polyhaven/textures").join(set);
    let load =
        |name: &str| ["jpg", "png"].iter().find_map(|e| Texture::load(dir.join(format!("{name}.{e}"))).ok()).map(|t| t.downscaled(2048));
    let (diff, arm, nor) = (load("diff")?, load("arm")?, load("nor_gl")?);
    let width = std::fs::read_to_string(dir.join("info.json"))
        .ok()
        .and_then(|j| {
            let rest = &j[j.find("\"dimensions_mm\"")?..];
            let num: String = rest[rest.find('[')? + 1..].chars().take_while(|c| c.is_ascii_digit() || *c == '.').collect();
            num.parse::<f32>().ok()
        })
        .map_or(1.5, |mm| mm / 1000.0);
    let mut m = Material::plastic(Vec3::ONE, 1.0).base_texture(scene.add_texture(diff).ok()?).normal_map(scene.add_texture(nor).ok()?);
    m.metallic_roughness_texture = Some(scene.add_texture(arm).ok()?);
    m.metallic = 1.0;
    Some(m.uv_scale(Vec2::splat(1.0 / width)))
}

fn soak(l: Vec2) -> f32 {
    let warp = Vec2::new(fbm2(l * 55.0, 3, 71), fbm2(l * 55.0 + Vec2::splat(9.0), 3, 72)) - Vec2::splat(0.5);
    let q = l + warp * 0.014;
    let c = Vec2::new(0.035, 0.0);
    let blob = 1.0 - ((q - c) / Vec2::new(0.032, 0.02)).length() + 0.3 * (fbm2(q * 40.0, 3, 73) - 0.5);
    let (a, b) = (c, Vec2::new(PAPER2_SIZE.x * 0.5 + 0.004, -0.04));
    let t = ((q - a).dot(b - a) / (b - a).length_squared()).clamp(0.0, 1.0);
    let run = 1.0 - (q - a.lerp(b, t)).length() / (0.008 * (1.0 - 0.55 * t));
    blob.max(run) + 1.0
}

fn paper2_to_world(l: Vec2) -> Vec2 {
    let w = at_yaw(Vec3::new(PAPER2_AT.x, 0.0, PAPER2_AT.y), PAPER2_YAW).transform_point3(Vec3::new(l.x, 0.0, l.y));
    Vec2::new(w.x, w.z)
}

fn arc(center: Vec2, radius: f32, from: f32, to: f32, steps: u32) -> Vec<Vec2> {
    (0..=steps).map(|k| center + Vec2::from_angle(from + (to - from) * k as f32 / steps as f32) * radius).collect()
}

fn fillet(corners: &[(f32, f32, f32)]) -> Vec<Vec2> {
    let p: Vec<Vec2> = corners.iter().map(|c| Vec2::new(c.0, c.1)).collect();
    let mut out = vec![p[0]];
    for i in 1..p.len() - 1 {
        let radius = corners[i].2;
        let (a, b) = ((p[i - 1] - p[i]).normalize(), (p[i + 1] - p[i]).normalize());
        let theta = a.dot(b).clamp(-1.0, 1.0).acos();
        if radius <= 0.0 || theta > PI - 1e-3 {
            out.push(p[i]);
            continue;
        }
        let max_d = 0.49 * p[i - 1].distance(p[i]).min(p[i + 1].distance(p[i]));
        let d = (radius / (theta * 0.5).tan()).min(max_d);
        let r = d * (theta * 0.5).tan();
        let center = p[i] + (a + b).normalize() * (r / (theta * 0.5).sin());
        let (t1, t2) = (p[i] + a * d, p[i] + b * d);
        let a1 = (t1 - center).to_angle();
        let mut sweep = (t2 - center).to_angle() - a1;
        if sweep > PI {
            sweep -= TAU;
        } else if sweep < -PI {
            sweep += TAU;
        }
        let steps = ((sweep.abs() / 0.1).ceil() as u32).max(2);
        out.extend(arc(center, r, a1, a1 + sweep, steps));
    }
    out.push(*p.last().unwrap());
    out
}

fn normals2(p: &[Vec2]) -> Vec<Vec2> {
    (0..p.len())
        .map(|i| {
            let t = (p[(i + 1).min(p.len() - 1)] - p[i.saturating_sub(1)]).normalize_or(Vec2::X);
            Vec2::new(t.y, -t.x)
        })
        .collect()
}

fn offset(p: &[Vec2], d: f32) -> Vec<Vec2> {
    p.iter()
        .zip(normals2(p))
        .map(|(&q, n)| {
            let r = q + n * d;
            Vec2::new(r.x.max(0.0), r.y)
        })
        .collect()
}

fn radius_at(p: &[Vec2], y: f32) -> f32 {
    for w in p.windows(2) {
        if (w[0].y <= y && y <= w[1].y) && w[1].y > w[0].y {
            return w[0].x + (w[1].x - w[0].x) * (y - w[0].y) / (w[1].y - w[0].y);
        }
    }
    p.last().unwrap().x
}

fn round_flask_outer(big: f32, neck: f32, f: f32, top: f32) -> Vec<Vec2> {
    let c = Vec2::new(0.0, big);
    let fc = Vec2::new(neck + f, big + ((big + f).powi(2) - (neck + f).powi(2)).sqrt());
    let touch = c + (fc - c).normalize() * big;
    let a_touch = (touch - c).to_angle();
    let mut p = arc(c, big, -FRAC_PI_2, a_touch, 48);
    p[0].x = 0.0;
    let a0 = (touch - fc).to_angle();
    p.extend(arc(fc, f, a0, PI, 10).into_iter().skip(1));
    p.extend([Vec2::new(neck, top - 0.003), Vec2::new(neck + 0.001, top)]);
    p
}

fn capsule(radius: f32, len: f32) -> Vec<Vec2> {
    let mut p = arc(Vec2::new(0.0, radius), radius, -FRAC_PI_2, 0.0, 10);
    p.extend(arc(Vec2::new(0.0, len - radius), radius, 0.0, FRAC_PI_2, 10));
    p[0].x = 0.0;
    p.last_mut().unwrap().x = 0.0;
    p
}

struct Vessel {
    outer: Vec<Vec2>,
    inner: Vec<Vec2>,
}

impl Vessel {
    fn new(outer: Vec<Vec2>, thickness: f32) -> Self {
        let inner = offset(&outer, -thickness);
        Self { outer, inner }
    }

    fn profile(&self) -> Vec<Vec2> {
        let (o, i) = (*self.outer.last().unwrap(), *self.inner.last().unwrap());
        let c = (o + i) * 0.5;
        let a0 = (o - c).to_angle();
        let mut p = self.outer.clone();
        let rim = arc(c, o.distance(i) * 0.5, a0, a0 + PI, 8);
        p.extend(&rim[1..rim.len() - 1]);
        p.extend(self.inner.iter().rev());
        p
    }

    fn mesh(&self, segments: u32, warp: &dyn Fn(f32, Vec2) -> Vec2) -> Mesh {
        revolve(&densify(&self.profile(), 0.004), segments, warp)
    }

    fn volume(&self, y: f32) -> f32 {
        let mut v = 0.0;
        for w in self.inner.windows(2) {
            let (a, b) = (w[0], w[1]);
            if b.y <= a.y || y <= a.y {
                continue;
            }
            let top = y.min(b.y);
            let rt = a.x + (b.x - a.x) * (top - a.y) / (b.y - a.y);
            v += PI * (top - a.y) * (a.x * a.x + a.x * rt + rt * rt) / 3.0;
        }
        v * 1e6
    }

    fn level(&self, ml: f32) -> f32 {
        let (mut lo, mut hi) = (self.inner[0].y, self.inner.last().unwrap().y);
        for _ in 0..40 {
            let mid = 0.5 * (lo + hi);
            if self.volume(mid) < ml {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        0.5 * (lo + hi)
    }

    fn liquid(&self, level: f32, meniscus: f32, segments: u32) -> Mesh {
        let wall = offset(&self.inner, -GAP);
        let top = level + meniscus;
        let mut p = Vec::new();
        for w in wall.windows(2) {
            p.push(w[0]);
            if w[1].y >= top {
                let t = (top - w[0].y) / (w[1].y - w[0].y);
                p.push(w[0].lerp(w[1], t));
                break;
            }
        }
        let edge = *p.last().unwrap();
        p.push(edge);
        let decay = 0.0014;
        let steps = 28;
        for k in 1..=steps {
            let d = edge.x * (k as f32 / steps as f32).powi(2);
            p.push(Vec2::new(edge.x - d, level + meniscus * (-d / decay).exp()));
        }
        p.last_mut().unwrap().x = 0.0;
        revolve(&p, segments, &|_, q| q)
    }
}

fn beaker_vessel(r: f32, h: f32, t: f32) -> Vessel {
    Vessel::new(fillet(&[(0.0, 0.0, 0.0), (r, 0.0, 0.004), (r, h - 0.0025, 0.002), (r + 0.0008, h, 0.0)]), t)
}

fn spout(h: f32, pull: f32) -> impl Fn(f32, Vec2) -> Vec2 {
    move |a: f32, p: Vec2| {
        let d = if a > PI { TAU - a } else { a };
        let w = (1.0 - (d / 0.5).powi(2)).max(0.0).powi(2);
        let depth = 0.016;
        let t = ((p.y - (h - depth)) / depth).clamp(0.0, 1.0);
        Vec2::new(p.x + pull * w * t * t, p.y - 0.0012 * w * t)
    }
}

fn densify(p: &[Vec2], max_len: f32) -> Vec<Vec2> {
    let mut out = vec![p[0]];
    for w in p.windows(2) {
        let n = (w[0].distance(w[1]) / max_len).ceil().max(1.0) as usize;
        if w[0] == w[1] {
            out.push(w[1]);
            continue;
        }
        out.extend((1..=n).map(|k| w[0].lerp(w[1], k as f32 / n as f32)));
    }
    out
}

fn revolve(profile: &[Vec2], segments: u32, warp: &dyn Fn(f32, Vec2) -> Vec2) -> Mesh {
    let seg = segments.max(3) as usize;
    let n = profile.len();
    let angle = |s: usize| TAU * (s % seg) as f32 / seg as f32;
    let point = |k: usize, s: usize| {
        let a = angle(s);
        let p = warp(a, profile[k]);
        Vec3::new(p.x * a.cos(), p.y, -p.x * a.sin())
    };
    let mut arc_len = vec![0.0f32];
    for w in profile.windows(2) {
        arc_len.push(arc_len.last().unwrap() + w[0].distance(w[1]));
    }
    let (mut positions, mut normals, mut uvs) = (Vec::new(), Vec::new(), Vec::new());
    for k in 0..n {
        let kp = if k > 0 && profile[k - 1] != profile[k] { k - 1 } else { k };
        let kn = if k + 1 < n && profile[k + 1] != profile[k] { k + 1 } else { k };
        for s in 0..=seg {
            let along = point(kn, s) - point(kp, s);
            let around = point(k, s + 1) - point(k, s + seg - 1);
            let mut nrm = around.cross(along);
            if nrm.length_squared() < 1e-14 {
                let t = profile[kn] - profile[kp];
                let n2 = Vec2::new(t.y, -t.x).normalize_or(Vec2::Y);
                let a = angle(s);
                nrm = Vec3::new(n2.x * a.cos(), n2.y, -n2.x * a.sin());
            }
            positions.push(point(k, s));
            normals.push(nrm.normalize_or(Vec3::Y));
            uvs.push(Vec2::new(s as f32 / seg as f32, arc_len[k]));
        }
    }
    let w = (seg + 1) as u32;
    let mut indices = Vec::new();
    for k in 0..n.saturating_sub(1) {
        if profile[k] == profile[k + 1] {
            continue;
        }
        let k = k as u32;
        for s in 0..seg as u32 {
            let (a, b, c, d) = (k * w + s, k * w + s + 1, (k + 1) * w + s, (k + 1) * w + s + 1);
            indices.extend([a, b, d, a, d, c]);
        }
    }
    Mesh { positions, normals, uvs, indices, ..Default::default() }
}

fn holed_plate(cells: usize, cell: f32, depth: f32, thickness: f32, hole_r: f32) -> Mesh {
    let (hx, hz) = (cell * 0.5, depth * 0.5);
    let mut m = Mesh::default();
    let corners = [Vec2::new(hx, -hz), Vec2::new(hx, hz), Vec2::new(-hx, hz), Vec2::new(-hx, -hz)];
    let k = 10;
    let rect: Vec<Vec2> = (0..4).flat_map(|s| (0..k).map(move |j| corners[s].lerp(corners[(s + 1) % 4], j as f32 / k as f32))).collect();
    let n = rect.len();
    let circle: Vec<Vec2> = rect.iter().map(|p| p.normalize() * hole_r).collect();
    let push = |m: &mut Mesh, p: Vec3, nrm: Vec3| {
        m.positions.push(p);
        m.normals.push(nrm);
        m.uvs.push(Vec2::new(p.x, p.z));
    };
    for c in 0..cells {
        let cx = (c as f32 - (cells - 1) as f32 * 0.5) * cell;
        for (y, ny) in [(thickness, 1.0), (0.0, -1.0)] {
            let base = m.positions.len() as u32;
            for i in 0..n {
                push(&mut m, Vec3::new(cx + rect[i].x, y, rect[i].y), Vec3::Y * ny);
                push(&mut m, Vec3::new(cx + circle[i].x, y, circle[i].y), Vec3::Y * ny);
            }
            for i in 0..n as u32 {
                let j = (i + 1) % n as u32;
                m.indices.extend([base + 2 * i, base + 2 * j, base + 2 * j + 1, base + 2 * i, base + 2 * j + 1, base + 2 * i + 1]);
            }
        }
        let base = m.positions.len() as u32;
        for i in 0..=n {
            let p = circle[i % n];
            let nrm = -p.normalize().extend(0.0);
            let nrm = Vec3::new(nrm.x, 0.0, nrm.y);
            push(&mut m, Vec3::new(cx + p.x, 0.0, p.y), nrm);
            push(&mut m, Vec3::new(cx + p.x, thickness, p.y), nrm);
        }
        for i in 0..n as u32 {
            let (a, b, c, d) = (base + 2 * i, base + 2 * i + 1, base + 2 * i + 2, base + 2 * i + 3);
            m.indices.extend([a, c, d, a, d, b]);
        }
    }
    let lx = cells as f32 * hx;
    for (nrm, a, b) in [
        (Vec3::Z, Vec3::new(-lx, 0.0, hz), Vec3::new(lx, 0.0, hz)),
        (Vec3::NEG_Z, Vec3::new(lx, 0.0, -hz), Vec3::new(-lx, 0.0, -hz)),
        (Vec3::X, Vec3::new(lx, 0.0, hz), Vec3::new(lx, 0.0, -hz)),
        (Vec3::NEG_X, Vec3::new(-lx, 0.0, -hz), Vec3::new(-lx, 0.0, hz)),
    ] {
        let base = m.positions.len() as u32;
        for p in [a, b, b + Vec3::Y * thickness, a + Vec3::Y * thickness] {
            push(&mut m, p, nrm);
        }
        m.indices.extend([base, base + 1, base + 2, base, base + 2, base + 3]);
    }
    wind_to_normals(&mut m);
    m
}

fn print_material(scene: &mut Scene, color: Vec3, tex: Option<rrender_model::TextureId>) -> MaterialId {
    let mut m = Material { alpha_mode: AlphaMode::Mask(0.5), ..Material::plastic(color, 0.35) };
    m.base_color_texture = tex;
    scene.add_material(m)
}

struct Artwork {
    width: f32,
    y0: f32,
    y1: f32,
    rects: Vec<(Vec2, Vec2)>,
}

impl Artwork {
    fn new(width: f32, y0: f32, y1: f32) -> Self {
        Self { width, y0, y1, rects: Vec::new() }
    }

    fn rect(&mut self, min: Vec2, max: Vec2) {
        self.rects.push((min, max));
    }

    fn text(&mut self, s: &str, at: Vec2, size: f32) {
        let (w, t) = (0.55, 0.14);
        let segs: [(f32, f32, f32, f32); 7] = [
            (0.0, 1.0 - t, w, 1.0),
            (w - t, 0.5, w, 1.0),
            (w - t, 0.0, w, 0.5),
            (0.0, 0.0, w, t),
            (0.0, 0.0, t, 0.5),
            (0.0, 0.5, t, 1.0),
            (0.0, 0.5 - t * 0.5, w, 0.5 + t * 0.5),
        ];
        let mut x = at.x;
        for ch in s.chars() {
            let rects: Vec<(f32, f32, f32, f32)> = match ch {
                '0'..='9' => {
                    let mask = [0x3f, 0x06, 0x5b, 0x4f, 0x66, 0x6d, 0x7d, 0x07, 0x7f, 0x6f][ch as usize - '0' as usize];
                    (0..7).filter(|b| mask & (1 << b) != 0).map(|b| segs[b]).collect()
                }
                'm' => {
                    vec![(0.0, 0.0, t, 0.6), (w * 0.5 - t * 0.5, 0.0, w * 0.5 + t * 0.5, 0.6), (w - t, 0.0, w, 0.6), (0.0, 0.6 - t, w, 0.6)]
                }
                'L' => vec![segs[3], segs[4], segs[5]],
                'A' => vec![segs[0], segs[1], segs[2], segs[4], segs[5], segs[6]],
                '~' => vec![(0.0, 0.45, w * 0.5, 0.45 + t), (w * 0.5, 0.55, w, 0.55 + t)],
                _ => Vec::new(),
            };
            for (x0, y0, x1, y1) in rects {
                self.rects.push((Vec2::new(x, at.y) + Vec2::new(x0, y0) * size, Vec2::new(x, at.y) + Vec2::new(x1, y1) * size));
            }
            x += size * 0.8;
        }
    }

    fn texture_size(&self) -> (u32, u32) {
        let px = |m: f32| ((m / 0.00006) as u32).clamp(64, 2048);
        (px(self.width), px(self.y1 - self.y0))
    }

    fn texture(&self, w: u32, h: u32) -> Texture {
        let bins = 128usize;
        let span = self.y1 - self.y0;
        let mut buckets = vec![Vec::new(); bins];
        for (k, (min, max)) in self.rects.iter().enumerate() {
            let b0 = (((min.y - self.y0) / span * bins as f32).floor().max(0.0) as usize).min(bins - 1);
            let b1 = (((max.y - self.y0) / span * bins as f32).floor().max(0.0) as usize).min(bins - 1);
            for b in &mut buckets[b0..=b1] {
                b.push(k);
            }
        }
        texture(w, h, |u, v| {
            let p = Vec2::new(u * self.width, self.y1 - v * span);
            let b = (((p.y - self.y0) / span * bins as f32) as usize).min(bins - 1);
            let on = buckets[b].iter().any(|&k| {
                let (min, max) = self.rects[k];
                p.cmpge(min).all() && p.cmple(max).all()
            });
            [1.0, 1.0, 1.0, if on { 1.0 } else { 0.0 }]
        })
    }
}

fn beaker_art(v: &Vessel, numbers: &[u32], step: u32, capacity: &str) -> Artwork {
    let top = v.level(*numbers.last().unwrap() as f32);
    let r = v.outer[v.outer.len() / 2].x;
    let mut art = Artwork::new(r * 1.15, v.level(step as f32) - 0.004, top + 0.016);
    let mut ml = step;
    while ml <= *numbers.last().unwrap() {
        let y = v.level(ml as f32);
        let major = numbers.contains(&ml);
        let len = if major { 0.009 } else { 0.0055 };
        art.rect(Vec2::new(0.003, y - 0.0003), Vec2::new(0.003 + len, y + 0.0003));
        if major {
            art.text(&ml.to_string(), Vec2::new(0.0135, y - 0.0013), 0.0026);
        }
        ml += step;
    }
    art.text(capacity, Vec2::new(0.003, top + 0.006), 0.0045);
    art.text("mL", Vec2::new(0.003 + 0.0036 * capacity.len() as f32 + 0.001, top + 0.006), 0.003);
    let x0 = art.width - 0.015;
    art.rect(Vec2::new(x0, top - 0.025), Vec2::new(x0 + 0.012, top - 0.014));
    art
}

fn scribble(p: Vec2, seed: u32, lines: u32, max_len: f32, width: f32) -> f32 {
    let line = p.y.floor();
    if line < 0.0 || line >= lines as f32 {
        return 0.0;
    }
    let (y, li) = (p.y - line, line as i32);
    if hash(li, 11, seed) < 0.15 {
        return 0.0;
    }
    let end = max_len * (0.35 + 0.65 * hash(li, 7, seed));
    let x = p.x - 0.2 * hash(li, 3, seed);
    if x < 0.0 || x > end {
        return 0.0;
    }
    let cell = 1.7;
    let word = (x / cell).floor();
    let wx = x - word * cell;
    let wi = word as i32;
    if wx > 0.5 + 0.95 * hash(li, wi, seed) {
        return 0.0;
    }
    let ph = hash(li, wi + 100, seed) * TAU;
    let f = 15.0 + 6.0 * hash(li, wi + 200, seed);
    let amp = 0.17 * (0.75 + 0.25 * (wx * 5.0 + ph).sin());
    let base = 0.5 + 0.06 * (wx * 2.3 + ph).sin();
    let phase = wx * f + ph;
    let stroke = base + amp * phase.sin();
    let slope = amp * f * phase.cos();
    let d = (y - stroke).abs() / (1.0 + slope * slope).sqrt();
    let letter = (phase / TAU).floor() as i32;
    let up = hash(letter, li * 37 + wi, seed) > 0.7;
    let top = base + amp;
    let asc = up && phase.sin() > 0.0 && (y - top).abs() < 0.0 + 0.25 && y > top - 0.02 && (phase.cos()).abs() < width * 3.0;
    let c = ((width - d) / (width * 0.4)).clamp(0.0, 1.0);
    if asc { 1.0 } else { c }
}

fn residue_band(w: u32, h: u32, seed: u32) -> Texture {
    texture(w, h, |u, v| {
        let wob = 0.02 * (fbm2(Vec2::new(u * 12.0, 0.0), 3, seed) - 0.5);
        let line_y = 0.2 + wob;
        let line = (1.0 - ((v - line_y).abs() / 0.05)).max(0.0);
        let streak = fbm2(Vec2::new(u * 40.0, v * 3.0), 4, seed + 1);
        let streaks = if v > line_y && streak > 0.68 - 0.1 * (v - line_y) { 1.0 } else { 0.0 };
        let speck = if hash((u * 300.0) as i32, (v * 150.0) as i32, seed) > 0.985 { 1.0 } else { 0.0 };
        let a = if line > 0.3 || streaks > 0.0 || speck > 0.0 { 1.0 } else { 0.0 };
        [1.0, 1.0, 1.0, a]
    })
}

fn periodic_table(w: u32, h: u32) -> Texture {
    let cat = |row: usize, col: usize| -> u8 {
        match (row, col) {
            (0, 0) => 1,
            (0, 17) => 8,
            (0, _) => 0,
            (1 | 2, 2..=11) => 0,
            (_, 0) => 2,
            (_, 1) => 3,
            (_, 17) => 8,
            (_, 16) => 7,
            (r, c) if (12..=15).contains(&c) && c as i32 - 12 >= r as i32 - 2 => 6,
            (_, 2..=11) => 4,
            _ => 5,
        }
    };
    let colors = [
        Vec3::ZERO,
        Vec3::new(0.85, 0.85, 0.85),
        Vec3::new(0.95, 0.45, 0.4),
        Vec3::new(0.98, 0.72, 0.4),
        Vec3::new(0.98, 0.88, 0.55),
        Vec3::new(0.6, 0.82, 0.6),
        Vec3::new(0.55, 0.78, 0.92),
        Vec3::new(0.65, 0.9, 0.85),
        Vec3::new(0.78, 0.65, 0.92),
    ];
    texture(w, h, |u, v| {
        let bg = Vec3::new(0.95, 0.94, 0.9);
        let (x, y) = (u * 20.0 - 1.0, v * 13.0 - 1.6);
        let mut c = bg;
        if (-0.6..0.6).contains(&y) && (5.0..13.0).contains(&x) {
            c = Vec3::new(0.15, 0.2, 0.35);
        }
        let (col, row) = (x.floor(), y.floor());
        let (fx, fy) = (x - col, y - row);
        let cell = |cat: u8| {
            if cat == 0 || fx < 0.06 || fy < 0.06 {
                return None;
            }
            let mut k = colors[cat as usize];
            let sym = (0.25..0.65).contains(&fx) && (0.3..0.7).contains(&fy);
            let num = (0.15..0.35).contains(&fx) && (0.12..0.22).contains(&fy);
            if sym || num {
                k *= 0.15;
            }
            Some(k)
        };
        if (0.0..18.0).contains(&col) && (1.0..8.0).contains(&row) {
            if let Some(k) = cell(cat(row as usize - 1, col as usize)) {
                c = k;
            }
        } else if (3.0..17.0).contains(&col) && (8.5..10.5).contains(&y) {
            let (row, fy2) = ((y - 8.5).floor(), (y - 8.5).fract());
            let _ = row;
            if fx >= 0.06 && fy2 >= 0.06 {
                c = Vec3::new(0.95, 0.65, 0.75) * if (0.25..0.65).contains(&fx) && (0.3..0.7).contains(&fy2) { 0.15 } else { 1.0 };
            }
        }
        [c.x, c.y, c.z, 1.0]
    })
}

fn wall_tiles(w: u32, h: u32, origin: Vec2, size: Vec2) -> (Texture, Texture) {
    const TILE: f32 = 0.1;
    const GROUT: f32 = 0.0013;
    let at = |u: f32, v: f32| Vec2::new(origin.x + u * size.x, origin.y - v * size.y);
    let cell = |p: Vec2| {
        let q = Vec2::new(p.x / TILE, (p.y - 0.1) / TILE);
        let ij = q.floor();
        ((q - ij) * TILE, ij.x as i32, ij.y as i32)
    };
    let chip = |p: Vec2| {
        let corner = Vec2::new(-0.2, 0.2);
        let d = p - corner;
        let r = 0.009 * (0.6 + 0.8 * fbm2(Vec2::from_angle(d.to_angle()) * 3.0, 3, 17));
        (d.length() < r && d.x < 0.0 && d.y > 0.0) || (p - Vec2::new(0.47, 0.3)).length() < 0.0025
    };
    let crack = |p: Vec2| {
        if !(0.2..0.3).contains(&p.x) || !(0.1..0.2).contains(&p.y) {
            return false;
        }
        let t = (0.19 - p.y) / 0.09;
        let x = 0.205 + 0.07 * t + 0.004 * (fbm2(Vec2::new(t * 9.0, 0.0), 3, 23) - 0.5);
        (p.x - x).abs() < 0.00035 && (0.0..1.0).contains(&t)
    };
    let height = |p: Vec2| -> f32 {
        let (f, i, j) = cell(p);
        let e = f.x.min(TILE - f.x).min(f.y).min(TILE - f.y);
        if e < GROUT {
            return -0.0016 + 0.0002 * fbm2(p * 900.0, 2, 4);
        }
        let bevel = ((e - GROUT) / 0.0025).min(1.0);
        let tilt = Vec2::new(hash(i, j, 5) - 0.5, hash(i, j, 6) - 0.5) * 0.014;
        let mut z = -0.0014 * (1.0 - bevel).powi(2) + tilt.dot(f - Vec2::splat(TILE * 0.5)) + 0.00003 * fbm2(p * 250.0, 2, 3);
        if chip(p) {
            z -= 0.0011;
        }
        if crack(p) {
            z -= 0.0003;
        }
        z
    };
    let near_bench = |p: Vec2, d: f32| (-(p.y - 0.1) / d).exp();
    let color = texture(w, h, |u, v| {
        let p = at(u, v);
        let (f, i, j) = cell(p);
        let e = f.x.min(TILE - f.x).min(f.y).min(TILE - f.y);
        let c = if e < GROUT {
            let g = 0.6 * (1.0 - 0.5 * near_bench(p, 0.06)) * (0.85 + 0.3 * fbm2(p * 120.0, 3, 8));
            Vec3::new(g, g * 0.98, g * 0.93)
        } else if chip(p) {
            Vec3::new(0.7, 0.66, 0.58) * (0.85 + 0.2 * fbm2(p * 2000.0, 2, 1))
        } else if crack(p) {
            Vec3::new(0.36, 0.34, 0.31)
        } else {
            let tone = 0.885 + 0.045 * hash(i, j, 9) + 0.02 * (fbm2(p * 9.0, 3, 5) - 0.5);
            let mut c = Vec3::new(tone, tone, tone * 0.985) * (1.0 - 0.1 * near_bench(p, 0.04));
            let s = (p / 0.006).floor();
            let k = hash(s.x as i32, s.y as i32, 31);
            if k > 0.94 && p.y < 0.24 {
                let dot = (p - (s + Vec2::splat(0.5)) * 0.006).length() < 0.0008 + 0.0015 * hash(s.x as i32, s.y as i32, 32);
                if dot {
                    let tint = if k > 0.975 { Vec3::new(0.55, 0.62, 0.75) } else { Vec3::new(0.7, 0.58, 0.45) };
                    c = c.lerp(tint, 0.5);
                }
            }
            for x0 in [-0.075f32, 0.075] {
                let r = (p - Vec2::new(-0.085 + x0 * 0.6, 0.39)).abs();
                if r.x < 0.022 && r.y < 0.008 && fbm2(p * 300.0, 3, 41) > 0.42 {
                    c = c.lerp(Vec3::new(0.78, 0.74, 0.6), 0.75);
                }
            }
            c
        };
        [c.x, c.y, c.z, 1.0]
    });
    let rows: Vec<u32> = (0..h).collect();
    let heights = rrender_model::par_map(&rows, |&y| {
        (0..w).map(|x| height(at((x as f32 + 0.5) / w as f32, (y as f32 + 0.5) / h as f32))).collect::<Vec<f32>>()
    })
    .concat();
    let (sx, sy) = (size.x / w as f32, size.y / h as f32);
    let hgt = |x: i64, y: i64| heights[(y.clamp(0, h as i64 - 1) * w as i64 + x.clamp(0, w as i64 - 1)) as usize];
    let normals = texture(w, h, |u, v| {
        let (x, y) = ((u * w as f32) as i64, (v * h as f32) as i64);
        let dx = (hgt(x + 1, y) - hgt(x - 1, y)) / (2.0 * sx);
        let dy = (hgt(x, y - 1) - hgt(x, y + 1)) / (2.0 * sy);
        normal_texel(Vec3::new(-dx, -dy, 1.0))
    });
    (color, normals)
}

struct Lettering {
    segments: Vec<(Vec2, Vec2, f32)>,
    grid: Option<(Vec2, f32, usize, Vec<Vec<u32>>)>,
}

impl Lettering {
    fn new() -> Self {
        Self { segments: Vec::new(), grid: None }
    }

    fn index(&mut self, cell: f32) {
        if self.segments.is_empty() {
            return;
        }
        let pad = self.segments.iter().map(|s| s.2).fold(0.0, f32::max);
        let lo = self.segments.iter().fold(Vec2::splat(f32::INFINITY), |m, s| m.min(s.0).min(s.1)) - Vec2::splat(pad + cell);
        let hi = self.segments.iter().fold(Vec2::splat(f32::NEG_INFINITY), |m, s| m.max(s.0).max(s.1)) + Vec2::splat(pad + cell);
        let (nx, ny) = (((hi.x - lo.x) / cell).ceil() as usize, ((hi.y - lo.y) / cell).ceil() as usize);
        let mut cells = vec![Vec::new(); nx * ny];
        for (k, &(a, b, w)) in self.segments.iter().enumerate() {
            let (smin, smax) = (a.min(b) - Vec2::splat(w), a.max(b) + Vec2::splat(w));
            let (i0, j0) = (((smin.x - lo.x) / cell) as usize, ((smin.y - lo.y) / cell) as usize);
            let (i1, j1) = (((smax.x - lo.x) / cell) as usize, ((smax.y - lo.y) / cell) as usize);
            for j in j0..=j1.min(ny - 1) {
                for i in i0..=i1.min(nx - 1) {
                    cells[j * nx + i].push(k as u32);
                }
            }
        }
        self.grid = Some((lo, cell, nx, cells));
    }

    #[allow(clippy::too_many_arguments)]
    fn text(&mut self, s: &str, at: Vec2, size: f32, width: f32, angle: f32, jitter: f32, seed: u32) -> f32 {
        let rot = Vec2::from_angle(angle);
        let mut x = 0.0;
        let mut prev_letter = false;
        for (k, ch) in s.chars().enumerate() {
            let k = k as i32;
            let j = |n: i32| (hash(k, n, seed) - 0.5) * jitter;
            let (scale, drop) = if ch.is_ascii_digit() && prev_letter {
                (0.6, -0.22)
            } else if ch.is_lowercase() {
                (0.72, 0.0)
            } else {
                (1.0, 0.0)
            };
            prev_letter = ch.is_alphabetic() || (prev_letter && ch.is_ascii_digit());
            let sz = size * scale * (1.0 + j(1) * 0.6);
            if ch == ' ' {
                x += size * 0.5;
                continue;
            }
            let slant = 0.12 * jitter.min(1.0) + j(2) * 0.4;
            let base = Vec2::new(x + j(3) * size * 0.3, (drop + j(4) * 0.3) * size);
            for (n, stroke) in lettering::strokes(ch.to_ascii_uppercase()).iter().enumerate() {
                let pts: Vec<Vec2> = stroke
                    .iter()
                    .enumerate()
                    .map(|(m, &(gx, gy))| {
                        let wob =
                            Vec2::new(hash(k * 31 + n as i32, m as i32, seed + 1) - 0.5, hash(k * 31 + n as i32, m as i32, seed + 2) - 0.5)
                                * jitter
                                * 0.12;
                        let q = base + (Vec2::new(gx + gy * slant, gy) + wob) * sz;
                        at + rot.rotate(q)
                    })
                    .collect();
                for w in pts.windows(2) {
                    self.segments.push((w[0], w[1], width * (1.0 + j(5) * 0.5)));
                }
            }
            x += sz * 0.78;
        }
        x
    }

    fn coverage(&self, p: Vec2, soft: f32) -> f32 {
        let mut best = 0.0f32;
        let all: Vec<u32>;
        let ids: &[u32] = match &self.grid {
            Some((lo, cell, nx, cells)) => {
                let q = (p - *lo) / *cell;
                if q.x < 0.0 || q.y < 0.0 || q.x as usize >= *nx || q.y as usize >= cells.len() / nx {
                    return 0.0;
                }
                &cells[q.y as usize * nx + q.x as usize]
            }
            None => {
                all = (0..self.segments.len() as u32).collect();
                &all
            }
        };
        for &(a, b, w) in ids.iter().map(|&k| &self.segments[k as usize]) {
            let ab = b - a;
            let t = ((p - a).dot(ab) / ab.length_squared().max(1e-12)).clamp(0.0, 1.0);
            let d = p.distance(a + ab * t);
            best = best.max(((w * 0.5 - d) / soft + 0.5).clamp(0.0, 1.0));
            if best >= 1.0 {
                break;
            }
        }
        best
    }
}

fn label_texture(w: u32, h: u32, size: Vec2, lines: &[&str], tape: Vec3, ink: Vec3, seed: u32) -> Texture {
    let mut l = Lettering::new();
    let n = lines.len().max(1) as f32;
    let longest = lines.iter().map(|l| l.chars().count()).max().unwrap_or(1) as f32;
    let cap = (size.y * 0.62 / n).min(size.y * 0.42).min(size.x * 0.8 / (0.8 * longest));
    let tilt = (hash(1, 2, seed) - 0.5) * 0.12;
    for (i, line) in lines.iter().enumerate() {
        let y = size.y * (1.0 - (i as f32 + 0.82) / n) + cap * 0.1;
        l.text(line, Vec2::new(size.x * 0.1, y.max(cap * 0.15)), cap, cap * 0.16, tilt, 0.6, seed + i as u32 * 7);
    }
    let soft = size.x / w as f32;
    texture(w, h, |u, v| {
        let torn = 0.02 + 0.03 * hash((v * 30.0) as i32, 0, seed);
        let torn_r = 0.02 + 0.03 * hash((v * 30.0) as i32, 1, seed);
        let alpha = if u < torn || u > 1.0 - torn_r { 0.0 } else { 1.0 };
        let fiber = fbm2(Vec2::new(u * 60.0, v * 20.0), 3, seed);
        let mut c = tape * (0.93 + 0.1 * fiber);
        let p = Vec2::new(u * size.x, (1.0 - v) * size.y);
        c = c.lerp(ink, l.coverage(p, soft) * 0.92);
        [c.x, c.y, c.z, alpha]
    })
}

fn sop_texture(w: u32, h: u32) -> Texture {
    let size = Vec2::new(0.148, 0.21);
    let mut print = Lettering::new();
    print.text("SOP 14 TITRATION", Vec2::new(0.012, 0.19), 0.0058, 0.0011, 0.0, 0.0, 1);
    print.text("REV 3", Vec2::new(0.112, 0.19), 0.003, 0.0005, 0.0, 0.0, 2);
    for (k, line) in ["1.", "2.", "3.", "4.", "5.", "6.", "7."].iter().enumerate() {
        print.text(line, Vec2::new(0.012, 0.168 - k as f32 * 0.012), 0.0026, 0.0005, 0.0, 0.0, 3);
    }
    let mut hand = Lettering::new();
    hand.text("LR 12/10", Vec2::new(0.085, 0.012), 0.005, 0.0007, 0.06, 0.8, 9);
    hand.text("CHECK PH!", Vec2::new(0.07, 0.112), 0.004, 0.0006, -0.08, 0.8, 11);
    texture(w, h, |u, v| {
        let p = Vec2::new(u * size.x, (1.0 - v) * size.y);
        let mut c = Vec3::new(0.93, 0.93, 0.9);
        let row = ((0.168 + 0.0045 - p.y) / 0.004).floor();
        if (0.0..21.0).contains(&row) && p.x > 0.02 && p.x < 0.135 {
            let ry = 0.168 + 0.0045 - (row + 0.5) * 0.004;
            let word = (p.x / 0.009).floor();
            let len = 0.005 + 0.0035 * hash(row as i32, word as i32, 4);
            let end = 0.135 - 0.04 * hash(row as i32, 0, 5);
            if (p.y - ry).abs() < 0.0007 && p.x - word * 0.009 < len && p.x < end && row as i32 % 3 != 2 {
                c = Vec3::splat(0.35);
            }
        }
        let b = (p - Vec2::new(0.074, 0.052)).abs();
        if b.x < 0.062 && b.y < 0.016 && (b.x > 0.0595 || b.y > 0.0135) {
            c = Vec3::new(0.75, 0.1, 0.08);
        }
        let ink = print.coverage(p, size.x / w as f32);
        c = c.lerp(Vec3::splat(0.08), ink);
        let pen = hand.coverage(p, size.x / w as f32);
        c = c.lerp(Vec3::new(0.05, 0.12, 0.45), pen);
        [c.x, c.y, c.z, 1.0]
    })
}

fn reagent_label(w: u32, h: u32, size: Vec2, name: &[&str], formula: &str, band: Vec3) -> Texture {
    let mut l = Lettering::new();
    let cap = size.y * 0.1;
    for (i, line) in name.iter().enumerate() {
        l.text(line, Vec2::new(size.x * 0.06, size.y * (0.58 - 0.13 * i as f32)), cap, cap * 0.15, 0.0, 0.0, 1);
    }
    l.text(formula, Vec2::new(size.x * 0.06, size.y * 0.2), cap * 0.85, cap * 0.12, 0.0, 0.0, 2);
    l.text("500 G", Vec2::new(size.x * 0.06, size.y * 0.07), cap * 0.6, cap * 0.1, 0.0, 0.0, 3);
    let diamond = Vec2::new(size.x * 0.78, size.y * 0.38);
    let dr = size.y * 0.2;
    let mut mark = Lettering::new();
    mark.text("!", diamond - Vec2::new(dr * 0.12, dr * 0.42), dr * 0.85, dr * 0.16, 0.0, 0.0, 4);
    texture(w, h, |u, v| {
        let p = Vec2::new(u * size.x, (1.0 - v) * size.y);
        let mut c = Vec3::new(0.92, 0.91, 0.87);
        if p.y > size.y * 0.8 {
            c = band;
        }
        if (p.y - size.y * 0.76).abs() < size.y * 0.012 {
            c = Vec3::splat(0.1);
        }
        if p.x > size.x * 0.5
            && p.x < size.x * 0.66
            && p.y < size.y * 0.16
            && p.y > size.y * 0.04
            && hash((p.x / size.x * 300.0) as i32, 0, 6) > 0.5
        {
            c = Vec3::splat(0.05);
        }
        let d = (p - diamond).abs();
        let m = d.x + d.y;
        if m < dr {
            c = if m > dr * 0.84 { Vec3::new(0.85, 0.05, 0.04) } else { Vec3::splat(0.97) };
        }
        let soft = size.x / w as f32;
        c = c.lerp(Vec3::splat(0.05), l.coverage(p, soft).max(mark.coverage(p, soft)));
        let scuff = fbm2(p * 260.0, 3, 7);
        if scuff > 0.66 {
            c = c.lerp(Vec3::new(0.8, 0.78, 0.72), 0.5);
        }
        let run_x = size.x * 0.33 + 0.002 * (p.y * 300.0).sin();
        if (p.x - run_x).abs() < 0.0012 * (0.4 + p.y / size.y) && p.y > size.y * 0.25 {
            c = c.lerp(Vec3::new(0.35, 0.08, 0.3), 0.7);
        }
        c *= 0.92 + 0.08 * fbm2(p * 40.0, 2, 8);
        [c.x, c.y, c.z, 1.0]
    })
}

fn tiles(size: u32, n: u32) -> Texture {
    texture(size, size, |u, v| {
        let (cu, cv) = (u * n as f32, v * n as f32);
        let (fu, fv) = (cu.fract(), cv.fract());
        let grout = 0.025;
        if fu < grout || fv < grout || fu > 1.0 - grout || fv > 1.0 - grout {
            let g = 0.62 + 0.06 * fbm2(Vec2::new(u, v) * 80.0, 2, 4);
            return [g, g, g * 0.97, 1.0];
        }
        let tone = 0.9 + 0.035 * hash(cu as i32, cv as i32, 9) + 0.015 * fbm2(Vec2::new(u, v) * 30.0, 3, 5);
        [tone, tone, tone * 0.985, 1.0]
    })
}

fn tile_height(u: f32, v: f32, n: u32) -> f32 {
    let (fu, fv) = ((u * n as f32).rem_euclid(1.0), (v * n as f32).rem_euclid(1.0));
    let e = fu.min(1.0 - fu).min(fv).min(1.0 - fv);
    let edge = ((e - 0.02) / 0.03).clamp(0.0, 1.0);
    0.004 * (1.0 - (1.0 - edge).powi(2)) + 0.0002 * fbm2(Vec2::new(u, v) * 40.0, 2, 3)
}

fn lying(at: Vec2, yaw: f32, r0: f32, r1: f32, len: f32) -> Affine3A {
    let tilt = ((r1 - r0) / len).asin();
    let rot = Quat::from_rotation_y(yaw) * Quat::from_rotation_z(-FRAC_PI_2 + tilt);
    Affine3A::from_rotation_translation(rot, Vec3::new(at.x, r0 + 0.0001, at.y))
}

fn shell(outer: &[Vec2], t: f32) -> Vec<Vec2> {
    let inner = offset(outer, -t);
    let mut p = outer.to_vec();
    let (o, i) = (*outer.last().unwrap(), *inner.last().unwrap());
    let c = (o + i) * 0.5;
    let a0 = (o - c).to_angle();
    let rim = arc(c, o.distance(i) * 0.5, a0, a0 + PI, 6);
    p.extend(&rim[1..rim.len() - 1]);
    p.extend(inner.iter().rev());
    let (o, i) = (outer[0], inner[0]);
    let c = (o + i) * 0.5;
    let a0 = (i - c).to_angle();
    let rim = arc(c, o.distance(i) * 0.5, a0, a0 + PI, 6);
    p.extend(&rim[1..]);
    p
}

fn puddle(radius: f32, height: f32, seed: u32, freq: f32, amp: f32) -> Mesh {
    let (rings, seg) = (14u32, 72u32);
    let lift = 0.00006;
    let outline = |a: f32| {
        let p = Vec2::from_angle(a) * freq;
        radius * (1.0 - amp * 0.5 + amp * fbm2(p + Vec2::splat(seed as f32 * 3.1), 3, seed))
    };
    let mut positions = Vec::new();
    let mut indices = Vec::new();
    for top in [true, false] {
        let base = positions.len() as u32;
        for i in 0..=rings {
            let rho = i as f32 / rings as f32;
            let y = if top { lift + height * (1.0 - rho.powi(3)).max(0.0).sqrt() } else { lift };
            for s in 0..seg {
                let a = TAU * s as f32 / seg as f32;
                let r = outline(a) * rho;
                positions.push(Vec3::new(1.15 * r * a.cos(), y, -0.9 * r * a.sin()));
            }
        }
        for i in 0..rings {
            for s in 0..seg {
                let j = (s + 1) % seg;
                let (a, b, c, d) = (base + i * seg + s, base + i * seg + j, base + (i + 1) * seg + s, base + (i + 1) * seg + j);
                indices.extend([a, d, b, a, c, d]);
            }
        }
    }
    let top_count = (rings + 1) * seg;
    for t in indices.as_chunks_mut::<3>().0 {
        let [p0, p1, p2] = t.map(|i| positions[i as usize]);
        let want = if t[0] < top_count { 1.0 } else { -1.0 };
        if (p1 - p0).cross(p2 - p0).y * want < 0.0 {
            t.swap(1, 2);
        }
    }
    Mesh::new(positions, indices)
}

fn glove_sdf(p: Vec2) -> f32 {
    let smin = |a: f32, b: f32, k: f32| {
        let h = (0.5 + 0.5 * (b - a) / k).clamp(0.0, 1.0);
        b + (a - b) * h - k * h * (1.0 - h)
    };
    let mut d = sdf::round_box(p, Vec2::ZERO, Vec2::new(0.041, 0.05), 0.018);
    d = smin(d, sdf::round_box(p, Vec2::new(0.003, 0.085), Vec2::new(0.047, 0.045), 0.01), 0.01);
    for (x, len, ang, r) in
        [(-0.029f32, 0.058, -0.2f32, 0.0092), (-0.01, 0.072, -0.05, 0.0098), (0.01, 0.07, 0.08, 0.0098), (0.029, 0.062, 0.22, 0.0094)]
    {
        let a = Vec2::new(x, -0.035);
        let b = a + Vec2::new(ang.sin(), -ang.cos()) * len;
        d = smin(d, sdf::capsule(p, a, b, r), 0.006);
    }
    let a = Vec2::new(-0.035, 0.012);
    smin(d, sdf::capsule(p, a, a + Vec2::new(-0.042, -0.03), 0.011), 0.008)
}

fn notebook_texture(tw: u32, th: u32, w: f32, d: f32) -> Texture {
    let mut ink = Lettering::new();
    let (s, wd) = (0.0042, 0.00055);
    let line = |ink: &mut Lettering, text: &str, x: f32, y: f32, size: f32, seed: u32| {
        ink.text(text, Vec2::new(x, y), size, wd, 0.01 * ((seed % 5) as f32 - 2.0), 0.9, seed)
    };
    line(&mut ink, "12/10/26", 0.098, 0.088, s * 0.9, 1);
    let head = line(&mut ink, "CUSO4 STD", 0.014, 0.079, s * 1.15, 2);
    ink.segments.push((Vec2::new(0.013, 0.0775), Vec2::new(0.014 + head, 0.0772), wd));
    line(&mut ink, "CuSO4 5H2O 12.48 g", 0.014, 0.068, s, 3);
    line(&mut ink, "-> 100 mL H2O", 0.02, 0.059, s, 4);
    let cross = line(&mut ink, "12.84 g", 0.02, 0.05, s, 5);
    ink.segments.push((Vec2::new(0.018, 0.0517), Vec2::new(0.022 + cross, 0.0522), wd * 1.3));
    line(&mut ink, "0.500 M", 0.07, 0.05, s, 6);
    let (tx, ty) = (0.016, 0.042);
    for (k, row) in [["T/C", "A", "PH"], ["20", "0.412", "4.1"], ["25", "0.405", "4.2"], ["30", "0.398", "4.0"]].iter().enumerate() {
        for (j, cell) in row.iter().enumerate() {
            line(&mut ink, cell, tx + 0.002 + j as f32 * 0.03, ty - 0.0065 * (k as f32 + 1.0), s * 0.85, 10 + (k * 3 + j) as u32);
        }
    }
    ink.segments.push((Vec2::new(tx, ty - 0.0072), Vec2::new(tx + 0.088, ty - 0.0069), wd));
    ink.segments.push((Vec2::new(tx + 0.028, ty - 0.001), Vec2::new(tx + 0.0282, ty - 0.027), wd));
    line(&mut ink, "OK LR", 0.075, 0.004, s, 30);
    ink.index(0.006);
    let soft = w / tw as f32;
    texture(tw, th, |u, v| {
        let (x, z) = ((u - 0.5) * w, (v - 0.5) * d);
        let grid = 0.005;
        let (gx, gz) = ((x / grid).rem_euclid(1.0), (z / grid).rem_euclid(1.0));
        let mut c = if gx < 0.06 || gz < 0.06 { Vec3::new(0.64, 0.75, 0.84) } else { Vec3::new(0.9, 0.89, 0.85) };
        if x.abs() < 0.004 {
            c *= 0.8;
        }
        let ring = (Vec2::new(x, z) - Vec2::new(0.115, 0.045)).length();
        if (ring - 0.028).abs() < 0.0007 + 0.0007 * fbm2(Vec2::new(x, z) * 400.0, 2, 3) && fbm2(Vec2::new(x, z) * 60.0, 2, 4) > 0.35 {
            c = c.lerp(Vec3::new(0.6, 0.45, 0.3), 0.5);
        }
        let pen = if x > 0.0 {
            ink.coverage(Vec2::new(x, -z), soft)
        } else {
            let (px, pz) = (x.abs() - 0.015, z + d * 0.5 - 0.02);
            if px > 0.0 && pz > 0.0 && px < w * 0.5 - 0.03 { scribble(Vec2::new(px / 0.006, pz / 0.0075), 3, 22, 18.0, 0.07) } else { 0.0 }
        };
        c = c.lerp(Vec3::new(0.05, 0.1, 0.42), pen);
        [c.x, c.y, c.z, 1.0]
    })
}

fn ring_texture(size: u32, seed: u32) -> Texture {
    texture(size, size, |u, v| {
        let p = Vec2::new(u - 0.5, v - 0.5) * 2.0;
        let (r, a) = (p.length(), p.to_angle());
        let wob = 0.04 * (fbm2(Vec2::from_angle(a) * 2.0 + Vec2::splat(5.0), 3, seed) - 0.5);
        let ring = (r - 0.8 - wob).abs() < 0.012 + 0.02 * fbm2(Vec2::from_angle(a) * 6.0, 2, seed + 1);
        let fill = r < 0.8 + wob && fbm2(p * 9.0, 4, seed + 2) > 0.66;
        [1.0, 1.0, 1.0, if ring || fill { 1.0 } else { 0.0 }]
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn builds_within_budget_without_assets() {
        let t = std::time::Instant::now();
        let (scene, _) = build(Path::new("/nonexistent"), 320, 180).unwrap();
        let tris: usize = scene.meshes().map(|m| m.triangle_count()).sum();
        println!("lab: {tris} unique triangles, {} instances, built in {:.2} s", scene.instances().len(), t.elapsed().as_secs_f32());
        assert!(tris < 3_000_000);
        assert!(scene.textures().iter().all(|t| t.width <= 2048 && t.height <= 2048));
    }

    #[test]
    fn nothing_interpenetrates() {
        let lab = build_lab(Path::new("/nonexistent")).unwrap();
        let fp = &lab.footprints;
        let mut clashes = std::collections::BTreeSet::new();
        let step = 0.0015;
        let (nx, nz) = ((1.6 / step) as i32, (0.8 / step) as i32);
        for i in 0..nx {
            for j in 0..nz {
                let p = Vec2::new(-0.8 + i as f32 * step, WALL_Z - 0.04 + j as f32 * step);
                let inside: Vec<&Footprint> = fp.iter().filter(|f| f.shape.sdf(p) < -0.0004).collect();
                if inside.is_empty() {
                    continue;
                }
                if p.y < WALL_Z + 0.0165 || p.y > 0.26 || p.x.abs() > 0.8 {
                    clashes.insert(format!("{} off the bench", inside[0].name));
                }
                for layer in [0, 1] {
                    let here: Vec<&&Footprint> = inside.iter().filter(|f| f.layer == layer).collect();
                    for a in 0..here.len() {
                        for b in a + 1..here.len() {
                            let pair = [here[a].name.as_str(), here[b].name.as_str()];
                            let allowed = (pair.contains(&"notebook") || pair.contains(&"glove")) && pair.contains(&"bench paper");
                            if here[a].name != here[b].name && !allowed {
                                clashes.insert(format!("{} / {} at {p:?}", here[a].name, here[b].name));
                            }
                        }
                    }
                }
                if inside.iter().any(|f| f.layer == 1) && !fp.iter().any(|f| f.support && f.shape.sdf(p) < 0.0) {
                    clashes.insert(format!("{} not supported", inside.iter().find(|f| f.layer == 1).unwrap().name));
                }
            }
        }
        let mut seen = std::collections::BTreeSet::new();
        let report: Vec<_> = clashes.into_iter().filter(|c| seen.insert(c.split(" at ").next().unwrap().to_string())).collect();
        assert!(report.is_empty(), "{}", report.join("\n"));
    }
}
