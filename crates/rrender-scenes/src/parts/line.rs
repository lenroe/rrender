use std::f32::consts::{FRAC_PI_2, FRAC_PI_4, PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender::Result;
use rrender::scene::{MaterialId, Scene};
use rrender_model::{Material, Mesh, Rng};

use super::containers::Supplies;
use super::factory::Shop;
use super::feet::Foot;
use super::fixtures::{WorkLight, annulus};
use super::images::{normal_map, texture};
use super::materials::{Grain, brushed, industrial};
use super::mesh::lathe;
use super::noise::{pfbm, smooth};
use super::place::{Boxes, at, on_wall};
use super::shapes::{At, disc};

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Surface {
    Belt,
    Modular,
    Slats,
}

#[derive(Clone, Copy, Debug)]
pub struct LineLook {
    pub belt: MaterialId,
    pub frame: MaterialId,
    pub alu: MaterialId,
    pub steel: MaterialId,
    pub strip: MaterialId,
    pub sheet: MaterialId,
    pub motor: MaterialId,
}

impl LineLook {
    pub fn new(scene: &mut Scene, kit: &mut Supplies, surface: Surface, rng: &mut Rng) -> Result<Self> {
        let belt = belt_material(scene, surface, rng)?;
        let frame = match rng.f32() {
            u if u < 0.45 => Material::metal(Vec3::splat(rng.range(&(0.72..0.86))), rng.range(&(0.3..0.45))),
            u if u < 0.75 => brushed(Vec3::splat(rng.range(&(0.6..0.72))), rng.range(&(0.2..0.35)), Grain::U),
            _ => industrial(rng),
        };
        let alu = if rng.chance(0.75) {
            Material::metal(Vec3::splat(rng.range(&(0.72..0.86))), rng.range(&(0.28..0.45)))
        } else {
            Material::plastic(Vec3::splat(0.035), 0.4)
        };
        let strip = *rng.choose(&[
            Vec3::splat(0.75),
            Vec3::new(0.04, 0.25, 0.1),
            Vec3::splat(0.03),
            Vec3::new(0.05, 0.15, 0.45),
            Vec3::new(0.7, 0.68, 0.6),
        ]);
        let motor = *rng.choose(&[
            Vec3::new(0.3, 0.36, 0.4),
            Vec3::new(0.25, 0.32, 0.26),
            Vec3::splat(0.5),
            Vec3::new(0.03, 0.12, 0.38),
            Vec3::splat(0.04),
        ]);
        let mut worn = |m: Material, rng: &mut Rng| -> Result<MaterialId> {
            let id = scene.add_material(m);
            kit.worn(scene, id, rng)?;
            Ok(id)
        };
        Ok(Self {
            belt: worn(belt, rng)?,
            frame: worn(frame, rng)?,
            alu: worn(alu, rng)?,
            steel: worn(Material::metal(Vec3::splat(rng.range(&(0.62..0.75))), rng.range(&(0.15..0.3))), rng)?,
            strip: worn(Material::plastic(strip, rng.range(&(0.3..0.5))), rng)?,
            sheet: worn(brushed(Vec3::splat(rng.range(&(0.6..0.72))), rng.range(&(0.15..0.3)), Grain::U), rng)?,
            motor: worn(Material::plastic(motor * rng.range(&(0.9..1.1)), rng.range(&(0.3..0.5))), rng)?,
        })
    }
}

fn belt_material(scene: &mut Scene, surface: Surface, rng: &mut Rng) -> Result<Material> {
    let seed = rng.below(1000) as u32;
    Ok(match surface {
        Surface::Belt => {
            let color = *rng.choose(&[
                Vec3::new(0.04, 0.2, 0.08),
                Vec3::new(0.06, 0.24, 0.12),
                Vec3::splat(0.025),
                Vec3::splat(0.12),
                Vec3::new(0.72, 0.73, 0.7),
                Vec3::new(0.12, 0.32, 0.55),
            ]) * rng.range(&(0.85..1.15));
            let grain = scene.add_texture(normal_map(64, 64, 0.04, move |u, v| pfbm(Vec2::new(u, v), [16, 16], 2, seed)))?;
            Material {
                normal_texture: Some(grain),
                normal_scale: rng.range(&(0.2..0.8)),
                uv_scale: Vec2::splat(1.0 / 0.02),
                ..Material::plastic(color, rng.range(&(0.35..0.8)))
            }
        }
        Surface::Modular => {
            let color = *rng.choose(&[
                Vec3::splat(0.75),
                Vec3::new(0.06, 0.18, 0.45),
                Vec3::splat(0.35),
                Vec3::splat(0.04),
                Vec3::new(0.62, 0.6, 0.52),
            ]);
            let pitch = *rng.choose(&[0.0254, 0.0381, 0.0508]);
            let brick = rng.range(&(0.1..0.16));
            let holes = rng.chance(0.5);
            let height = move |u: f32, v: f32| {
                let row = (u * 2.0).floor();
                let along = (u * 2.0).fract();
                let across = (v + 0.5 * row).fract();
                let hinge = smooth(0.0, 0.06, along.min(1.0 - along));
                let joint = smooth(0.0, 0.012, across.min(1.0 - across));
                let hole = if holes {
                    let d = Vec2::new((along - 0.5) * pitch, ((across * 6.0).fract() - 0.5) * brick / 6.0);
                    smooth(0.003, 0.0045, d.length())
                } else {
                    1.0
                };
                hinge.min(joint).min(hole)
            };
            let base = scene.add_texture(texture(128, 128, move |u, v| {
                let h = height(u, v);
                let c = 0.45 + 0.55 * h * (0.94 + 0.06 * pfbm(Vec2::new(u, v), [4, 4], 2, seed));
                [c, c, c, 1.0]
            }))?;
            let normal = scene.add_texture(normal_map(128, 128, 0.03, height))?;
            Material {
                base_color_texture: Some(base),
                normal_texture: Some(normal),
                uv_scale: Vec2::new(1.0 / (2.0 * pitch), 1.0 / brick),
                ..Material::plastic(color, rng.range(&(0.35..0.6)))
            }
        }
        Surface::Slats => {
            if rng.chance(0.55) {
                brushed(Vec3::splat(rng.range(&(0.6..0.72))), rng.range(&(0.2..0.4)), Grain::U)
            } else {
                let c = *rng.choose(&[Vec3::splat(0.4), Vec3::new(0.05, 0.15, 0.4), Vec3::splat(0.75), Vec3::new(0.65, 0.6, 0.5)]);
                Material::plastic(c, rng.range(&(0.3..0.5)))
            }
        }
    })
}

fn unweld(mesh: &Mesh) -> Mesh {
    let positions: Vec<Vec3> = mesh.indices.iter().map(|&i| mesh.positions[i as usize]).collect();
    let uvs = mesh.indices.iter().map(|&i| mesh.uvs[i as usize]).collect();
    let n = positions.len() as u32;
    Mesh::new(positions, (0..n).collect()).with_uvs(uvs)
}

pub struct Conveyor {
    pub boxes: Boxes,
    pub outer: f32,
    pub drive: Affine3A,
    pub drive_yaw: f32,
    pub frame: (f32, f32),
}

pub const DRIVE_HALF: Vec2 = Vec2::new(0.17, 0.11);
pub const DRIVE_OUT: f32 = 0.16;

#[allow(clippy::too_many_arguments)]
pub fn conveyor(
    a: &mut At,
    look: &LineLook,
    shop: &Shop,
    supplies: &Supplies,
    surface: Surface,
    len: f32,
    width: f32,
    height: f32,
    head_drive: bool,
    rng: &mut Rng,
) -> Conveyor {
    let hw = width * 0.5;
    let (x0, x1) = (-len * 0.5, len * 0.5);
    let r = rng.range(&(0.03..0.055));
    let roll = Affine3A::from_rotation_x(FRAC_PI_2);
    match surface {
        Surface::Belt | Surface::Modular => {
            let t = if surface == Surface::Modular { rng.range(&(0.008..0.014)) } else { rng.range(&(0.002..0.005)) };
            a.block(look.belt, Vec3::new(x0, -t, -hw), Vec3::new(x1, 0.0, hw));
            a.block(look.belt, Vec3::new(x0, -2.0 * r, -hw), Vec3::new(x1, -2.0 * r + t, hw));
            for x in [x0, x1] {
                a.mesh(look.belt, &Mesh::cylinder(r, width, 32), at(Vec3::new(x, -r, 0.0)) * roll);
            }
        }
        Surface::Slats => {
            let pitch = rng.range(&(0.04..0.1));
            let gap = rng.range(&(0.002..0.005));
            let t = rng.range(&(0.005..0.009));
            let n = (len / pitch).floor() as usize;
            let start = -(n as f32) * pitch * 0.5;
            for k in 0..n {
                let xa = start + k as f32 * pitch;
                a.block(look.belt, Vec3::new(xa + gap * 0.5, -t, -hw), Vec3::new(xa + pitch - gap * 0.5, 0.0, hw));
            }
            a.block(shop.dark, Vec3::new(x0, -t - 0.03, -hw + 0.01), Vec3::new(x1, -t - 0.02, hw - 0.01));
            for x in [x0 + r, x1 - r] {
                a.mesh(shop.dark, &Mesh::cylinder(r, width - 0.02, 20), at(Vec3::new(x, -r - t, 0.0)) * roll);
            }
            a.block(look.belt, Vec3::new(x0 + r, -2.0 * r - t - 0.01, -hw), Vec3::new(x1 - r, -2.0 * r - 0.01, hw));
        }
    }
    let fh = (2.0 * r + rng.range(&(0.03..0.07))).max(0.08);
    let proud = if rng.chance(0.5) { rng.range(&(0.005..0.02)) } else { -rng.range(&(0.0..0.006)) };
    let profile = rng.chance(0.6);
    let th = if profile { rng.range(&(0.02..0.04)) } else { rng.range(&(0.003..0.006)) };
    let zf = hw + 0.004;
    let (fx0, fx1) = (x0 - r - 0.01, x1 + r + 0.01);
    let flange = if profile { 0.0 } else { 0.025 };
    for s in [-1.0f32, 1.0] {
        a.block(look.frame, Vec3::new(fx0, proud - fh, s * zf), Vec3::new(fx1, proud, s * (zf + th)));
        if profile {
            let (y, z) = (proud - fh * 0.5, s * (zf + th));
            a.block(shop.black, Vec3::new(fx0, y - 0.004, z - 0.0015), Vec3::new(fx1, y + 0.004, z + 0.0015));
        } else {
            a.block(look.frame, Vec3::new(fx0, proud - fh, s * (zf + th)), Vec3::new(fx1, proud - fh + th, s * (zf + th + flange)));
        }
    }
    let outer = zf + th + flange;
    let legs = ((len / 1.5).ceil() as usize).max(1) + 1;
    let leg = rng.range(&(0.035..0.05));
    let bottom = proud - fh;
    let zl = zf + th.max(leg) * 0.5;
    let brace = -height + rng.range(&(0.15..0.3));
    let catalog = Foot::pick(supplies, leg);
    let foot = catalog.map_or(0.05, |f| f.leg_end());
    let xs: Vec<f32> = (0..legs).map(|k| x0 + 0.1 + (len - 0.2) * k as f32 / (legs - 1) as f32).collect();
    for &x in &xs {
        for s in [-1.0f32, 1.0] {
            let z = s * zl;
            a.block(look.frame, Vec3::new(x - leg * 0.5, -height + foot, z - leg * 0.5), Vec3::new(x + leg * 0.5, bottom, z + leg * 0.5));
            if let Some(f) = catalog {
                f.place(supplies, a.pose * at(Vec3::new(x, -height, z)));
                continue;
            }
            a.tube(look.steel, &[Vec3::new(x, -height + 0.01, z), Vec3::new(x, -height + foot, z)], 0.006, 8);
            a.lathe(
                shop.black,
                &[Vec2::new(0.0, 0.0), Vec2::new(0.03, 0.0), Vec2::new(0.025, 0.012), Vec2::new(0.0, 0.012)],
                16,
                Vec3::new(x, -height, z),
            );
        }
        a.block(look.frame, Vec3::new(x - leg * 0.4, brace, -zl), Vec3::new(x + leg * 0.4, brace + leg * 0.8, zl));
    }
    for s in [-1.0f32, 1.0] {
        let z = s * zl;
        a.block(look.frame, Vec3::new(xs[0], brace, z - leg * 0.4), Vec3::new(xs[legs - 1], brace + leg * 0.8, z + leg * 0.4));
    }
    let side = if rng.chance(0.5) { 1.0 } else { -1.0 };
    let drum_x = match (head_drive, surface == Surface::Slats) {
        (false, slats) => {
            if slats {
                x1 - r
            } else {
                x1
            }
        }
        (true, slats) => {
            if slats {
                x0 + r
            } else {
                x0
            }
        }
    };
    let spacer = 0.03;
    a.block(look.frame, Vec3::new(drum_x - 0.03, -r - 0.03, side * outer), Vec3::new(drum_x + 0.03, -r + 0.03, side * (outer + spacer)));
    let face = side * (outer + spacer);
    let drive = on_wall(Vec3::new(drum_x, -r, face), Vec3::Z * side);
    let drive_yaw = if (side > 0.0) != head_drive { 0.0 } else { PI };
    let (h, out) = (DRIVE_HALF, side * DRIVE_OUT);
    let motor = (Vec3::new(drum_x - h.x, -r - h.y, face.min(face + out)), Vec3::new(drum_x + h.x, -r + h.y, face.max(face + out)));
    let boxes = vec![(Vec3::new(fx0, -height, -(outer + 0.02)), Vec3::new(fx1, proud.max(0.0), outer + 0.02)), motor];
    Conveyor { boxes, outer, drive, drive_yaw, frame: (proud, bottom) }
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum GuideKind {
    Bars { radius: f32, rows: usize },
    Strip { thickness: f32 },
    Angle,
}

#[derive(Clone, Copy, Debug)]
pub struct Guide {
    kind: GuideKind,
    lift: f32,
    pub top: f32,
}

impl Guide {
    pub fn random(rng: &mut Rng) -> Self {
        let lift = rng.range(&(0.002..0.008));
        match rng.below(3) {
            0 => {
                let radius = rng.range(&(0.006..0.01));
                let rows = if rng.chance(0.35) { 2 } else { 1 };
                Self { kind: GuideKind::Bars { radius, rows }, lift, top: lift + 2.0 * radius + (rows - 1) as f32 * 0.025 }
            }
            1 => Self { kind: GuideKind::Strip { thickness: rng.range(&(0.01..0.02)) }, lift, top: lift + rng.range(&(0.03..0.07)) },
            _ => Self { kind: GuideKind::Angle, lift, top: lift + rng.range(&(0.03..0.05)) },
        }
    }

    pub fn depth(&self) -> f32 {
        match self.kind {
            GuideKind::Bars { radius, .. } => 2.0 * radius,
            GuideKind::Strip { thickness } => thickness + 0.004,
            GuideKind::Angle => 0.025,
        }
    }
}

#[allow(clippy::too_many_arguments)]
pub fn guide(a: &mut At, look: &LineLook, shop: &Shop, g: &Guide, side: f32, x0: f32, x1: f32, gap: f32, mount: f32, rng: &mut Rng) {
    let s = side;
    let zi = s * gap * 0.5;
    let arm_y = g.top - 0.012;
    match g.kind {
        GuideKind::Bars { radius, rows } => {
            for k in 0..rows {
                let y = g.lift + radius + k as f32 * 0.025;
                a.tube(look.steel, &[Vec3::new(x0, y, zi + s * radius), Vec3::new(x1, y, zi + s * radius)], radius, 12);
            }
        }
        GuideKind::Strip { thickness } => {
            a.block(look.strip, Vec3::new(x0, g.lift, zi), Vec3::new(x1, g.top, zi + s * thickness));
            let z = zi + s * thickness;
            a.block(look.steel, Vec3::new(x0, g.top - 0.022, z), Vec3::new(x1, g.top - 0.004, z + s * 0.004));
        }
        GuideKind::Angle => {
            a.block(look.steel, Vec3::new(x0, g.lift, zi), Vec3::new(x1, g.top, zi + s * 0.003));
            a.block(look.steel, Vec3::new(x0, g.top - 0.003, zi), Vec3::new(x1, g.top, zi + s * 0.025));
        }
    }
    let zg = zi + s * g.depth();
    let zm = s * (mount + 0.012);
    let spacing = rng.range(&(0.4..0.7));
    let n = ((x1 - x0 - 0.2) / spacing).floor().max(0.0) as usize + 1;
    for k in 0..n {
        let x = if n == 1 { (x0 + x1) * 0.5 } else { x0 + 0.1 + (x1 - x0 - 0.2) * k as f32 / (n - 1) as f32 };
        a.block(shop.dark, Vec3::new(x - 0.015, -0.06, zm - 0.012), Vec3::new(x + 0.015, -0.02, zm + 0.012));
        a.tube(look.steel, &[Vec3::new(x, -0.05, zm), Vec3::new(x, arm_y, zm)], 0.006, 8);
        a.tube(look.steel, &[Vec3::new(x, arm_y, zm), Vec3::new(x, arm_y, zg)], 0.005, 8);
        a.block(shop.dark, Vec3::new(x - 0.012, arm_y - 0.012, zm - 0.012), Vec3::new(x + 0.012, arm_y + 0.012, zm + 0.012));
    }
}

pub fn profile(a: &mut At, m: MaterialId, p: Vec3, q: Vec3, size: f32) {
    let mut b = crate::parts::mesh::MeshBuilder::new();
    super::fixtures::profile(&mut b, &super::fixtures::profile_outline(size), p, q);
    a.mesh(m, &b.build(), Affine3A::IDENTITY);
}

pub fn camera(a: &mut At, look: &LineLook, shop: &Shop, rng: &mut Rng, lens: Vec3, mount: f32) -> (Vec3, Vec3) {
    let (lr, ll) = (rng.range(&(0.014..0.028)), rng.range(&(0.03..0.08)));
    let (bw, bh) = (rng.range(&(0.03..0.06)), rng.range(&(0.04..0.09)));
    let body = *rng.choose(&[shop.dark, look.alu, shop.accent, shop.white]);
    a.lathe(
        shop.black,
        &[Vec2::new(0.0, 0.0), Vec2::new(lr, 0.0), Vec2::new(lr, ll), Vec2::new(lr * 0.8, ll + 0.004), Vec2::new(0.0, ll + 0.004)],
        24,
        lens,
    );
    a.lathe(look.alu, &[Vec2::new(lr + 0.0015, ll * 0.25), Vec2::new(lr + 0.0015, ll * 0.4)], 24, lens);
    a.mesh(shop.glass, &disc(lr * 0.75, 20), at(lens - Vec3::Y * 0.0005) * Affine3A::from_rotation_x(FRAC_PI_2));
    let top = ll + bh;
    a.rounded(body, lens + Vec3::Y * (ll + bh * 0.5), Vec3::new(bw, bh, bw), 0.004);
    a.block(look.alu, lens + Vec3::new(-0.012, top, -0.012), Vec3::new(lens.x + 0.012, mount, lens.z + 0.012));
    let c = lens + Vec3::new(bw * 0.5, ll + bh * 0.6, 0.0);
    a.tube(shop.black, &[c, c + Vec3::new(0.03, 0.0, 0.0), c + Vec3::new(0.04, 0.05, 0.0), Vec3::new(c.x + 0.04, mount, c.z)], 0.004, 8);
    (lens - Vec3::new(bw * 0.5 + 0.02, 0.0, bw * 0.5 + 0.02), Vec3::new(lens.x + bw * 0.5 + 0.06, mount, lens.z + bw * 0.5 + 0.02))
}

pub fn ring_light(a: &mut At, housing: MaterialId, glow: MaterialId, center: Vec3, r0: f32, r1: f32) -> f32 {
    let profile = [Vec2::new(r1, 0.0), Vec2::new(r1, 0.025), Vec2::new(r0, 0.025), Vec2::new(r0, 0.0)];
    a.lathe(housing, &profile, 48, center);
    a.mesh(glow, &annulus(r0 + 0.003, r1 - 0.003, 48), at(center - Vec3::Y * 0.001));
    PI * ((r1 - 0.003).powi(2) - (r0 + 0.003).powi(2))
}

fn bar_light(a: &mut At, housing: MaterialId, glow: MaterialId, pose: Affine3A, len: f32, width: f32) -> f32 {
    a.mesh(
        housing,
        &crate::parts::mesh::world_box(Vec3::new(-len * 0.5, 0.0, -width * 0.5 - 0.006), Vec3::new(len * 0.5, 0.03, width * 0.5 + 0.006)),
        pose,
    );
    a.mesh(
        glow,
        &Mesh::plane(1.0, 1.0),
        pose * at(Vec3::Y * -0.001) * Affine3A::from_scale(Vec3::new(len, 1.0, width)) * Affine3A::from_rotation_x(PI),
    );
    len * width
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Illumination {
    Ring,
    Bars,
    Line,
    Ambient,
}

pub struct Inspection {
    pub boxes: Boxes,
    pub lamp: Option<WorkLight>,
    pub over: f32,
    pub low: f32,
    pub top: f32,
}

#[allow(clippy::too_many_arguments)]
pub fn inspection(
    a: &mut At,
    look: &LineLook,
    shop: &Shop,
    rng: &mut Rng,
    glow: MaterialId,
    light: Illumination,
    post: f32,
    mast: Option<f32>,
    height: f32,
) -> Inspection {
    let cam_h = rng.range(&(0.5..1.0));
    let beam_y = cam_h + rng.range(&(0.14..0.22));
    let p = 0.045;
    let mut boxes = Vec::new();
    let sides: &[f32] = match mast {
        Some(s) if s > 0.0 => &[1.0],
        Some(_) => &[-1.0],
        None => &[-1.0, 1.0],
    };
    for &s in sides {
        let z = s * post;
        profile(a, look.alu, Vec3::new(0.0, -height, z), Vec3::new(0.0, beam_y + p * 0.5, z), p);
        a.block(shop.dark, Vec3::new(-0.08, -height, z - 0.08), Vec3::new(0.08, -height + 0.012, z + 0.08));
        boxes.push((Vec3::new(-0.05, -height, z - 0.05), Vec3::new(0.05, beam_y + p, z + 0.05)));
    }
    let (za, zb) = match mast {
        Some(s) => ((s * post).min(-s * 0.06), (s * post).max(-s * 0.06)),
        None => (-post - p * 0.5, post + p * 0.5),
    };
    profile(a, look.alu, Vec3::new(0.0, beam_y, za), Vec3::new(0.0, beam_y, zb), p);
    boxes.push((Vec3::new(-0.04, beam_y - 0.04, za), Vec3::new(0.04, beam_y + 0.04, zb)));
    boxes.push(camera(a, look, shop, rng, Vec3::new(0.0, cam_h, 0.0), beam_y - p * 0.5));
    let housing = *rng.choose(&[shop.dark, look.alu, shop.black]);
    let light = if mast.is_some() && light == Illumination::Line { Illumination::Ring } else { light };
    let (mut over, mut low) = (cam_h, cam_h);
    let lamp = match light {
        Illumination::Ring => {
            let on_lens = rng.chance(0.4);
            let y = if on_lens { cam_h - 0.03 } else { rng.range(&(0.3f32.min(cam_h - 0.12)..cam_h - 0.1)) };
            let r0 = if on_lens { rng.range(&(0.035..0.05)) } else { rng.range(&(0.04..0.09)) };
            let r1 = r0 + rng.range(&(0.02..0.05));
            let area = ring_light(a, housing, glow, Vec3::new(0.0, y, 0.0), r0, r1);
            if !on_lens {
                for z in [-r1 + 0.01, r1 - 0.01] {
                    a.tube(look.steel, &[Vec3::new(0.0, y + 0.025, z), Vec3::new(0.0, beam_y - p * 0.5, z)], 0.005, 8);
                }
            }
            boxes.push((Vec3::new(-r1, y, -r1), Vec3::new(r1, y + 0.03, r1)));
            (over, low) = (y, y);
            Some(WorkLight { glow, area, distance: y })
        }
        Illumination::Bars => {
            let (len, w) = (rng.range(&(0.2..0.4)), rng.range(&(0.03..0.05)));
            let spread = rng.range(&(0.1..0.25));
            let y = rng.range(&(0.25f32.min(cam_h - 0.05)..cam_h));
            let tilt = rng.range(&(0.3..0.8));
            let mut area = 0.0;
            for s in [-1.0f32, 1.0] {
                let z = s * spread;
                area += bar_light(a, housing, glow, at(Vec3::new(0.0, y, z)) * Affine3A::from_rotation_x(s * tilt), len, w);
                a.tube(look.steel, &[Vec3::new(0.0, y + 0.02, z), Vec3::new(0.0, beam_y - p * 0.5, z)], 0.005, 8);
                boxes.push((Vec3::new(-len * 0.5, y - 0.03, z - 0.04), Vec3::new(len * 0.5, y + 0.05, z + 0.04)));
            }
            low = low.min(y - 0.03);
            Some(WorkLight { glow, area, distance: y })
        }
        Illumination::Line => {
            let dx = if rng.chance(0.5) { 1.0 } else { -1.0 } * rng.range(&(0.1..0.2));
            let y = rng.range(&(0.15..0.3));
            let w = rng.range(&(0.025..0.04));
            let len = 2.0 * post - 0.1;
            let tilt = rng.range(&(0.4..0.9));
            let pose = at(Vec3::new(dx, y, 0.0)) * Affine3A::from_rotation_y(FRAC_PI_2) * Affine3A::from_rotation_x(dx.signum() * tilt);
            let area = bar_light(a, housing, glow, pose, len, w);
            for s in [-1.0f32, 1.0] {
                let z = s * (post - 0.03);
                a.block(look.alu, Vec3::new(dx.min(0.0), y, z - 0.012), Vec3::new(dx.max(0.0), y + 0.025, z + 0.012));
            }
            boxes.push((Vec3::new(dx - 0.05, y - 0.04, -post), Vec3::new(dx + 0.05, y + 0.05, post)));
            low = low.min(y - 0.04);
            Some(WorkLight { glow, area, distance: y })
        }
        Illumination::Ambient => None,
    };
    over = over.min(cam_h);
    Inspection { boxes, lamp, over, low, top: beam_y + p * 0.5 }
}

pub fn sensors(a: &mut At, look: &LineLook, shop: &Shop, rng: &mut Rng, z: f32, y: f32) -> Option<[Affine3A; 2]> {
    if rng.chance(0.3) {
        let body = *rng.choose(&[shop.yellow, shop.dark, look.alu, shop.cabinet]);
        let h = rng.range(&(0.15..0.3));
        for s in [-1.0f32, 1.0] {
            let zz = s * (z + 0.015);
            a.block(body, Vec3::new(-0.015, -0.02, zz - 0.012), Vec3::new(0.015, h, zz + 0.012));
            a.block(shop.black, Vec3::new(-0.016, h - 0.02, zz - 0.013), Vec3::new(0.016, h + 0.005, zz + 0.013));
            a.block(shop.signals[0], Vec3::new(-0.006, 0.01, zz - s * 0.0125), Vec3::new(0.006, h - 0.03, zz - s * 0.0135));
            a.block(look.steel, Vec3::new(-0.02, -0.06, zz + s * 0.012), Vec3::new(0.02, 0.0, zz + s * 0.015));
        }
        return None;
    }
    let shelf = (y - 0.026).max(0.025);
    Some([-1.0f32, 1.0].map(|s| {
        let zz = s * (z + SENSOR_HALF.y + 0.005);
        let back = zz + s * (SENSOR_HALF.y + 0.003);
        a.block(look.steel, Vec3::new(-0.015, shelf - 0.003, zz.min(back)), Vec3::new(0.015, shelf, zz.max(back)));
        a.block(look.steel, Vec3::new(-0.015, -0.05, back.min(back + s * 0.003)), Vec3::new(0.015, shelf, back.max(back + s * 0.003)));
        Affine3A::from_translation(Vec3::new(0.0, shelf, zz)) * Affine3A::from_rotation_y(if s > 0.0 { PI } else { 0.0 })
    }))
}

pub const SENSOR_HALF: Vec2 = Vec2::new(0.035, 0.04);
pub const SENSOR_HEIGHT: f32 = 0.15;

pub const CYLINDER_HALF: Vec2 = Vec2::new(0.04, 0.04);

pub fn stop_gate(a: &mut At, look: &LineLook, rng: &mut Rng, side: f32, mount: f32, gap: f32) -> ((Vec3, Vec3), Affine3A, f32) {
    let s = side;
    let (bh, t) = (rng.range(&(0.03..0.05)), rng.range(&(0.006..0.012)));
    let y0 = 0.003;
    let blade = *rng.choose(&[look.strip, look.steel]);
    let half = gap * 0.5 - 0.002;
    a.block(blade, Vec3::new(-t * 0.5, y0, -half), Vec3::new(t * 0.5, y0 + bh, half));
    let zc = s * (mount + 0.03);
    let bar_y = y0 + bh;
    a.block(look.steel, Vec3::new(-0.012, bar_y, zc.min(-s * half)), Vec3::new(0.012, bar_y + 0.015, zc.max(-s * half)));
    let length = rng.range(&(0.14..0.3));
    let top = bar_y + 0.015 + length;
    a.block(look.steel, Vec3::new(-0.012, bar_y, zc - 0.012), Vec3::new(0.062, bar_y + 0.015, zc + 0.012));
    a.tube(look.steel, &[Vec3::new(0.052, bar_y + 0.015, zc), Vec3::new(0.052, top + 0.03, zc)], 0.005, 10);
    a.block(look.alu, Vec3::new(-0.045, top, zc - 0.045), Vec3::new(0.065, top + 0.012, zc + 0.045));
    let post = (zc + s * 0.045, zc + s * 0.068);
    a.block(look.alu, Vec3::new(-0.022, -0.08, post.0.min(post.1)), Vec3::new(0.022, top + 0.012, post.0.max(post.1)));
    let hang = Affine3A::from_translation(Vec3::new(0.0, top, zc)) * Affine3A::from_rotation_x(PI);
    ((Vec3::new(-t * 0.5, y0, -half), Vec3::new(t * 0.5, y0 + bh, half)), hang, length)
}

pub fn reject_chute(a: &mut At, look: &LineLook, rng: &mut Rng, side: f32, edge: f32, width: f32) -> ((Vec3, Vec3), Vec3) {
    let run = rng.range(&(0.25..0.42));
    let slope = rng.range(&(0.5..0.8));
    let drop = run * slope.tan();
    let (start, end) = (Vec3::new(0.0, -0.012, side * edge), Vec3::new(0.0, -0.012 - drop, side * (edge + run)));
    let l = start.distance(end);
    let frame = at((start + end) * 0.5) * Affine3A::from_rotation_y(if side < 0.0 { PI } else { 0.0 }) * Affine3A::from_rotation_x(slope);
    let mut c = a.then(frame);
    c.block(look.sheet, Vec3::new(-width * 0.5, -0.002, -l * 0.5), Vec3::new(width * 0.5, 0.0, l * 0.5));
    for x in [-width * 0.5, width * 0.5 - 0.002] {
        c.block(look.sheet, Vec3::new(x, 0.0, -l * 0.5), Vec3::new(x + 0.002, 0.05, l * 0.5));
    }
    let lo = start.min(end) - Vec3::new(width * 0.5, 0.03, 0.0);
    let hi = start.max(end) + Vec3::new(width * 0.5, 0.06, 0.0);
    ((lo, hi), end)
}

pub fn ejector(a: &mut At, look: &LineLook, shop: &Shop, rng: &mut Rng, side: f32, mount: f32, gap: f32) -> Option<(Affine3A, f32)> {
    let s = side;
    let y = rng.range(&(0.015..0.03));
    let along = Affine3A::from_rotation_x(FRAC_PI_2);
    if rng.chance(0.5) {
        let yc = rng.range(&(0.045..0.06));
        let length = rng.range(&(0.12..0.22));
        let z0 = s * (mount + 0.02);
        let plate = z0 + s * length;
        let zi = s * gap * 0.5;
        a.mesh(look.steel, &Mesh::cylinder(0.006, (z0 - zi).abs(), 10), at(Vec3::new(0.0, yc, (z0 + zi) * 0.5)) * along);
        a.block(look.strip, Vec3::new(-0.035, 0.004, zi.min(zi + s * 0.012)), Vec3::new(0.035, yc + 0.015, zi.max(zi + s * 0.012)));
        let (lo, hi) = (s * mount, plate + s * 0.006);
        a.block(look.alu, Vec3::new(-0.03, yc - 0.052, lo.min(hi)), Vec3::new(0.03, yc - 0.044, lo.max(hi)));
        a.block(look.alu, Vec3::new(-0.04, yc - 0.052, plate.min(hi)), Vec3::new(0.04, yc + 0.045, plate.max(hi)));
        return Some((on_wall(Vec3::new(0.0, yc, plate), Vec3::Z * -s), length));
    }
    let z = s * (gap * 0.5 + 0.02);
    a.block(look.alu, Vec3::new(-0.015, y - 0.012, z - 0.012), Vec3::new(0.015, y + 0.012, z + 0.012));
    a.tube(look.steel, &[Vec3::new(0.0, y, z), Vec3::new(0.0, y - 0.004, z - s * 0.03)], 0.003, 8);
    a.block(look.steel, Vec3::new(-0.012, -0.05, s * (mount + 0.01)), Vec3::new(0.012, y + 0.012, s * (mount + 0.013)));
    a.block(look.steel, Vec3::new(-0.012, y + 0.012, z.min(s * (mount + 0.013))), Vec3::new(0.012, y + 0.016, z.max(s * (mount + 0.013))));
    a.tube(
        shop.hose,
        &[Vec3::new(0.0, y + 0.012, z), Vec3::new(0.0, y + 0.06, z + s * 0.05), Vec3::new(0.0, -0.15, s * (mount + 0.06))],
        0.004,
        6,
    );
    None
}

pub fn bowl_feeder(a: &mut At, look: &LineLook, shop: &Shop, rng: &mut Rng, radius: f32, rim: f32) -> Boxes {
    let bh = rng.range(&(0.1..0.18));
    let dh = rng.range(&(0.15..0.22));
    let dr = radius * rng.range(&(0.6..0.8));
    let yb = rim - bh;
    let stand = (yb - dh).max(0.05);
    let s = radius.max(dr + 0.05);
    a.block(look.frame, Vec3::new(-s, stand - 0.015, -s), Vec3::new(s, stand, s));
    for (x, z) in [(-1.0f32, -1.0f32), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
        let c = Vec2::new(x, z) * (s - 0.03);
        a.block(look.frame, Vec3::new(c.x - 0.02, 0.0, c.y - 0.02), Vec3::new(c.x + 0.02, stand - 0.015, c.y + 0.02));
    }
    let drive = if rng.chance(0.5) { look.motor } else { shop.dark };
    let base = Vec3::Y * stand;
    a.lathe(shop.black, &[Vec2::new(0.0, 0.0), Vec2::new(dr * 0.9, 0.0), Vec2::new(dr * 0.9, 0.02), Vec2::new(0.0, 0.02)], 32, base);
    a.lathe(
        drive,
        &[Vec2::new(0.0, 0.0), Vec2::new(dr, 0.0), Vec2::new(dr, yb - stand - 0.02), Vec2::new(0.0, yb - stand - 0.02)],
        40,
        base + Vec3::Y * 0.02,
    );
    let bowl = [
        Vec2::new(0.0, 0.0),
        Vec2::new(radius * 0.85, 0.0),
        Vec2::new(radius, 0.02),
        Vec2::new(radius, bh),
        Vec2::new(radius - 0.004, bh),
        Vec2::new(radius - 0.004, 0.025),
        Vec2::new(0.0, 0.055),
    ];
    a.lathe(look.sheet, &bowl, 48, Vec3::Y * yb);
    let turns = rng.range(&(1.5..2.5));
    let tw = rng.range(&(0.02..0.035)).min(radius * 0.3);
    let n = (turns * 28.0) as usize;
    let rr = radius - 0.004 - tw * 0.5;
    let (y0, y1) = (0.04, bh - 0.004);
    for k in 0..n {
        let t = (k as f32 + 0.5) / n as f32;
        let angle = -FRAC_PI_2 - (1.0 - t) * turns * TAU;
        let seg = rr * turns * TAU / n as f32 + 0.002;
        let p = Vec3::new(rr * angle.cos(), yb + y0 + (y1 - y0) * t, -rr * angle.sin());
        let pose = at(p) * Affine3A::from_rotation_y(angle + FRAC_PI_2);
        a.mesh(
            look.sheet,
            &crate::parts::mesh::world_box(Vec3::new(-seg * 0.5, -0.004, -tw * 0.5), Vec3::new(seg * 0.5, 0.0, tw * 0.5)),
            pose,
        );
    }
    vec![(Vec3::new(-s, 0.0, -s), Vec3::new(s, rim + 0.01, s))]
}

pub fn linear_track(a: &mut At, look: &LineLook, shop: &Shop, len: f32, width: f32, free: f32, height: f32) -> Boxes {
    let w = width * 0.5;
    a.block(look.sheet, Vec3::new(-w - 0.003, -0.003, 0.0), Vec3::new(w + 0.003, 0.0, len));
    for x in [-w - 0.003, w] {
        a.block(look.sheet, Vec3::new(x, 0.0, 0.0), Vec3::new(x + 0.003, 0.015, len));
    }
    let free = free.max(0.08);
    a.block(shop.dark, Vec3::new(-0.04, -0.09, 0.01), Vec3::new(0.04, -0.003, free));
    let z = free * 0.5;
    a.block(look.alu, Vec3::new(-0.02, -height, z - 0.02), Vec3::new(0.02, -0.09, z + 0.02));
    a.block(shop.dark, Vec3::new(-0.08, -height, z - 0.08), Vec3::new(0.08, -height + 0.012, z + 0.08));
    vec![(Vec3::new(-0.08, -height, -0.02), Vec3::new(0.08, 0.02, len))]
}

#[allow(clippy::too_many_arguments)]
pub fn flex_feeder(
    a: &mut At,
    look: &LineLook,
    shop: &Shop,
    rng: &mut Rng,
    inner: Vec2,
    rim: f32,
    floor: MaterialId,
    height: f32,
) -> (Boxes, Boxes) {
    let t = rng.range(&(0.006..0.012));
    a.block(floor, Vec3::new(-inner.x, -0.006, -inner.y), Vec3::new(inner.x, 0.0, inner.y));
    let wall = *rng.choose(&[look.alu, shop.dark, look.sheet]);
    let o = inner + Vec2::splat(t);
    let walls = vec![
        (Vec3::new(-o.x, -0.006, -o.y), Vec3::new(o.x, rim, -inner.y)),
        (Vec3::new(-o.x, -0.006, inner.y), Vec3::new(o.x, rim, o.y)),
        (Vec3::new(-o.x, -0.006, -inner.y), Vec3::new(-inner.x, rim, inner.y)),
        (Vec3::new(inner.x, -0.006, -inner.y), Vec3::new(o.x, rim, inner.y)),
    ];
    for &(lo, hi) in &walls {
        a.block(wall, lo, hi);
    }
    let housing = *rng.choose(&[shop.dark, shop.cabinet, shop.white, shop.accent]);
    let hh = rng.range(&(0.1..0.18));
    let h = o + Vec2::splat(0.01);
    a.rounded(housing, Vec3::new(0.0, -0.006 - hh * 0.5, 0.0), Vec3::new(2.0 * h.x, hh, 2.0 * h.y), 0.008);
    let top = -0.006 - hh;
    let c = h - Vec2::splat(0.03);
    for (sx, sz) in [(-1.0f32, -1.0f32), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
        let p = Vec3::new(sx * c.x, 0.0, sz * c.y);
        profile(a, look.alu, Vec3::new(p.x, -height, p.z), Vec3::new(p.x, top, p.z), 0.04);
        a.block(shop.dark, Vec3::new(p.x - 0.05, -height, p.z - 0.05), Vec3::new(p.x + 0.05, -height + 0.01, p.z + 0.05));
    }
    for y in [top - 0.02, -height + 0.15] {
        for s in [-1.0f32, 1.0] {
            profile(a, look.alu, Vec3::new(-c.x + 0.02, y, s * c.y), Vec3::new(c.x - 0.02, y, s * c.y), 0.04);
            profile(a, look.alu, Vec3::new(s * c.x, y, -c.y + 0.02), Vec3::new(s * c.x, y, c.y - 0.02), 0.04);
        }
    }
    (vec![(Vec3::new(-h.x - 0.03, -height, -h.y - 0.03), Vec3::new(h.x + 0.03, rim, h.y + 0.03))], walls)
}

#[allow(clippy::too_many_arguments)]
pub fn camera_mast(
    a: &mut At,
    look: &LineLook,
    shop: &Shop,
    rng: &mut Rng,
    glow: MaterialId,
    foot: Vec3,
    lens: Vec3,
    surface: f32,
) -> (Boxes, Option<WorkLight>) {
    let p = 0.045;
    let top = lens.y + rng.range(&(0.15..0.22));
    profile(a, look.alu, foot, Vec3::new(foot.x, top + p * 0.5, foot.z), p);
    a.block(shop.dark, foot - Vec3::new(0.08, 0.0, 0.08), foot + Vec3::new(0.08, 0.012, 0.08));
    let (lo, hi) = (lens.min(foot), lens.max(foot));
    profile(a, look.alu, Vec3::new(foot.x, top, foot.z), Vec3::new(lens.x, top, lens.z), p);
    let mut boxes = vec![
        (Vec3::new(foot.x - 0.05, foot.y, foot.z - 0.05), Vec3::new(foot.x + 0.05, top + p, foot.z + 0.05)),
        (Vec3::new(lo.x - 0.04, top - 0.04, lo.z - 0.04), Vec3::new(hi.x + 0.04, top + 0.04, hi.z + 0.04)),
    ];
    boxes.push(camera(a, look, shop, rng, lens, top - p * 0.5));
    let lamp = rng.chance(0.5).then(|| {
        let (r0, r1) = (rng.range(&(0.035..0.05)), rng.range(&(0.06..0.09)));
        let area = ring_light(a, *rng.choose(&[shop.dark, look.alu]), glow, lens - Vec3::Y * 0.03, r0, r1);
        boxes.push((lens - Vec3::new(r1, 0.03, r1), lens + Vec3::new(r1, 0.0, r1)));
        WorkLight { glow, area, distance: lens.y - 0.03 - surface }
    });
    (boxes, lamp)
}

#[allow(clippy::too_many_arguments)]
pub fn hopper(a: &mut At, look: &LineLook, shop: &Shop, top: Vec2, bottom: Vec2, height: f32, floor: f32, legs: f32) -> Boxes {
    let k = (bottom.x / top.x).min(bottom.y / top.y);
    let r = std::f32::consts::SQRT_2;
    let t = 0.004 / top.min_element();
    let shell = unweld(&lathe(
        &[Vec2::new(r * k, 0.0), Vec2::new(r, height), Vec2::new(r - t, height), Vec2::new(r * k - t, 0.0), Vec2::new(r * k, 0.0)],
        4,
    ));
    a.mesh(look.sheet, &shell, Affine3A::from_scale(Vec3::new(top.x, 1.0, top.y)) * Affine3A::from_rotation_y(FRAC_PI_4));
    let y = height - 0.03;
    for (sx, sz) in [(-1.0f32, -1.0f32), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
        let p = Vec3::new(sx * (top.x - 0.02), 0.0, sz * legs);
        profile(a, look.alu, Vec3::new(p.x, -floor, p.z), Vec3::new(p.x, y, p.z), 0.04);
        a.block(shop.dark, Vec3::new(p.x - 0.05, -floor, p.z - 0.05), Vec3::new(p.x + 0.05, -floor + 0.01, p.z + 0.05));
    }
    for s in [-1.0f32, 1.0] {
        profile(a, look.alu, Vec3::new(s * (top.x - 0.02), y, -legs), Vec3::new(s * (top.x - 0.02), y, legs), 0.04);
    }
    let w = Vec2::new(top.x, legs.max(top.y)) + Vec2::splat(0.03);
    vec![(Vec3::new(-w.x, -floor, -w.y), Vec3::new(w.x, height + 0.01, w.y))]
}

pub fn operator_post(a: &mut At, shop: &Shop) -> (Boxes, Affine3A) {
    a.block(shop.cabinet, Vec3::new(-0.04, 0.0, -0.04), Vec3::new(0.04, 1.05, 0.04));
    a.block(shop.cabinet, Vec3::new(-0.08, 1.05, -0.06), Vec3::new(0.08, 1.06, 0.06));
    a.block(shop.dark, Vec3::new(-0.2, 0.0, -0.2), Vec3::new(0.2, 0.015, 0.2));
    let station = at(Vec3::Y * 1.06) * Affine3A::from_rotation_x(0.35);
    (vec![(Vec3::new(-0.2, 0.0, -0.2), Vec3::new(0.2, 1.25, 0.2))], station)
}

pub const STATION_HALF: Vec2 = Vec2::new(0.16, 0.08);
pub const STATION_HEIGHT: f32 = 0.12;

pub fn slide(a: &mut At, look: &LineLook, from: Vec3, to: Vec3, width: f32) {
    let along = (to - from).normalize();
    let across = Vec3::Y.cross(along).normalize();
    let frame = Affine3A::from_cols(across.into(), along.cross(across).into(), along.into(), ((from + to) * 0.5).into());
    let l = from.distance(to);
    a.mesh(
        look.sheet,
        &crate::parts::mesh::world_box(Vec3::new(-width * 0.5, -0.002, -l * 0.5), Vec3::new(width * 0.5, 0.0, l * 0.5)),
        frame,
    );
}
