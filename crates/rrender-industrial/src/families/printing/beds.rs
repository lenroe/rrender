use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;
use rrender_model::Symmetry;
use rrender_model::{FinishLayer, Mask, Material};

use super::silicone;
use crate::cabling::{Cable, CableExit, Outlet};
use crate::finish::{self, Grain};
use crate::mesh::{circle_at, plate_xz, revolve, rounded_rect};
use crate::metric::{self, MM};
use crate::{Part, hull};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BedHeater {
    Mk2bPcb,
    AluminiumPcb,
    SiliconePad,
}

#[derive(Clone, Copy, Debug)]
pub struct HeatedBed {
    pub heater: BedHeater,
    pub size: Vec2,
    pub thickness: f32,
    pub screws: u32,
    pub screw_d: f32,
    pub magnetic: bool,
    pub color: Vec3,
}

impl HeatedBed {
    pub fn sample(rng: &mut Rng) -> Self {
        let side = *rng.choose(&[120.0, 150.0, 180.0, 214.0, 220.0, 235.0, 235.0, 250.0, 300.0, 310.0, 350.0]) * MM;
        Self::square(side, rng)
    }

    pub fn square(side: f32, rng: &mut Rng) -> Self {
        Self::new(Vec2::splat(side), rng)
    }

    pub fn new(size: Vec2, rng: &mut Rng) -> Self {
        let heater = if (size.x - 214.0 * MM).abs() < 1.0 * MM && rng.chance(0.6) {
            BedHeater::Mk2bPcb
        } else if size.max_element() <= 260.0 * MM && rng.chance(0.3) {
            BedHeater::AluminiumPcb
        } else {
            BedHeater::SiliconePad
        };
        let thickness = match heater {
            BedHeater::Mk2bPcb => 1.6 * MM,
            BedHeater::AluminiumPcb => 3.0 * MM,
            BedHeater::SiliconePad => *rng.choose(&[3.0, 3.0, 4.0, 5.0, 6.0]) * MM,
        };
        let screws = if size.max_element() > 300.0 * MM && rng.chance(0.4) {
            8
        } else if rng.chance(0.3) {
            3
        } else {
            4
        };
        let color = match heater {
            BedHeater::Mk2bPcb => Vec3::new(0.4, 0.02, 0.02),
            BedHeater::AluminiumPcb => *rng.choose(&[Vec3::splat(0.02), Vec3::new(0.4, 0.02, 0.02), Vec3::new(0.02, 0.05, 0.3)]),
            BedHeater::SiliconePad => *rng.choose(&[Vec3::new(0.6, 0.08, 0.02), Vec3::new(0.75, 0.25, 0.03), Vec3::new(0.5, 0.03, 0.03)]),
        };
        Self {
            heater,
            size,
            thickness,
            screws,
            screw_d: if rng.chance(0.6) { 4.0 * MM } else { 3.0 * MM },
            magnetic: heater != BedHeater::Mk2bPcb && rng.chance(0.55),
            color,
        }
    }

    pub fn holes(&self) -> Vec<Vec2> {
        let inset = if self.size.x < 160.0 * MM { 5.0 * MM } else { 7.5 * MM };
        let h = 0.5 * self.size - Vec2::splat(inset);
        let corners = [Vec2::new(-h.x, -h.y), Vec2::new(h.x, -h.y), Vec2::new(h.x, h.y), Vec2::new(-h.x, h.y)];
        match self.screws {
            3 => vec![corners[0], corners[1], Vec2::new(0.0, h.y)],
            8 => {
                let mut v = corners.to_vec();
                v.extend([Vec2::new(0.0, -h.y), Vec2::new(h.x, 0.0), Vec2::new(0.0, h.y), Vec2::new(-h.x, 0.0)]);
                v
            }
            _ => corners.to_vec(),
        }
    }

    pub fn top(&self) -> f32 {
        self.thickness + if self.magnetic { 0.9 * MM } else { 0.0 }
    }

    pub fn bottom(&self) -> f32 {
        if self.heater == BedHeater::SiliconePad { -1.4 * MM } else { 0.0 }
    }

    pub fn countersink(&self) -> f32 {
        2.0 * self.screw_d
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let s = self.size;
        let what = match self.heater {
            BedHeater::Mk2bPcb => "FR4 PCB heated bed",
            BedHeater::AluminiumPcb => "Aluminium PCB heated bed",
            BedHeater::SiliconePad => "Aluminium heated bed with silicone heater",
        };
        let mut part = Part::new(
            "heated_bed",
            format!(
                "{what} {}×{} mm, {} mm, {} M{} levelling holes{}",
                metric::mm(s.x, 2),
                metric::mm(s.y, 2),
                metric::mm(self.thickness, 2),
                self.screws,
                metric::mm(self.screw_d, 2),
                if self.magnetic { ", magnetic sheet" } else { "" }
            ),
        );
        let t = self.thickness;
        let corner = if self.heater == BedHeater::Mk2bPcb { 2.0 * MM } else { rng.range(&(0.5..4.0)) * MM };
        let outline = rounded_rect(s, corner);
        let hole_r = 0.5 * crate::metric::Metric::of(self.screw_d / MM).clearance_hole(crate::metric::Fit::Medium);
        let cs_r = 0.5 * self.countersink();
        let holes = self.holes();
        let cut = |r: f32| -> Vec<Vec<Vec2>> { holes.iter().map(|&c| circle_at(c, r, 32)).collect() };
        let (top_m, edge_m) = match self.heater {
            BedHeater::Mk2bPcb => {
                let mask = Material::plastic(self.color * rng.range(&(0.9..1.1)), 0.3).clearcoat(0.6, 0.1);
                let fr4 = Material::plastic(Vec3::new(0.55, 0.5, 0.3), 0.6);
                (mask, fr4)
            }
            BedHeater::AluminiumPcb => {
                let mask = Material::plastic(self.color * rng.range(&(0.9..1.1)), 0.35).clearcoat(0.5, 0.15);
                (mask, finish::aluminium(rng, Grain::V))
            }
            BedHeater::SiliconePad => {
                let plate = if rng.chance(0.7) { finish::aluminium(rng, Grain::U) } else { finish::blasted_aluminium(rng) };
                (plate.clone(), plate)
            }
        };
        let top = part.material(top_m);
        let edge = part.material(edge_m);
        let cs_depth = (cs_r - hole_r).min(0.6 * t);
        let cs_top_r = hole_r + cs_depth;
        part.add(edge, &plate_xz(&outline, &cut(hole_r), 0.0, t - cs_depth, 0.0));
        let upper = plate_xz(&outline, &cut(cs_top_r), t - cs_depth, t, 0.0);
        let (sides, face) = crate::families::molded::split(&upper, |c| c.y > t - 0.01 * MM);
        part.add(edge, &sides);
        part.add(top, &face);
        for &c in &holes {
            let cone = revolve(&[Vec2::new(cs_top_r, t), Vec2::new(hole_r, t - cs_depth)], 32);
            part.add(edge, &cone.transformed(Affine3A::from_translation(Vec3::new(c.x, 0.0, c.y))));
        }
        if self.heater != BedHeater::SiliconePad {
            let copper = part.material(Material::plastic(self.color * 1.35 + Vec3::new(0.05, 0.02, 0.0), 0.3).clearcoat(0.6, 0.1));
            let margin = 14.0 * MM;
            let runs = ((s.y - 2.0 * margin) / (6.0 * MM)) as u32;
            let pitch = (s.y - 2.0 * margin) / runs as f32;
            for k in 0..runs {
                let z = -0.5 * s.y + margin + (k as f32 + 0.5) * pitch;
                let strip = crate::mesh::cuboid(
                    Vec3::new(-0.5 * s.x + margin, t - 0.02 * MM, z - 1.2 * MM),
                    Vec3::new(0.5 * s.x - margin, t + 0.03 * MM, z + 1.2 * MM),
                );
                part.add(copper, &strip);
                if k + 1 < runs {
                    let x = if k % 2 == 0 { 0.5 * s.x - margin } else { -0.5 * s.x + margin };
                    part.add(
                        copper,
                        &crate::mesh::cuboid(Vec3::new(x - 1.2 * MM, t - 0.02 * MM, z), Vec3::new(x + 1.2 * MM, t + 0.03 * MM, z + pitch)),
                    );
                }
            }
        }
        if self.magnetic {
            let shade = rng.range(&(0.02..0.05));
            let mag = part.material(finish::rubber(rng, Vec3::splat(shade)));
            let inset = 1.0 * MM;
            let sheet = rounded_rect(s - Vec2::splat(2.0 * inset), corner.max(1.0 * MM));
            part.add(mag, &plate_xz(&sheet, &cut(cs_r + 1.0 * MM), t - 0.05 * MM, self.top(), 0.2 * MM));
        }
        if self.heater == BedHeater::SiliconePad {
            let pad = part.material(silicone(rng, self.color));
            let inset = 10.0 * MM;
            let pad_outline = rounded_rect(s - Vec2::splat(2.0 * inset), 6.0 * MM);
            let keep_clear: Vec<Vec<Vec2>> = holes
                .iter()
                .filter(|c| c.x.abs() < 0.5 * s.x - inset - 6.0 * MM || c.y.abs() < 0.5 * s.y - inset - 6.0 * MM)
                .map(|&c| circle_at(c, 6.0 * MM, 24))
                .collect();
            part.add(pad, &plate_xz(&pad_outline, &keep_clear, self.bottom(), 0.05 * MM, 0.3 * MM));
            part.add(pad, &crate::mesh::cylinder(5.0 * MM, self.bottom() - 1.2 * MM, self.bottom() + 0.1 * MM, 0.6 * MM, 32));
            let relief = crate::mesh::rounded_box(
                Vec3::new(-14.0 * MM, self.bottom() - 4.0 * MM, -0.5 * s.y + inset - 2.0 * MM),
                Vec3::new(14.0 * MM, self.bottom() + 0.1 * MM, -0.5 * s.y + inset + 16.0 * MM),
                1.5 * MM,
            );
            part.add(pad, &relief);
        }
        let z0 = self.leads_z();
        if self.heater != BedHeater::SiliconePad {
            let glue = part.material(Material::plastic(Vec3::new(0.8, 0.8, 0.75), 0.2).clearcoat(1.0, 0.05));
            let blob = crate::mesh::rounded_box(
                Vec3::new(-11.0 * MM, -2.5 * MM, z0 - 4.0 * MM),
                Vec3::new(11.0 * MM, 0.05 * MM, z0 + 6.0 * MM),
                2.0 * MM,
            );
            part.add(glue, &blob);
        }
        let b = Vec3::new(0.5 * s.x, 0.0, 0.5 * s.y);
        part.hull(hull::cuboid(Vec3::new(-b.x, self.bottom(), -b.z), Vec3::new(b.x, self.top(), b.z)));
        part
    }

    fn leads_z(&self) -> f32 {
        -0.5 * self.size.y + if self.heater == BedHeater::SiliconePad { 12.0 * MM } else { 3.0 * MM }
    }

    pub fn cable_exits(&self) -> [CableExit; 3] {
        let y = if self.heater == BedHeater::SiliconePad { self.bottom() - 2.0 * MM } else { -1.5 * MM };
        let z = self.leads_z() - 6.0 * MM;
        let dir = Vec3::new(0.0, -0.15, -1.0);
        [(-1.0f32, 3.6 * MM), (0.0, 3.6 * MM), (1.0, 2.4 * MM)].map(|(k, d)| CableExit::new(Vec3::new(k * 6.0 * MM, y, z), dir, d))
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SheetSurface {
    SmoothPei,
    TexturedPei,
    Glass,
    CoatedGlass,
}

#[derive(Clone, Copy, Debug)]
pub struct BuildSheet {
    pub surface: SheetSurface,
    pub size: Vec2,
    pub tab: bool,
    pub notches: bool,
    pub color: Vec3,
}

impl BuildSheet {
    pub fn sample(rng: &mut Rng) -> Self {
        let side = *rng.choose(&[120.0, 150.0, 180.0, 220.0, 235.0, 235.0, 250.0, 300.0, 310.0]) * MM;
        Self::for_bed(Vec2::splat(side), rng)
    }

    pub fn for_bed(size: Vec2, rng: &mut Rng) -> Self {
        let surface = match rng.below(10) {
            0..=3 => SheetSurface::TexturedPei,
            4..=6 => SheetSurface::SmoothPei,
            7 | 8 => SheetSurface::Glass,
            _ => SheetSurface::CoatedGlass,
        };
        Self::with_surface(surface, size, rng)
    }

    pub fn with_surface(surface: SheetSurface, size: Vec2, rng: &mut Rng) -> Self {
        let steel = matches!(surface, SheetSurface::SmoothPei | SheetSurface::TexturedPei);
        let color = match surface {
            SheetSurface::SmoothPei => Vec3::new(0.62, 0.36, 0.07),
            SheetSurface::TexturedPei => *rng.choose(&[Vec3::new(0.62, 0.42, 0.1), Vec3::new(0.35, 0.18, 0.06), Vec3::splat(0.03)]),
            SheetSurface::Glass => Vec3::new(0.93, 0.97, 0.95),
            SheetSurface::CoatedGlass => Vec3::splat(0.03),
        };
        Self { surface, size, tab: steel && rng.chance(0.6), notches: steel && rng.chance(0.4), color }
    }

    pub fn thickness(&self) -> f32 {
        match self.surface {
            SheetSurface::SmoothPei | SheetSurface::TexturedPei => 0.6 * MM,
            _ if self.size.x > 250.0 * MM => 4.0 * MM,
            _ => 3.0 * MM,
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let s = self.size;
        let t = self.thickness();
        let what = match self.surface {
            SheetSurface::SmoothPei => "Spring steel sheet, smooth PEI",
            SheetSurface::TexturedPei => "Spring steel sheet, textured PEI",
            SheetSurface::Glass => "Borosilicate glass bed",
            SheetSurface::CoatedGlass => "Carborundum-coated glass bed",
        };
        let mut part = Part::new("build_sheet", format!("{what} {}×{}×{} mm", metric::mm(s.x, 2), metric::mm(s.y, 2), metric::mm(t, 2)));
        let corner = if t < 1.0 * MM { 4.0 * MM } else { 1.0 * MM };
        let mut outline = rounded_rect(s, corner);
        if self.tab {
            let w = rng.range(&(20.0..40.0)) * MM;
            let d = rng.range(&(8.0..14.0)) * MM;
            outline = tabbed(s, corner, w, d);
        }
        let holes: Vec<Vec<Vec2>> = if self.notches {
            [-1.0f32, 1.0]
                .iter()
                .map(|&x| {
                    rounded_rect(Vec2::new(5.0 * MM, 8.0 * MM), 2.4 * MM)
                        .into_iter()
                        .map(|p| p + Vec2::new(x * 0.3 * s.x, -0.5 * s.y + 6.0 * MM))
                        .collect()
                })
                .collect()
        } else {
            Vec::new()
        };
        match self.surface {
            SheetSurface::SmoothPei | SheetSurface::TexturedPei => {
                let coat = if self.surface == SheetSurface::SmoothPei {
                    Material::plastic(self.color, rng.range(&(0.08..0.2))).clearcoat(0.7, 0.03)
                } else {
                    let grain =
                        FinishLayer { bump: rng.range(&(0.25..0.5)), ..FinishLayer::new(Mask::Noise, rng.range(&(0.00025..0.0005))) };
                    Material::plastic(self.color, rng.range(&(0.45..0.65))).with_finish(grain)
                };
                let coat = part.material(coat);
                let steel = part.material(finish::spring_steel(rng, Grain::None));
                let double = rng.chance(0.6);
                let steel_t = 0.45 * MM;
                part.add(steel, &plate_xz(&outline, &holes, 0.075 * MM, 0.075 * MM + steel_t, 0.0));
                part.add(coat, &plate_xz(&outline, &holes, t - 0.075 * MM, t, 0.03 * MM));
                if double {
                    part.add(coat, &plate_xz(&outline, &holes, 0.0, 0.075 * MM, 0.03 * MM));
                }
            }
            SheetSurface::Glass | SheetSurface::CoatedGlass => {
                let glass = part.material(Material::glass(1.47).tint(Vec3::new(0.93, 0.97, 0.95)).roughness(0.01));
                part.add(glass, &plate_xz(&outline, &[], 0.0, t, 0.3 * MM));
                if self.surface == SheetSurface::CoatedGlass {
                    let grain = FinishLayer { bump: 0.4, ..FinishLayer::new(Mask::Noise, 0.0002) };
                    let coat = part.material(Material::plastic(self.color, 0.6).with_finish(grain));
                    part.add(coat, &plate_xz(&rounded_rect(s - Vec2::splat(1.0 * MM), corner), &[], t - 0.02 * MM, t + 0.05 * MM, 0.0));
                }
            }
        }
        let b = part.bounds();
        part.hull(hull::cuboid(b.min, b.max));
        if !self.tab && !self.notches && self.surface != SheetSurface::CoatedGlass {
            part.symmetry(
                Symmetry::dihedral(Vec3::Y, if (s.x - s.y).abs() < 1e-6 { 4 } else { 2 }, Vec3::X)
                    .transformed(Affine3A::from_translation(Vec3::new(0.0, 0.5 * t, 0.0))),
            );
        }
        part
    }
}

fn tabbed(size: Vec2, corner: f32, width: f32, depth: f32) -> Vec<Vec2> {
    use crate::mesh::{Corner, rounded};
    let h = 0.5 * size;
    let w = 0.5 * width;
    let points = [
        Vec2::new(-h.x, -h.y),
        Vec2::new(h.x, -h.y),
        Vec2::new(h.x, h.y),
        Vec2::new(w + 4.0 * MM, h.y),
        Vec2::new(w, h.y + depth),
        Vec2::new(-w, h.y + depth),
        Vec2::new(-w - 4.0 * MM, h.y),
        Vec2::new(-h.x, h.y),
    ];
    let corners = [
        Corner::Fillet(corner),
        Corner::Fillet(corner),
        Corner::Fillet(corner),
        Corner::Fillet(3.0 * MM),
        Corner::Fillet(4.0 * MM),
        Corner::Fillet(4.0 * MM),
        Corner::Fillet(3.0 * MM),
        Corner::Fillet(corner),
    ];
    rounded(&points, &corners, true)
}

pub fn heated_bed(rng: &mut Rng) -> Part {
    let s = HeatedBed::sample(rng);
    let mut part = s.build(rng);
    let colors = [Vec3::new(0.6, 0.02, 0.02), Vec3::splat(0.02), Vec3::splat(0.75)];
    for (exit, color) in s.cable_exits().into_iter().zip(colors) {
        part.outlet(Outlet::new(exit, Cable::lead(exit.diameter, color)).length(0.2..0.8).carried(0.5));
    }
    part
}

pub fn build_sheet(rng: &mut Rng) -> Part {
    BuildSheet::sample(rng).build(rng)
}
