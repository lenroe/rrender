use std::f32::consts::TAU;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;

use super::print_color;
use crate::cabling::path as route;
use crate::mesh::{Corner, circle, circle_at, helical, plate_xz, rounded, segments_for, tube};
use crate::metric::{self, MM};
use crate::{Part, hull};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SpoolBody {
    Plastic,
    Clear,
    Cardboard,
}

pub const SPOOL_SIZES: [(f32, f32, f32, f32, f32); 5] = [
    (200.0, 66.0, 100.0, 53.0, 1.0),
    (200.0, 70.0, 90.0, 56.0, 1.0),
    (170.0, 55.0, 90.0, 53.0, 0.5),
    (140.0, 45.0, 80.0, 38.0, 0.25),
    (300.0, 100.0, 105.0, 53.0, 2.3),
];

#[derive(Clone, Copy, Debug)]
pub struct FilamentSpool {
    pub size: usize,
    pub body: SpoolBody,
    pub fill: f32,
    pub filament: f32,
    pub color: (&'static str, Vec3),
    pub material: &'static str,
    pub flange_color: Vec3,
}

impl FilamentSpool {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::with_size(*rng.choose(&[0, 0, 0, 1, 1, 2, 3, 4]), rng)
    }

    pub fn with_size(size: usize, rng: &mut Rng) -> Self {
        let body = match rng.below(10) {
            0..=5 => SpoolBody::Plastic,
            6 | 7 => SpoolBody::Cardboard,
            _ => SpoolBody::Clear,
        };
        let fill = if rng.chance(0.3) { 1.0 } else { rng.range(&(0.05..1.0)) };
        Self {
            size,
            body,
            fill,
            filament: super::sample_filament(rng),
            color: print_color(rng),
            material: *rng.choose(&["PLA", "PLA", "PLA", "PETG", "PETG", "ABS", "ASA", "TPU"]),
            flange_color: if rng.chance(0.7) { Vec3::splat(0.025) } else { Vec3::new(0.8, 0.8, 0.77) },
        }
    }

    fn dims(&self) -> (f32, f32, f32, f32) {
        let (d, w, drum, hub, _) = SPOOL_SIZES[self.size];
        (0.5 * d * MM, w * MM, 0.5 * drum * MM, 0.5 * hub * MM)
    }

    pub fn radius(&self) -> f32 {
        self.dims().0
    }

    pub fn width(&self) -> f32 {
        self.dims().1
    }

    pub fn hub_bore(&self) -> f32 {
        2.0 * self.dims().3
    }

    fn flange(&self) -> f32 {
        if self.body == SpoolBody::Cardboard { 3.0 * MM } else { 2.5 * MM }
    }

    pub fn filament_radius(&self) -> f32 {
        let (r, _, drum, _) = self.dims();
        drum + self.fill * (r - 6.0 * MM - drum)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (r, w, drum, hub) = self.dims();
        let weight = SPOOL_SIZES[self.size].4;
        let left = if self.fill >= 1.0 { "full".to_string() } else { format!("{:.0}% left", 100.0 * self.fill) };
        let mut part = Part::new(
            "filament_spool",
            format!(
                "Filament spool {} kg, {} {} {} mm, Ø{}×{} mm {} spool, {left}",
                weight,
                self.color.0,
                self.material,
                metric::mm(self.filament, 2),
                metric::mm(2.0 * r, 2),
                metric::mm(w, 2),
                match self.body {
                    SpoolBody::Plastic => "plastic",
                    SpoolBody::Clear => "clear",
                    SpoolBody::Cardboard => "cardboard",
                }
            ),
        );
        let ft = self.flange();
        let body = match self.body {
            SpoolBody::Plastic => crate::finish::molded(rng, self.flange_color),
            SpoolBody::Clear => Material::glass(1.59).tint(Vec3::new(0.95, 0.96, 0.97)).roughness(0.04),
            SpoolBody::Cardboard => {
                let shade = rng.range(&(0.85..1.1));
                Material::plastic(Vec3::new(0.36, 0.22, 0.1) * shade, 0.85).sheen(Vec3::splat(0.15), 0.6)
            }
        };
        let body = part.material(body);
        let hw = 0.5 * w;
        let mut holes = vec![circle(hub, 96)];
        if self.body != SpoolBody::Cardboard {
            let windows = *rng.choose(&[0u32, 4, 5, 6, 6, 8]);
            let (r0, r1) = (drum + 6.0 * MM, r - 9.0 * MM);
            let web = rng.range(&(6.0..12.0)) * MM;
            for k in 0..windows {
                let a0 = TAU * k as f32 / windows as f32;
                let a1 = a0 + TAU / windows as f32;
                let (da0, da1) = (web / (2.0 * r0), web / (2.0 * r1));
                let outline = [
                    Vec2::from_angle(a0 + da0) * r0,
                    Vec2::from_angle(a0 + da1) * r1,
                    Vec2::from_angle(0.5 * (a0 + a1)) * r1,
                    Vec2::from_angle(a1 - da1) * r1,
                    Vec2::from_angle(a1 - da0) * r0,
                ];
                holes.push(rounded(&outline, &[Corner::Fillet(4.0 * MM); 5], true));
            }
        }
        let clip_holes = 6;
        for k in 0..clip_holes {
            let a = TAU * (k as f32 + 0.5) / clip_holes as f32;
            holes.push(circle_at(Vec2::from_angle(a) * (r - 4.0 * MM), 1.6 * MM, 12));
        }
        let disc = circle(r, 160);
        for (y0, y1) in [(-hw, -hw + ft), (hw - ft, hw)] {
            part.add(body, &plate_xz(&disc, &holes, y0, y1, 0.4 * MM));
        }
        part.add(body, &tube(drum - 1.5 * MM, drum, -hw + 0.5 * ft, hw - 0.5 * ft, 0.0, 128));
        part.add(body, &tube(hub, hub + 1.6 * MM, -hw + 0.5 * ft, hw - 0.5 * ft, 0.0, 96));
        let ribs = if self.body == SpoolBody::Cardboard { 0 } else { 6 };
        for k in 0..ribs {
            let a = TAU * k as f32 / ribs as f32;
            let rib = crate::mesh::cuboid(Vec3::new(hub + 1.0 * MM, -hw + ft, -0.8 * MM), Vec3::new(drum - 1.0 * MM, hw - ft, 0.8 * MM));
            part.add(body, &rib.transformed(Affine3A::from_rotation_y(a)));
        }
        if self.body == SpoolBody::Cardboard {
            let insert = part.material(crate::finish::molded(rng, Vec3::splat(0.03)));
            part.add(insert, &tube(hub - 0.1 * MM, hub + 2.5 * MM, -hw - 0.6 * MM, hw + 0.6 * MM, 0.4 * MM, 96));
        }
        let f = self.filament;
        let outer = self.filament_radius();
        let plastic = part.material(filament_material(rng, self.color.1, self.material));
        let inner_w = hw - ft - 0.1 * MM;
        if self.fill > 0.0 {
            let segments = (segments_for(outer) * 2).min(160);
            let mut s = helical(f, -inner_w, inner_w, 4, segments, false, |phase, _| {
                let u = 2.0 * phase - 1.0;
                outer - 0.5 * f + 0.5 * f * (1.0 - u * u).max(0.0).sqrt()
            });
            s.append(&crate::metric::annulus(drum - 0.5 * MM, outer, inner_w, true, segments));
            s.append(&crate::metric::annulus(drum - 0.5 * MM, outer, -inner_w, false, segments));
            part.add(plastic, &s);
            let a = TAU * 0.5 / clip_holes as f32;
            let dir = Vec3::new(a.cos(), 0.0, -a.sin());
            let side = Vec3::new(-a.sin(), 0.0, -a.cos());
            let path: Vec<Vec3> = (0..=16)
                .map(|i| {
                    let t = i as f32 / 16.0;
                    let radial = outer - 0.5 * f + (r - 4.0 * MM - outer + 0.5 * f) * (t * 1.6).min(1.0);
                    let y = hw - ft - 3.0 * MM + (ft + 6.0 * MM) * ((t - 0.4).max(0.0) / 0.6);
                    dir * radial + side * (0.03 * (1.0 - t)) + Vec3::Y * y
                })
                .collect();
            part.add(plastic, &route::round(&path, 0.5 * f));
        }
        let paper = part.material(Material::plastic(Vec3::new(0.85, 0.85, 0.82), 0.5));
        let label = if rng.chance(0.5) {
            crate::mesh::rounded_rect(Vec2::new(0.5 * (r - drum), 0.3 * (r - drum)), 3.0 * MM)
        } else {
            circle(0.22 * (r - drum), 48)
        };
        let label_at = Vec2::new(0.0, -(drum + 0.55 * (r - drum)));
        let label: Vec<Vec2> = label.into_iter().map(|p| p + label_at).collect();
        part.add(paper, &plate_xz(&label, &[], hw - 0.05 * MM, hw + 0.12 * MM, 0.0));
        let swatch = part.material(Material::plastic(self.color.1, 0.4));
        let dot: Vec<Vec2> = circle_at(label_at + Vec2::new(0.12 * (r - drum), 0.0), 0.06 * (r - drum), 24);
        part.add(swatch, &plate_xz(&dot, &[], hw + 0.1 * MM, hw + 0.16 * MM, 0.0));
        part.hulls(hull::ring(hub, r, -hw, hw, 10));
        part
    }
}

fn filament_material(rng: &mut Rng, color: Vec3, material: &str) -> Material {
    let shade = (color * rng.range(&(0.92..1.06))).min(Vec3::ONE);
    match material {
        "PETG" => Material::plastic(shade, rng.range(&(0.08..0.18))).clearcoat(0.8, 0.03),
        "ABS" | "ASA" => Material::plastic(shade, rng.range(&(0.4..0.6))),
        "TPU" => Material::plastic(shade, rng.range(&(0.35..0.5))).sheen(Vec3::splat(0.1), 0.5),
        _ if rng.chance(0.15) => Material::metal((shade * 0.9 + Vec3::splat(0.08)).min(Vec3::ONE), 0.25).clearcoat(0.5, 0.05),
        _ => Material::plastic(shade, rng.range(&(0.2..0.35))),
    }
}

pub fn filament_spool(rng: &mut Rng) -> Part {
    FilamentSpool::sample(rng).build(rng)
}
