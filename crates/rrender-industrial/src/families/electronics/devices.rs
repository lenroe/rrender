use std::f32::consts::{FRAC_PI_2, PI};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::color::linear_to_srgb8;

use super::packages::face;
use super::{LEAD_BELOW, OnBoard, draw_line, enamel, ferrite, ink, print, print_canvas};
use crate::finish::{self, Grain};
use crate::mesh::{
    Shape, circle, circle_at, cuboid, cylinder, densify, extrude_x, plate_xz, prism, radial, rounded_box, rounded_rect, tube,
};
use crate::metric::{self, MM};
use crate::text::{Canvas, marking};
use crate::{Joint, Part, hull};

fn square_lead(x: f32, z: f32, a: f32, top: f32) -> Shape {
    cuboid(Vec3::new(x - 0.5 * a, -LEAD_BELOW, z - 0.5 * a), Vec3::new(x + 0.5 * a, top, z + 0.5 * a))
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum LedPackage {
    Round(f32),
    Chip(f32, f32),
    Plcc2,
    Plcc6,
    MidPower,
}

#[derive(Clone, Debug)]
pub struct Led {
    pub package: LedPackage,
    pub color: Vec3,
    pub white: bool,
    pub diffused: bool,
    pub standoff: f32,
}

const LED_COLORS: [Vec3; 5] = [
    Vec3::new(1.0, 0.05, 0.03),
    Vec3::new(0.1, 0.9, 0.15),
    Vec3::new(1.0, 0.75, 0.05),
    Vec3::new(0.08, 0.25, 1.0),
    Vec3::new(1.0, 0.35, 0.02),
];

impl Led {
    pub fn sample(rng: &mut Rng) -> Self {
        let package = *rng.choose(&[
            LedPackage::Round(5.0 * MM),
            LedPackage::Round(5.0 * MM),
            LedPackage::Round(3.0 * MM),
            LedPackage::Chip(3.2 * MM, 1.6 * MM),
            LedPackage::Plcc2,
            LedPackage::Plcc6,
            LedPackage::MidPower,
        ]);
        Self::new(package, rng)
    }

    pub fn new(package: LedPackage, rng: &mut Rng) -> Self {
        let white = match package {
            LedPackage::MidPower => true,
            LedPackage::Plcc6 => false,
            _ => rng.chance(0.25),
        };
        Self {
            package,
            color: *rng.choose(&LED_COLORS),
            white,
            diffused: rng.chance(0.5),
            standoff: if rng.chance(0.6) { 0.0 } else { rng.range(&(1.0..5.0)) * MM },
        }
    }

    fn lens(&self) -> Material {
        let tint = if self.white { Vec3::splat(0.95) } else { self.color.lerp(Vec3::ONE, 0.25) };
        Material::glass(1.52).tint(tint).roughness(if self.diffused { 0.45 } else { 0.02 })
    }

    fn body(&self) -> Vec3 {
        match self.package {
            LedPackage::Round(d) => Vec3::new(d + 0.8 * MM, if d > 4.0 * MM { 8.6 * MM } else { 5.3 * MM }, d + 0.8 * MM),
            LedPackage::Chip(l, w) => Vec3::new(l, if l > 2.5 * MM { 1.1 * MM } else { 0.8 * MM }, w),
            LedPackage::Plcc2 => Vec3::new(3.5, 1.9, 2.8) * MM,
            LedPackage::Plcc6 => Vec3::new(5.0, 1.6, 5.0) * MM,
            LedPackage::MidPower => Vec3::new(3.5, 0.8, 2.8) * MM,
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let color_name = match LED_COLORS.iter().position(|c| *c == self.color) {
            _ if self.white => "white",
            Some(0) => "red",
            Some(1) => "green",
            Some(2) => "yellow",
            Some(3) => "blue",
            _ => "orange",
        };
        let package = match self.package {
            LedPackage::Round(d) => format!("{} mm", metric::mm(d, 2)),
            LedPackage::Chip(l, _) => (if l > 2.5 * MM { "1206" } else { "0805" }).to_string(),
            LedPackage::Plcc2 => "PLCC-2 3528".into(),
            LedPackage::Plcc6 => "PLCC-6 5050 RGB".into(),
            LedPackage::MidPower => "2835".into(),
        };
        let mut part = Part::new(
            "led",
            format!(
                "LED {package}, {}{}",
                if self.package == LedPackage::Plcc6 { "RGB".to_string() } else { color_name.to_string() },
                if self.diffused { ", diffused" } else { "" }
            ),
        );
        let lens_m = part.material(self.lens());
        let tin_m = part.material(finish::tin(rng));
        let b = self.body();
        let white_body = Material::plastic(Vec3::new(0.85, 0.85, 0.82), 0.45);
        let phosphor = Material::plastic(Vec3::new(0.85, 0.68, 0.12), 0.25).clearcoat(0.8, 0.03);
        match self.package {
            LedPackage::Round(d) => {
                let r = 0.5 * d;
                let rf = r + 0.4 * MM;
                let s = self.standoff;
                let h = b.y;
                let mut profile = vec![
                    Vec2::new(0.0, s),
                    Vec2::new(rf, s),
                    Vec2::new(rf, s + 1.0 * MM),
                    Vec2::new(r, s + 1.0 * MM),
                    Vec2::new(r, s + h - r),
                ];
                profile.extend((1..=10).map(|k| {
                    let a = FRAC_PI_2 * k as f32 / 10.0;
                    Vec2::new(r * a.cos(), s + h - r + r * a.sin())
                }));
                let flange_rings = 4;
                let flat = r - 0.05 * MM;
                part.add(
                    lens_m,
                    &radial(profile.len(), 48, false, |theta, i| {
                        let p = profile[i];
                        let clip = if i < flange_rings && theta.cos() < 0.0 { flat / -theta.cos() } else { f32::MAX };
                        Vec2::new(p.x.min(clip), p.y)
                    }),
                );
                let a = 0.5 * MM;
                let p2 = 1.27 * MM;
                part.add(
                    tin_m,
                    &cuboid(Vec3::new(-p2 - 0.6 * MM, s + 0.5 * MM, -0.25 * a), Vec3::new(-p2 + 0.9 * MM, s + 0.45 * h, 0.25 * a)),
                );
                part.add(
                    tin_m,
                    &cylinder(0.6 * MM, s + 0.45 * h, s + 0.45 * h + 0.5 * MM, 0.1 * MM, 12)
                        .transformed(Affine3A::from_translation(Vec3::X * -0.2 * MM)),
                );
                part.add(
                    tin_m,
                    &cuboid(Vec3::new(p2 - 0.4 * MM, s + 0.5 * MM, -0.25 * a), Vec3::new(p2 + 0.3 * MM, s + 0.5 * h, 0.25 * a)),
                );
                for x in [-p2, p2] {
                    part.add(tin_m, &square_lead(x, 0.0, a, s + 0.6 * MM));
                }
                part.hull(hull::cylinder(rf, s, s + h));
                part.hull(hull::cuboid(Vec3::new(-p2 - a, -LEAD_BELOW, -a), Vec3::new(p2 + a, s, a)));
            }
            LedPackage::Chip(l, w) => {
                let sub_m = part.material(white_body);
                part.add(sub_m, &cuboid(Vec3::new(-0.5 * l, 0.0, -0.5 * w), Vec3::new(0.5 * l, 0.35 * MM, 0.5 * w)));
                part.add(
                    lens_m,
                    &rounded_box(
                        Vec3::new(-0.5 * l + 0.25 * l, 0.34 * MM, -0.5 * w + 0.05 * MM),
                        Vec3::new(0.5 * l - 0.25 * l, b.y, 0.5 * w - 0.05 * MM),
                        0.1 * MM,
                    ),
                );
                let die_m = part.material(Material::plastic(Vec3::splat(0.08), 0.3));
                part.add(die_m, &cuboid(Vec3::new(-0.15 * MM, 0.35 * MM, -0.15 * MM), Vec3::new(0.15 * MM, 0.48 * MM, 0.15 * MM)));
                for s in [-1.0f32, 1.0] {
                    part.add(
                        tin_m,
                        &cuboid(
                            Vec3::new(0.3 * l, 0.0, -0.5 * w - 0.01 * MM),
                            Vec3::new(0.5 * l + 0.01 * MM, 0.37 * MM, 0.5 * w + 0.01 * MM),
                        )
                        .transformed(Affine3A::from_scale(Vec3::new(s, 1.0, 1.0))),
                    );
                }
                part.hull(hull::cuboid(Vec3::new(-0.5 * l, 0.0, -0.5 * w), Vec3::new(0.5 * l, b.y, 0.5 * w)));
            }
            LedPackage::Plcc2 | LedPackage::Plcc6 | LedPackage::MidPower => {
                let body_m = part.material(white_body);
                let fill_m = part.material(if self.white { phosphor } else { self.lens() });
                let (l, h, w) = (b.x, b.y, b.z);
                let ch = 0.5 * MM;
                let outline = vec![
                    Vec2::new(-0.5 * l + ch, -0.5 * w),
                    Vec2::new(0.5 * l, -0.5 * w),
                    Vec2::new(0.5 * l, 0.5 * w),
                    Vec2::new(-0.5 * l, 0.5 * w),
                    Vec2::new(-0.5 * l, -0.5 * w + ch),
                ];
                let cavity: Vec<Vec2> = match self.package {
                    LedPackage::MidPower => rounded_rect(Vec2::new(l - 0.9 * MM, w - 0.7 * MM), 0.5 * MM),
                    LedPackage::Plcc2 => circle(1.2 * MM, 32),
                    _ => circle(2.1 * MM, 40),
                };
                let floor = 0.35 * h;
                part.add(body_m, &plate_xz(&outline, std::slice::from_ref(&cavity), floor, h, 0.05 * MM));
                part.add(body_m, &plate_xz(&outline, &[], 0.05 * MM, floor + 0.01 * MM, 0.0));
                part.add(fill_m, &plate_xz(&cavity, &[], floor, h - 0.05 * MM, 0.0));
                let die_m = part.material(Material::plastic(Vec3::splat(0.05), 0.3));
                if self.package == LedPackage::Plcc6 {
                    part.add(die_m, &cuboid(Vec3::new(-0.6 * MM, floor, 0.1 * MM), Vec3::new(0.6 * MM, floor + 0.25 * MM, 1.1 * MM)));
                    for x in [-0.7f32, 0.0, 0.7] {
                        part.add(
                            die_m,
                            &cuboid(Vec3::new((x - 0.15) * MM, floor, -0.9 * MM), Vec3::new((x + 0.15) * MM, floor + 0.12 * MM, -0.6 * MM)),
                        );
                    }
                } else if !self.white {
                    part.add(die_m, &cuboid(Vec3::new(-0.15 * MM, floor, -0.15 * MM), Vec3::new(0.15 * MM, floor + 0.12 * MM, 0.15 * MM)));
                }
                let leads: Vec<(f32, f32)> =
                    if self.package == LedPackage::Plcc6 { vec![(-1.6, 0.9), (0.0, 0.9), (1.6, 0.9)] } else { vec![(0.0, 0.7 * w / MM)] };
                for s in [-1.0f32, 1.0] {
                    for &(z, tw) in &leads {
                        let (z, tw) = (z * MM, tw * MM);
                        part.add(
                            tin_m,
                            &cuboid(
                                Vec3::new(0.5 * l - 0.6 * MM, 0.0, z - 0.5 * tw),
                                Vec3::new(0.5 * l + 0.08 * MM, 0.1 * MM, z + 0.5 * tw),
                            )
                            .transformed(Affine3A::from_scale(Vec3::new(s, 1.0, 1.0))),
                        );
                        if self.package != LedPackage::MidPower {
                            part.add(
                                tin_m,
                                &cuboid(Vec3::new(0.5 * l, 0.0, z - 0.5 * tw), Vec3::new(0.5 * l + 0.08 * MM, 0.55 * h, z + 0.5 * tw))
                                    .transformed(Affine3A::from_scale(Vec3::new(s, 1.0, 1.0))),
                            );
                        }
                    }
                }
                part.hull(hull::cuboid(Vec3::new(-0.5 * l - 0.08 * MM, 0.0, -0.5 * w), Vec3::new(0.5 * l + 0.08 * MM, h, 0.5 * w)));
            }
        }
        part
    }
}

impl OnBoard for Led {
    fn extent(&self) -> (Vec2, Vec2) {
        let b = self.body();
        let h = 0.5 * Vec2::new(b.x + 0.16 * MM, b.z);
        (-h, h)
    }
    fn height(&self) -> f32 {
        let b = self.body();
        if matches!(self.package, LedPackage::Round(_)) { self.standoff + b.y } else { b.y }
    }
    fn holes(&self) -> Vec<(Vec2, f32)> {
        if matches!(self.package, LedPackage::Round(_)) {
            vec![(Vec2::new(-1.27 * MM, 0.0), 0.9 * MM), (Vec2::new(1.27 * MM, 0.0), 0.9 * MM)]
        } else {
            Vec::new()
        }
    }
}

pub fn led(rng: &mut Rng) -> Part {
    Led::sample(rng).build(rng)
}

fn cross_slotted(r: f32, y0: f32, y_slot: f32, y1: f32, half: f32) -> Shape {
    let mut s = cylinder(r, y0, y_slot + 0.01 * MM, 0.05 * r, 32);
    let edge = (r * r - half * half).sqrt();
    let a0 = (half / r).asin();
    let mut quarter = vec![Vec2::splat(half), Vec2::new(edge, half)];
    for i in 1..8 {
        let a = a0 + (FRAC_PI_2 - 2.0 * a0) * i as f32 / 8.0;
        quarter.push(r * Vec2::from_angle(a));
    }
    quarter.push(Vec2::new(half, edge));
    let piece = plate_xz(&quarter, &[], y_slot, y1, 0.0);
    for k in 0..4 {
        s.append_at(&piece, Affine3A::from_rotation_y(k as f32 * FRAC_PI_2));
    }
    s
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum TrimmerStyle {
    MultiTurn,
    Square,
    Open,
    Pot9,
    Pot16,
    Smd,
}

#[derive(Clone, Debug)]
pub struct Trimmer {
    pub style: TrimmerStyle,
    pub color: Vec3,
    pub shaft: f32,
    pub knurled: bool,
}

impl Trimmer {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::new(
            *rng.choose(&[
                TrimmerStyle::MultiTurn,
                TrimmerStyle::Square,
                TrimmerStyle::Square,
                TrimmerStyle::Open,
                TrimmerStyle::Pot9,
                TrimmerStyle::Pot16,
                TrimmerStyle::Smd,
            ]),
            rng,
        )
    }

    pub fn new(style: TrimmerStyle, rng: &mut Rng) -> Self {
        let color = match style {
            TrimmerStyle::Open => {
                *rng.choose(&[Vec3::new(0.6, 0.03, 0.02), Vec3::splat(0.8), Vec3::new(0.02, 0.1, 0.45), Vec3::new(0.8, 0.6, 0.03)])
            }
            TrimmerStyle::Pot9 | TrimmerStyle::Pot16 => Vec3::splat(0.03),
            _ => *rng.choose(&[Vec3::new(0.02, 0.12, 0.45), Vec3::new(0.02, 0.12, 0.45), Vec3::splat(0.82), Vec3::splat(0.03)]),
        };
        Self { style, color, shaft: *rng.choose(&[10.0, 15.0, 20.0, 25.0]) * MM, knurled: rng.chance(0.5) }
    }

    fn pins(&self) -> Vec<Vec2> {
        let p = 2.54 * MM;
        match self.style {
            TrimmerStyle::MultiTurn => vec![Vec2::new(-p, 0.0), Vec2::ZERO, Vec2::new(p, 0.0)],
            TrimmerStyle::Square => vec![Vec2::new(-p, 1.27 * MM), Vec2::new(0.0, -1.27 * MM), Vec2::new(p, 1.27 * MM)],
            TrimmerStyle::Open => vec![Vec2::new(-5.0 * MM, 0.0), Vec2::new(0.0, 0.0), Vec2::new(5.0 * MM, 0.0)],
            TrimmerStyle::Pot9 => vec![Vec2::new(-p, 0.0), Vec2::ZERO, Vec2::new(p, 0.0)],
            TrimmerStyle::Pot16 => vec![Vec2::new(-5.0 * MM, 0.0), Vec2::ZERO, Vec2::new(5.0 * MM, 0.0)],
            TrimmerStyle::Smd => Vec::new(),
        }
    }

    fn tabs(&self) -> Vec<Vec2> {
        if self.style != TrimmerStyle::Smd {
            return Vec::new();
        }
        vec![Vec2::new(-MM, -1.9 * MM), Vec2::new(1.0 * MM, -1.9 * MM), Vec2::new(0.0, 1.9 * MM)]
    }

    fn body(&self) -> Vec3 {
        (match self.style {
            TrimmerStyle::MultiTurn => Vec3::new(9.53, 10.03, 4.83),
            TrimmerStyle::Square => Vec3::new(6.8, 4.5, 6.6),
            TrimmerStyle::Open => Vec3::new(10.0, 11.0, 2.5),
            TrimmerStyle::Pot9 => Vec3::new(9.5, 11.0, 6.0),
            TrimmerStyle::Pot16 => Vec3::new(16.0, 17.5, 8.5),
            TrimmerStyle::Smd => Vec3::new(3.0, 1.6, 3.4),
        }) * MM
    }

    pub fn bushing(&self) -> Option<(f32, f32)> {
        match self.style {
            TrimmerStyle::Pot9 => Some((-0.5 * self.body().z, 7.0 * MM)),
            TrimmerStyle::Pot16 => Some((-0.5 * self.body().z, 7.0 * MM)),
            _ => None,
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let name = match self.style {
            TrimmerStyle::MultiTurn => "Multi-turn trimmer 3296 style".to_string(),
            TrimmerStyle::Square => "Trimmer 3362 style".to_string(),
            TrimmerStyle::Open => "Carbon trimmer 10 mm".to_string(),
            TrimmerStyle::Pot9 => {
                format!("Potentiometer 9 mm, {} shaft {} mm", if self.knurled { "knurled" } else { "D" }, metric::mm(self.shaft, 2))
            }
            TrimmerStyle::Pot16 => {
                format!("Potentiometer 16 mm, {} shaft {} mm", if self.knurled { "knurled" } else { "D" }, metric::mm(self.shaft, 2))
            }
            TrimmerStyle::Smd => "SMD trimmer 3 mm".to_string(),
        };
        let mut part = Part::new("trimmer", name);
        let body_m = part.material(finish::textured(rng, self.color));
        let tin_m = part.material(finish::tin(rng));
        let b = self.body();
        let lead = 0.5 * MM;
        for p in self.pins() {
            part.add(
                tin_m,
                &cuboid(
                    Vec3::new(p.x - 0.5 * lead, -LEAD_BELOW, p.y - 0.25 * lead),
                    Vec3::new(p.x + 0.5 * lead, 0.8 * MM, p.y + 0.25 * lead),
                ),
            );
        }
        if !self.pins().is_empty() {
            let (lo, hi) = self.pins().iter().fold((Vec2::splat(f32::MAX), Vec2::splat(f32::MIN)), |(a, b), p| (a.min(*p), b.max(*p)));
            part.hull(hull::cuboid(
                Vec3::new(lo.x - 0.5 * MM, -LEAD_BELOW, lo.y - 0.5 * MM),
                Vec3::new(hi.x + 0.5 * MM, 0.0, hi.y + 0.5 * MM),
            ));
        }
        for t in self.tabs() {
            let s = t.y.signum();
            part.add(
                tin_m,
                &cuboid(Vec3::new(t.x - 0.35 * MM, 0.0, t.y - 0.4 * MM), Vec3::new(t.x + 0.35 * MM, 0.12 * MM, t.y + 0.4 * MM)),
            );
            part.add(
                tin_m,
                &cuboid(
                    Vec3::new(t.x - 0.35 * MM, 0.0, s * 1.7 * MM - 0.06 * MM),
                    Vec3::new(t.x + 0.35 * MM, 0.7 * MM, s * 1.7 * MM + 0.06 * MM),
                ),
            );
        }
        let slot = |r: f32, h: f32| -> Shape { crate::families::electrical::slotted_head(r, h, false) };
        match self.style {
            TrimmerStyle::MultiTurn => {
                part.add(
                    body_m,
                    &rounded_box(Vec3::new(-0.5 * b.x, 0.3 * MM, -0.5 * b.z), Vec3::new(0.5 * b.x, b.y, 0.5 * b.z), 0.25 * MM),
                );
                let brass_m = part.material(finish::brass(rng, Grain::None));
                let x = -0.5 * b.x + 1.4 * MM;
                let rotor =
                    part.joint("screw", Joint::revolute("screw", 0, 0, Vec3::Y, Vec3::new(x, b.y, 0.0), -PI..PI).spread(1.0).held());
                let screw_m = part.material_on(rotor, finish::brass(rng, Grain::None));
                part.add(
                    brass_m,
                    &tube(1.0 * MM, 1.3 * MM, b.y - 0.2 * MM, b.y + 0.2 * MM, 0.05 * MM, 20)
                        .transformed(Affine3A::from_translation(Vec3::new(x, 0.0, 0.0))),
                );
                part.add(screw_m, &slot(1.05 * MM, 0.9 * MM).transformed(Affine3A::from_translation(Vec3::new(x, b.y, 0.0))));
                part.hull_on(rotor, hull::cylinder(1.05 * MM, 0.0, 0.9 * MM).iter().map(|&p| p + Vec3::new(x, b.y, 0.0)).collect());
                let ink_m = part.material(ink(Vec3::splat(0.85)));
                part.add(ink_m, &marking(&["103".into()], 1.2 * MM, face(-Vec3::Z, Vec3::Y, Vec3::new(0.8 * MM, 0.6 * b.y, -0.5 * b.z))));
                part.hull(hull::cuboid(Vec3::new(-0.5 * b.x, 0.0, -0.5 * b.z), Vec3::new(0.5 * b.x, b.y, 0.5 * b.z)));
            }
            TrimmerStyle::Square => {
                part.add(
                    body_m,
                    &rounded_box(Vec3::new(-0.5 * b.x, 0.2 * MM, -0.5 * b.z), Vec3::new(0.5 * b.x, b.y - 0.6 * MM, 0.5 * b.z), 0.2 * MM),
                );
                let rotor =
                    part.joint("rotor", Joint::revolute("rotor", 0, 0, Vec3::Y, Vec3::new(0.0, b.y, 0.0), -2.3..2.3).spread(1.0).held());
                let rotor_m = part.material_on(rotor, finish::textured(rng, Vec3::splat(0.82)));
                let r = 2.4 * MM;
                part.add(rotor_m, &cross_slotted(r, b.y - 0.8 * MM, b.y - 0.45 * MM, b.y, 0.3 * MM));
                part.hull_on(rotor, hull::cylinder(r, b.y - 0.8 * MM, b.y));
                part.hull(hull::cuboid(Vec3::new(-0.5 * b.x, 0.0, -0.5 * b.z), Vec3::new(0.5 * b.x, b.y - 0.6 * MM, 0.5 * b.z)));
            }
            TrimmerStyle::Open => {
                let y0 = 1.0 * MM;
                let center = Vec3::new(0.0, y0 + 0.5 * b.x, 0.0);
                let frame_m = part.material(finish::textured(rng, Vec3::new(0.25, 0.2, 0.15)));
                let outline =
                    rounded_rect(Vec2::new(b.x, b.x), 1.0 * MM).into_iter().map(|p| p + Vec2::new(center.x, center.y)).collect::<Vec<_>>();
                part.add(frame_m, &prism(&outline, &[], 0.0, 1.2 * MM, 0.1 * MM));
                let track_m = part.material(Material::plastic(Vec3::splat(0.02), 0.6));
                part.add(
                    track_m,
                    &cylinder(3.8 * MM, 0.0, 0.08 * MM, 0.0, 40)
                        .transformed(Affine3A::from_translation(center) * Affine3A::from_rotation_x(-FRAC_PI_2)),
                );
                let rotor = part.joint("rotor", Joint::revolute("rotor", 0, 0, -Vec3::Z, center, -2.2..2.2).spread(1.0).held());
                let rotor_m = part.material_on(rotor, finish::textured(rng, self.color));
                let disc = cylinder(4.0 * MM, 0.0, 1.0 * MM, 0.15 * MM, 40);
                let to_front = Affine3A::from_translation(center) * Affine3A::from_rotation_x(-FRAC_PI_2);
                part.add(rotor_m, &disc.transformed(to_front * Affine3A::from_translation(Vec3::Y * 0.05 * MM)));
                part.add(
                    rotor_m,
                    &cuboid(Vec3::new(-0.6 * MM, 1.0 * MM, -3.0 * MM), Vec3::new(0.6 * MM, 2.2 * MM, 3.0 * MM)).transformed(to_front),
                );
                part.add(
                    rotor_m,
                    &cuboid(Vec3::new(-0.8 * MM, 0.0, 3.8 * MM), Vec3::new(0.8 * MM, 1.4 * MM, 5.0 * MM)).transformed(to_front),
                );
                part.hull_on(rotor, hull::transformed(&hull::cylinder(4.0 * MM, 0.0, 2.2 * MM), to_front));
                part.hull(hull::cuboid(Vec3::new(-0.5 * b.x, 0.0, -0.1 * MM), Vec3::new(0.5 * b.x, y0 + b.x, 1.2 * MM)));
            }
            TrimmerStyle::Smd => {
                part.add(
                    body_m,
                    &rounded_box(Vec3::new(-0.5 * b.x, 0.1 * MM, -0.5 * b.z), Vec3::new(0.5 * b.x, 0.9 * MM, 0.5 * b.z), 0.15 * MM),
                );
                let rotor =
                    part.joint("rotor", Joint::revolute("rotor", 0, 0, Vec3::Y, Vec3::new(0.0, b.y, 0.0), -2.3..2.3).spread(1.0).held());
                let rotor_m = part.material_on(rotor, finish::textured(rng, Vec3::splat(0.85)));
                let r = 1.25 * MM;
                part.add(rotor_m, &cross_slotted(r, 0.85 * MM, b.y - 0.3 * MM, b.y, 0.18 * MM));
                part.hull_on(rotor, hull::cylinder(r, 0.85 * MM, b.y));
                part.hull(hull::cuboid(Vec3::new(-0.5 * b.x, 0.0, -0.5 * b.z), Vec3::new(0.5 * b.x, 0.9 * MM, 0.5 * b.z)));
            }
            TrimmerStyle::Pot9 | TrimmerStyle::Pot16 => {
                let big = self.style == TrimmerStyle::Pot16;
                let metal_m = part.material(finish::zinc_plated(rng));
                let z_front = -0.5 * b.z;
                let center = Vec3::new(0.0, if big { 9.0 * MM } else { 6.5 * MM }, 0.0);
                if big {
                    part.add(
                        body_m,
                        &cylinder(0.5 * b.x, 0.0, 0.6 * b.z, 0.3 * MM, 64).transformed(
                            Affine3A::from_translation(Vec3::new(center.x, center.y, 0.5 * b.z)) * Affine3A::from_rotation_x(-FRAC_PI_2),
                        ),
                    );
                    part.add(
                        metal_m,
                        &cylinder(0.5 * b.x + 0.1 * MM, 0.0, 0.4 * b.z, 0.2 * MM, 64).transformed(
                            Affine3A::from_translation(Vec3::new(center.x, center.y, -0.1 * b.z)) * Affine3A::from_rotation_x(-FRAC_PI_2),
                        ),
                    );
                    part.add(body_m, &cuboid(Vec3::new(-6.5 * MM, 0.0, -0.4 * b.z), Vec3::new(6.5 * MM, 2.0 * MM, 0.5 * b.z)));
                } else {
                    part.add(
                        body_m,
                        &rounded_box(
                            Vec3::new(-0.5 * b.x, 0.5 * MM, -0.5 * b.z + 1.0 * MM),
                            Vec3::new(0.5 * b.x, b.y, 0.5 * b.z),
                            0.3 * MM,
                        ),
                    );
                    part.add(metal_m, &cuboid(Vec3::new(-0.5 * b.x, 0.5 * MM, z_front), Vec3::new(0.5 * b.x, b.y, z_front + 1.0 * MM)));
                    for s in [-1.0f32, 1.0] {
                        part.add(
                            metal_m,
                            &cuboid(
                                Vec3::new(0.5 * b.x - 0.6 * MM, -LEAD_BELOW, z_front + 0.2 * MM),
                                Vec3::new(0.5 * b.x, 1.0 * MM, z_front + 0.8 * MM),
                            )
                            .transformed(Affine3A::from_scale(Vec3::new(s, 1.0, 1.0))),
                        );
                    }
                }
                let (bz, d) = self.bushing().unwrap();
                let bl = if big { 7.0 * MM } else { 5.0 * MM };
                let to_front = Affine3A::from_translation(Vec3::new(center.x, center.y, bz)) * Affine3A::from_rotation_x(-FRAC_PI_2);
                part.add(
                    metal_m,
                    &crate::metric::external_thread(d, 0.75 * MM, 0.0, bl, |r, y| r.min(0.5 * d - 0.3 * MM + (bl - y)).max(0.0))
                        .transformed(to_front),
                );
                part.add(metal_m, &cylinder(0.5 * d - 0.4 * MM, bl - 0.3 * MM, bl, 0.0, 32).transformed(to_front));
                let shaft = part.joint(
                    "shaft",
                    Joint::revolute("shaft", 0, 0, -Vec3::Z, Vec3::new(center.x, center.y, bz), -2.6..2.6).spread(1.0).held(),
                );
                let shaft_m = part.material_on(shaft, finish::aluminium(rng, Grain::U));
                let sr = 3.0 * MM;
                let len = bl + self.shaft;
                if self.knurled {
                    let profile = densify(
                        &[
                            Vec2::new(0.0, bl - 0.2 * MM),
                            Vec2::new(sr, bl - 0.2 * MM),
                            Vec2::new(sr, len - 0.4 * MM),
                            Vec2::new(sr - 0.4 * MM, len),
                            Vec2::new(0.0, len),
                        ],
                        0.6 * MM,
                        false,
                    );
                    let knurl_from = len - 0.6 * self.shaft.min(12.0 * MM);
                    part.add(
                        shaft_m,
                        &radial(profile.len(), 72, false, |theta, i| {
                            let p = profile[i];
                            let ridge = if p.y > knurl_from && p.x >= sr - 0.45 * MM && i > 0 && i + 1 < profile.len() {
                                0.15 * MM * (0.5 + 0.5 * (18.0 * theta).cos())
                            } else {
                                0.0
                            };
                            Vec2::new((p.x - ridge).max(0.0), p.y)
                        })
                        .transformed(to_front),
                    );
                    let slot_m = part.material_on(shaft, Material::plastic(Vec3::splat(0.02), 0.8));
                    part.add(
                        slot_m,
                        &cuboid(
                            Vec3::new(-sr - 0.02 * MM, len - 6.0 * MM, -0.5 * MM),
                            Vec3::new(sr + 0.02 * MM, len + 0.01 * MM, 0.5 * MM),
                        )
                        .transformed(to_front),
                    );
                } else {
                    let profile = densify(
                        &[
                            Vec2::new(0.0, bl - 0.2 * MM),
                            Vec2::new(sr, bl - 0.2 * MM),
                            Vec2::new(sr, len - 0.4 * MM),
                            Vec2::new(sr - 0.4 * MM, len),
                            Vec2::new(0.0, len),
                        ],
                        0.6 * MM,
                        false,
                    );
                    let flat_from = len - self.shaft.min(10.0 * MM);
                    part.add(
                        shaft_m,
                        &radial(profile.len(), 48, false, |theta, i| {
                            let p = profile[i];
                            let clip = if p.y > flat_from && theta.sin() > 0.0 { (sr - 1.5 * MM) / theta.sin() } else { f32::MAX };
                            Vec2::new(p.x.min(clip), p.y)
                        })
                        .transformed(to_front),
                    );
                }
                part.hull_on(shaft, hull::transformed(&hull::cylinder(sr, bl, len), to_front));
                part.hull(hull::transformed(&hull::cylinder(0.5 * d, 0.0, bl), to_front));
                part.hull(hull::cuboid(
                    Vec3::new(-0.5 * b.x, 0.0, z_front),
                    Vec3::new(0.5 * b.x, if big { center.y + 0.5 * b.x } else { b.y }, 0.5 * b.z),
                ));
            }
        }
        part
    }
}

impl OnBoard for Trimmer {
    fn extent(&self) -> (Vec2, Vec2) {
        let b = self.body();
        if self.style == TrimmerStyle::Smd {
            return (Vec2::new(-0.5 * b.x, -2.3 * MM), Vec2::new(0.5 * b.x, 2.3 * MM));
        }
        if self.style == TrimmerStyle::Open {
            return (Vec2::new(-0.5 * b.x - 0.3 * MM, -2.3 * MM), Vec2::new(0.5 * b.x + 0.3 * MM, 1.3 * MM));
        }
        let front = match self.bushing() {
            Some((z, _)) => z - if self.style == TrimmerStyle::Pot16 { 7.0 * MM } else { 5.0 * MM } - self.shaft,
            None => -0.5 * b.z,
        };
        (Vec2::new(-0.5 * b.x, front), Vec2::new(0.5 * b.x, 0.5 * b.z.max(2.5 * MM)))
    }
    fn height(&self) -> f32 {
        match self.style {
            TrimmerStyle::Open => 11.0 * MM,
            TrimmerStyle::Pot16 => 17.0 * MM,
            TrimmerStyle::Smd => self.body().y,
            _ => self.body().y + if self.style == TrimmerStyle::MultiTurn { 0.9 * MM } else { 0.0 },
        }
    }
    fn holes(&self) -> Vec<(Vec2, f32)> {
        let mut holes: Vec<(Vec2, f32)> = self.pins().into_iter().map(|p| (p, 0.9 * MM)).collect();
        if self.style == TrimmerStyle::Pot9 {
            let b = self.body();
            holes.extend([-1.0, 1.0].iter().map(|&s| (Vec2::new(s * (0.5 * b.x - 0.3 * MM), -0.5 * b.z + 0.5 * MM), 1.6 * MM)));
        }
        holes
    }
    fn pads(&self) -> Vec<(Vec2, Vec2)> {
        self.tabs().into_iter().map(|t| (t, Vec2::new(1.0 * MM, 1.2 * MM))).collect()
    }
}

pub fn trimmer(rng: &mut Rng) -> Part {
    Trimmer::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum RelayStyle {
    Cube,
    Slim,
    Signal,
    Power,
}

#[derive(Clone, Debug)]
pub struct PcbRelay {
    pub style: RelayStyle,
    pub color: Vec3,
    pub clear: bool,
    pub marking: Vec<String>,
    pub print: Vec<String>,
}

impl PcbRelay {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::new(*rng.choose(&[RelayStyle::Cube, RelayStyle::Cube, RelayStyle::Slim, RelayStyle::Signal, RelayStyle::Power]), rng)
    }

    pub fn new(style: RelayStyle, rng: &mut Rng) -> Self {
        let color = *rng.choose(&[Vec3::new(0.02, 0.12, 0.5), Vec3::splat(0.02), Vec3::splat(0.8), Vec3::new(0.02, 0.12, 0.5)]);
        let coil = *rng.choose(&["05VDC", "12VDC", "24VDC"]);
        let rating = match style {
            RelayStyle::Signal => "2A 30VDC",
            RelayStyle::Slim => "6A 250VAC",
            _ => "10A 250VAC",
        };
        let clear = style == RelayStyle::Power && rng.chance(0.3);
        let series = *rng.choose(&["HR3F", "KT1", "RL5", "PRJ", "MZ4"]);
        let (form, ratings): (&str, &[&str]) = match style {
            RelayStyle::Cube => ("SL-C", &["10A 250VAC 10A 125VAC", "10A 30VDC 10A 28VDC"]),
            RelayStyle::Slim => ("1A", &["6A 250VAC"]),
            RelayStyle::Signal => ("2C", &["2A 30VDC", "0.5A 125VAC"]),
            RelayStyle::Power => ("1C", &["16A 250VAC", "16A 30VDC"]),
        };
        let mut print = vec![format!("{series}-{coil}-{form}")];
        print.extend(ratings.iter().map(|r| r.to_string()));
        Self { style, color, clear, marking: vec![coil.into(), rating.into()], print }
    }

    fn contacts(&self) -> (u32, bool) {
        match self.style {
            RelayStyle::Slim => (1, false),
            RelayStyle::Signal => (2, true),
            _ => (1, true),
        }
    }

    pub fn size(&self) -> Vec3 {
        (match self.style {
            RelayStyle::Cube => Vec3::new(19.0, 15.5, 15.5),
            RelayStyle::Slim => Vec3::new(20.0, 12.5, 5.0),
            RelayStyle::Signal => Vec3::new(20.0, 9.8, 9.9),
            RelayStyle::Power => Vec3::new(29.0, 15.7, 12.7),
        }) * MM
    }

    fn pins(&self) -> Vec<Vec2> {
        let v: Vec<(f32, f32)> = match self.style {
            RelayStyle::Cube => vec![(-7.5, 0.0), (-5.5, -6.0), (-5.5, 6.0), (6.5, -6.0), (6.5, 6.0)],
            RelayStyle::Slim => vec![(-7.6, 0.0), (-2.5, 0.0), (5.0, 0.0), (7.6, 0.0)],
            RelayStyle::Signal => [-7.62, -5.08, 5.08, 7.62].iter().flat_map(|&x| [(x, -3.81), (x, 3.81)]).collect(),
            RelayStyle::Power => vec![(-12.3, -3.75), (-12.3, 3.75), (-2.3, 3.75), (12.3, -3.75), (12.3, 3.75)],
        };
        v.into_iter().map(|(x, z)| Vec2::new(x, z) * MM).collect()
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let name = match self.style {
            RelayStyle::Cube => "PCB relay, sugar cube",
            RelayStyle::Slim => "PCB relay, slim",
            RelayStyle::Signal => "Signal relay, DIP",
            RelayStyle::Power => "PCB power relay",
        };
        let mut part = Part::new(
            "pcb_relay",
            format!("{name} {}, {}{}", self.marking[0], self.marking[1], if self.clear { ", clear cover" } else { "" }),
        );
        let s = self.size();
        let base_m = part.material(finish::textured(rng, Vec3::splat(0.03)));
        let tin_m = part.material(finish::tin(rng));
        let base_h = 1.2 * MM;
        part.add(base_m, &rounded_box(Vec3::new(-0.5 * s.x, 0.3 * MM, -0.5 * s.z), Vec3::new(0.5 * s.x, base_h, 0.5 * s.z), 0.2 * MM));
        for (sx, sz) in [(1.0f32, 1.0f32), (-1.0, 1.0), (1.0, -1.0), (-1.0, -1.0)] {
            part.add(
                base_m,
                &cuboid(
                    Vec3::new(sx * 0.5 * s.x - sx * 1.5 * MM - 0.6 * MM, 0.0, sz * 0.5 * s.z - sz * 0.9 * MM - 0.3 * MM),
                    Vec3::new(sx * 0.5 * s.x - sx * 1.5 * MM + 0.6 * MM, 0.35 * MM, sz * 0.5 * s.z - sz * 0.9 * MM + 0.3 * MM),
                ),
            );
        }
        let cover_shape =
            rounded_box(Vec3::new(-0.5 * s.x, base_h - 0.05 * MM, -0.5 * s.z), Vec3::new(0.5 * s.x, s.y, 0.5 * s.z), 0.4 * MM);
        if self.clear {
            let cover_m = part.material(Material::thin_glass(Vec3::new(0.92, 0.92, 0.9)));
            part.add(cover_m, &cover_shape);
            let wire_m = part.material(enamel(rng));
            let steel_m = part.material(finish::zinc_plated(rng));
            let coil_at =
                Affine3A::from_translation(Vec3::new(-0.15 * s.x, base_h + 0.45 * s.y, 0.0)) * Affine3A::from_rotation_z(FRAC_PI_2);
            part.add(wire_m, &cylinder(0.32 * s.y, -0.25 * s.x, 0.25 * s.x, 0.5 * MM, 32).transformed(coil_at));
            part.add(base_m, &tube(0.15 * s.y, 0.38 * s.y, -0.27 * s.x, -0.25 * s.x, 0.0, 32).transformed(coil_at));
            part.add(base_m, &tube(0.15 * s.y, 0.38 * s.y, 0.25 * s.x, 0.27 * s.x, 0.0, 32).transformed(coil_at));
            part.add(steel_m, &cuboid(Vec3::new(0.12 * s.x, base_h, -0.3 * s.z), Vec3::new(0.15 * s.x, s.y - 1.0 * MM, 0.3 * s.z)));
            part.add(steel_m, &cuboid(Vec3::new(0.15 * s.x, s.y - 2.0 * MM, -0.3 * s.z), Vec3::new(0.42 * s.x, s.y - 1.2 * MM, 0.3 * s.z)));
            part.add(tin_m, &cuboid(Vec3::new(0.3 * s.x, base_h, -0.15 * s.z), Vec3::new(0.32 * s.x, s.y - 2.5 * MM, 0.15 * s.z)));
            part.add(tin_m, &cuboid(Vec3::new(0.38 * s.x, base_h, -0.15 * s.z), Vec3::new(0.4 * s.x, s.y - 2.5 * MM, 0.15 * s.z)));
        } else {
            let cover = finish::textured(rng, self.color);
            let cover_m = part.material(cover.clone());
            part.add(cover_m, &cover_shape);
            let wide = s.z > 6.0 * MM;
            let nub = if wide { Vec3::new(0.5 * s.x - 1.6 * MM, 0.0, 0.5 * s.z - 1.6 * MM) } else { Vec3::new(0.32 * s.x, 0.0, 0.0) };
            part.add(
                cover_m,
                &cylinder(0.6 * MM, s.y - 0.05 * MM, s.y + 0.4 * MM, 0.1 * MM, 16).transformed(Affine3A::from_translation(nub)),
            );
            let ink = linear_to_srgb8(if self.color.x > 0.5 { Vec3::splat(0.02) } else { Vec3::splat(0.85) });
            let (size, at) = if wide {
                (Vec2::new(s.x - 2.0 * MM, s.z - 2.0 * MM), Affine3A::from_translation(Vec3::Y * s.y))
            } else {
                let h = s.y - base_h - 2.0 * MM;
                (Vec2::new(s.x - 2.0 * MM, h), face(-Vec3::Z, Vec3::Y, Vec3::new(0.0, base_h + 1.0 * MM + 0.5 * h, -0.5 * s.z)))
            };
            let mut canvas = print_canvas(size, 16.0, self.color);
            let (w, h) = (canvas.w as f32, canvas.h as f32);
            let (poles, changeover) = self.contacts();
            let side = w > 1.6 * h;
            let (text_w, text_h) = if side { (0.62 * w, h) } else { (w, 0.58 * h) };
            let lines = self.print.len() as f32;
            let line = (text_h / (lines + 0.6)).min(0.16 * h);
            for (k, l) in self.print.iter().enumerate() {
                let size = if k == 0 { 0.62 * line } else { 0.5 * line };
                canvas.text(0.5 * text_w, h - (k as f32 + 0.75) * line, size, 0.92 * text_w, l, ink);
            }
            let (lo, hi) = if side {
                (Vec2::new(text_w, 0.08 * h), Vec2::new(w, 0.92 * h))
            } else {
                (Vec2::new(0.2 * w, 0.0), Vec2::new(0.8 * w, h - text_h))
            };
            relay_diagram(&mut canvas, lo, hi, poles, changeover, ink);
            print(&mut part, &cover, &canvas, size, at);
        }
        let flat = if self.style == RelayStyle::Signal { (0.5 * MM, 0.25 * MM) } else { (0.9 * MM, 0.35 * MM) };
        for p in self.pins() {
            part.add(
                tin_m,
                &cuboid(
                    Vec3::new(p.x - 0.5 * flat.0, -LEAD_BELOW, p.y - 0.5 * flat.1),
                    Vec3::new(p.x + 0.5 * flat.0, 0.5 * MM, p.y + 0.5 * flat.1),
                ),
            );
        }
        part.hull(hull::cuboid(Vec3::new(-0.5 * s.x, 0.0, -0.5 * s.z), Vec3::new(0.5 * s.x, s.y, 0.5 * s.z)));
        part.hull(hull::cuboid(Vec3::new(-0.45 * s.x, -LEAD_BELOW, -0.45 * s.z), Vec3::new(0.45 * s.x, 0.0, 0.45 * s.z)));
        part
    }
}

fn relay_diagram(c: &mut Canvas, lo: Vec2, hi: Vec2, poles: u32, changeover: bool, ink: [u8; 3]) {
    let size = hi - lo;
    let w = (0.035 * size.y).max(1.2);
    let col = size.x / (1 + poles) as f32;
    let mid = lo.y + 0.5 * size.y;
    let (bottom, top) = (lo.y + 0.12 * size.y, hi.y - 0.12 * size.y);
    let dot = |c: &mut Canvas, p: Vec2| {
        let r = 1.8 * w;
        let mut y = -r;
        while y <= r {
            let x = (r * r - y * y).max(0.0).sqrt();
            c.fill(p.x - x, p.y + y - 0.5, p.x + x, p.y + y + 0.5, ink);
            y += 1.0;
        }
    };
    let cx = lo.x + 0.5 * col;
    let (a, b) = (Vec2::new(cx - 0.2 * col, mid - 0.18 * size.y), Vec2::new(cx + 0.2 * col, mid + 0.18 * size.y));
    for (p, q) in [(a, Vec2::new(b.x, a.y)), (Vec2::new(b.x, a.y), b), (b, Vec2::new(a.x, b.y)), (Vec2::new(a.x, b.y), a), (a, b)] {
        draw_line(c, p, q, w, ink);
    }
    for (from, to) in [(b.y, top), (a.y, bottom)] {
        draw_line(c, Vec2::new(cx, from), Vec2::new(cx, to), w, ink);
        dot(c, Vec2::new(cx, to));
    }
    let contact = mid + 0.2 * size.y;
    let mut last = Vec2::ZERO;
    for k in 0..poles {
        let x0 = lo.x + (k + 1) as f32 * col;
        let com = Vec2::new(x0 + 0.5 * col, bottom);
        let pivot = Vec2::new(com.x, mid - 0.08 * size.y);
        draw_line(c, com, pivot, w, ink);
        dot(c, com);
        let tip = Vec2::new(x0 + if changeover { 0.24 } else { 0.7 } * col, contact - 1.2 * w);
        draw_line(c, pivot, tip, w, ink);
        last = pivot.lerp(tip, 0.5);
        let terminals: &[(f32, f32)] = if changeover { &[(0.18, 0.36), (0.82, 0.64)] } else { &[(0.82, 0.64)] };
        for &(at, stub) in terminals {
            let t = Vec2::new(x0 + at * col, top);
            draw_line(c, t, Vec2::new(t.x, contact), w, ink);
            draw_line(c, Vec2::new(t.x, contact), Vec2::new(x0 + stub * col, contact), w, ink);
            dot(c, t);
        }
    }
    let (from, to) = (Vec2::new(b.x + 2.0 * w, mid), Vec2::new(last.x, mid));
    let n = ((to.x - from.x) / (4.0 * w)).floor().max(1.0) as u32;
    for i in 0..n {
        let x = from.x + i as f32 * 4.0 * w;
        draw_line(c, Vec2::new(x, mid), Vec2::new((x + 2.0 * w).min(to.x), mid), w, ink);
    }
}

impl OnBoard for PcbRelay {
    fn extent(&self) -> (Vec2, Vec2) {
        let s = self.size();
        (-0.5 * Vec2::new(s.x, s.z), 0.5 * Vec2::new(s.x, s.z))
    }
    fn height(&self) -> f32 {
        self.size().y
    }
    fn holes(&self) -> Vec<(Vec2, f32)> {
        let d = if self.style == RelayStyle::Signal { 0.8 * MM } else { 1.3 * MM };
        self.pins().into_iter().map(|p| (p, d)).collect()
    }
}

pub fn pcb_relay(rng: &mut Rng) -> Part {
    PcbRelay::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BoardHeatsinkStyle {
    Stamped,
    Extruded { fins: u32 },
    Chip { pin_fins: bool },
    Fan { hole_spacing: f32 },
}

#[derive(Clone, Debug)]
pub struct BoardHeatsink {
    pub style: BoardHeatsinkStyle,
    pub size: Vec3,
    pub hole_height: f32,
    pub color: Option<Vec3>,
}

impl BoardHeatsink {
    pub fn sample(rng: &mut Rng) -> Self {
        match rng.below(8) {
            0 | 1 => Self::stamped(rng),
            2 | 3 => Self::extruded(rng),
            4 | 5 => Self::chip(*rng.choose(&[10.0, 14.0, 19.0, 23.0, 30.0, 40.0]) * MM, rng),
            _ => Self::for_fan(*rng.choose(&[40.0, 50.0, 60.0]), rng),
        }
    }

    fn finish_color(rng: &mut Rng) -> Option<Vec3> {
        match rng.below(6) {
            0..=2 => Some(Vec3::splat(0.025)),
            3 => Some(Vec3::new(0.03, 0.1, 0.45)),
            _ => None,
        }
    }

    pub fn stamped(rng: &mut Rng) -> Self {
        let h = *rng.choose(&[19.0, 21.0, 25.0]) * MM;
        Self {
            style: BoardHeatsinkStyle::Stamped,
            size: Vec3::new(19.0 * MM, h, 12.7 * MM),
            hole_height: 15.0 * MM,
            color: Some(Vec3::splat(0.025)),
        }
    }

    pub fn extruded(rng: &mut Rng) -> Self {
        let h = *rng.choose(&[25.4, 38.1, 50.8]) * MM;
        let w = *rng.choose(&[21.0, 25.0, 30.0]) * MM;
        Self {
            style: BoardHeatsinkStyle::Extruded { fins: 2 * rng.count(&(2..4)) },
            size: Vec3::new(w, h, rng.range(&(10.0..16.0)) * MM),
            hole_height: 15.0 * MM,
            color: Self::finish_color(rng),
        }
    }

    pub fn chip(side: f32, rng: &mut Rng) -> Self {
        let h = (side * rng.range(&(0.35..0.6))).clamp(5.0 * MM, 15.0 * MM);
        Self {
            style: BoardHeatsinkStyle::Chip { pin_fins: rng.chance(0.4) },
            size: Vec3::new(side, h, side),
            hole_height: 0.0,
            color: Self::finish_color(rng),
        }
    }

    pub fn for_fan(fan: f32, rng: &mut Rng) -> Self {
        let spacing = match fan as u32 {
            40 => 32.0,
            50 => 40.0,
            60 => 50.0,
            70 => 60.0,
            _ => 71.5,
        };
        let h = *rng.choose(&[10.0, 15.0, 20.0, 25.0]) * MM;
        Self {
            style: BoardHeatsinkStyle::Fan { hole_spacing: spacing * MM },
            size: Vec3::new(fan * MM, h, fan * MM),
            hole_height: 0.0,
            color: Self::finish_color(rng),
        }
    }

    pub fn fan_holes(&self) -> Vec<Vec3> {
        match self.style {
            BoardHeatsinkStyle::Fan { hole_spacing: s } => [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]
                .iter()
                .map(|&(a, b)| Vec3::new(a * 0.5 * s, self.size.y, b * 0.5 * s))
                .collect(),
            _ => Vec::new(),
        }
    }

    fn comb(z0: f32, z1: f32, h: f32, base: f32, fins: u32, t: f32, channels: &[f32]) -> Vec<Vec2> {
        let mut pts = vec![Vec2::new(z0, 0.0), Vec2::new(z1, 0.0)];
        let mut tops: Vec<(f32, f32, bool)> = (0..fins)
            .map(|i| {
                let c = z0 + 0.5 * t + (z1 - z0 - t) * i as f32 / (fins - 1) as f32;
                (c - 0.5 * t, c + 0.5 * t, false)
            })
            .collect();
        for &c in channels {
            let w = 3.6 * MM;
            tops.retain(|f| f.1 < c - 0.5 * w - 0.6 * MM || f.0 > c + 0.5 * w + 0.6 * MM);
            tops.push((c - 0.5 * w, c + 0.5 * w, true));
        }
        tops.sort_by(|a, b| a.0.total_cmp(&b.0));
        tops.reverse();
        for (a, b, channel) in tops {
            if channel {
                let slot = 1.25 * MM;
                let c = 0.5 * (a + b);
                pts.extend([
                    Vec2::new(b, base),
                    Vec2::new(b, h),
                    Vec2::new(c + slot, h),
                    Vec2::new(c + slot, h - 6.0 * MM),
                    Vec2::new(c - slot, h - 6.0 * MM),
                    Vec2::new(c - slot, h),
                    Vec2::new(a, h),
                    Vec2::new(a, base),
                ]);
            } else {
                pts.extend([Vec2::new(b, base), Vec2::new(b, h), Vec2::new(a, h), Vec2::new(a, base)]);
            }
        }
        pts.dedup_by(|a, b| a.distance(*b) < 1e-7);
        if pts.first().map(|p| p.distance(*pts.last().unwrap()) < 1e-7) == Some(true) {
            pts.pop();
        }
        pts
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let s = self.size;
        let what = match self.style {
            BoardHeatsinkStyle::Stamped => "Stamped TO-220 heat sink".to_string(),
            BoardHeatsinkStyle::Extruded { fins } => format!("Extruded TO-220 heat sink, {fins} fins"),
            BoardHeatsinkStyle::Chip { pin_fins } => format!("Chip heat sink, {}", if pin_fins { "pin fins" } else { "straight fins" }),
            BoardHeatsinkStyle::Fan { .. } => "Fan heat sink".to_string(),
        };
        let finish_name = match self.color {
            None => "natural",
            Some(c) if c.z > 0.2 => "blue anodized",
            Some(_) => "black anodized",
        };
        let mut part = Part::new(
            "board_heatsink",
            format!("{what} {}×{}×{} mm, {finish_name}", metric::mm(s.x, 2), metric::mm(s.z, 2), metric::mm(s.y, 2)),
        );
        let alu_m = part.material(finish::anodized(rng, self.color));
        let tin_m = part.material(finish::tin(rng));
        match self.style {
            BoardHeatsinkStyle::Stamped => {
                let t = 1.5 * MM;
                let hole: Vec<Vec2> = circle_at(Vec2::new(0.0, self.hole_height), 1.7 * MM, 24);
                let plate = [
                    Vec2::new(-0.5 * s.x + 1.5 * MM, 0.6 * MM),
                    Vec2::new(0.5 * s.x - 1.5 * MM, 0.6 * MM),
                    Vec2::new(0.5 * s.x - 1.5 * MM, s.y),
                    Vec2::new(-0.5 * s.x + 1.5 * MM, s.y),
                ];
                part.add(alu_m, &prism(&plate, &[hole], 0.0, t, 0.0));
                let wing = crate::mesh::strip(
                    &crate::mesh::bent(
                        &[
                            Vec2::new(0.5 * s.x - 2.5 * MM, 0.5 * t),
                            Vec2::new(0.5 * s.x - 0.5 * t, 0.5 * t),
                            Vec2::new(0.5 * s.x - 0.5 * t, s.z - 3.0 * MM),
                            Vec2::new(0.5 * s.x + 2.0 * MM, s.z - 0.5 * t),
                        ],
                        1.2 * MM,
                    ),
                    t,
                );
                for k in [-1.0f32, 1.0] {
                    part.add(
                        alu_m,
                        &plate_xz(&wing.iter().map(|p| Vec2::new(p.x, p.y)).collect::<Vec<_>>(), &[], 0.6 * MM, s.y, 0.0)
                            .transformed(Affine3A::from_scale(Vec3::new(k, 1.0, 1.0))),
                    );
                }
                for k in [-1.0f32, 1.0] {
                    part.add(
                        tin_m,
                        &cuboid(Vec3::new(k * 5.0 * MM - 1.0 * MM, -LEAD_BELOW, 0.0), Vec3::new(k * 5.0 * MM + 1.0 * MM, 0.7 * MM, t)),
                    );
                }
                part.hull(hull::cuboid(Vec3::new(-0.5 * s.x - 2.8 * MM, 0.6 * MM, 0.0), Vec3::new(0.5 * s.x + 2.8 * MM, s.y, s.z)));
                part.hull(hull::cuboid(Vec3::new(-6.0 * MM, -LEAD_BELOW, 0.0), Vec3::new(6.0 * MM, 0.6 * MM, t)));
            }
            BoardHeatsinkStyle::Extruded { fins } => {
                let base = 2.0 * MM;
                let hole: Vec<Vec2> = circle_at(Vec2::new(0.0, self.hole_height), 1.7 * MM, 24);
                let plate = [Vec2::new(-0.5 * s.x, 0.0), Vec2::new(0.5 * s.x, 0.0), Vec2::new(0.5 * s.x, s.y), Vec2::new(-0.5 * s.x, s.y)];
                part.add(alu_m, &prism(&plate, &[hole], 0.0, base, 0.0));
                let t = 1.2 * MM;
                let mut fin_shape = Shape::new();
                for i in 0..fins {
                    let x = -0.5 * s.x + 0.5 * t + (s.x - t) * i as f32 / (fins - 1) as f32;
                    fin_shape.append(&cuboid(Vec3::new(x - 0.5 * t, 0.0, base - 0.01 * MM), Vec3::new(x + 0.5 * t, s.y, s.z)));
                }
                part.add(alu_m, &fin_shape);
                for k in [-1.0f32, 1.0] {
                    part.add(
                        tin_m,
                        &cylinder(0.8 * MM, -LEAD_BELOW, 0.5 * MM, 0.2 * MM, 12).transformed(Affine3A::from_translation(Vec3::new(
                            k * (0.5 * s.x - 3.0 * MM),
                            0.0,
                            0.5 * base,
                        ))),
                    );
                }
                part.hull(hull::cuboid(Vec3::new(-0.5 * s.x, 0.0, 0.0), Vec3::new(0.5 * s.x, s.y, s.z)));
                part.hull(hull::cuboid(Vec3::new(-0.5 * s.x + 2.0 * MM, -LEAD_BELOW, 0.0), Vec3::new(0.5 * s.x - 2.0 * MM, 0.0, base)));
            }
            BoardHeatsinkStyle::Chip { pin_fins } => {
                let tape_m = part.material(Material::plastic(Vec3::new(0.55, 0.55, 0.52), 0.7));
                let tape = 0.25 * MM;
                part.add(tape_m, &cuboid(Vec3::new(-0.48 * s.x, 0.0, -0.48 * s.z), Vec3::new(0.48 * s.x, tape, 0.48 * s.z)));
                let base = (0.12 * s.y).max(1.5 * MM);
                part.add(alu_m, &cuboid(Vec3::new(-0.5 * s.x, tape, -0.5 * s.z), Vec3::new(0.5 * s.x, tape + base, 0.5 * s.z)));
                let n = ((s.x / (2.4 * MM)) as u32).clamp(4, 14);
                let pitch = s.x / n as f32;
                let t = 0.45 * pitch;
                let mut fins_shape = Shape::new();
                for i in 0..n {
                    let x = -0.5 * s.x + (i as f32 + 0.5) * pitch;
                    if pin_fins {
                        for j in 0..n {
                            let z = -0.5 * s.z + (j as f32 + 0.5) * pitch;
                            fins_shape.append(&cuboid(
                                Vec3::new(x - 0.5 * t, tape + base - 0.01 * MM, z - 0.5 * t),
                                Vec3::new(x + 0.5 * t, s.y, z + 0.5 * t),
                            ));
                        }
                    } else {
                        fins_shape.append(&cuboid(
                            Vec3::new(x - 0.5 * t, tape + base - 0.01 * MM, -0.5 * s.z),
                            Vec3::new(x + 0.5 * t, s.y, 0.5 * s.z),
                        ));
                    }
                }
                part.add(alu_m, &fins_shape);
                part.hull(hull::cuboid(Vec3::new(-0.5 * s.x, 0.0, -0.5 * s.z), Vec3::new(0.5 * s.x, s.y, 0.5 * s.z)));
                part.symmetry(rrender_model::Symmetry::cyclic(Vec3::Y, if pin_fins { 4 } else { 2 }));
            }
            BoardHeatsinkStyle::Fan { hole_spacing } => {
                let base = 3.0 * MM;
                let fins = ((s.z / (2.8 * MM)) as u32).max(8);
                let profile = Self::comb(-0.5 * s.z, 0.5 * s.z, s.y, base, fins, 1.0 * MM, &[-0.5 * hole_spacing, 0.5 * hole_spacing]);
                part.add(alu_m, &extrude_x(&profile, &[], -0.5 * s.x, 0.5 * s.x, 0.0));
                part.hull(hull::cuboid(Vec3::new(-0.5 * s.x, 0.0, -0.5 * s.z), Vec3::new(0.5 * s.x, s.y, 0.5 * s.z)));
                part.symmetry(rrender_model::Symmetry::cyclic(Vec3::Y, 2));
            }
        }
        part
    }
}

impl OnBoard for BoardHeatsink {
    fn extent(&self) -> (Vec2, Vec2) {
        let s = self.size;
        match self.style {
            BoardHeatsinkStyle::Stamped => (Vec2::new(-0.5 * s.x - 2.8 * MM, 0.0), Vec2::new(0.5 * s.x + 2.8 * MM, s.z)),
            BoardHeatsinkStyle::Extruded { .. } => (Vec2::new(-0.5 * s.x, 0.0), Vec2::new(0.5 * s.x, s.z)),
            _ => (-0.5 * Vec2::new(s.x, s.z), 0.5 * Vec2::new(s.x, s.z)),
        }
    }
    fn height(&self) -> f32 {
        self.size.y
    }
    fn holes(&self) -> Vec<(Vec2, f32)> {
        let s = self.size;
        match self.style {
            BoardHeatsinkStyle::Stamped => vec![(Vec2::new(-5.0 * MM, 0.75 * MM), 2.8 * MM), (Vec2::new(5.0 * MM, 0.75 * MM), 2.8 * MM)],
            BoardHeatsinkStyle::Extruded { .. } => {
                [-1.0, 1.0].iter().map(|&k| (Vec2::new(k * (0.5 * s.x - 3.0 * MM), 1.0 * MM), 1.9 * MM)).collect()
            }
            _ => Vec::new(),
        }
    }
}

pub fn board_heatsink(rng: &mut Rng) -> Part {
    BoardHeatsink::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum TransformerStyle {
    Ferrite,
    Encapsulated,
    Laminated,
}

#[derive(Clone, Debug)]
pub struct Transformer {
    pub style: TransformerStyle,
    pub core: Vec3,
    pub leg: f32,
    pub pins: u32,
    pub pitch: f32,
    pub tape: Vec3,
    pub marking: Vec<String>,
    pub print: Vec<String>,
}

impl Transformer {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::new(
            *rng.choose(&[
                TransformerStyle::Ferrite,
                TransformerStyle::Ferrite,
                TransformerStyle::Encapsulated,
                TransformerStyle::Laminated,
            ]),
            rng,
        )
    }

    pub fn new(style: TransformerStyle, rng: &mut Rng) -> Self {
        let (core, leg, pins, pitch) = match style {
            TransformerStyle::Ferrite => *rng.choose(&[
                (Vec3::new(16.0, 14.2, 4.8), 4.0, 5, 3.75),
                (Vec3::new(19.1, 16.0, 4.8), 4.8, 5, 3.75),
                (Vec3::new(20.0, 20.0, 5.9), 5.9, 5, 5.0),
                (Vec3::new(25.4, 19.2, 6.35), 6.35, 6, 5.0),
            ]),
            TransformerStyle::Encapsulated => *rng.choose(&[
                (Vec3::new(32.5, 22.5, 27.5), 0.0, 4, 5.0),
                (Vec3::new(38.0, 27.0, 32.5), 0.0, 5, 5.0),
                (Vec3::new(42.0, 30.0, 35.0), 0.0, 5, 6.0),
            ]),
            TransformerStyle::Laminated => *rng.choose(&[
                (Vec3::new(30.0, 25.0, 10.5), 10.0, 4, 5.0),
                (Vec3::new(38.0, 31.8, 13.6), 12.7, 5, 5.0),
                (Vec3::new(48.0, 40.0, 16.0), 16.0, 5, 7.5),
            ]),
        };
        let tape = *rng.choose(&[Vec3::new(0.85, 0.65, 0.05), Vec3::new(0.85, 0.65, 0.05), Vec3::splat(0.8), Vec3::new(0.08, 0.2, 0.55)]);
        let (va, power): (&str, f32) = *rng.choose(&[("1.5VA", 1.5), ("3.2VA", 3.2), ("5VA", 5.0), ("10VA", 10.0)]);
        let (out, windings, volts) = *rng.choose(&[("2X6V", 2.0, 6.0), ("2X9V", 2.0, 9.0), ("2X12V", 2.0, 12.0), ("1X15V", 1.0, 15.0)]);
        let series = *rng.choose(&["ET", "VTR", "PT", "BV"]);
        let milliamps = (1000.0 * power / (windings * volts)).round();
        let print = vec![
            format!("{series} {}/{}/{}", va.trim_end_matches("VA"), windings, volts),
            "PRI 230V 50/60HZ".into(),
            format!("SEC {out} {}{milliamps}MA", if windings > 1.0 { "2X" } else { "" }),
            format!("{va} TA 70C"),
        ];
        Self {
            style,
            core: core * MM,
            leg: leg * MM,
            pins,
            pitch: pitch * MM,
            tape,
            marking: vec!["230V 50HZ".into(), format!("{out} {va}")],
            print,
        }
    }

    fn winding(&self) -> f32 {
        0.5 * self.core.x - self.leg - 0.4 * MM
    }

    fn depth(&self) -> f32 {
        match self.style {
            TransformerStyle::Encapsulated => self.core.z,
            _ => self.core.z + 2.0 * self.winding() + 4.0 * MM,
        }
    }

    fn pin_centers(&self) -> Vec<Vec2> {
        let z = 0.5 * self.depth() - 1.5 * MM;
        (0..self.pins)
            .flat_map(|i| {
                let x = (i as f32 - 0.5 * (self.pins as f32 - 1.0)) * self.pitch;
                [Vec2::new(x, -z), Vec2::new(x, z)]
            })
            .collect()
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let c = self.core;
        let name = match self.style {
            TransformerStyle::Ferrite => {
                format!("SMPS transformer, ferrite core {}×{}×{} mm", metric::mm(c.x, 2), metric::mm(c.y, 2), metric::mm(c.z, 2))
            }
            TransformerStyle::Encapsulated => format!("Encapsulated PCB transformer {} {}", self.marking[0], self.marking[1]),
            TransformerStyle::Laminated => format!("PCB transformer, EI{} lamination stack", (c.x / MM).round()),
        };
        let mut part = Part::new("transformer", name);
        let tin_m = part.material(finish::tin(rng));
        for p in self.pin_centers() {
            part.add(
                tin_m,
                &cylinder(0.4 * MM, -LEAD_BELOW, 1.0 * MM, 0.12 * MM, 12).transformed(Affine3A::from_translation(Vec3::new(p.x, 0.0, p.y))),
            );
        }
        let d = self.depth();
        if self.style == TransformerStyle::Encapsulated {
            let case_color = if rng.chance(0.6) { Vec3::splat(0.03) } else { Vec3::splat(0.25) };
            let case = finish::textured(rng, case_color);
            let case_m = part.material(case.clone());
            let foot = 0.6 * MM;
            part.add(case_m, &rounded_box(Vec3::new(-0.5 * c.x, foot, -0.5 * c.z), Vec3::new(0.5 * c.x, c.y, 0.5 * c.z), 1.2 * MM));
            for (sx, sz) in [(1.0f32, 1.0f32), (-1.0, 1.0), (1.0, -1.0), (-1.0, -1.0)] {
                let at = Vec3::new(sx * (0.5 * c.x - 1.8 * MM), 0.0, sz * (0.5 * c.z - 1.8 * MM));
                part.add(case_m, &cuboid(at - Vec3::new(1.0 * MM, 0.0, 1.0 * MM), at + Vec3::new(1.0 * MM, foot + 0.1 * MM, 1.0 * MM)));
            }
            let fill_m = part.material(Material::plastic(Vec3::splat(0.02), 0.45));
            part.add(
                fill_m,
                &plate_xz(&rounded_rect(Vec2::new(c.x - 2.4 * MM, c.z - 2.4 * MM), 0.6 * MM), &[], foot - 0.01 * MM, foot + 0.3 * MM, 0.0),
            );
            let ink = linear_to_srgb8(Vec3::splat(0.8));
            let size = Vec2::new(c.x - 4.0 * MM, c.z - 4.0 * MM);
            let mut canvas = print_canvas(size, 12.0, case_color);
            let (w, h) = (canvas.w as f32, canvas.h as f32);
            let line = 0.17 * h;
            for (k, l) in self.print.iter().enumerate() {
                let size = if k == 0 { 0.75 * line } else { 0.55 * line };
                canvas.text(0.42 * w, h - (k as f32 + 0.8) * line, size, 0.8 * w, l, ink);
            }
            let r = 0.075 * h;
            let lw = (0.012 * h).max(1.2);
            let ring = |canvas: &mut Canvas, center: Vec2| {
                let n = 28;
                for i in 0..n {
                    let (a, b) = (std::f32::consts::TAU * i as f32 / n as f32, std::f32::consts::TAU * (i + 1) as f32 / n as f32);
                    draw_line(canvas, center + r * Vec2::from_angle(a), center + r * Vec2::from_angle(b), lw, ink);
                }
            };
            let y = 0.17 * h;
            for (k, framed) in [(0.0f32, false), (1.0, true)] {
                let x = 0.25 * w + k * 0.3 * w;
                ring(&mut canvas, Vec2::new(x - 0.6 * r, y));
                ring(&mut canvas, Vec2::new(x + 0.6 * r, y));
                if framed {
                    let (a, b) = (Vec2::new(x - 2.0 * r, y - 1.4 * r), Vec2::new(x + 2.0 * r, y + 1.4 * r));
                    for (p, q) in [(a, Vec2::new(b.x, a.y)), (Vec2::new(b.x, a.y), b), (b, Vec2::new(a.x, b.y)), (Vec2::new(a.x, b.y), a)] {
                        draw_line(&mut canvas, p, q, lw, ink);
                    }
                }
            }
            print(&mut part, &case, &canvas, size, Affine3A::from_translation(Vec3::Y * c.y));
            part.hull(hull::cuboid(Vec3::new(-0.5 * c.x, 0.0, -0.5 * c.z), Vec3::new(0.5 * c.x, c.y, 0.5 * c.z)));
            part.hull(hull::cuboid(
                Vec3::new(-0.5 * c.x + 2.0 * MM, -LEAD_BELOW, -0.5 * c.z + 1.0 * MM),
                Vec3::new(0.5 * c.x - 2.0 * MM, 0.0, 0.5 * c.z - 1.0 * MM),
            ));
            return part;
        }
        let laminated = self.style == TransformerStyle::Laminated;
        let core_m = part.material(if laminated { finish::phosphated(rng) } else { ferrite(rng) });
        let bobbin_m = part.material(finish::textured(rng, Vec3::splat(0.03)));
        let tape_m = part.material(Material::plastic(self.tape, 0.35).clearcoat(0.6, 0.1));
        let y0 = 2.0 * MM;
        let outer = 0.5 * self.leg;
        let yoke = 0.5 * self.leg;
        let win_x = (0.5 * self.leg, 0.5 * c.x - outer);
        let win_y = (y0 + yoke, y0 + c.y - yoke);
        let outline =
            [Vec2::new(-0.5 * c.x, y0), Vec2::new(0.5 * c.x, y0), Vec2::new(0.5 * c.x, y0 + c.y), Vec2::new(-0.5 * c.x, y0 + c.y)];
        let windows: Vec<Vec<Vec2>> = [-1.0f32, 1.0]
            .iter()
            .map(|&k| {
                let (a, b) = (k * win_x.0, k * win_x.1);
                vec![Vec2::new(a.min(b), win_y.0), Vec2::new(a.max(b), win_y.0), Vec2::new(a.max(b), win_y.1), Vec2::new(a.min(b), win_y.1)]
            })
            .collect();
        part.add(core_m, &prism(&outline, &windows, -0.5 * c.z, 0.5 * c.z, 0.15 * MM));
        let seam_y = if laminated { win_y.1 } else { y0 + 0.5 * c.y };
        let seam_m = part.material(Material::plastic(Vec3::splat(0.01), 0.8));
        part.add(
            seam_m,
            &cuboid(
                Vec3::new(-0.5 * c.x - 0.01 * MM, seam_y - 0.04 * MM, -0.5 * c.z - 0.01 * MM),
                Vec3::new(0.5 * c.x + 0.01 * MM, seam_y + 0.04 * MM, 0.5 * c.z + 0.01 * MM),
            ),
        );
        if !laminated {
            let w = self.winding();
            let band = rounded_rect(Vec2::new(c.x + 0.2 * MM, c.z + 2.0 * w + 0.2 * MM), 0.6 * MM);
            let inner = rounded_rect(Vec2::new(c.x, c.z + 2.0 * w), 0.5 * MM);
            let half = 0.22 * c.y;
            part.add(tape_m, &plate_xz(&band, &[inner], seam_y - half, seam_y + half, 0.05 * MM));
        }
        let w = self.winding();
        let wind = rounded_rect(Vec2::new(self.leg + 2.0 * w, c.z + 2.0 * w), 0.8 * w);
        let hole = rounded_rect(Vec2::new(self.leg + 0.2 * MM, c.z + 0.2 * MM), 0.2 * MM);
        part.add(tape_m, &plate_xz(&wind, &[hole], win_y.0 + 0.7 * MM, win_y.1 - 0.7 * MM, 0.3 * MM));
        let flange = rounded_rect(Vec2::new(self.leg + 2.0 * w + 0.6 * MM, c.z + 2.0 * w + 0.6 * MM), 0.6 * MM);
        let leg_hole = rounded_rect(Vec2::new(self.leg + 0.1 * MM, c.z + 0.1 * MM), 0.1 * MM);
        for (ya, yb) in [(win_y.0, win_y.0 + 0.7 * MM), (win_y.1 - 0.7 * MM, win_y.1)] {
            part.add(bobbin_m, &plate_xz(&flange, std::slice::from_ref(&leg_hole), ya, yb, 0.1 * MM));
        }
        let carrier_x = 0.5 * (self.pins as f32 * self.pitch).max(self.leg + 2.0 * w + 0.6 * MM);
        for k in [-1.0f32, 1.0] {
            let z_in = 0.5 * c.z + 0.3 * MM;
            part.add(
                bobbin_m,
                &cuboid(Vec3::new(-carrier_x, 0.0, z_in), Vec3::new(carrier_x, win_y.0 + 0.7 * MM, 0.5 * d))
                    .transformed(Affine3A::from_scale(Vec3::new(1.0, 1.0, k))),
            );
        }
        let wire_m = part.material(enamel(rng));
        for p in self.pin_centers() {
            part.add(
                wire_m,
                &tube(0.4 * MM, 0.55 * MM, win_y.0 + 0.7 * MM, win_y.0 + 1.4 * MM, 0.0, 12)
                    .transformed(Affine3A::from_translation(Vec3::new(p.x, 0.0, p.y))),
            );
            part.add(
                tin_m,
                &cylinder(0.4 * MM, win_y.0 + 0.6 * MM, win_y.0 + 1.6 * MM, 0.1 * MM, 12)
                    .transformed(Affine3A::from_translation(Vec3::new(p.x, 0.0, p.y))),
            );
        }
        part.hull(hull::cuboid(Vec3::new(-0.5 * c.x, y0, -0.5 * c.z), Vec3::new(0.5 * c.x, y0 + c.y, 0.5 * c.z)));
        part.hull(hull::cuboid(Vec3::new(-carrier_x, 0.0, -0.5 * d), Vec3::new(carrier_x, win_y.0 + 0.7 * MM, 0.5 * d)));
        part.hull(hull::cuboid(
            Vec3::new(-0.5 * self.leg - w, win_y.0, -0.5 * c.z - w),
            Vec3::new(0.5 * self.leg + w, win_y.1, 0.5 * c.z + w),
        ));
        part.hull(hull::cuboid(Vec3::new(-carrier_x, -LEAD_BELOW, -0.5 * d + 1.0 * MM), Vec3::new(carrier_x, 0.0, 0.5 * d - 1.0 * MM)));
        part
    }
}

impl OnBoard for Transformer {
    fn extent(&self) -> (Vec2, Vec2) {
        let x = 0.5 * self.core.x.max(self.pins as f32 * self.pitch);
        (Vec2::new(-x, -0.5 * self.depth()), Vec2::new(x, 0.5 * self.depth()))
    }
    fn height(&self) -> f32 {
        if self.style == TransformerStyle::Encapsulated { self.core.y } else { 2.0 * MM + self.core.y }
    }
    fn holes(&self) -> Vec<(Vec2, f32)> {
        self.pin_centers().into_iter().map(|p| (p, 1.1 * MM)).collect()
    }
}

pub fn transformer(rng: &mut Rng) -> Part {
    Transformer::sample(rng).build(rng)
}
