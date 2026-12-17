use std::f32::consts::{FRAC_PI_2, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::Finish;
use crate::families::handling::shapes::plate;
use crate::mesh::{Corner, arc, convex_hull, densify, radial, revolve, rounded, segments_for};
use crate::metric::MM;
use crate::{Joint, Part, hull};

fn nylon(rng: &mut Rng) -> Finish {
    let (name, color) = match rng.below(10) {
        0..=5 => ("black", Vec3::splat(rng.range(&(0.015..0.03)))),
        6..=7 => ("white", Vec3::new(0.78, 0.78, 0.74)),
        8 => ("natural", Vec3::new(0.72, 0.68, 0.56)),
        _ => ("gray", Vec3::new(0.22, 0.23, 0.24)),
    };
    Finish::new(name, Material::plastic(color, rng.range(&(0.35..0.55))))
}

#[derive(Clone, Debug)]
pub struct PushRivet {
    pub hole: f32,
    pub head_d: f32,
    pub grip: f32,
    pub legs: u32,
    pub domed: bool,
    pub finish: Finish,
}

impl PushRivet {
    pub fn sample(rng: &mut Rng) -> Self {
        let hole = *rng.choose(&[3.0f32, 4.0, 5.0, 6.0, 6.0, 6.5, 7.0, 8.0]);
        Self::for_hole(hole, rng)
    }

    pub fn for_hole(hole: f32, rng: &mut Rng) -> Self {
        let head_d = (hole * rng.range(&(2.0..3.0))).round();
        let grip = (hole * rng.range(&(1.2..2.4)) + 3.0).round();
        let legs = *rng.choose(&[2u32, 2, 4]);
        let domed = rng.chance(0.6);
        Self { hole, head_d, grip, legs, domed, finish: nylon(rng) }
    }

    pub fn hole_diameter(&self) -> f32 {
        self.hole * MM
    }

    pub fn length(&self) -> f32 {
        self.grip * MM
    }

    pub fn grip_range(&self) -> (f32, f32) {
        (0.2 * self.length(), 0.55 * self.length())
    }

    pub fn head_height(&self) -> f32 {
        if self.domed { (0.22 * self.head_d).max(1.6) * MM } else { (0.12 * self.head_d).max(1.2) * MM }
    }

    pub fn build(&self, _rng: &mut Rng) -> Part {
        let Self { hole, head_d, grip, legs, domed, .. } = *self;
        let material = self.finish.material.clone();
        let head_name = if domed { "dome head" } else { "flat head" };
        let mut part =
            Part::new("push_rivet", format!("Push rivet {hole}×{grip:.0}, {head_name} {head_d:.0}, PA 6.6 {}", self.finish.name));
        let body = part.material(material.clone());

        let (rh, r, l) = (0.5 * head_d * MM, 0.5 * hole * MM * 0.96, grip * MM);
        let pin_r = 0.32 * r;
        let hh = self.head_height();
        let pin_hole = pin_r + 0.25 * MM;
        let mut pts = vec![Vec2::new(pin_hole, 0.0), Vec2::new(rh, 0.0), Vec2::new(rh, if domed { 0.25 * hh } else { hh })];
        let mut corners = vec![Corner::Sharp, Corner::Fillet(0.15 * hh), Corner::Fillet(if domed { 0.2 * hh } else { 0.3 * hh })];
        if domed {
            pts.push(Vec2::new(0.55 * rh, hh));
            corners.push(Corner::Fillet(0.6 * rh));
        }
        pts.extend([Vec2::new(pin_hole + 0.3 * MM, hh), Vec2::new(pin_hole, hh - 0.3 * MM)]);
        corners.extend([Corner::Sharp, Corner::Sharp]);
        let mut section = rounded(&pts, &corners, false);
        section.push(Vec2::new(pin_hole, 0.0));
        section.remove(0);
        part.add(body, &crate::mesh::revolve_closed(&section, segments_for(rh).max(48)));
        part.hull(hull::cylinder(rh, 0.0, hh));

        let pin = part.joint("pin", Joint::prismatic("pin", 0, 0, Vec3::Y, 0.0..0.6 * l).held());
        let pin_slot = part.material_on(pin, material);
        let pin_top = hh + 0.3 * MM;
        let cap_r = pin_r * 1.6;
        part.add(
            pin_slot,
            &revolve(
                &rounded(
                    &[
                        Vec2::new(0.0, -0.8 * l),
                        Vec2::new(pin_r, -0.8 * l),
                        Vec2::new(pin_r, pin_top - 0.25 * cap_r),
                        Vec2::new(cap_r, pin_top - 0.25 * cap_r),
                        Vec2::new(cap_r, pin_top),
                        Vec2::new(0.0, pin_top + 0.1 * cap_r),
                    ],
                    &[Corner::Sharp, Corner::Chamfer(0.3 * pin_r), Corner::Sharp, Corner::Sharp, Corner::Fillet(0.2 * cap_r)],
                    false,
                ),
                32,
            ),
        );
        part.hull_on(pin, hull::cylinder(cap_r, -0.8 * l, pin_top));

        let gap = (0.12 * hole).max(0.6) * MM;
        let inner = pin_r + 0.15 * MM;
        let sector = TAU / legs as f32;
        let barb = 1.12 * r;
        let split = -0.55 * l;
        let to_down = Affine3A::from_rotation_x(FRAC_PI_2);
        for k in 0..legs {
            let a = sector * k as f32;
            let half = 0.5 * sector - (0.5 * gap / r).asin();
            let section = |outer: f32| {
                let half_in = 0.5 * sector - (0.5 * gap / inner).asin();
                let mut s = arc(Vec2::ZERO, outer, a - half, a + half, 12);
                s.extend(arc(Vec2::ZERO, inner, a + half_in.max(0.05), a - half_in.max(0.05), 8));
                s
            };
            let upper = section(r);
            let lower = section(barb);
            part.add(body, &plate(&upper, &[], -0.2 * MM, -split, 0.0, 0.0).transformed(to_down));
            part.add(body, &plate(&lower, &[], -split - 0.4 * MM, l, 0.15 * (barb - r), 0.35 * (barb - inner)).transformed(to_down));
            let outline = convex_hull(&lower);
            part.hull(hull::transformed(&hull::prism(&outline, 0.0, l), to_down));
        }
        part.symmetry(Symmetry::cyclic(Vec3::Y, legs));
        part
    }
}

pub fn push_rivet(rng: &mut Rng) -> Part {
    PushRivet::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct PanelClip {
    pub hole: f32,
    pub length: f32,
    pub umbrella_d: f32,
    pub flat: bool,
    pub finish: Finish,
}

impl PanelClip {
    pub fn sample(rng: &mut Rng) -> Self {
        let hole = *rng.choose(&[5.0f32, 6.0, 6.5, 7.0, 8.0, 9.0, 10.0]);
        Self::for_hole(hole, rng)
    }

    pub fn for_hole(hole: f32, rng: &mut Rng) -> Self {
        let length = (hole * rng.range(&(1.6..2.6)) + 4.0).round();
        let umbrella_d = (hole * rng.range(&(2.0..3.0))).round();
        let flat = rng.chance(0.35);
        Self { hole, length, umbrella_d, flat, finish: nylon(rng) }
    }

    pub fn hole_diameter(&self) -> f32 {
        self.hole * MM
    }

    pub fn stem_length(&self) -> f32 {
        self.length * MM
    }

    pub fn umbrella(&self) -> (f32, f32) {
        let ru = 0.5 * self.umbrella_d * MM;
        (ru, -0.12 * ru)
    }

    pub fn build(&self, _rng: &mut Rng) -> Part {
        let Self { hole, length, umbrella_d, flat, .. } = *self;
        let form = if flat { "arrow clip" } else { "fir-tree clip" };
        let mut part = Part::new(
            "panel_clip",
            format!("{form} for hole {hole}, length {length:.0}, umbrella {umbrella_d:.0}, PA {}", self.finish.name),
        );
        let body = part.material(self.finish.material.clone());

        let (rh, l, ru) = (0.5 * hole * MM, length * MM, 0.5 * umbrella_d * MM);
        let core = 0.45 * rh;
        let fin_r = 1.3 * rh;
        let fins = ((l / (0.55 * rh)).floor() as u32).clamp(3, 9);
        let pitch = 0.63 * l / fins as f32;
        let fin_t = 0.3 * pitch;
        let tip = -l;
        let mut profile = vec![Vec2::new(0.0, tip), Vec2::new(core, tip + 0.18 * l)];
        let mut y = tip + 0.22 * l;
        for _ in 0..fins {
            profile.extend([
                Vec2::new(core, y),
                Vec2::new(fin_r, y + 0.75 * pitch),
                Vec2::new(fin_r * 0.97, y + 0.75 * pitch + 0.3 * fin_t),
                Vec2::new(core, y + fin_t),
            ]);
            y += pitch;
        }
        profile.push(Vec2::new(core * 1.2, -0.3 * MM));
        let ut = (0.06 * umbrella_d).max(0.7) * MM;
        let dish = 0.12 * ru;
        let button_r = (0.35 * ru).max(core * 1.4);
        let button_h = (0.25 * umbrella_d).max(2.0) * MM;
        profile.extend([
            Vec2::new(1.4 * core, 0.0),
            Vec2::new(ru, -dish),
            Vec2::new(ru, -dish + 0.6 * ut),
            Vec2::new(0.9 * ru, -dish + ut),
            Vec2::new(button_r, ut + 0.2 * dish),
            Vec2::new(button_r, ut + button_h),
            Vec2::new(0.0, ut + button_h + 0.2 * button_r),
        ]);
        let n = profile.len();
        let corners: Vec<Corner> = (0..n)
            .map(|i| match n - i {
                7 => Corner::Fillet(0.5 * core),
                5 | 4 => Corner::Fillet(0.4 * ut),
                3 => Corner::Fillet(0.6 * dish.max(ut)),
                2 => Corner::Fillet(0.3 * button_r),
                _ => Corner::Sharp,
            })
            .collect();
        let profile = densify(&rounded(&profile, &corners, false), 0.25 * rh, false);
        let cut = 0.55 * rh;
        let segments = 64;
        part.add(
            body,
            &radial(profile.len(), segments, false, |theta, i| {
                let p = profile[i];
                if flat && p.y < -0.5 * MM {
                    let s = theta.sin().abs();
                    Vec2::new(p.x.min(if s > 1e-4 { cut / s } else { f32::MAX }), p.y)
                } else {
                    p
                }
            }),
        );
        if flat {
            part.hull(hull::cuboid(Vec3::new(-fin_r, tip, -cut), Vec3::new(fin_r, 0.0, cut)));
        } else {
            part.hull(hull::frustum(0.0, tip, fin_r, -0.2 * l));
            part.hull(hull::cylinder(fin_r, -0.2 * l, 0.0));
        }
        part.hull(hull::frustum(ru, -dish, button_r, ut + button_h));
        part.symmetry(if flat { Symmetry::cyclic(Vec3::Y, 2) } else { Symmetry::revolution(Vec3::Y) });
        part
    }
}

pub fn panel_clip(rng: &mut Rng) -> Part {
    PanelClip::sample(rng).build(rng)
}
