use std::f32::consts::TAU;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::shapes::{Finish, dome, grip_plastic, loft, stud, superellipse, threaded_insert};
use crate::detail::Detail;
use crate::families::screws::CapScrew;
use crate::finish::{self, Grain};
use crate::mesh::{Corner, radial, revolve, revolve_closed, rounded, segments_for};
use crate::metric::{self, MM, Metric};
use crate::{Part, hull};

fn keyed_bore(r: f32, width: f32, depth: f32, theta: f32) -> f32 {
    let (s, c) = theta.sin_cos();
    if c <= 0.0 {
        return r;
    }
    let to_wall = if s.abs() > 1e-6 { 0.5 * width / s.abs() } else { f32::MAX };
    r.max(((r + depth) / c).min(to_wall))
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum WheelMaterial {
    CastIron,
    Aluminium,
    Plastic,
}

#[derive(Clone, Debug)]
pub struct Handwheel {
    pub diameter: f32,
    pub material: WheelMaterial,
    pub finish: Finish,
    pub rim: Option<Finish>,
    pub disc: bool,
    pub spokes: u32,
    pub bore: f32,
    pub keyway: bool,
    pub handle: bool,
    hub_scale: f32,
}

impl Handwheel {
    pub fn sample(rng: &mut Rng) -> Self {
        let diameter = *rng.choose(&[80.0f32, 100.0, 100.0, 125.0, 125.0, 140.0, 160.0, 160.0, 200.0, 200.0, 250.0, 315.0]);
        let (material, finish): (WheelMaterial, Finish) = match rng.below(10) {
            0..=3 => (WheelMaterial::CastIron, ("cast iron", finish::cast_iron(rng)).into()),
            4..=6 => (
                WheelMaterial::Aluminium,
                ("aluminium", if rng.chance(0.5) { finish::aluminium(rng, Grain::U) } else { finish::blasted_aluminium(rng) }).into(),
            ),
            _ => (WheelMaterial::Plastic, grip_plastic(rng).into()),
        };
        let plastic = material == WheelMaterial::Plastic;
        let disc = plastic && rng.chance(0.6);
        let spokes = if plastic { *rng.choose(&[3, 3, 5]) } else { *rng.choose(&[3, 5, 5, 5, 4, 6]) };
        let keyway = rng.chance(0.4);
        let handle = rng.chance(0.5);
        let rim = match material {
            WheelMaterial::Plastic => None,
            _ if !rng.chance(0.6) => None,
            WheelMaterial::CastIron => Some(("machined", finish::machined_cast_iron(rng, Grain::U)).into()),
            WheelMaterial::Aluminium => Some(("machined", finish::aluminium(rng, Grain::U)).into()),
        };
        let bore = Self::standard_bore(diameter);
        Self { diameter, material, finish, rim, disc, spokes, bore, keyway, handle, hub_scale: rng.range(&(0.9..1.1)) }
    }

    pub fn standard_bore(diameter: f32) -> f32 {
        (0.06 * diameter + 6.0).round()
    }

    pub fn hub_length(&self) -> f32 {
        (0.17 * self.diameter + 12.0) * MM * self.hub_scale
    }

    pub fn keyway_width(&self) -> f32 {
        (0.25 * self.bore + 1.0).round() * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let Self { diameter, bore, keyway, handle, disc, spokes, .. } = *self;
        let plastic = self.material == WheelMaterial::Plastic;
        let form = if disc { "disc".to_string() } else { format!("{spokes} spokes") };
        let bore_name = if keyway { format!("bore {bore:.0}H7 keyed") } else { format!("bore {bore:.0}H7") };
        let handle_name = if handle { ", revolving handle" } else { "" };
        let material_name = self.finish.name;
        let mut part = Part::new("handwheel", format!("DIN 950 handwheel {diameter:.0} {form}, {bore_name}, {material_name}{handle_name}"));
        let body = part.material(self.finish.material.clone());
        let rim_slot = match (&self.rim, plastic) {
            (Some(rim), false) => part.material(rim.material.clone()),
            _ => body,
        };

        let d = diameter * MM;
        let radial_t = (0.07 * diameter + 4.0) * MM * rng.range(&(0.9..1.1));
        let axial_t = radial_t * rng.range(&(1.1..1.35));
        let rim_r = 0.5 * d - 0.5 * radial_t;
        let hub_r = (bore + 0.12 * diameter + 6.0) * 0.5 * MM;
        let hub_l = self.hub_length();
        let rim_y = hub_l * rng.range(&(0.55..1.0)) - 0.5 * axial_t;

        let section: Vec<Vec2> =
            superellipse(Vec2::new(0.5 * radial_t, 0.5 * axial_t), 2.4, 32).into_iter().map(|p| p + Vec2::new(rim_r, rim_y)).collect();
        let segments = segments_for(0.5 * d).max(120);
        part.add(rim_slot, &revolve_closed(&section, segments));

        let bore_r = 0.5 * bore * MM;
        let key_w = self.keyway_width();
        let key_depth = 0.45 * key_w;
        let c = 0.08 * hub_r;
        let hub_profile = rounded(
            &[Vec2::new(bore_r, 0.0), Vec2::new(hub_r, 0.0), Vec2::new(hub_r, hub_l), Vec2::new(bore_r, hub_l)],
            &[Corner::Chamfer(0.5 * c), Corner::Chamfer(c), Corner::Chamfer(c), Corner::Chamfer(0.5 * c)],
            true,
        );
        let hub_segments = 96;
        part.add(
            body,
            &radial(hub_profile.len(), hub_segments, true, |theta, i| {
                let p = hub_profile[i];
                if keyway && p.x < bore_r + 0.6 * c {
                    Vec2::new(p.x - bore_r + keyed_bore(bore_r, key_w, key_depth, theta), p.y)
                } else {
                    p
                }
            }),
        );

        if disc {
            let web = 0.3 * axial_t;
            let (y_hub, y_rim) = (0.45 * hub_l, rim_y);
            let profile = [
                Vec2::new(hub_r - 0.5 * c, y_hub - web),
                Vec2::new(rim_r, y_rim - 0.6 * web),
                Vec2::new(rim_r, y_rim + 0.6 * web),
                Vec2::new(hub_r - 0.5 * c, y_hub + web),
            ];
            part.add(
                body,
                &revolve_closed(&rounded(&profile, &[Corner::Sharp, Corner::Fillet(0.5 * web), Corner::Fillet(0.5 * web)], true), segments),
            );
        } else {
            let (w0, w1) = (0.5 * (0.05 * diameter + 5.0) * MM, 0.5 * (0.035 * diameter + 3.5) * MM);
            let flat = rng.range(&(0.55..0.75));
            let steps = 8;
            for k in 0..spokes {
                let a = TAU * (k as f32 + 0.5) / spokes as f32;
                let dir = Vec3::new(a.cos(), 0.0, -a.sin());
                let start = dir * (hub_r - 0.3 * hub_r) + Vec3::Y * (0.45 * hub_l);
                let end = dir * (rim_r + 0.1 * radial_t) + Vec3::Y * rim_y;
                let path: Vec<Vec3> = (0..=steps).map(|i| start.lerp(end, i as f32 / steps as f32)).collect();
                let half: Vec<Vec2> = (0..=steps)
                    .map(|i| {
                        let w = w0 + (w1 - w0) * i as f32 / steps as f32;
                        Vec2::new(w * flat, w)
                    })
                    .collect();
                let up = (end - start).cross(dir.cross(Vec3::Y)).normalize();
                part.add(body, &loft(&path, &half, 2.0, up, 24));
                let side = dir.cross(Vec3::Y);
                part.hull(
                    [(start, w0), (end, w1)]
                        .into_iter()
                        .flat_map(|(p, w)| {
                            [(1.0, 1.0), (1.0, -1.0), (-1.0, 1.0), (-1.0, -1.0)].map(|(a, b)| p + side * (a * w) + up * (b * w * flat))
                        })
                        .collect(),
                );
            }
        }

        if handle {
            let boss_r = 0.42 * radial_t.max(axial_t);
            let top = rim_y + 0.5 * axial_t;
            let at = Vec3::new(rim_r, 0.0, 0.0);
            let boss = revolve(
                &rounded(
                    &[
                        Vec2::new(0.0, rim_y),
                        Vec2::new(boss_r, rim_y),
                        Vec2::new(boss_r, top + 0.2 * boss_r),
                        Vec2::new(0.0, top + 0.2 * boss_r),
                    ],
                    &[Corner::Sharp, Corner::Sharp, Corner::Fillet(0.3 * boss_r)],
                    false,
                ),
                32,
            );
            part.add(rim_slot, &boss.transformed(Affine3A::from_translation(at)));
            let length = (0.35 * diameter).clamp(45.0, 110.0) * MM;
            let grip_r = (0.13 * length + 4.0 * MM).min(0.016);
            let y0 = top + 0.2 * boss_r + 0.6 * MM;
            let end = 0.4 * grip_r;
            let mut profile = vec![Vec2::new(0.0, y0)];
            profile.extend((0..=32).map(|k| {
                let t = k as f32 / 32.0;
                let s = (length * t).min(length * (1.0 - t));
                let round = if s < end { end - (end * end - (end - s).powi(2)).sqrt() } else { 0.0 };
                Vec2::new(grip_r * (1.0 - 0.18 * (2.0 * t - 1.0).powi(2)) - round, y0 + length * t)
            }));
            profile.push(Vec2::new(0.0, y0 + length));
            let (_, grip_material) = grip_plastic(rng);
            let grip = part.material(grip_material);
            part.add(grip, &revolve(&profile, 48).transformed(Affine3A::from_translation(at)));
            let pin_r = 0.22 * grip_r;
            let pin = part.material(finish::zinc_plated(rng));
            part.add(
                pin,
                &revolve(&[Vec2::new(0.0, top), Vec2::new(pin_r, top), Vec2::new(pin_r, y0 + 0.2 * MM), Vec2::new(0.0, y0 + 0.2 * MM)], 24)
                    .transformed(Affine3A::from_translation(at)),
            );
            part.hull(hull::transformed(&hull::cylinder(grip_r, y0, y0 + length), Affine3A::from_translation(at)));
        }

        part.hulls(hull::ring(rim_r - 0.5 * radial_t, 0.5 * d, rim_y - 0.5 * axial_t, rim_y + 0.5 * axial_t, 8));
        part.hull(hull::cylinder(hub_r, 0.0, hub_l));
        if disc {
            part.hull(hull::frustum(rim_r, rim_y - 0.3 * axial_t, hub_r, 0.45 * hub_l + 0.3 * axial_t));
        }
        let symmetry = match (keyway || handle, disc) {
            (true, _) => Symmetry::none(),
            (false, true) => Symmetry::revolution(Vec3::Y),
            (false, false) => Symmetry::cyclic(Vec3::Y, spokes),
        };
        part.symmetry(symmetry);
        part
    }
}

pub fn handwheel(rng: &mut Rng) -> Part {
    Handwheel::sample(rng).build(rng)
}

pub const CLAMPING_LEVER_SIZES: &[(f32, f32)] = &[(5.0, 45.0), (6.0, 63.0), (8.0, 78.0), (10.0, 92.0), (12.0, 108.0), (16.0, 130.0)];

#[derive(Clone, Debug)]
pub struct ClampingLever {
    pub size: (f32, f32),
    pub stud: Option<f32>,
    pub finish: Finish,
    length_scale: f32,
    hub_scale: f32,
}

impl ClampingLever {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = CLAMPING_LEVER_SIZES[*rng.choose(&[0, 1, 1, 2, 2, 2, 3, 3, 4, 5])];
        let thread = size.0;
        let stud = rng.chance(0.55).then(|| *rng.choose(&metric::lengths(1.5 * thread, (6.0 * thread).min(80.0))));
        let finish: Finish = match rng.below(10) {
            0..=4 => ("zinc die-cast, powder coated", {
                let color = match rng.below(6) {
                    0..=2 => Vec3::splat(0.022),
                    3 => Vec3::new(0.25, 0.27, 0.28),
                    4 => Vec3::new(0.65, 0.3, 0.02),
                    _ => *rng.choose(&[Vec3::new(0.5, 0.03, 0.02), Vec3::new(0.02, 0.08, 0.3), Vec3::new(0.62, 0.64, 0.62)]),
                };
                finish::paint(rng, color)
            })
                .into(),
            5..=7 => grip_plastic(rng).into(),
            8 => ("zinc die-cast, chrome plated", finish::chrome(rng)).into(),
            _ => ("stainless steel", finish::stainless(rng, Grain::None)).into(),
        };
        Self { size, stud, finish, length_scale: rng.range(&(0.97..1.03)), hub_scale: rng.range(&(0.92..1.08)) }
    }

    pub fn with_thread(d: f32, rng: &mut Rng) -> Option<Self> {
        let size = *CLAMPING_LEVER_SIZES.iter().find(|s| s.0 == d)?;
        let mut lever = Self::sample(rng);
        lever.size = size;
        lever.stud = lever.stud.map(|l| l.clamp(1.5 * d, 6.0 * d).round());
        Some(lever)
    }

    pub fn thread(&self) -> &'static Metric {
        Metric::of(self.size.0)
    }

    pub fn hub_height(&self) -> f32 {
        (0.26 * self.size.1 + 4.0) * MM * self.hub_scale
    }

    pub fn hub_radius(&self) -> f32 {
        0.5 * (0.28 * self.size.1 + 4.0) * MM
    }

    pub fn length(&self) -> f32 {
        self.size.1 * MM * self.length_scale
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let length = self.size.1;
        let size = self.thread();
        let pitch = size.pitch * MM;
        let stud_length = self.stud;
        let lever_name = self.finish.name;
        let fitting = match stud_length {
            Some(l) => format!("{}×{l:.0} stud", size.name()),
            None => format!("{} bush", size.name()),
        };
        let mut part = Part::new("clamping_lever", format!("Clamping lever {length:.0} {fitting}, {lever_name}"));
        let lever = part.material(self.finish.material.clone());
        let steel = part.material(finish::zinc_plated(rng));

        let l = self.length();
        let hub_r = self.hub_radius();
        let hub_h = self.hub_height();
        let d = size.d * MM;
        let cb_r = 0.5 * size.socket_head * MM + 0.6 * MM;
        let cb_depth = (0.25 * hub_h).max(0.8 * d);
        let insert_r = (0.5 * d + 0.3 * d).min(hub_r - 1.5 * MM);
        let mouth = if stud_length.is_some() { 0.0 } else { insert_r };
        let c = 0.08 * hub_r;
        let hub_profile = rounded(
            &[
                Vec2::new(mouth, 0.0),
                Vec2::new(hub_r, 0.0),
                Vec2::new(hub_r, hub_h),
                Vec2::new(cb_r, hub_h),
                Vec2::new(cb_r, hub_h - cb_depth),
                Vec2::new(0.0, hub_h - cb_depth),
            ],
            &[Corner::Sharp, Corner::Fillet(c), Corner::Fillet(1.5 * c), Corner::Chamfer(0.06 * cb_r)],
            false,
        );
        let mut hub_profile = hub_profile;
        if stud_length.is_none() {
            hub_profile.splice(0..0, [Vec2::new(0.0, 0.5 * hub_h), Vec2::new(insert_r, 0.5 * hub_h)]);
        }
        part.add(lever, &revolve(&hub_profile, segments_for(hub_r).max(64)));
        let screw = part.material(finish::black_oxide(rng));
        let head = CapScrew::black(size, 2.0 * size.d).head(Detail::Full, rng);
        part.add(screw, &head.transformed(Affine3A::from_translation(Vec3::new(0.0, hub_h - cb_depth, 0.0))));

        let rise = l * rng.range(&(0.04..0.14));
        let reach = l - hub_r;
        let (w0, w1) = (0.9 * hub_r, 0.5 * hub_r);
        let (h0, h1) = (0.42 * hub_h, 0.24 * hub_h);
        let y0 = 0.46 * hub_h;
        let tip = w1;
        let mut path = Vec::new();
        let mut half = Vec::new();
        let n = 14;
        for i in 0..=n {
            let t = i as f32 / n as f32;
            let x = (reach + hub_r - tip) * t;
            path.push(Vec3::new(x, y0 + rise * t * t, 0.0));
            half.push(Vec2::new(h0 + (h1 - h0) * t, w0 + (w1 - w0) * t));
        }
        let end = *path.last().expect("arm");
        let dir = (end - path[n - 1]).normalize();
        for (back, f) in dome(6).into_iter().skip(1) {
            path.push(end + dir * tip * (1.0 - back));
            half.push(Vec2::new(h1 * f.max(0.08), w1 * f.max(0.08)));
        }
        part.add(lever, &loft(&path, &half, 3.0, Vec3::Y, 48));

        if let Some(length) = stud_length {
            part.add(steel, &stud(d, pitch, length * MM, 0.45 * hub_h));
            part.hull(hull::cylinder(0.5 * d, -length * MM, 0.0));
        } else {
            part.add(steel, &threaded_insert(d, pitch, insert_r - 0.05 * MM, 0.0, 0.5 * hub_h - 0.05 * MM, false));
        }
        part.hull(hull::cylinder(hub_r, 0.0, hub_h));
        let k = path.len();
        for (a, b) in [(0, k / 3), (k / 3, 2 * k / 3), (2 * k / 3, k - 1)] {
            let pts: Vec<Vec3> = (a..=b)
                .flat_map(|i| {
                    let (p, s) = (path[i], half[i]);
                    [Vec3::new(0.0, s.x, s.y), Vec3::new(0.0, -s.x, s.y), Vec3::new(0.0, s.x, -s.y), Vec3::new(0.0, -s.x, -s.y)]
                        .map(|o| p + o)
                })
                .collect();
            part.hull(pts);
        }
        part.symmetry(Symmetry::none());
        part
    }
}

pub fn clamping_lever(rng: &mut Rng) -> Part {
    ClampingLever::sample(rng).build(rng)
}
