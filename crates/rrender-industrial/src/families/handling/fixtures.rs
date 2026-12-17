use std::f32::consts::FRAC_PI_2;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::shapes::{Finish, dome, grip_plastic, hex_prism, loft, stud, thread_travel};
use crate::finish::{self, Grain};
use crate::mesh::{Corner, densify, radial, revolve, revolve_closed, rounded, segments_for, sphere, torus};
use crate::metric::{self, MM, Metric};
use crate::{Joint, Part, hull};

fn fluted(r: f32, depth: f32, flutes: u32, theta: f32) -> f32 {
    let c = (0.5 + 0.5 * (flutes as f32 * theta).cos()).powf(3.0);
    r - depth * c
}

pub fn indexing_plunger(rng: &mut Rng) -> Part {
    IndexingPlunger::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlungerSize {
    pub thread: f32,
    pub pitch: f32,
    pub pin: f32,
    pub hex: f32,
}

const fn plunger(thread: f32, pitch: f32, pin: f32, hex: f32) -> PlungerSize {
    PlungerSize { thread, pitch, pin, hex }
}

pub const PLUNGER_SIZES: &[PlungerSize] = &[
    plunger(8.0, 1.0, 4.0, 11.0),
    plunger(10.0, 1.0, 5.0, 13.0),
    plunger(12.0, 1.5, 6.0, 17.0),
    plunger(16.0, 1.5, 8.0, 22.0),
    plunger(20.0, 1.5, 10.0, 27.0),
];

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PlungerHandle {
    Knob,
    SteelKnob,
    Ring,
}

#[derive(Clone, Debug)]
pub struct IndexingPlunger {
    pub size: &'static PlungerSize,
    pub thread_length: f32,
    pub handle: PlungerHandle,
    pub lock_nut: bool,
    pub finish: Finish,
    protrude: f32,
}

impl IndexingPlunger {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = &PLUNGER_SIZES[*rng.choose(&[0, 1, 1, 2, 2, 3, 3, 4])];
        let thread_length = (size.thread * rng.range(&(1.0..1.8))).round();
        let handle =
            *rng.choose(&[PlungerHandle::Knob, PlungerHandle::Knob, PlungerHandle::Knob, PlungerHandle::SteelKnob, PlungerHandle::Ring]);
        let lock_nut = rng.chance(0.5);
        let finish =
            if rng.chance(0.7) { ("steel", finish::zinc_plated(rng)) } else { ("stainless", finish::stainless(rng, Grain::U)) }.into();
        Self { size, thread_length, handle, lock_nut, finish, protrude: rng.range(&(1.0..1.6)) }
    }

    pub fn with_thread(d: f32, rng: &mut Rng) -> Option<Self> {
        let size = PLUNGER_SIZES.iter().find(|s| s.thread == d)?;
        let mut plunger = Self::sample(rng);
        plunger.thread_length = (plunger.thread_length / plunger.size.thread * d).round();
        plunger.size = size;
        Some(plunger)
    }

    pub fn thread(&self) -> (f32, f32) {
        (self.size.thread * MM, self.size.pitch * MM)
    }

    pub fn pin_protrusion(&self) -> f32 {
        self.size.pin * self.protrude * MM
    }

    pub fn collar(&self) -> (f32, f32) {
        let lt = self.thread_length * MM;
        (lt - 0.2 * MM, lt - 0.2 * MM + (0.45 * self.size.thread).max(4.0) * MM)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let PlungerSize { thread, pitch, pin, hex } = *self.size;
        let thread_l = self.thread_length;
        let handle = match self.handle {
            PlungerHandle::Knob => "knob",
            PlungerHandle::SteelKnob => "steel knob",
            PlungerHandle::Ring => "ring",
        };
        let lock_nut = self.lock_nut;
        let (finish_name, material) = (self.finish.name, self.finish.material.clone());
        let nut_name = if lock_nut { ", lock nut" } else { "" };
        let mut part =
            Part::new("indexing_plunger", format!("Indexing plunger M{thread:.0}×{pitch} pin {pin:.0}, {handle}, {finish_name}{nut_name}"));
        let body = part.material(material.clone());
        let pin_material = finish::ground_steel(rng, Grain::U);

        let (d, p, rp, s) = (thread * MM, pitch * MM, 0.5 * pin * MM, hex * MM);
        let lt = thread_l * MM;
        let protrude = self.pin_protrusion();
        let plunger = part.joint("plunger", Joint::prismatic("pull", 0, 0, Vec3::Y, 0.0..protrude).spread(0.25).held());
        let pin_slot = part.material_on(plunger, pin_material);
        let head_slot = part.material_on(plunger, material.clone());
        let c = 0.15 * rp;
        part.add(
            pin_slot,
            &revolve(
                &rounded(
                    &[Vec2::new(0.0, -protrude), Vec2::new(rp, -protrude), Vec2::new(rp, 0.5 * lt), Vec2::new(0.0, 0.5 * lt)],
                    &[Corner::Sharp, Corner::Fillet(c)],
                    false,
                ),
                segments_for(rp).max(32),
            ),
        );
        let minor = metric::external_minor(d, p);
        let mouth = rp + 0.3 * MM;
        let body_thread = metric::external_thread(d, p, 0.0, lt, |r, y| r.min(minor - 0.1 * p + y));
        part.add(body, &body_thread);
        part.add(body, &metric::annulus(mouth, minor - 0.1 * p, 0.0, false, segments_for(0.5 * d)));
        part.add(body, &revolve(&[Vec2::new(0.0, 0.5 * lt), Vec2::new(mouth, 0.5 * lt), Vec2::new(mouth, 0.0)], 24));
        let hex_h = (0.45 * thread).max(4.0) * MM;
        part.add(body, &hex_prism(s, hex_h, 0.0, true, true).transformed(Affine3A::from_translation(Vec3::new(0.0, lt - 0.2 * MM, 0.0))));
        part.hull_on(plunger, hull::cylinder(rp, -protrude, 0.0));
        part.hulls([hull::cylinder(0.5 * d, 0.0, lt), hull::cylinder(s / 3f32.sqrt(), lt, lt + hex_h)]);
        if lock_nut {
            let m = (0.5 * thread).max(4.0) * MM;
            let y = lt * rng.range(&(0.2..0.6));
            let travel = (0.5 * m + 0.3 * MM - y)..(lt - 0.5 * MM - 0.5 * m - y);
            let nut = part.joint("nut", thread_travel("nut", 0, Vec3::Y, Vec3::new(0.0, y, 0.0), p, travel));
            let nut_slot = part.material_on(nut, material.clone());
            part.hull_on(nut, hull::cylinder(s / 3f32.sqrt(), y - 0.5 * m, y + 0.5 * m));
            part.add(
                nut_slot,
                &hex_prism(s, m, minor, true, true).transformed(
                    Affine3A::from_translation(Vec3::new(0.0, y - 0.5 * m, 0.0)) * Affine3A::from_rotation_y(rng.range(&(0.0..1.0))),
                ),
            );
        }
        let top = lt + hex_h;
        let stem_l = (0.3 * thread + 2.0) * MM;
        part.add(
            pin_slot,
            &revolve(
                &[
                    Vec2::new(0.0, top - protrude - 0.5 * MM),
                    Vec2::new(rp, top - protrude - 0.5 * MM),
                    Vec2::new(rp, top + stem_l + 1.0 * MM),
                    Vec2::new(0.0, top + stem_l + 1.0 * MM),
                ],
                32,
            ),
        );
        let y0 = top + stem_l;
        part.hull_on(plunger, hull::cylinder(rp, top, y0));
        let mut symmetry = Symmetry::cyclic(Vec3::Y, 6);
        match handle {
            "ring" => {
                let hr = 1.4 * rp;
                let hh = 3.0 * rp;
                part.add(
                    head_slot,
                    &revolve(
                        &rounded(
                            &[Vec2::new(0.0, y0), Vec2::new(hr, y0), Vec2::new(hr, y0 + hh), Vec2::new(0.0, y0 + hh)],
                            &[Corner::Sharp, Corner::Chamfer(0.15 * hr), Corner::Fillet(0.5 * hr)],
                            false,
                        ),
                        32,
                    ),
                );
                let ring_r = (2.2 * hex).max(20.0) * MM * 0.5;
                let wire = (0.12 * thread + 0.8).min(2.5) * MM;
                let center = y0 + 0.55 * hh + ring_r - wire;
                let pivot = Vec3::new(0.0, center - ring_r, 0.0);
                let ring = part.joint("ring", Joint::revolute("ring", plunger, 0, Vec3::X, pivot, -FRAC_PI_2..FRAC_PI_2));
                let ring_slot = part.material_on(ring, material);
                part.add(
                    ring_slot,
                    &torus(ring_r, wire, 64, 16)
                        .transformed(Affine3A::from_translation(Vec3::new(0.0, center, 0.0)) * Affine3A::from_rotation_x(FRAC_PI_2)),
                );
                part.hull_on(plunger, hull::cylinder(hr, y0, y0 + hh));
                for h in hull::ring(ring_r - wire, ring_r + wire, -wire, wire, 6) {
                    part.hull_on(
                        ring,
                        hull::transformed(
                            &h,
                            Affine3A::from_translation(Vec3::new(0.0, center, 0.0)) * Affine3A::from_rotation_x(FRAC_PI_2),
                        ),
                    );
                }
                symmetry = Symmetry::cyclic(Vec3::Y, 2);
            }
            _ => {
                let steel = handle == "steel knob";
                let kr = (0.62 * hex + 4.0) * MM;
                let kh = kr * rng.range(&(0.85..1.1));
                let profile = densify(
                    &rounded(
                        &[
                            Vec2::new(0.0, y0),
                            Vec2::new(0.55 * kr, y0),
                            Vec2::new(kr, y0 + 0.35 * kh),
                            Vec2::new(kr, y0 + 0.7 * kh),
                            Vec2::new(0.55 * kr, y0 + kh),
                            Vec2::new(0.0, y0 + 1.04 * kh),
                        ],
                        &[
                            Corner::Sharp,
                            Corner::Fillet(0.2 * kh),
                            Corner::Fillet(0.2 * kh),
                            Corner::Fillet(0.35 * kr),
                            Corner::Fillet(0.6 * kr),
                        ],
                        false,
                    ),
                    0.05 * kr,
                    false,
                );
                let flutes = if steel { 36 } else { *rng.choose(&[12, 18, 24]) };
                let depth = if steel { 0.025 * kr } else { 0.07 * kr };
                let knob = radial(profile.len(), flutes * 12, false, |theta, i| {
                    let q = profile[i];
                    let side = ((q.y - y0) / kh).clamp(0.0, 1.0);
                    let fade = ((side - 0.15) / 0.2).clamp(0.0, 1.0) * (1.0 - ((side - 0.55) / 0.35).clamp(0.0, 1.0));
                    Vec2::new(fluted(q.x, depth * fade, flutes, theta), q.y)
                });
                let material: Material = if steel { finish::machined_steel(rng, Grain::U) } else { grip_plastic(rng).1 };
                let knob_slot = part.material_on(plunger, material);
                part.add(knob_slot, &knob);
                part.hull_on(plunger, hull::frustum(0.55 * kr, y0, kr, y0 + 0.35 * kh));
                part.hull_on(plunger, hull::cylinder(kr, y0 + 0.35 * kh, y0 + kh));
            }
        }
        part.symmetry(symmetry);
        part
    }
}

pub fn quick_release_pin(rng: &mut Rng) -> Part {
    QuickReleasePin::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PinHandle {
    Button,
    THandle,
    LHandle,
    Ring,
}

#[derive(Clone, Debug)]
pub struct QuickReleasePin {
    pub diameter: f32,
    pub grip: f32,
    pub handle: PinHandle,
    pub handle_finish: Finish,
}

impl QuickReleasePin {
    pub fn sample(rng: &mut Rng) -> Self {
        let diameter = *rng.choose(&[5.0f32, 6.0, 8.0, 8.0, 10.0, 10.0, 12.0, 16.0]);
        let grip = (diameter * rng.range(&(2.0..7.0))).round().clamp(10.0, 100.0);
        let handle = *rng.choose(&[PinHandle::Button, PinHandle::Button, PinHandle::THandle, PinHandle::LHandle, PinHandle::Ring]);
        let handle_finish = match rng.below(3) {
            0 => ("aluminium", finish::anodized(rng, None)),
            1 => ("stainless", finish::stainless(rng, Grain::U)),
            _ => grip_plastic(rng),
        }
        .into();
        Self { diameter, grip, handle, handle_finish }
    }

    pub fn balls(&self) -> f32 {
        -self.grip * MM + 0.1 * self.diameter * MM
    }

    pub fn tip(&self) -> f32 {
        -self.grip * MM - 0.6 * self.diameter * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (d, grip) = (self.diameter, self.grip);
        let handle = match self.handle {
            PinHandle::Button => "button",
            PinHandle::THandle => "T-handle",
            PinHandle::LHandle => "L-handle",
            PinHandle::Ring => "ring",
        };
        let (handle_name, handle_material) = (self.handle_finish.name, self.handle_finish.material.clone());
        let mut part = Part::new("quick_release_pin", format!("Ball-lock pin {d:.0}×{grip:.0}, {handle} {handle_name}, stainless shank"));
        let shank = part.material(finish::ground_steel(rng, Grain::U));
        let (r, l) = (0.5 * d * MM, grip * MM);
        let button_r = 0.5 * (1.5 * r + 3.0 * MM);
        let press = 0.25 * button_r;
        let button = (handle == "button")
            .then(|| part.joint("button", Joint::prismatic("button", 0, 0, Vec3::NEG_Y, 0.0..press).spread(0.3).held()));
        let tip = 0.35 * r;
        part.add(
            shank,
            &revolve(
                &rounded(
                    &[
                        Vec2::new(0.0, -l - 1.2 * r),
                        Vec2::new(r - tip, -l - 1.2 * r),
                        Vec2::new(r, -l - 1.2 * r + tip),
                        Vec2::new(r, 0.5 * MM),
                        Vec2::new(0.0, 0.5 * MM),
                    ],
                    &[Corner::Sharp, Corner::Fillet(0.3 * tip), Corner::Fillet(0.3 * tip)],
                    false,
                ),
                segments_for(r).max(32),
            ),
        );
        let ball_material = finish::ground_steel(rng, Grain::None);
        let br = 0.22 * d * MM;
        for (k, side) in [-1.0f32, 1.0].into_iter().enumerate() {
            let at = Vec3::new(side * (r - 0.55 * br), -l + 0.2 * r, 0.0);
            let link = match button {
                Some(_) => {
                    let sink =
                        Joint::prismatic(format!("ball_{k}"), 0, 0, Vec3::X * -side, 0.0..0.45 * br).mimic(0, 0.45 * br / press, 0.0);
                    let link = part.joint(format!("ball_{k}"), sink);
                    part.hull_on(link, hull::transformed(&hull::cylinder(br, -br, br), Affine3A::from_translation(at)));
                    link
                }
                None => 0,
            };
            let slot = part.material_on(link, ball_material.clone());
            part.add(slot, &sphere(br, 20).transformed(Affine3A::from_translation(at)));
        }
        part.hull(hull::cylinder(r + 0.45 * br, -l - 1.2 * r, 0.0));
        let body = part.material(handle_material);
        let mut symmetry = Symmetry::cyclic(Vec3::Y, 2);
        match handle {
            "button" => {
                let hr = 1.5 * r + 3.0 * MM;
                let hh = 2.2 * r + 6.0 * MM;
                let profile = rounded(
                    &[Vec2::new(0.0, 0.0), Vec2::new(1.25 * r, 0.0), Vec2::new(hr, 0.45 * hh), Vec2::new(hr, hh), Vec2::new(0.0, hh)],
                    &[Corner::Sharp, Corner::Fillet(0.2 * hh), Corner::Fillet(0.15 * hh), Corner::Fillet(0.15 * hr)],
                    false,
                );
                part.add(body, &revolve(&profile, segments_for(hr).max(48)));
                let color = *rng.choose(&[Vec3::new(0.55, 0.02, 0.015), Vec3::splat(0.02), Vec3::new(0.02, 0.07, 0.3)]);
                let button = button.expect("button link");
                let button_slot = part.material_on(button, Material::plastic(color, 0.35));
                part.add(
                    button_slot,
                    &revolve(
                        &rounded(
                            &[
                                Vec2::new(0.0, hh - 1.0 * MM),
                                Vec2::new(button_r, hh - 1.0 * MM),
                                Vec2::new(button_r, hh + 0.25 * button_r),
                                Vec2::new(0.0, hh + 0.4 * button_r),
                            ],
                            &[Corner::Sharp, Corner::Sharp, Corner::Fillet(0.3 * button_r)],
                            false,
                        ),
                        32,
                    ),
                );
                part.hull(hull::frustum(1.25 * r, 0.0, hr, 0.45 * hh));
                part.hull(hull::cylinder(hr, 0.45 * hh, hh));
                part.hull_on(button, hull::cylinder(button_r, hh - 1.0 * MM, hh + 0.4 * button_r));
            }
            "ring" => {
                let hr = 1.2 * r + 1.0 * MM;
                let hh = 2.0 * r + 3.0 * MM;
                part.add(
                    body,
                    &revolve(
                        &rounded(
                            &[Vec2::new(0.0, 0.0), Vec2::new(hr, 0.0), Vec2::new(hr, hh), Vec2::new(0.0, hh)],
                            &[Corner::Sharp, Corner::Chamfer(0.1 * hr), Corner::Fillet(0.5 * hr)],
                            false,
                        ),
                        32,
                    ),
                );
                let ring_r = (2.0 * d + 8.0) * MM * 0.5;
                let wire = (0.12 * d + 0.6) * MM;
                let at = Affine3A::from_translation(Vec3::new(0.0, 0.6 * hh + ring_r - wire, 0.0)) * Affine3A::from_rotation_x(FRAC_PI_2);
                let pivot = Vec3::new(0.0, 0.6 * hh - wire, 0.0);
                let ring = part.joint("ring", Joint::revolute("ring", 0, 0, Vec3::X, pivot, -FRAC_PI_2..FRAC_PI_2));
                let ring_slot = part.material_on(ring, finish::stainless(rng, Grain::U));
                part.add(ring_slot, &torus(ring_r, wire, 64, 16).transformed(at));
                part.hull(hull::cylinder(hr, 0.0, hh));
                for h in hull::ring(ring_r - wire, ring_r + wire, -wire, wire, 6) {
                    part.hull_on(ring, hull::transformed(&h, at));
                }
            }
            _ => {
                let hub_r = 1.25 * r + 1.0 * MM;
                let hub_h = 2.0 * r + 4.0 * MM;
                part.add(
                    body,
                    &revolve(
                        &rounded(
                            &[Vec2::new(0.0, 0.0), Vec2::new(hub_r, 0.0), Vec2::new(hub_r, hub_h), Vec2::new(0.0, hub_h)],
                            &[Corner::Sharp, Corner::Chamfer(0.1 * hub_r), Corner::Fillet(0.3 * hub_r)],
                            false,
                        ),
                        32,
                    ),
                );
                part.hull(hull::cylinder(hub_r, 0.0, hub_h));
                let bar_r = 0.8 * hub_r;
                let reach = (3.0 * d + 15.0) * MM;
                let y = hub_h - bar_r;
                let x0 = if handle == "T-handle" { -reach } else { 0.0 };
                let mut path: Vec<Vec3> = Vec::new();
                let mut half: Vec<Vec2> = Vec::new();
                if handle == "T-handle" {
                    for (back, f) in dome(5).into_iter().rev() {
                        path.push(Vec3::new(x0 - bar_r * 0.9 * (1.0 - back), y, 0.0));
                        half.push(Vec2::splat(bar_r * f.max(0.06)));
                    }
                }
                let n = 8;
                for k in 0..=n {
                    path.push(Vec3::new(x0 + (reach - x0) * k as f32 / n as f32, y, 0.0));
                    half.push(Vec2::splat(bar_r));
                }
                for (back, f) in dome(5).into_iter().skip(1) {
                    path.push(Vec3::new(reach + bar_r * 0.9 * (1.0 - back), y, 0.0));
                    half.push(Vec2::splat(bar_r * f.max(0.06)));
                }
                part.add(body, &loft(&path, &half, 2.0, Vec3::Y, 32));
                part.hull(hull::cuboid(Vec3::new(x0 - bar_r, y - bar_r, -bar_r), Vec3::new(reach + bar_r, y + bar_r, bar_r)));
                if handle == "L-handle" {
                    symmetry = Symmetry::none();
                }
            }
        }
        part.symmetry(symmetry);
        part
    }
}

pub fn locating_pin(rng: &mut Rng) -> Part {
    LocatingPin::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct LocatingPin {
    pub diameter: f32,
    pub diamond: bool,
    pub threaded: bool,
    pub ball_nose: bool,
    pub finish: Finish,
    head: f32,
    shank: f32,
}

impl LocatingPin {
    pub fn sample(rng: &mut Rng) -> Self {
        let diameter = *rng.choose(&[6.0f32, 8.0, 10.0, 10.0, 12.0, 12.0, 16.0, 20.0, 25.0]);
        let diamond = rng.chance(0.35);
        let threaded = rng.chance(0.4);
        let ball_nose = rng.chance(0.5);
        let finish = match rng.below(10) {
            0..=5 => ("hardened, ground", finish::ground_steel(rng, Grain::U)),
            6..=7 => ("black oxide", finish::black_oxide(rng)),
            _ => ("stainless", finish::stainless(rng, Grain::U)),
        }
        .into();
        Self { diameter, diamond, threaded, ball_nose, finish, head: rng.range(&(0.8..1.4)), shank: rng.range(&(1.0..1.6)) }
    }

    pub fn with_lengths(diameter: f32, head: f32, shank: f32, rng: &mut Rng) -> Self {
        Self { diameter, head, shank, ..Self::sample(rng) }
    }

    pub fn thread(&self) -> &'static Metric {
        metric::SIZES.iter().rev().find(|s| s.d <= 0.6 * self.diameter).unwrap_or(&metric::SIZES[2])
    }

    pub fn shank_diameter(&self) -> f32 {
        if self.threaded { self.thread().d * MM } else { 0.75 * self.diameter * MM }
    }

    pub fn shank_length(&self) -> f32 {
        self.diameter * self.shank * MM
    }

    pub fn collar(&self) -> (f32, f32) {
        let d1 = self.diameter;
        ((0.5 * d1 + 0.2 * d1 + 2.0) * MM, (0.25 * d1 + 2.0) * MM)
    }

    pub fn tip(&self) -> f32 {
        self.collar().1 + self.diameter * self.head * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (d1, diamond, threaded, ball_nose) = (self.diameter, self.diamond, self.threaded, self.ball_nose);
        let (finish_name, material) = (self.finish.name, self.finish.material.clone());
        let form = if diamond { "diamond" } else { "round" };
        let thread = self.thread();
        let shank_name = if threaded { format!("threaded {}", thread.name()) } else { "press fit".to_string() };
        let mut part = Part::new("locating_pin", format!("Locating pin {form} {d1:.0} h6, {shank_name}, {finish_name}"));
        let steel = part.material(material);
        let r = 0.5 * d1 * MM;
        let (collar_r, collar_h) = self.collar();
        let (land, flank) = (0.25 * r, 0.4);
        let tip_y = self.tip();
        let shank_r = if threaded { 0.5 * thread.d * MM } else { 0.75 * r };
        let mut profile = vec![Vec2::new(0.0, 0.0)];
        profile.extend([Vec2::new(shank_r, 0.0), Vec2::new(collar_r, 0.0), Vec2::new(collar_r, collar_h), Vec2::new(r, collar_h)]);
        let mut corners =
            vec![Corner::Sharp, Corner::Sharp, Corner::Chamfer(0.06 * collar_r), Corner::Chamfer(0.1 * collar_h), Corner::Fillet(0.3 * MM)];
        if ball_nose {
            let nose = r * rng.range(&(0.6..1.0));
            profile.push(Vec2::new(r, tip_y - nose));
            corners.push(Corner::Sharp);
            let n = 10;
            for k in 1..=n {
                let a = FRAC_PI_2 * k as f32 / n as f32;
                profile.push(Vec2::new(r - nose + nose * a.cos(), tip_y - nose + nose * a.sin()));
                corners.push(Corner::Sharp);
            }
            profile.push(Vec2::new(0.0, tip_y));
        } else {
            let lead = 0.4 * (tip_y - collar_h);
            profile.extend([Vec2::new(r, tip_y - lead), Vec2::new(0.45 * r, tip_y), Vec2::new(0.0, tip_y)]);
            corners.extend([Corner::Fillet(0.6 * r), Corner::Fillet(0.15 * r), Corner::Sharp]);
        }
        corners.resize(profile.len(), Corner::Sharp);
        let profile = densify(&rounded(&profile, &corners, false), 0.08 * r, false);
        let relief = |theta: f32, q: Vec2| -> Vec2 {
            if diamond && q.y > collar_h + 0.1 * MM {
                let cut = (land + flank * r) / (theta.sin().abs() + flank * theta.cos().abs());
                Vec2::new(q.x.min(cut), q.y)
            } else {
                q
            }
        };
        part.add(steel, &radial(profile.len(), 96, false, |theta, i| relief(theta, profile[i])));
        let shank_l = self.shank_length();
        if threaded {
            part.add(steel, &stud(thread.d * MM, thread.pitch * MM, shank_l, 0.5 * collar_h));
        } else {
            let c = 0.12 * shank_r;
            part.add(
                steel,
                &revolve(
                    &rounded(
                        &[Vec2::new(0.0, -shank_l), Vec2::new(shank_r, -shank_l), Vec2::new(shank_r, 0.3 * MM), Vec2::new(0.0, 0.3 * MM)],
                        &[Corner::Sharp, Corner::Chamfer(2.0 * c)],
                        false,
                    ),
                    segments_for(shank_r).max(32),
                ),
            );
        }
        part.hulls([hull::cylinder(shank_r, -shank_l, 0.0), hull::cylinder(collar_r, 0.0, collar_h)]);
        if diamond {
            part.hull(hull::cuboid(Vec3::new(-r, collar_h, -land - flank * r), Vec3::new(r, tip_y, land + flank * r)));
            part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
        } else {
            part.hull(hull::frustum(r, collar_h, 0.45 * r, tip_y));
            part.symmetry(Symmetry::revolution(Vec3::Y));
        }
        part
    }
}

pub fn drill_bushing(rng: &mut Rng) -> Part {
    DrillBushing::sample(rng).build(rng)
}

pub const DRILL_BUSHING_SIZES: &[(f32, f32, [f32; 3])] = &[
    (1.8, 4.0, [6.0, 9.0, 12.0]),
    (2.6, 5.0, [8.0, 12.0, 16.0]),
    (3.3, 6.0, [8.0, 12.0, 16.0]),
    (4.0, 7.0, [8.0, 12.0, 16.0]),
    (5.0, 8.0, [8.0, 12.0, 16.0]),
    (6.0, 10.0, [10.0, 16.0, 20.0]),
    (8.0, 12.0, [10.0, 16.0, 20.0]),
    (10.0, 15.0, [12.0, 20.0, 25.0]),
    (12.0, 18.0, [12.0, 20.0, 25.0]),
    (15.0, 22.0, [16.0, 28.0, 36.0]),
    (18.0, 26.0, [16.0, 28.0, 36.0]),
    (22.0, 30.0, [20.0, 36.0, 45.0]),
];

#[derive(Clone, Debug)]
pub struct DrillBushing {
    pub bore: f32,
    pub outer: f32,
    pub length: f32,
    pub headed: bool,
}

impl DrillBushing {
    pub fn sample(rng: &mut Rng) -> Self {
        let i = rng.below(DRILL_BUSHING_SIZES.len());
        let (max_bore, outer, lengths) = DRILL_BUSHING_SIZES[i];
        let min_bore = if i == 0 { 1.0 } else { DRILL_BUSHING_SIZES[i - 1].0 };
        let bore = ((min_bore + (max_bore - min_bore) * rng.range(&(0.1..1.0))) * 10.0).round() / 10.0;
        let length = *rng.choose(&lengths);
        Self { bore, outer, length, headed: rng.chance(0.5) }
    }

    pub fn for_bore(bore: f32, rng: &mut Rng) -> Option<Self> {
        let (_, outer, lengths) = *DRILL_BUSHING_SIZES.iter().find(|s| bore <= s.0 && bore >= 1.0)?;
        Some(Self { bore, outer, length: *rng.choose(&lengths), headed: rng.chance(0.5) })
    }

    pub fn head(&self) -> Option<(f32, f32)> {
        let d2 = self.outer;
        self.headed.then(|| ((0.5 * d2 + 0.15 * d2 + 1.5) * MM, (0.25 * d2 + 1.5).max(2.5) * MM))
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (bore, d2, length, headed) = (self.bore, self.outer, self.length, self.headed);
        let standard = if headed { "DIN 172" } else { "DIN 179" };
        let mut part = Part::new("drill_bushing", format!("{standard} A {bore:.1}×{length:.0}, hardened"));
        let steel = part.material(finish::ground_steel(rng, Grain::U));
        let (r1, r2, l) = (0.5 * bore * MM, 0.5 * d2 * MM, length * MM);
        let wall = r2 - r1;
        let lead = (0.35 * wall).min(1.5 * MM);
        let press = 0.12 * wall;
        let mut pts = vec![Vec2::new(r1, 0.0), Vec2::new(r2 - press, 0.0), Vec2::new(r2, 3.7 * press)];
        let mut corners = vec![Corner::Chamfer(0.1 * wall), Corner::Sharp, Corner::Sharp];
        if headed {
            let r3 = r2 + (0.15 * d2 + 1.5) * MM;
            let k = (0.25 * d2 + 1.5).max(2.5) * MM;
            pts.extend([Vec2::new(r2, l - k), Vec2::new(r3, l - k), Vec2::new(r3, l)]);
            corners.extend([Corner::Fillet(0.2 * MM), Corner::Chamfer(0.06 * (r3 - r2) + 0.2 * MM), Corner::Chamfer(0.15 * k)]);
        } else {
            pts.push(Vec2::new(r2, l));
            corners.push(Corner::Chamfer(0.1 * wall));
        }
        pts.push(Vec2::new(r1, l));
        corners.push(Corner::Fillet(lead));
        let section = rounded(&pts, &corners, true);
        part.add(steel, &revolve_closed(&section, segments_for(pts.iter().map(|p| p.x).fold(0.0, f32::max)).max(48)));
        let outer = pts.iter().map(|p| p.x).fold(0.0, f32::max);
        part.hulls(hull::ring(r1, r2, 0.0, l, 6));
        if headed {
            part.hulls(hull::ring(r1, outer, l - (0.25 * d2 + 1.5).max(2.5) * MM, l, 6));
        }
        part.symmetry(Symmetry::revolution(Vec3::Y));
        part
    }
}
