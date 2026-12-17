use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::Finish;
use crate::families::handling::shapes::{ChamferedHole, loft, plate, superellipse};
use crate::finish::{self, Grain};
use crate::mesh::{Corner, LAY_FLAT, densify, radial, revolve, rounded, rounded_rect, segments_for, torus};
use crate::metric;
use crate::metric::MM;
use crate::{Part, hull};

fn bottle_plastic(rng: &mut Rng, color: Vec3) -> Material {
    Material::plastic(color, rng.range(&(0.2..0.4))).clearcoat(0.2, 0.15)
}

pub const BOTTLE_SIZES: [(f32, f32, f32); 3] = [(10.0, 20.0, 36.0), (50.0, 36.0, 62.0), (250.0, 58.0, 108.0)];

#[derive(Clone, Debug)]
pub struct AdhesiveBottle {
    pub ml: f32,
    pub grade: &'static str,
    pub color: Vec3,
    pub cap_color: Vec3,
    pub scale: f32,
    pub shoulder_radius: f32,
    pub shoulder_height: f32,
    pub nozzle: f32,
}

impl AdhesiveBottle {
    pub fn sample(rng: &mut Rng) -> Self {
        let ml = BOTTLE_SIZES[*rng.choose(&[0usize, 1, 1, 2])].0;
        Self::with_volume(ml, rng)
    }

    pub fn with_volume(ml: f32, rng: &mut Rng) -> Self {
        let ml = BOTTLE_SIZES.iter().min_by(|a, b| (a.0 - ml).abs().total_cmp(&(b.0 - ml).abs())).expect("sizes").0;
        let (grade, color) = *rng.choose(&[
            ("high strength", Vec3::new(0.55, 0.03, 0.02)),
            ("medium strength", Vec3::new(0.03, 0.12, 0.5)),
            ("wicking", Vec3::new(0.05, 0.4, 0.1)),
            ("low strength", Vec3::new(0.3, 0.08, 0.4)),
            ("retaining", Vec3::new(0.1, 0.4, 0.15)),
            ("sealant", Vec3::new(0.82, 0.82, 0.78)),
        ]);
        let cap_color = if rng.chance(0.5) {
            color
        } else {
            *rng.choose(&[Vec3::splat(0.02), Vec3::new(0.82, 0.82, 0.78), Vec3::new(0.55, 0.03, 0.02)])
        };
        let scale = rng.range(&(0.97..1.03));
        let shoulder_radius = rng.range(&(0.72..0.85));
        let shoulder_height = rng.range(&(0.7..0.8));
        let nozzle = rng.range(&(0.4..0.55));
        Self { ml, grade, color, cap_color, scale, shoulder_radius, shoulder_height, nozzle }
    }

    fn size(&self) -> (f32, f32) {
        let &(_, d, h) = BOTTLE_SIZES.iter().find(|s| s.0 == self.ml).unwrap_or(&BOTTLE_SIZES[1]);
        (d * MM * self.scale, h * MM * self.scale)
    }

    pub fn diameter(&self) -> f32 {
        self.size().0
    }

    pub fn body_height(&self) -> f32 {
        self.size().1
    }

    pub fn height(&self) -> f32 {
        let (d, h) = self.size();
        let r = 0.5 * d;
        let skirt_r = 0.36 * r + 0.18 * r;
        h - 0.02 * h + 0.16 * h + self.nozzle * h + 0.3 * 0.22 * skirt_r
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (ml, grade) = (self.ml, self.grade);
        let mut part = Part::new("adhesive_bottle", format!("Threadlocker bottle {ml:.0} ml, {grade}"));
        let body = bottle_plastic(rng, self.color);
        let body = part.material(body);
        let cap = bottle_plastic(rng, self.cap_color);
        let cap = part.material(cap);

        let (d, h) = self.size();
        let r = 0.5 * d;
        let top_r = r * self.shoulder_radius;
        let neck = 0.36 * r;
        let shoulder = h * self.shoulder_height;
        let profile = rounded(
            &[
                Vec2::new(0.0, 0.8 * MM),
                Vec2::new(0.8 * r, 0.6 * MM),
                Vec2::new(r, 0.0),
                Vec2::new(top_r, shoulder),
                Vec2::new(neck, h),
                Vec2::new(neck, h + 0.1 * h),
                Vec2::new(0.0, h + 0.1 * h),
            ],
            &[Corner::Sharp, Corner::Sharp, Corner::Fillet(0.12 * r), Corner::Fillet(0.6 * r), Corner::Fillet(0.15 * r)],
            false,
        );
        part.add(body, &revolve(&profile, segments_for(r).max(64)));
        let skirt_r = neck + 0.18 * r;
        let skirt_h = 0.16 * h;
        let cone_h = h * self.nozzle;
        let tip_r = 0.22 * skirt_r;
        let y0 = h - 0.02 * h;
        let cap_profile = densify(
            &rounded(
                &[
                    Vec2::new(0.0, y0),
                    Vec2::new(skirt_r, y0),
                    Vec2::new(skirt_r, y0 + skirt_h),
                    Vec2::new(tip_r, y0 + skirt_h + cone_h),
                    Vec2::new(0.0, y0 + skirt_h + cone_h + 0.3 * tip_r),
                ],
                &[Corner::Sharp, Corner::Fillet(0.08 * skirt_h), Corner::Fillet(0.3 * skirt_r), Corner::Fillet(0.8 * tip_r)],
                false,
            ),
            0.1 * skirt_r,
            false,
        );
        let ribs = 24;
        part.add(
            cap,
            &radial(cap_profile.len(), ribs * 6, false, |theta, i| {
                let p = cap_profile[i];
                let on_skirt = p.y > y0 + 0.1 * skirt_h && p.y < y0 + 0.9 * skirt_h && p.x > 0.98 * skirt_r;
                let rib = if on_skirt { 0.03 * skirt_r * (0.5 + 0.5 * (ribs as f32 * theta).cos()).powf(3.0) } else { 0.0 };
                Vec2::new(p.x + rib, p.y)
            }),
        );
        part.hulls([
            hull::frustum(r, 0.0, top_r, shoulder),
            hull::frustum(top_r, shoulder, neck, h),
            hull::cylinder(skirt_r * 1.03, y0, y0 + skirt_h),
            hull::frustum(skirt_r, y0 + skirt_h, tip_r, y0 + skirt_h + cone_h + 0.3 * tip_r),
        ]);
        part.symmetry(Symmetry::cyclic(Vec3::Y, ribs));
        part
    }
}

pub fn adhesive_bottle(rng: &mut Rng) -> Part {
    AdhesiveBottle::sample(rng).build(rng)
}

fn open_end(r: f32, wall: f32, depth: f32) -> Vec<Vec2> {
    rounded(
        &[Vec2::new(0.0, depth), Vec2::new(r - wall, depth), Vec2::new(r - wall, 0.0), Vec2::new(r, 0.0)],
        &[Corner::Sharp, Corner::Fillet(0.6 * depth.min(3.0 * MM)), Corner::Fillet(0.4 * wall), Corner::Fillet(0.4 * wall)],
        false,
    )
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CartridgeKind {
    Caulk { radius: f32, length: f32, nozzle: bool },
    Grease { metal_tube: bool, pull_tab: bool },
    Dual { two_to_one: bool, length: f32 },
}

#[derive(Clone, Debug)]
pub struct Cartridge {
    pub kind: CartridgeKind,
    pub color_name: &'static str,
    pub color: Vec3,
}

impl Cartridge {
    pub fn sample(rng: &mut Rng) -> Self {
        match rng.below(6) {
            0..=2 => {
                let (color_name, color) = *rng.choose(&[
                    ("white", Vec3::new(0.8, 0.8, 0.77)),
                    ("white", Vec3::new(0.8, 0.8, 0.77)),
                    ("natural", Vec3::new(0.7, 0.68, 0.6)),
                    ("gray", Vec3::new(0.3, 0.31, 0.32)),
                    ("black", Vec3::splat(0.025)),
                    ("brown", Vec3::new(0.25, 0.15, 0.08)),
                ]);
                let nozzle = rng.chance(0.5);
                let (radius, length) = (24.0 * MM * rng.range(&(0.98..1.02)), 205.0 * MM * rng.range(&(0.98..1.04)));
                Self { kind: CartridgeKind::Caulk { radius, length, nozzle }, color_name, color }
            }
            3 | 4 => {
                let (color_name, color) = *rng.choose(&[
                    ("red", Vec3::new(0.55, 0.03, 0.02)),
                    ("blue", Vec3::new(0.02, 0.1, 0.45)),
                    ("yellow", Vec3::new(0.85, 0.62, 0.02)),
                    ("black", Vec3::splat(0.02)),
                    ("green", Vec3::new(0.03, 0.3, 0.08)),
                    ("silver", Vec3::new(0.6, 0.6, 0.6)),
                ]);
                let metal_tube = rng.chance(0.5);
                let pull_tab = rng.chance(0.6);
                Self { kind: CartridgeKind::Grease { metal_tube, pull_tab }, color_name, color }
            }
            _ => {
                let two_to_one = *rng.choose(&[false, false, true]);
                let length = rng.range(&(85.0..100.0)) * MM;
                Self { kind: CartridgeKind::Dual { two_to_one, length }, color_name: "natural", color: Vec3::new(0.78, 0.77, 0.72) }
            }
        }
    }

    pub fn diameter(&self) -> f32 {
        match self.kind {
            CartridgeKind::Caulk { radius, .. } => 2.0 * radius,
            CartridgeKind::Grease { .. } => 2.0 * 26.75 * MM,
            CartridgeKind::Dual { two_to_one, .. } => (if two_to_one { 24.0 } else { 21.0 }) * MM,
        }
    }

    pub fn length(&self) -> f32 {
        match self.kind {
            CartridgeKind::Caulk { length, .. } | CartridgeKind::Dual { length, .. } => length,
            CartridgeKind::Grease { .. } => 235.0 * MM,
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (name, color) = (self.color_name, self.color);
        let mut part;
        match self.kind {
            CartridgeKind::Caulk { radius: r, length: l, nozzle } => {
                part =
                    Part::new("cartridge", format!("Sealant cartridge 310 ml, HDPE {name}{}", if nozzle { ", nozzle fitted" } else { "" }));
                let m = part.material(Material::plastic(color, rng.range(&(0.35..0.55))));
                let wall = 1.2 * MM;
                let mut profile = open_end(r, wall, rng.range(&(4.0..12.0)) * MM);
                let shoulder = 0.25 * r;
                let neck = 8.0 * MM;
                let root = neck - 0.2 * MM;
                let spout_y = l + shoulder + 0.5 * MM;
                profile.extend(
                    rounded(
                        &[Vec2::new(r, 0.0), Vec2::new(r, l), Vec2::new(neck + 1.0 * MM, l + shoulder), Vec2::new(root, spout_y)],
                        &[Corner::Sharp, Corner::Fillet(0.3 * r), Corner::Fillet(1.0 * MM)],
                        false,
                    )
                    .into_iter()
                    .skip(1),
                );
                let profile = densify(&profile, 0.1 * r, false);
                let mut shape = revolve(&profile, segments_for(r).max(64));
                let spout_l = 16.0 * MM;
                let pitch = 2.5 * MM;
                let major = neck + 0.6 * MM;
                let top = spout_y + spout_l;
                shape.append(&metric::external_thread(2.0 * major, pitch, spout_y, top, |rr, y| {
                    let fade = ((y - spout_y).min(top - y) / (1.5 * pitch)).clamp(0.0, 1.0);
                    root + (rr - root) * fade
                }));
                shape.append(&revolve(
                    &rounded(
                        &[Vec2::new(root, top), Vec2::new(0.45 * neck, top + 2.0 * MM), Vec2::new(0.0, top + 2.0 * MM)],
                        &[Corner::Sharp, Corner::Fillet(1.0 * MM)],
                        false,
                    ),
                    48,
                ));
                part.add(m, &shape);
                part.hulls([hull::cylinder(r, 0.0, l), hull::frustum(r, l, major, spout_y + spout_l)]);
                if nozzle {
                    let n = part.material(Material::plastic(Vec3::new(0.75, 0.74, 0.7), rng.range(&(0.3..0.5))));
                    let length = rng.range(&(100.0..135.0)) * MM;
                    let collar = major + 1.6 * MM;
                    let base = spout_y + 1.0 * MM;
                    let tip = rng.range(&(1.8..3.5)) * MM;
                    let p = rounded(
                        &[
                            Vec2::new(0.0, base),
                            Vec2::new(collar, base),
                            Vec2::new(collar, base + spout_l + 2.0 * MM),
                            Vec2::new(0.55 * collar, base + spout_l + 8.0 * MM),
                            Vec2::new(tip, base + length),
                            Vec2::new(0.0, base + length),
                        ],
                        &[
                            Corner::Sharp,
                            Corner::Fillet(0.5 * MM),
                            Corner::Fillet(2.0 * MM),
                            Corner::Fillet(4.0 * MM),
                            Corner::Fillet(0.3 * MM),
                        ],
                        false,
                    );
                    part.add(n, &revolve(&densify(&p, 4.0 * MM, false), 48));
                    part.hulls([
                        hull::cylinder(collar, base, base + spout_l + 2.0 * MM),
                        hull::frustum(0.55 * collar, base + spout_l + 8.0 * MM, tip, base + length),
                    ]);
                }
                part.symmetry(Symmetry::revolution(Vec3::Y));
            }
            CartridgeKind::Grease { metal_tube, pull_tab: tab } => {
                part = Part::new(
                    "cartridge",
                    format!(
                        "Grease cartridge 400 g DIN 1284, {} {name}{}",
                        if metal_tube { "steel" } else { "plastic" },
                        if tab { ", pull-tab lid" } else { "" }
                    ),
                );
                let tube_material = if metal_tube {
                    finish::paint(rng, color).clearcoat(0.6, 0.1)
                } else {
                    Material::plastic(color, rng.range(&(0.3..0.5)))
                };
                let tube = part.material(tube_material);
                let lid = part.material(finish::galvanized(rng));
                let (r, l) = (26.75 * MM, 235.0 * MM);
                let bead = 1.3 * MM;
                let inset = 2.5 * MM;
                let segments = segments_for(r).max(72);
                let rim = r - 0.6 * MM;
                part.add(
                    tube,
                    &revolve(
                        &[Vec2::new(rim, bead), Vec2::new(r, 2.0 * bead), Vec2::new(r, l - 2.0 * bead), Vec2::new(rim, l - bead)],
                        segments,
                    ),
                );
                let (low, high) = (bead + inset, l - bead - inset);
                part.add(
                    lid,
                    &revolve(
                        &[Vec2::new(0.0, low), Vec2::new(r - 1.5 * bead, low), Vec2::new(r - 0.8 * bead, bead), Vec2::new(rim, bead)],
                        segments,
                    ),
                );
                part.add(
                    lid,
                    &revolve(
                        &[
                            Vec2::new(rim, l - bead),
                            Vec2::new(r - 0.8 * bead, l - bead),
                            Vec2::new(r - 1.5 * bead, high),
                            Vec2::new(0.0, high),
                        ],
                        segments,
                    ),
                );
                for y in [bead, l - bead] {
                    part.add(lid, &torus(r - 0.2 * MM, bead, segments, 16).transformed(Affine3A::from_translation(Vec3::new(0.0, y, 0.0))));
                }
                part.hull(hull::cylinder(r + 0.5 * bead, 0.0, l));
                if tab {
                    let ring_r = 0.3 * r;
                    let wire = 0.9 * MM;
                    let at = Affine3A::from_translation(Vec3::new(0.25 * r, high + wire, 0.0));
                    part.add(lid, &torus(ring_r, wire, 48, 12).transformed(at));
                    part.add(
                        lid,
                        &revolve(
                            &[
                                Vec2::new(0.0, high - 0.2 * MM),
                                Vec2::new(2.5 * MM, high - 0.2 * MM),
                                Vec2::new(2.5 * MM, high + 1.0 * MM),
                                Vec2::new(0.0, high + 1.4 * MM),
                            ],
                            24,
                        ),
                    );
                    part.symmetry(Symmetry::none());
                } else {
                    part.symmetry(Symmetry::revolution_flip(Vec3::Y, Vec3::X).transformed(Affine3A::from_translation(Vec3::new(
                        0.0,
                        0.5 * l,
                        0.0,
                    ))));
                }
            }
            CartridgeKind::Dual { two_to_one, length: l } => {
                let ratio = if two_to_one { "2:1" } else { "1:1" };
                part = Part::new("cartridge", format!("Two-component cartridge 50 ml {ratio}, PP {name}"));
                let m = part.material(Material::plastic(color, rng.range(&(0.3..0.45))));
                let (ra, rb) = if ratio == "1:1" { (10.5 * MM, 10.5 * MM) } else { (12.0 * MM, 8.5 * MM) };
                let gap = 0.8 * MM;
                let (xa, xb) = (-(ra + 0.5 * gap), rb + 0.5 * gap);
                let recess = rng.range(&(3.0..8.0)) * MM;
                for (x, r) in [(xa, ra), (xb, rb)] {
                    let mut profile = open_end(r, 1.0 * MM, recess);
                    profile.extend(
                        rounded(
                            &[Vec2::new(r, 0.0), Vec2::new(r, l), Vec2::new(0.0, l + 0.25 * r)],
                            &[Corner::Sharp, Corner::Fillet(0.4 * r)],
                            false,
                        )
                        .into_iter()
                        .skip(1),
                    );
                    part.add(
                        m,
                        &revolve(&profile, segments_for(r).max(48)).transformed(Affine3A::from_translation(Vec3::new(x, 0.0, 0.0))),
                    );
                    part.hull(hull::transformed(&hull::cylinder(r, 0.0, l + 0.25 * r), Affine3A::from_translation(Vec3::new(x, 0.0, 0.0))));
                }
                let web = 0.5 * ra.min(rb);
                part.add(m, &crate::mesh::cuboid(Vec3::new(xa, 2.0 * MM, -0.4 * web), Vec3::new(xb, l, 0.4 * web)));
                let flange_w = 2.0 * (ra + rb + gap) + 14.0 * MM;
                let flange = rounded_rect(Vec2::new(flange_w, 2.0 * ra.max(rb) + 6.0 * MM), 6.0 * MM);
                let center = 0.5 * (xa + xb);
                let flat = Affine3A::from_translation(Vec3::new(center, 0.0, 0.0)) * LAY_FLAT;
                let holes: Vec<ChamferedHole> = [(xa, ra), (xb, rb)]
                    .iter()
                    .map(|&(x, r)| ChamferedHole::round(Vec2::new(x - center, 0.0), r - 1.0 * MM, 0.0))
                    .collect();
                part.add(m, &plate(&flange, &holes, 0.0, 2.5 * MM, 0.5 * MM, 0.5 * MM).transformed(flat));
                part.hull(hull::transformed(
                    &hull::cuboid(
                        Vec3::new(-0.5 * flange_w, -ra.max(rb) - 3.0 * MM, 0.0),
                        Vec3::new(0.5 * flange_w, ra.max(rb) + 3.0 * MM, 2.5 * MM),
                    ),
                    flat,
                ));
                let top = l + 0.2 * ra.min(rb);
                let block = superellipse(Vec2::new(0.5 * (xb - xa) + 0.6 * ra.min(rb), 0.7 * ra.min(rb)), 4.0, 32);
                let raise = Affine3A::from_translation(Vec3::new(center, top, 0.0)) * LAY_FLAT;
                part.add(m, &plate(&block, &[], -4.0 * MM, 4.0 * MM, 1.0 * MM, 1.5 * MM).transformed(raise));
                let neck_r = 5.5 * MM;
                let neck = revolve(
                    &rounded(
                        &[
                            Vec2::new(0.0, top),
                            Vec2::new(neck_r, top),
                            Vec2::new(neck_r, top + 12.0 * MM),
                            Vec2::new(0.6 * neck_r, top + 13.0 * MM),
                            Vec2::new(0.0, top + 13.0 * MM),
                        ],
                        &[Corner::Sharp, Corner::Sharp, Corner::Fillet(1.0 * MM), Corner::Fillet(1.0 * MM)],
                        false,
                    ),
                    40,
                );
                part.add(m, &neck.transformed(Affine3A::from_translation(Vec3::new(center, 0.0, 0.0))));
                part.hull(hull::transformed(
                    &hull::cylinder(neck_r, top - 4.0 * MM, top + 13.0 * MM),
                    Affine3A::from_translation(Vec3::new(center, 0.0, 0.0)),
                ));
                part.symmetry(if ratio == "1:1" { Symmetry::cyclic(Vec3::Y, 2) } else { Symmetry::none() });
            }
        }
        part
    }
}

pub fn cartridge(rng: &mut Rng) -> Part {
    Cartridge::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum OilCanKind {
    Pump,
    Precision,
}

#[derive(Clone, Debug)]
pub struct OilCan {
    pub kind: OilCanKind,
    pub volume: f32,
    pub radius: f32,
    pub height: f32,
    pub finish: Finish,
}

impl OilCan {
    pub fn sample(rng: &mut Rng) -> Self {
        let kind = if rng.chance(0.6) { OilCanKind::Pump } else { OilCanKind::Precision };
        let volume = match kind {
            OilCanKind::Pump => *rng.choose(&[200.0f32, 300.0, 500.0]),
            OilCanKind::Precision => *rng.choose(&[30.0f32, 50.0, 100.0, 125.0]),
        };
        Self::with_volume(kind, volume, rng)
    }

    pub fn finish_for(kind: OilCanKind, rng: &mut Rng) -> Finish {
        match kind {
            OilCanKind::Pump => {
                let (name, material) = match rng.below(8) {
                    0..=1 => ("red", finish::paint(rng, Vec3::new(0.5, 0.03, 0.02))),
                    2 => ("green", finish::paint(rng, Vec3::new(0.03, 0.2, 0.06))),
                    3 => ("blue", finish::paint(rng, Vec3::new(0.02, 0.08, 0.35))),
                    4 => ("yellow", finish::paint(rng, Vec3::new(0.8, 0.55, 0.02))),
                    5 => ("brass", finish::brass(rng, Grain::U)),
                    _ => ("galvanized", finish::galvanized(rng)),
                };
                Finish { name, material }
            }
            OilCanKind::Precision => {
                let (name, color) = *rng.choose(&[
                    ("natural", Vec3::new(0.78, 0.76, 0.68)),
                    ("white", Vec3::new(0.82, 0.82, 0.78)),
                    ("red", Vec3::new(0.55, 0.03, 0.02)),
                    ("black", Vec3::splat(0.025)),
                ]);
                Finish { name, material: bottle_plastic(rng, color) }
            }
        }
    }

    pub fn with_volume(kind: OilCanKind, volume: f32, rng: &mut Rng) -> Self {
        let finish = Self::finish_for(kind, rng);
        let (radius, height) = match kind {
            OilCanKind::Pump => {
                let s = (volume / 300.0).cbrt();
                (36.0 * MM * s * rng.range(&(0.92..1.08)), 70.0 * MM * s * rng.range(&(0.9..1.1)))
            }
            OilCanKind::Precision => {
                let s = (volume / 100.0).cbrt();
                (20.0 * MM * s, 62.0 * MM * s * rng.range(&(0.9..1.15)))
            }
        };
        Self { kind, volume, radius, height, finish }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let volume = self.volume;
        let mut part;
        match self.kind {
            OilCanKind::Pump => {
                part = Part::new("oil_can", format!("Pump oiler {volume:.0} ml, {}", self.finish.name));
                let can = part.material(self.finish.material.clone());
                let steel = part.material(finish::nickel(rng));
                let (r, h) = (self.radius, self.height);
                let seam = 1.4 * MM;
                let dome = 0.3 * r;
                let collar_r = 0.3 * r;
                let profile = rounded(
                    &[
                        Vec2::new(0.0, 1.5 * MM),
                        Vec2::new(r - 2.0 * MM, 1.5 * MM),
                        Vec2::new(r - 1.0 * MM, 0.0),
                        Vec2::new(r, 2.5 * seam),
                        Vec2::new(r, h),
                        Vec2::new(r - 1.5 * MM, h + seam),
                        Vec2::new(collar_r, h + dome),
                        Vec2::new(0.0, h + dome),
                    ],
                    &[
                        Corner::Sharp,
                        Corner::Fillet(0.6 * MM),
                        Corner::Fillet(0.6 * MM),
                        Corner::Fillet(1.0 * MM),
                        Corner::Fillet(0.6 * MM),
                        Corner::Fillet(0.4 * MM),
                        Corner::Fillet(0.4 * r),
                    ],
                    false,
                );
                part.add(can, &revolve(&densify(&profile, 0.08 * r, false), segments_for(r).max(72)));
                for y in [1.2 * seam, h] {
                    part.add(
                        can,
                        &torus(r - 0.3 * MM, seam, segments_for(r).max(72), 12)
                            .transformed(Affine3A::from_translation(Vec3::new(0.0, y, 0.0))),
                    );
                }
                let collar_h = 0.25 * r;
                let y0 = h + dome - 1.0 * MM;
                let knurl = 40;
                let collar_profile = rounded(
                    &[
                        Vec2::new(0.0, y0),
                        Vec2::new(collar_r, y0),
                        Vec2::new(collar_r, y0 + collar_h),
                        Vec2::new(0.4 * collar_r, y0 + collar_h + 2.0 * MM),
                        Vec2::new(0.0, y0 + collar_h + 2.0 * MM),
                    ],
                    &[Corner::Sharp, Corner::Chamfer(0.5 * MM), Corner::Chamfer(0.5 * MM), Corner::Fillet(1.0 * MM)],
                    false,
                );
                let collar_profile = densify(&collar_profile, 1.0 * MM, false);
                part.add(
                    steel,
                    &radial(collar_profile.len(), knurl * 4, false, |theta, i| {
                        let p = collar_profile[i];
                        let on_side = p.x > 0.97 * collar_r && p.y > y0 + 0.15 * collar_h && p.y < y0 + 0.85 * collar_h;
                        Vec2::new(if on_side { p.x - 0.5 * MM * (0.5 + 0.5 * (knurl as f32 * theta).cos()) } else { p.x }, p.y)
                    }),
                );
                let lean = rng.range(&(0.35..0.9));
                let length = r * rng.range(&(2.0..3.2));
                let spout_r = rng.range(&(2.8..4.2)) * MM;
                let base = Vec3::new(0.0, y0 + collar_h, 0.0);
                let dir = Vec3::new(lean.sin(), lean.cos(), 0.0);
                let n = 12;
                let path: Vec<Vec3> = (0..=n).map(|k| base + dir * (length * k as f32 / n as f32)).collect();
                let half: Vec<Vec2> = (0..=n)
                    .map(|k| {
                        let f = if k == 0 {
                            (0.75 * collar_r / spout_r).max(1.0)
                        } else if k == 1 {
                            1.3
                        } else if k + 2 >= n {
                            0.7
                        } else {
                            1.0
                        };
                        Vec2::splat(spout_r * f)
                    })
                    .collect();
                let spout = loft(&path, &half, 2.0, Vec3::Z, 20);
                part.add(steel, &spout);
                let pump_at = Vec3::new(-0.55 * r, 0.0, 0.0);
                let pump_y = h + dome * (1.0 - (0.55f32).powi(2)) - 1.5 * MM;
                part.add(
                    steel,
                    &revolve(
                        &rounded(
                            &[
                                Vec2::new(0.0, pump_y),
                                Vec2::new(5.0 * MM, pump_y),
                                Vec2::new(5.0 * MM, pump_y + 7.0 * MM),
                                Vec2::new(0.0, pump_y + 8.0 * MM),
                            ],
                            &[Corner::Sharp, Corner::Sharp, Corner::Fillet(1.5 * MM)],
                            false,
                        ),
                        32,
                    )
                    .transformed(Affine3A::from_translation(pump_at)),
                );
                part.hulls([
                    hull::cylinder(r + 0.5 * seam, 0.0, h + seam),
                    hull::frustum(r, h, collar_r, h + dome),
                    hull::cylinder(collar_r, y0, y0 + collar_h + 2.0 * MM),
                ]);
                part.hull(vec![
                    base - Vec3::X * spout_r,
                    base + Vec3::X * spout_r,
                    base + Vec3::Z * spout_r,
                    base - Vec3::Z * spout_r,
                    path[n] + Vec3::X * spout_r,
                    path[n] - Vec3::X * spout_r,
                    path[n] + Vec3::Z * spout_r,
                    path[n] - Vec3::Z * spout_r,
                ]);
                part.hull(hull::transformed(&hull::cylinder(5.0 * MM, pump_y, pump_y + 8.0 * MM), Affine3A::from_translation(pump_at)));
                part.symmetry(Symmetry::none());
            }
            OilCanKind::Precision => {
                part = Part::new("oil_can", format!("Precision oiler {volume:.0} ml, PE {}, needle spout", self.finish.name));
                let bottle = part.material(self.finish.material.clone());
                let needle = part.material(finish::stainless(rng, Grain::U));
                let (r, h) = (self.radius, self.height);
                let neck = 0.42 * r;
                let profile = rounded(
                    &[
                        Vec2::new(0.0, 0.8 * MM),
                        Vec2::new(r - 2.0 * MM, 0.5 * MM),
                        Vec2::new(r, 0.0),
                        Vec2::new(r, 0.78 * h),
                        Vec2::new(neck, h),
                        Vec2::new(neck, h + 0.12 * h),
                        Vec2::new(0.0, h + 0.12 * h),
                    ],
                    &[Corner::Sharp, Corner::Sharp, Corner::Fillet(0.15 * r), Corner::Fillet(0.5 * r), Corner::Fillet(0.2 * neck)],
                    false,
                );
                part.add(bottle, &revolve(&densify(&profile, 0.1 * r, false), segments_for(r).max(64)));
                let cap_r = neck + 2.0 * MM;
                let y0 = h + 0.02 * h;
                let cap_h = 0.14 * h;
                let cap_profile = rounded(
                    &[
                        Vec2::new(0.0, y0),
                        Vec2::new(cap_r, y0),
                        Vec2::new(cap_r, y0 + cap_h),
                        Vec2::new(0.35 * cap_r, y0 + cap_h + 0.6 * cap_r),
                        Vec2::new(0.0, y0 + cap_h + 0.6 * cap_r),
                    ],
                    &[Corner::Sharp, Corner::Fillet(0.5 * MM), Corner::Fillet(0.3 * cap_r), Corner::Fillet(0.3 * MM)],
                    false,
                );
                part.add(bottle, &revolve(&cap_profile, 48));
                let needle_l = h * rng.range(&(0.3..0.6));
                let nr = 0.7 * MM;
                let top = y0 + cap_h + 0.6 * cap_r;
                part.add(
                    needle,
                    &revolve(
                        &[
                            Vec2::new(0.0, top - 2.0 * MM),
                            Vec2::new(nr, top - 2.0 * MM),
                            Vec2::new(nr, top + needle_l),
                            Vec2::new(0.0, top + needle_l),
                        ],
                        16,
                    ),
                );
                part.hulls([
                    hull::cylinder(r, 0.0, 0.78 * h),
                    hull::frustum(r, 0.78 * h, neck, h),
                    hull::cylinder(cap_r, y0, y0 + cap_h),
                    hull::cylinder(nr.max(0.35 * cap_r), y0 + cap_h, top + needle_l),
                ]);
                part.symmetry(Symmetry::revolution(Vec3::Y));
            }
        }
        part
    }
}

pub fn oil_can(rng: &mut Rng) -> Part {
    OilCan::sample(rng).build(rng)
}
