use std::f32::consts::{PI, TAU};

use glam::{Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::fitting_color;
use super::flanges::{HoleKind, Plate, PlateHole};
use crate::finish::{self, Grain};
use crate::hole::Bore;
use crate::mesh::{Corner, circle, circle_at, plate, revolve, rounded, segments_for};
use crate::metric::{Fit, MM, Metric};
use crate::{Part, hull};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CapStyle {
    PressIn { collar: bool },
    EndPlate,
    Cover,
}

#[derive(Clone, Debug)]
pub struct ShaftEndCap {
    pub style: CapStyle,
    pub diameter: f32,
    pub outer: f32,
    pub thickness: f32,
    pub height: f32,
    pub screws: u32,
    pub screw: f32,
    pub finish: (&'static str, Material),
}

impl ShaftEndCap {
    pub fn sample(rng: &mut Rng) -> Self {
        let style = rng.weighted(&[
            (CapStyle::PressIn { collar: false }, 3.0),
            (CapStyle::PressIn { collar: true }, 2.0),
            (CapStyle::EndPlate, 4.0),
            (CapStyle::Cover, 3.0),
        ]);
        let diameter = match style {
            CapStyle::PressIn { .. } => *rng.choose(&[22.0f32, 26.0, 30.0, 32.0, 35.0, 40.0, 47.0, 52.0, 62.0, 72.0, 80.0, 90.0]),
            CapStyle::EndPlate => *rng.choose(&[16.0f32, 20.0, 25.0, 30.0, 35.0, 40.0, 50.0, 60.0]),
            CapStyle::Cover => *rng.choose(&[30.0f32, 40.0, 50.0, 60.0, 70.0, 80.0]),
        };
        Self::new(style, diameter, rng)
    }

    pub fn new(style: CapStyle, diameter: f32, rng: &mut Rng) -> Self {
        match style {
            CapStyle::PressIn { collar } => {
                let thickness = if diameter < 30.0 {
                    0.5
                } else if diameter < 60.0 {
                    0.8
                } else {
                    1.0
                };
                let outer = if collar { (diameter + 0.12 * diameter + 3.0).round() } else { diameter };
                let height = (0.22 * diameter + 2.0).round().max(4.0);
                let finish = match rng.below(4) {
                    0 | 1 => ("steel, zinc plated", finish::zinc_plated(rng)),
                    2 => ("steel, black", Material::plastic(Vec3::splat(0.03), 0.4).clearcoat(0.4, 0.2)),
                    _ => ("steel, oiled", finish::machined_steel(rng, Grain::U)),
                };
                Self { style, diameter, outer, thickness, height, screws: 0, screw: 0.0, finish }
            }
            CapStyle::EndPlate => {
                let screw = if diameter <= 20.0 {
                    6.0
                } else if diameter <= 30.0 {
                    8.0
                } else if diameter <= 45.0 {
                    10.0
                } else {
                    12.0
                };
                let outer = (diameter + rng.range(&(6.0..14.0))).round();
                let thickness = (0.12 * diameter + 3.0).round().max(screw);
                let screws = if diameter >= 50.0 && rng.chance(0.5) { 2 } else { 1 };
                let finish = match rng.below(5) {
                    0 | 1 => ("steel, black oxide", finish::black_oxide(rng)),
                    2 => ("steel, zinc plated", finish::zinc_plated(rng)),
                    3 => ("steel", finish::machined_steel(rng, Grain::U)),
                    _ => ("stainless", finish::stainless(rng, Grain::U)),
                };
                Self { style, diameter, outer, thickness, height: thickness, screws, screw, finish }
            }
            CapStyle::Cover => {
                let screw = if diameter < 45.0 {
                    5.0
                } else if diameter < 70.0 {
                    6.0
                } else {
                    8.0
                };
                let outer = (diameter + 2.0 * Metric::of(screw).washer_outer + 10.0).round();
                let molded = rng.chance(0.35);
                let thickness = if molded {
                    3.0
                } else if diameter < 60.0 {
                    1.5
                } else {
                    2.0
                };
                let height = (0.45 * diameter + rng.range(&(8.0..20.0))).round();
                let finish = if molded {
                    let color = fitting_color(rng);
                    ("PE, molded", finish::molded(rng, color))
                } else if rng.chance(0.5) {
                    ("steel, zinc plated", finish::zinc_plated(rng))
                } else {
                    let color = finish::machine_color(rng);
                    ("steel, painted", finish::paint(rng, color))
                };
                Self { style, diameter, outer, thickness, height, screws: *rng.choose(&[3u32, 4]), screw, finish }
            }
        }
    }

    pub fn metric(&self) -> &'static Metric {
        Metric::of(self.screw)
    }

    pub fn holes(&self) -> Vec<Vec3> {
        match self.style {
            CapStyle::PressIn { .. } => Vec::new(),
            CapStyle::EndPlate => {
                let mut h = vec![Vec3::ZERO];
                if self.screws > 1 {
                    let (a, b) = (self.metric(), Metric::of(small(self.screw)));
                    let apart = (Bore::counterbore_mouth(a) + Bore::counterbore_mouth(b)) / MM + 1.5;
                    h.push(Vec3::new((0.36 * self.diameter).max(apart) * MM, 0.0, 0.0));
                }
                h
            }
            CapStyle::Cover => {
                let r = 0.25 * (self.outer + self.diameter + 4.0) * MM;
                (0..self.screws)
                    .map(|k| {
                        let a = TAU * k as f32 / self.screws as f32 + PI / self.screws as f32;
                        Vec3::new(r * a.cos(), 0.0, -r * a.sin())
                    })
                    .collect()
            }
        }
    }

    pub fn screw_seat(&self) -> f32 {
        let t = self.thickness * MM;
        match self.style {
            CapStyle::EndPlate => t - Bore::counterbore_depth(self.metric(), t),
            _ => t,
        }
    }

    pub fn top(&self) -> f32 {
        match self.style {
            CapStyle::PressIn { collar: true } => self.thickness * MM,
            CapStyle::PressIn { collar: false } => 0.0,
            CapStyle::EndPlate => self.thickness * MM,
            CapStyle::Cover => self.height * MM,
        }
    }

    pub fn build(&self, _rng: &mut Rng) -> Part {
        match self.style {
            CapStyle::PressIn { collar } => self.press_in(collar),
            CapStyle::EndPlate => self.end_plate(),
            CapStyle::Cover => self.cover(),
        }
    }

    fn press_in(&self, collar: bool) -> Part {
        let mut part = Part::new(
            "shaft_end_cap",
            format!("closure cap DIN 443 {} {:.0}, {}", if collar { "B" } else { "A" }, self.diameter, self.finish.0),
        );
        let slot = part.material(self.finish.1.clone());
        let r = 0.5 * self.diameter * MM;
        let t = self.thickness * MM;
        let depth = self.height * MM;
        let ro = collar.then_some(0.5 * self.outer * MM);
        part.add(slot, &revolve(&cup_profile(r, t, depth, 0.04 * r, ro), segments_for(r).max(64)));
        part.hull(hull::cylinder(r, -depth, if collar { t } else { -0.2 * MM }));
        if let Some(ro) = ro {
            part.hull(hull::cylinder(ro, 0.0, t));
        }
        part.symmetry(Symmetry::revolution(Vec3::Y));
        part
    }

    fn end_plate(&self) -> Part {
        let mut part = Part::new(
            "shaft_end_cap",
            format!(
                "shaft end plate Ø{:.0}×{:.0} for shaft {:.0}, {} × M{:.0}, {}",
                self.outer, self.thickness, self.diameter, self.screws, self.screw, self.finish.0
            ),
        );
        let slot = part.material(self.finish.1.clone());
        let ro = 0.5 * self.outer * MM;
        let t = self.thickness * MM;
        let holes = self
            .holes()
            .into_iter()
            .enumerate()
            .map(|(k, h)| PlateHole {
                at: Vec2::new(h.x, -h.z),
                kind: HoleKind::Counterbored { size: if k == 0 { self.metric() } else { Metric::of(small(self.screw)) } },
                from_top: true,
            })
            .collect();
        let plate = Plate {
            outline: circle(ro, segments_for(ro).max(64)),
            thickness: t,
            chamfer: (0.08 * t).max(0.5 * MM),
            recess: None,
            spigot: None,
            bore: 0.0,
            holes,
        };
        part.add(slot, &plate.shape(segments_for(ro).max(64)));
        part.hull(hull::cylinder(ro, 0.0, t));
        part.symmetry(if self.screws == 1 { Symmetry::revolution(Vec3::Y) } else { Symmetry::none() });
        part
    }

    fn cover(&self) -> Part {
        let mut part = Part::new(
            "shaft_end_cap",
            format!("hollow shaft cover {:.0}, {} × M{:.0}, {}", self.diameter, self.screws, self.screw, self.finish.0),
        );
        let slot = part.material(self.finish.1.clone());
        let t = self.thickness * MM;
        let ro = 0.5 * self.outer * MM;
        let rd = 0.5 * (self.diameter + 6.0) * MM;
        let h = self.height * MM;
        let hole_r = 0.5 * self.metric().clearance_hole(Fit::Medium);
        let mut holes: Vec<Vec<Vec2>> = self.holes().iter().map(|p| circle_at(Vec2::new(p.x, -p.z), hole_r, 24)).collect();
        let segs = segments_for(ro).max(64);
        holes.push(circle(rd - t, segs));
        part.add(slot, &plate(&circle(ro, segs), &holes, 0.0, t, 0.3 * t));
        part.add(slot, &revolve(&dome_profile(rd, t, h, 0.25 * rd, 2.0 * t), segs));
        part.hull(hull::cylinder(ro, 0.0, t));
        part.hull(hull::cylinder(rd, t, h - 0.25 * rd));
        part.hull(hull::frustum(rd, h - 0.25 * rd, 0.5 * rd, h));
        part.symmetry(Symmetry::cyclic(Vec3::Y, self.screws));
        part
    }
}

fn cup_profile(r: f32, t: f32, depth: f32, lead: f32, collar: Option<f32>) -> Vec<Vec2> {
    let bend = 2.0 * t;
    let top = if collar.is_some() { t } else { -0.2 * MM };
    let mut pts = vec![
        Vec2::new(0.0, top - t),
        Vec2::new(r - t, top - t),
        Vec2::new(r - t, -depth),
        Vec2::new(r - lead, -depth),
        Vec2::new(r, -depth + 3.0 * t),
    ];
    let mut corners = vec![Corner::Sharp, Corner::Fillet(bend - t), Corner::Sharp, Corner::Sharp, Corner::Sharp];
    match collar {
        Some(ro) => {
            pts.extend([Vec2::new(r, 0.0), Vec2::new(ro, 0.0), Vec2::new(ro, t), Vec2::new(0.0, t)]);
            corners.extend([Corner::Fillet(0.5 * t), Corner::Chamfer(0.3 * t), Corner::Chamfer(0.3 * t), Corner::Sharp]);
        }
        None => {
            pts.extend([Vec2::new(r, top), Vec2::new(0.0, top)]);
            corners.extend([Corner::Fillet(bend), Corner::Sharp]);
        }
    }
    rounded(&pts, &corners, false)
}

fn dome_profile(rd: f32, t: f32, h: f32, crown: f32, bend: f32) -> Vec<Vec2> {
    let under = t - 0.02 * MM;
    let pts = [
        Vec2::new(0.0, h - t),
        Vec2::new(rd - t, h - crown - t),
        Vec2::new(rd - t, 0.0),
        Vec2::new(rd + bend, 0.0),
        Vec2::new(rd + bend, under),
        Vec2::new(rd, under),
        Vec2::new(rd, h - crown),
        Vec2::new(0.0, h),
    ];
    let corners = [
        Corner::Sharp,
        Corner::Fillet((0.5 * rd - t).max(t)),
        Corner::Sharp,
        Corner::Sharp,
        Corner::Sharp,
        Corner::Fillet(bend),
        Corner::Fillet(0.5 * rd),
        Corner::Sharp,
    ];
    rounded(&pts, &corners, false)
}
fn small(d: f32) -> f32 {
    match d as u32 {
        0..=6 => 4.0,
        8 => 5.0,
        10 => 6.0,
        _ => 8.0,
    }
}

pub fn shaft_end_cap(rng: &mut Rng) -> Part {
    ShaftEndCap::sample(rng).build(rng)
}
