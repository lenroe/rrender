use std::f32::consts::PI;

use glam::{Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::{bolt_circle, centering_recess, tapped};
use crate::finish;
use crate::hole::{Bore, Step, bores, exits};
use crate::mesh::{cap, circle, lathe, offset, rounded_rect, segments_for};
use crate::metric::{self, MM};
use crate::{Part, hull};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Iso9409 {
    pub pitch: f32,
    pub spigot: f32,
    pub screw: f32,
    pub count: u32,
    pub pin: f32,
    pub outer: f32,
}

pub const ISO_9409: [Iso9409; 9] = [
    Iso9409 { pitch: 31.5, spigot: 20.0, screw: 5.0, count: 4, pin: 5.0, outer: 40.0 },
    Iso9409 { pitch: 40.0, spigot: 25.0, screw: 5.0, count: 4, pin: 5.0, outer: 50.0 },
    Iso9409 { pitch: 50.0, spigot: 31.5, screw: 6.0, count: 4, pin: 6.0, outer: 63.0 },
    Iso9409 { pitch: 63.0, spigot: 40.0, screw: 6.0, count: 4, pin: 6.0, outer: 80.0 },
    Iso9409 { pitch: 80.0, spigot: 50.0, screw: 6.0, count: 6, pin: 6.0, outer: 100.0 },
    Iso9409 { pitch: 100.0, spigot: 63.0, screw: 8.0, count: 6, pin: 8.0, outer: 125.0 },
    Iso9409 { pitch: 125.0, spigot: 80.0, screw: 10.0, count: 6, pin: 10.0, outer: 160.0 },
    Iso9409 { pitch: 160.0, spigot: 100.0, screw: 10.0, count: 6, pin: 10.0, outer: 200.0 },
    Iso9409 { pitch: 200.0, spigot: 125.0, screw: 12.0, count: 6, pin: 12.0, outer: 250.0 },
];

impl Iso9409 {
    pub fn of(pitch: f32) -> Self {
        *ISO_9409.iter().find(|p| (p.pitch - pitch).abs() < 0.1).unwrap_or_else(|| panic!("ISO 9409-1 has no {pitch} mm pitch circle"))
    }

    pub fn for_outer(outer: f32) -> Self {
        *ISO_9409.iter().rev().find(|p| p.outer * MM <= outer + 1e-4).unwrap_or(&ISO_9409[0])
    }

    pub fn sample(rng: &mut Rng) -> Self {
        *rng.choose(&[ISO_9409[0], ISO_9409[1], ISO_9409[2], ISO_9409[2], ISO_9409[3], ISO_9409[4], ISO_9409[4], ISO_9409[5], ISO_9409[6]])
    }

    pub fn designation(&self) -> String {
        format!("ISO 9409-1-{}-{}-M{}", self.pitch, self.count, self.screw)
    }

    pub fn holes(&self) -> Vec<Vec2> {
        bolt_circle(self.count, 0.5 * self.pitch * MM, PI / self.count as f32)
    }

    pub fn pin_at(&self) -> Vec2 {
        Vec2::new(0.5 * self.pitch * MM, 0.0)
    }

    pub fn pin_hole(&self, depth: f32) -> Bore {
        Bore::blind(0.5 * self.pin * MM, depth, 0.2 * MM)
    }

    pub fn tapped_hole(&self, depth: f32) -> Bore {
        tapped(self.screw, depth)
    }

    pub fn spigot_radius(&self) -> f32 {
        0.5 * self.spigot * MM
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FlangeShape {
    Round,
    Square,
    Extension,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ToolSide {
    Iso(Iso9409),
    Square { spacing: f32, screw: f32 },
    Holes { points: [Vec2; 4], screw: f32 },
}

#[derive(Clone, Copy, Debug)]
pub struct ToolFlange {
    pub robot: Iso9409,
    pub tool: ToolSide,
    pub shape: FlangeShape,
    pub thickness: f32,
    pub plastic: bool,
    pub steel: bool,
}

impl ToolFlange {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::for_robot(Iso9409::sample(rng), rng)
    }

    pub fn for_robot(robot: Iso9409, rng: &mut Rng) -> Self {
        let shape = match rng.below(6) {
            0..=2 => FlangeShape::Round,
            3 | 4 => FlangeShape::Square,
            _ => FlangeShape::Extension,
        };
        let tool = if rng.chance(0.5) {
            let i = ISO_9409.iter().position(|p| *p == robot).unwrap_or(2);
            let j = (i as i32 + rng.below(3) as i32 - 1).clamp(0, ISO_9409.len() as i32 - 1) as usize;
            ToolSide::Iso(ISO_9409[j])
        } else {
            let spacing = (robot.pitch * rng.range(&(0.5..0.8))).round();
            ToolSide::Square {
                spacing,
                screw: if spacing < 30.0 {
                    4.0
                } else if spacing < 50.0 {
                    5.0
                } else {
                    6.0
                },
            }
        };
        let base = (robot.screw * 2.0).max(8.0) * MM;
        let thickness = match shape {
            FlangeShape::Extension => robot.pitch * MM * rng.range(&(0.6..1.2)),
            _ => base * rng.range(&(1.0..1.6)),
        };
        let plastic = rng.chance(0.15);
        Self { robot, tool, shape, thickness, plastic, steel: !plastic && rng.chance(0.2) }
    }

    pub fn half_width(&self) -> f32 {
        let tool = match self.tool {
            ToolSide::Iso(p) => 0.5 * p.outer * MM,
            ToolSide::Square { spacing, screw } => (0.5 * spacing * 2f32.sqrt() + 1.5 * screw) * MM,
            ToolSide::Holes { points, screw } => points.iter().map(|p| p.length()).fold(0.0, f32::max) + 1.6 * screw * MM,
        };
        (0.5 * self.robot.outer * MM).max(tool)
    }

    fn outline(&self) -> Vec<Vec2> {
        let r = self.half_width();
        match self.shape {
            FlangeShape::Square => rounded_rect(Vec2::splat(2.0 * r * 0.92), 0.2 * r),
            _ => circle(r, segments_for(r).max(64)),
        }
    }

    fn tool_pattern(&self) -> (Vec<Vec2>, f32, Vec<Vec2>, f32) {
        match self.tool {
            ToolSide::Iso(p) => {
                let turn = if (p.pitch - self.robot.pitch).abs() < 20.0 { 0.5 * PI / p.count as f32 } else { 0.0 };
                let r = Vec2::from_angle(turn);
                (p.holes().into_iter().map(|q| r.rotate(q)).collect(), p.screw, vec![r.rotate(p.pin_at())], p.spigot_radius())
            }
            ToolSide::Square { spacing, screw } => {
                let h = 0.5 * spacing * MM;
                let taps = vec![Vec2::new(h, h), Vec2::new(-h, h), Vec2::new(-h, -h), Vec2::new(h, -h)];
                (taps, screw, vec![Vec2::new(0.6 * h, -0.6 * h), Vec2::new(-0.6 * h, 0.6 * h)], 0.0)
            }
            ToolSide::Holes { points, screw } => (points.iter().map(|p| Vec2::new(p.x, -p.y)).collect(), screw, Vec::new(), 0.0),
        }
    }

    pub fn tool_holes(&self) -> Vec<Vec2> {
        let mouth = Bore::counterbore_mouth(metric::Metric::of(self.robot.screw));
        let robot = self.robot.holes();
        let (points, ..) = self.tool_pattern();
        points
            .into_iter()
            .filter(|q| robot.iter().all(|p| p.distance(*q) > mouth + 2.0 * MM + 0.6 * self.robot.screw * MM))
            .map(|q| Vec2::new(q.x, -q.y))
            .collect()
    }

    pub fn robot_screw_seat(&self) -> f32 {
        let through = match self.shape {
            FlangeShape::Extension => (0.5 * self.thickness).max(12.0 * MM),
            _ => self.thickness,
        };
        let m = crate::metric::Metric::of(self.robot.screw);
        through - Bore::counterbore_depth(m, through)
    }

    pub fn spigot_height(&self) -> f32 {
        (0.1 * self.robot.spigot * MM).clamp(3.0 * MM, 6.0 * MM)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let t = self.thickness;
        let outline = self.outline();
        let r = self.half_width();
        let c = 0.6 * MM;
        let (material_name, material) = if self.plastic {
            ("POM", Material::plastic(Vec3::splat(rng.range(&(0.02..0.04))), 0.35))
        } else if self.steel {
            ("steel, black oxide", finish::black_oxide(rng))
        } else {
            finish::anodized_named(rng)
        };
        let tool_name = match self.tool {
            ToolSide::Iso(p) => format!("{:.0}-{}-M{}", p.pitch, p.count, p.screw),
            ToolSide::Square { spacing, screw } => format!("{spacing:.0} square M{screw}"),
            ToolSide::Holes { points, screw } => {
                format!("{:.0}×{:.0} M{screw}", 2.0 * points[0].x.abs() / MM, 2.0 * points[0].y.abs() / MM)
            }
        };
        let shape = match self.shape {
            FlangeShape::Round => "round",
            FlangeShape::Square => "square",
            FlangeShape::Extension => "extension",
        };
        let mut part = Part::new(
            "tool_flange",
            format!("Tool flange {} to {tool_name}, {shape}, {:.0} mm, {material_name}", self.robot.designation(), t / MM),
        );
        let slot = part.material(material);
        let screw_depth = match self.shape {
            FlangeShape::Extension => (0.5 * t).max(12.0 * MM),
            _ => t,
        };
        let robot_screws = Bore::counterbored(metric::Metric::of(self.robot.screw), screw_depth);
        let deep = match self.shape {
            FlangeShape::Extension => {
                Some(Bore::new(robot_screws.mouth).then(Step::Bore { r: robot_screws.mouth, depth: t - screw_depth }))
            }
            _ => None,
        };
        let robot_holes = self.robot.holes();
        let (_, tool_screw, tool_pins, recess) = self.tool_pattern();
        let tap = tapped(tool_screw, (2.0 * tool_screw * MM).min(0.8 * t));
        let tool_taps: Vec<(Vec2, Bore)> = self.tool_holes().into_iter().map(|q| (Vec2::new(q.x, -q.y), tap.clone())).collect();
        let pin_depth = (0.6 * t).min(10.0 * MM);
        let tool_pin = match self.tool {
            ToolSide::Iso(p) => p.pin_hole(pin_depth),
            ToolSide::Square { .. } | ToolSide::Holes { .. } => Bore::blind(2.5 * MM, pin_depth, 0.2 * MM),
        };
        let clear = robot_screws.mouth + 2.0 * MM;
        let mut top: Vec<(Vec2, &Bore)> = Vec::new();
        for p in &robot_holes {
            top.push((*p, deep.as_ref().unwrap_or(&robot_screws)));
        }
        for (q, b) in &tool_taps {
            top.push((*q, b));
        }
        for q in &tool_pins {
            if robot_holes.iter().all(|p| p.distance(*q) > clear) {
                top.push((*q, &tool_pin));
            }
        }
        let (mut rims, surfaces) = bores(t, true, &top, 20);
        let recess_depth = (0.1 * t).clamp(1.5 * MM, 4.0 * MM);
        if recess > 0.0 && recess < 0.5 * t.max(r) {
            rims.push(circle(recess, segments_for(recess)));
            part.add(slot, &centering_recess(recess, t, recess_depth));
        }
        part.add(slot, &surfaces);
        if deep.is_some() {
            let (_, s) = bores(screw_depth, true, &robot_holes.iter().map(|p| (*p, &robot_screws)).collect::<Vec<_>>(), 20);
            part.add(slot, &s);
        }
        let inner_outline = offset(&outline, -c);
        part.add(slot, &cap(&inner_outline, 0.0, t, true, &rims));
        let robot_pin = Bore::blind(0.5 * self.robot.pin * MM, (0.5 * t).min(8.0 * MM), 0.2 * MM);
        let below: Vec<(Vec2, &Bore)> = vec![(self.robot.pin_at(), &robot_pin)];
        let (pin_rims, pin_surface) = bores(0.0, false, &below, 20);
        let mut bottom = exits(&robot_holes.iter().map(|p| (*p, &robot_screws)).collect::<Vec<_>>(), 20);
        bottom.extend(pin_rims);
        let spigot = self.robot.spigot_radius() - 0.02 * MM;
        bottom.push(circle(spigot, segments_for(spigot)));
        part.add(slot, &cap(&inner_outline, 0.0, 0.0, false, &bottom));
        part.add(slot, &pin_surface);
        let sh = self.spigot_height();
        part.add(slot, &crate::mesh::cylinder(spigot, -sh, 0.0, 0.5 * MM, segments_for(spigot)));
        let profile = match self.shape {
            FlangeShape::Extension => {
                let f = (0.18 * t).max(5.0 * MM);
                let waist = -(r - (0.5 * self.robot.pitch * MM + robot_screws.mouth + 2.5 * MM)).max(0.0);
                vec![
                    Vec2::new(-c, 0.0),
                    Vec2::new(0.0, c),
                    Vec2::new(0.0, f),
                    Vec2::new(waist, f + 0.5 * f),
                    Vec2::new(waist, t - 1.5 * f),
                    Vec2::new(0.0, t - f),
                    Vec2::new(0.0, t - c),
                    Vec2::new(-c, t),
                ]
            }
            _ => vec![Vec2::new(-c, 0.0), Vec2::new(0.0, c), Vec2::new(0.0, t - c), Vec2::new(-c, t)],
        };
        part.add(slot, &lathe(&outline, &profile));
        match self.shape {
            FlangeShape::Square => part.hull(hull::prism(&rounded_rect(Vec2::splat(2.0 * r * 0.92), 0.2 * r), 0.0, 1.0)),
            _ => part.hull(hull::cylinder(r, 0.0, t)),
        }
        if self.shape == FlangeShape::Square {
            let h = part.hulls.pop().expect("a hull");
            part.hull(h.iter().map(|p| Vec3::new(p.x, p.z * t, -p.y)).collect());
        }
        part.hull(hull::cylinder(spigot, -sh, 0.0));
        part.symmetry(Symmetry::none());
        part
    }
}

pub fn tool_flange(rng: &mut Rng) -> Part {
    ToolFlange::sample(rng).build(rng)
}
