use std::f32::consts::{PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::{Iso9409, bolt_circle, hardened, tapped};
use crate::families::transmission::tools::{BandHole, HoleEnd, TurnSamples, pierced_band};
use crate::finish::{self, Grain};
use crate::hole::{Bore, Step, bores, exits};
use crate::mesh::{Corner, cap, circle, cuboid, cylinder, revolve, rounded, segments_for, sphere, torus, tube};
use crate::metric::MM;
use crate::{Part, hull, metric};

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ChangerFinish {
    Hard,
    Natural,
    Black,
    Color(Vec3),
}

#[derive(Clone, Copy, Debug)]
pub struct ToolChanger {
    pub diameter: f32,
    pub robot: Iso9409,
    pub tool: Iso9409,
    pub passages: u32,
    pub module: bool,
    pub finish: ChangerFinish,
}

impl ToolChanger {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::of_diameter(rng.range(&(0.045..0.16)), rng)
    }

    pub fn of_diameter(diameter: f32, rng: &mut Rng) -> Self {
        let robot = Iso9409::for_outer(0.72 * diameter);
        Self {
            diameter,
            robot,
            tool: robot,
            passages: *rng.choose(&[2u32, 4, 4, 6, 8]),
            module: rng.chance(0.35),
            finish: match rng.below(6) {
                0 | 1 => ChangerFinish::Hard,
                2 | 3 => ChangerFinish::Natural,
                4 => ChangerFinish::Black,
                _ => ChangerFinish::Color(*rng.choose(&[Vec3::new(0.03, 0.12, 0.5), Vec3::new(0.5, 0.03, 0.03)])),
            },
        }
    }

    fn material(&self, rng: &mut Rng) -> (&'static str, Material) {
        match self.finish {
            ChangerFinish::Hard => ("hard anodized", finish::anodized(rng, Some(Vec3::new(0.16, 0.14, 0.11)))),
            ChangerFinish::Natural => ("anodized", finish::anodized(rng, None)),
            ChangerFinish::Black => ("black anodized", finish::anodized(rng, Some(Vec3::splat(0.03)))),
            ChangerFinish::Color(c) => ("color anodized", finish::anodized(rng, Some(c))),
        }
    }

    pub fn master_height(&self) -> f32 {
        0.42 * self.diameter
    }

    pub fn tool_height(&self) -> f32 {
        0.24 * self.diameter
    }

    pub fn piston(&self) -> (f32, f32) {
        (0.27 * 0.5 * self.diameter, 0.2 * 0.5 * self.diameter)
    }

    pub fn tool_at(&self) -> Affine3A {
        Affine3A::from_translation(Vec3::new(0.0, self.master_height() + 0.1 * MM, 0.0))
    }

    fn outer_circle(&self) -> f32 {
        0.82 * 0.5 * self.diameter
    }

    fn passage_angles(&self) -> Vec<f32> {
        let n = self.passages;
        let step = 0.11 * PI;
        (0..n)
            .map(|k| {
                let side = if k % 2 == 0 { 0.5 * PI } else { 1.5 * PI };
                let i = (k / 2) as f32 - 0.5 * ((n / 2).max(1) - 1) as f32;
                side + i * step
            })
            .collect()
    }

    fn pin_radius(&self) -> f32 {
        (0.05 * self.diameter).max(2.0 * MM)
    }

    fn side_ports(&self, h: f32, r: f32) -> (Vec<BandHole>, Vec<f32>) {
        let angles = TurnSamples::new(None, None, r).angles();
        let m = metric::Metric::of(5.0);
        let holes = self
            .passage_angles()
            .iter()
            .map(|&a| {
                BandHole::radial(
                    a,
                    0.5 * h,
                    metric::internal_minor(5.0 * MM, m.pitch * MM),
                    6.0 * MM,
                    HoleEnd::Tapped(5.0 * MM, m.pitch * MM),
                )
            })
            .collect();
        (holes, angles)
    }

    pub fn master(&self, rng: &mut Rng) -> Part {
        let (r, h) = (0.5 * self.diameter, self.master_height());
        let n = segments_for(r).max(64);
        let c = 0.8 * MM;
        let (finish_name, body_m) = self.material(rng);
        let mut part = Part::new(
            "tool_changer_master",
            format!(
                "Tool changer master Ø{:.0}, {}, {} air passages, {finish_name}",
                self.diameter / MM,
                self.robot.designation(),
                self.passages
            ),
        );
        let body = part.material(body_m);
        let steel = part.material(hardened(rng));
        let seal = part.material(finish::black_rubber(rng));
        let screws = Bore::counterbored(metric::Metric::of(self.robot.screw), h);
        let pin_r = self.pin_radius();
        let pin_hole_bore = Bore::new(pin_r).then(Step::Bore { r: pin_r, depth: 2.0 * pin_r });
        let port_r = (0.012 * self.diameter).max(1.0 * MM);
        let port = Bore::new(port_r + 1.2 * MM)
            .then(Step::Bore { r: port_r + 1.2 * MM, depth: 1.0 * MM })
            .then(Step::Shoulder { r: port_r })
            .then(Step::Bore { r: port_r, depth: 0.5 * h })
            .then(Step::Cone { r: 0.0, depth: 0.6 * port_r });
        let oc = self.outer_circle();
        let mut top: Vec<(Vec2, &Bore)> = self.robot.holes().into_iter().map(|p| (p, &screws)).collect();
        for s in [-1.0f32, 1.0] {
            top.push((Vec2::new(s * oc, 0.0), &pin_hole_bore));
        }
        let passages: Vec<Vec2> = self.passage_angles().into_iter().map(|a| Vec2::from_angle(a) * oc).collect();
        for p in &passages {
            top.push((*p, &port));
        }
        let (mut rims, surfaces) = bores(h, true, &top, 20);
        let (pr, ph) = self.piston();
        rims.push(circle(pr + 0.3 * MM, segments_for(pr)));
        part.add(body, &cap(&circle(r - c, n), 0.0, h, true, &rims));
        part.add(body, &surfaces);
        let ring = torus(port_r + 0.6 * MM, 0.55 * MM, 24, 8);
        for p in &passages {
            part.add(seal, &ring.clone().transformed(Affine3A::from_translation(Vec3::new(p.x, h - 0.6 * MM, -p.y))));
        }
        let pin_len = 1.3 * ph;
        let pin_profile = rounded(
            &[
                Vec2::new(0.0, h - 2.0 * pin_r),
                Vec2::new(pin_r, h - 2.0 * pin_r),
                Vec2::new(pin_r, h + pin_len),
                Vec2::new(0.0, h + pin_len),
            ],
            &[Corner::Sharp, Corner::Sharp, Corner::Fillet(0.6 * pin_r), Corner::Sharp],
            false,
        );
        let pin = revolve(&pin_profile, segments_for(pin_r));
        for s in [-1.0f32, 1.0] {
            part.add(steel, &pin.clone().transformed(Affine3A::from_translation(Vec3::new(s * oc, 0.0, 0.0))));
        }
        let piston = rounded(
            &[Vec2::new(0.0, h - 1.0 * MM), Vec2::new(pr, h - 1.0 * MM), Vec2::new(pr, h + ph), Vec2::new(0.0, h + ph)],
            &[Corner::Sharp, Corner::Sharp, Corner::Chamfer(0.25 * ph), Corner::Sharp],
            false,
        );
        part.add(steel, &revolve(&piston, segments_for(pr)));
        part.add(
            body,
            &revolve(
                &[Vec2::new(pr + 0.3 * MM, h), Vec2::new(pr + 0.3 * MM, h - 1.0 * MM), Vec2::new(pr - 0.2 * MM, h - 1.0 * MM)],
                segments_for(pr),
            ),
        );
        let ball = 0.16 * pr;
        let count = ((TAU * pr) / (2.6 * ball)).floor().clamp(6.0, 16.0) as u32;
        let bs = sphere(ball, 12);
        for p in bolt_circle(count, pr - 0.35 * ball, 0.0) {
            part.add(steel, &bs.clone().transformed(Affine3A::from_translation(Vec3::new(p.x, h + 0.45 * ph, -p.y))));
        }
        let (holes, angles) = self.side_ports(h, r);
        part.add(body, &pierced_band(r, c, h - c, &angles, &holes));
        part.add(body, &TurnSamples::new(None, None, r).turn(&[Vec2::new(r - c, 0.0), Vec2::new(r, c)], false, |_| 0.0));
        part.add(body, &TurnSamples::new(None, None, r).turn(&[Vec2::new(r, h - c), Vec2::new(r - c, h)], false, |_| 0.0));
        let robot_pin = Bore::blind(0.5 * self.robot.pin * MM, 8.0 * MM, 0.2 * MM);
        let (prims, psurf) = bores(0.0, false, &[(self.robot.pin_at(), &robot_pin)], 20);
        let mut bottom = exits(&self.robot.holes().into_iter().map(|p| (p, &screws)).collect::<Vec<_>>(), 20);
        bottom.extend(prims);
        let spigot = self.robot.spigot_radius() - 0.02 * MM;
        bottom.push(circle(spigot, segments_for(spigot)));
        part.add(body, &cap(&circle(r - c, n), 0.0, 0.0, false, &bottom));
        part.add(body, &psurf);
        let sh = (0.1 * self.robot.spigot * MM).clamp(3.0 * MM, 6.0 * MM);
        part.add(body, &cylinder(spigot, -sh, 0.0, 0.5 * MM, segments_for(spigot)));
        part.hulls([hull::cylinder(r, 0.0, h), hull::cylinder(pr, h, h + ph), hull::cylinder(spigot, -sh, 0.0)]);
        if self.module {
            self.add_module(&mut part, h, r, true, rng);
        }
        part.symmetry(Symmetry::none());
        part
    }

    fn add_module(&self, part: &mut Part, h: f32, r: f32, master: bool, rng: &mut Rng) {
        let w = 0.62 * r;
        let housing = part.material(Material::plastic(Vec3::splat(rng.range(&(0.02..0.05))), 0.45));
        let (y0, y1) = if master { (0.15 * h, h) } else { (0.0, 0.85 * h) };
        let turn = Affine3A::from_rotation_y(-0.5 * PI);
        let (z0, z1) = ((r * r - 0.25 * w * w).sqrt() - 1.0 * MM, r + (0.12 * r).max(5.0 * MM));
        let block = cuboid(Vec3::new(-0.5 * w, y0, z0), Vec3::new(0.5 * w, y1, z1));
        part.add(housing, &block.transformed(turn));
        let gold = part.material(finish::brass(rng, Grain::None));
        let pins = (w / (3.0 * MM)).floor().clamp(3.0, 12.0) as u32;
        let contact = if master { cylinder(0.6 * MM, -MM, 1.2 * MM, 0.2 * MM, 12) } else { cylinder(MM, -MM, 0.15 * MM, 0.0, 16) };
        let (y, flip) = if master { (y1, Affine3A::IDENTITY) } else { (y0, Affine3A::from_rotation_x(PI)) };
        for k in 0..pins {
            let x = (k as f32 - 0.5 * (pins - 1) as f32) * 0.8 * w / pins as f32;
            part.add(gold, &contact.clone().transformed(turn * Affine3A::from_translation(Vec3::new(x, y, 0.5 * (z0 + z1))) * flip));
        }
        part.hull(hull::transformed(&hull::cuboid(Vec3::new(-0.5 * w, y0, z0), Vec3::new(0.5 * w, y1, z1)), turn));
    }

    pub fn tool(&self, rng: &mut Rng) -> Part {
        let (r, h) = (0.5 * self.diameter, self.tool_height());
        let n = segments_for(r).max(64);
        let c = 0.8 * MM;
        let (finish_name, body_m) = self.material(rng);
        let mut part = Part::new(
            "tool_changer_tool",
            format!("Tool changer tool plate Ø{:.0}, {}, {finish_name}", self.diameter / MM, self.tool.designation()),
        );
        let body = part.material(body_m);
        let steel = part.material(hardened(rng));
        let (pr, ph) = self.piston();
        let oc = self.outer_circle();
        let pin_r = self.pin_radius();
        let bushing = Bore::new(pin_r + 1.2 * MM)
            .then(Step::Bore { r: pin_r + 1.2 * MM, depth: 0.5 * MM })
            .then(Step::Shoulder { r: pin_r + 0.05 * MM })
            .then(Step::Bore { r: pin_r + 0.05 * MM, depth: 0.85 * h });
        let port_r = (0.012 * self.diameter).max(1.0 * MM);
        let port = Bore::drilled(port_r, 0.6 * h);
        let mut below: Vec<(Vec2, &Bore)> = vec![(Vec2::new(oc, 0.0), &bushing), (Vec2::new(-oc, 0.0), &bushing)];
        let passages: Vec<Vec2> = self.passage_angles().into_iter().map(|a| Vec2::from_angle(a) * oc).collect();
        for p in &passages {
            below.push((*p, &port));
        }
        let (mut rims, surfaces) = bores(0.0, false, &below, 20);
        let bore_r = pr + 0.4 * MM;
        rims.push(circle(bore_r, segments_for(bore_r)));
        part.add(body, &cap(&circle(r - c, n), 0.0, 0.0, false, &rims));
        part.add(body, &surfaces);
        let ring_m = part.material(hardened(rng));
        for s in [-1.0f32, 1.0] {
            part.add(
                ring_m,
                &tube(pin_r + 0.05 * MM, pin_r + 1.2 * MM, 0.5 * MM, 0.6 * h, 0.15 * MM, 24)
                    .transformed(Affine3A::from_translation(Vec3::new(s * oc, 0.0, 0.0))),
            );
        }
        let depth = ph + 1.5 * MM;
        part.add(steel, &tube(bore_r - 0.01 * MM, bore_r + (0.08 * r).max(1.5 * MM), 0.3 * MM, depth, 0.3 * MM, segments_for(bore_r)));
        part.add(body, &revolve(&[Vec2::new(0.0, depth), Vec2::new(bore_r, depth), Vec2::new(bore_r, 0.0)], segments_for(bore_r)));
        let thread = tapped(self.tool.screw, (1.5 * self.tool.screw * MM).min(h - depth - 1.0 * MM).max(4.0 * MM));
        let tpin = Bore::blind(0.5 * self.tool.pin * MM, (0.6 * h).min(8.0 * MM), 0.2 * MM);
        let turn = PI / self.tool.count as f32 * 0.5;
        let mut top: Vec<(Vec2, &Bore)> = self.tool.holes().into_iter().map(|p| (Vec2::from_angle(turn).rotate(p), &thread)).collect();
        top.push((Vec2::from_angle(turn).rotate(self.tool.pin_at()), &tpin));
        let (mut trims, tsurf) = bores(h, true, &top, 20);
        let recess = self.tool.spigot_radius() + 0.01 * MM;
        let recess_depth = (h - depth - 1.0 * MM).clamp(0.5 * MM, 3.0 * MM);
        trims.push(circle(recess, segments_for(recess)));
        part.add(body, &cap(&circle(r - c, n), 0.0, h, true, &trims));
        part.add(body, &tsurf);
        part.add(
            body,
            &revolve(&[Vec2::new(recess, h), Vec2::new(recess, h - recess_depth), Vec2::new(0.0, h - recess_depth)], segments_for(recess)),
        );
        let (holes, angles) = self.side_ports(h, r);
        part.add(body, &pierced_band(r, c, h - c, &angles, &holes));
        part.add(body, &TurnSamples::new(None, None, r).turn(&[Vec2::new(r - c, 0.0), Vec2::new(r, c)], false, |_| 0.0));
        part.add(body, &TurnSamples::new(None, None, r).turn(&[Vec2::new(r, h - c), Vec2::new(r - c, h)], false, |_| 0.0));
        part.hull(hull::cylinder(r, 0.0, h));
        if self.module {
            self.add_module(&mut part, h, r, false, rng);
        }
        part.symmetry(Symmetry::none());
        part
    }
}

pub fn tool_changer_master(rng: &mut Rng) -> Part {
    ToolChanger::sample(rng).master(rng)
}

pub fn tool_changer_tool(rng: &mut Rng) -> Part {
    ToolChanger::sample(rng).tool(rng)
}
