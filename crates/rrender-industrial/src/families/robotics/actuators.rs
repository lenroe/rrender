use std::f32::consts::PI;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;

use super::{bolt_circle, tapped};
use crate::detail::Detail;
use crate::families::screws::CapScrew;
use crate::finish::{self, Grain};
use crate::hole::{Bore, bores};
use crate::mesh::{Corner, Shape, cap, circle, cylinder, polygon_radius, radial, revolve, rounded, segments_for, tube};
use crate::metric::MM;
use crate::{Joint, Part, hull, metric};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ActuatorStyle {
    Inline,
    Pancake,
    Hollow,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ActuatorFinish {
    Natural,
    Black,
    Painted(Vec3),
}

#[derive(Clone, Copy, Debug)]
pub struct JointActuator {
    pub diameter: f32,
    pub length: f32,
    pub style: ActuatorStyle,
    pub bore: f32,
    pub output_holes: u32,
    pub finish: ActuatorFinish,
    pub connectors: u32,
    pub led: Option<Vec3>,
    pub lit: bool,
}

impl JointActuator {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::of_diameter(rng.range(&(0.05..0.15)), rng)
    }

    pub fn of_diameter(diameter: f32, rng: &mut Rng) -> Self {
        let style = match rng.below(5) {
            0 | 1 => ActuatorStyle::Inline,
            2 => ActuatorStyle::Pancake,
            _ => ActuatorStyle::Hollow,
        };
        let length = diameter
            * match style {
                ActuatorStyle::Inline => rng.range(&(0.95..1.4)),
                ActuatorStyle::Pancake => rng.range(&(0.38..0.55)),
                ActuatorStyle::Hollow => rng.range(&(0.7..1.0)),
            };
        let bore = match style {
            ActuatorStyle::Hollow => (diameter / MM * rng.range(&(0.22..0.3))).round(),
            ActuatorStyle::Inline if rng.chance(0.4) => (diameter / MM * rng.range(&(0.12..0.18))).round(),
            _ => 0.0,
        };
        let finish = match rng.below(6) {
            0 | 1 => ActuatorFinish::Natural,
            2 | 3 => ActuatorFinish::Black,
            _ => ActuatorFinish::Painted(*rng.choose(&[
                Vec3::new(0.8, 0.8, 0.78),
                Vec3::new(0.62, 0.64, 0.64),
                Vec3::new(0.25, 0.27, 0.28),
                Vec3::new(0.08, 0.3, 0.55),
            ])),
        };
        let led = rng.chance(0.35).then(|| *rng.choose(&[Vec3::new(0.2, 0.5, 1.0), Vec3::new(0.2, 1.0, 0.3), Vec3::ONE]));
        Self {
            diameter,
            length,
            style,
            bore,
            output_holes: *rng.choose(&[6u32, 8, 8, 12]),
            finish,
            connectors: 1 + rng.below(2) as u32,
            led,
            lit: false,
        }
    }

    fn screw(&self) -> f32 {
        let d = self.diameter / MM;
        if d < 65.0 {
            3.0
        } else if d < 90.0 {
            4.0
        } else if d < 120.0 {
            5.0
        } else {
            6.0
        }
    }

    pub fn output_diameter(&self) -> f32 {
        self.diameter * if self.style == ActuatorStyle::Pancake { 0.62 } else { 0.72 }
    }

    pub fn output_proud(&self) -> f32 {
        (0.06 * self.diameter).max(3.0 * MM)
    }

    pub fn output_holes(&self) -> (f32, u32, f32) {
        let d = self.screw();
        let inner = 0.5 * self.bore * MM + 1.5 * d * MM;
        ((0.5 * self.output_diameter() - 1.2 * d * MM - 1.0 * MM).max(inner), self.output_holes, d)
    }

    pub fn mounting_holes(&self) -> (f32, u32, f32) {
        let d = self.screw();
        (0.5 * self.diameter - 1.3 * d * MM - 1.5 * MM, if self.diameter > 0.1 { 8 } else { 6 }, d)
    }

    pub fn rear_extent(&self) -> f32 {
        let r = 0.5 * self.diameter;
        let pilot_h = (0.04 * r).max(1.5 * MM);
        let cover_t = (0.03 * r).max(1.0 * MM);
        let screw = metric::Metric::of(if r > 0.05 { 3.0 } else { 2.5 });
        let connector_r = if self.diameter > 0.08 { 6.0 * MM } else { 4.0 * MM };
        pilot_h + cover_t + if self.style == ActuatorStyle::Hollow { screw.socket_height * MM } else { 1.25 * connector_r }
    }

    pub fn pilot_diameter(&self) -> f32 {
        let (pcd, _, d) = self.mounting_holes();
        2.0 * (pcd - 1.2 * d * MM)
    }

    fn housing_material(&self, rng: &mut Rng) -> (String, Material) {
        match self.finish {
            ActuatorFinish::Natural => ("anodized aluminium".into(), finish::anodized(rng, None)),
            ActuatorFinish::Black => {
                let shade = rng.range(&(0.02..0.04));
                ("black anodized".into(), finish::anodized(rng, Some(Vec3::splat(shade))))
            }
            ActuatorFinish::Painted(c) => ("painted".into(), finish::paint(rng, c)),
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (r, l) = (0.5 * self.diameter, self.length);
        let ro = 0.5 * self.output_diameter();
        let proud = self.output_proud();
        let front = l - proud;
        let n = segments_for(r).max(64);
        let c = (0.03 * r).max(0.8 * MM);
        let (housing_name, housing_m) = self.housing_material(rng);
        let style = match self.style {
            ActuatorStyle::Inline => "inline",
            ActuatorStyle::Pancake => "flat",
            ActuatorStyle::Hollow => "hollow shaft",
        };
        let mut part = Part::new(
            "joint_actuator",
            format!(
                "Joint actuator module Ø{:.0}×{:.0}, {style}{}, {housing_name}",
                self.diameter / MM,
                l / MM,
                if self.bore > 0.0 { format!(", bore {:.0}", self.bore) } else { String::new() }
            ),
        );
        let housing = part.material(housing_m);
        let dark = part.material(finish::anodized(rng, Some(Vec3::splat(0.025))));
        let seal = part.material(finish::black_rubber(rng));
        let shoulder = (0.08 * r).max(3.0 * MM);
        let band = (0.05 * r).max(2.0 * MM);
        let top = front - shoulder - if self.led.is_some() { band } else { 0.0 };
        let front_r = r - 0.35 * shoulder;
        let mut side = vec![(Vec2::new(r - c, 0.0), Corner::Sharp), (Vec2::new(r, c), Corner::Sharp)];
        match self.style {
            ActuatorStyle::Pancake => {
                let fins = ((top - 3.0 * c) / (0.07 * r).max(2.5 * MM)).floor().clamp(3.0, 12.0) as u32;
                let pitch = (top - 3.0 * c) / fins as f32;
                for k in 0..fins {
                    let y = 2.0 * c + pitch * k as f32;
                    side.push((Vec2::new(r, y), Corner::Sharp));
                    side.push((Vec2::new(r - 0.05 * r, y + 0.15 * pitch), Corner::Fillet(0.1 * pitch)));
                    side.push((Vec2::new(r - 0.05 * r, y + 0.55 * pitch), Corner::Fillet(0.1 * pitch)));
                    side.push((Vec2::new(r, y + 0.7 * pitch), Corner::Sharp));
                }
            }
            ActuatorStyle::Inline | ActuatorStyle::Hollow => {
                let y = top * rng.range(&(0.45..0.6));
                let g = (0.012 * r).max(0.4 * MM);
                side.extend([
                    (Vec2::new(r, y - g), Corner::Sharp),
                    (Vec2::new(r - 1.5 * g, y - 0.3 * g), Corner::Sharp),
                    (Vec2::new(r - 1.5 * g, y + 0.3 * g), Corner::Sharp),
                    (Vec2::new(r, y + g), Corner::Sharp),
                ]);
            }
        }
        if self.led.is_some() {
            let y = front - shoulder;
            side.extend([
                (Vec2::new(r, y - band), Corner::Chamfer(0.3 * MM)),
                (Vec2::new(r - 1.5 * MM, y - band), Corner::Sharp),
                (Vec2::new(r - 1.5 * MM, y), Corner::Sharp),
                (Vec2::new(r, y), Corner::Chamfer(0.3 * MM)),
            ]);
        } else {
            side.push((Vec2::new(r, front - shoulder), Corner::Fillet(0.5 * shoulder)));
        }
        side.push((Vec2::new(front_r, front), Corner::Chamfer(0.3 * MM)));
        side.push((Vec2::new(ro + 1.0 * MM, front), Corner::Sharp));
        let (pts, corners): (Vec<Vec2>, Vec<Corner>) = side.into_iter().unzip();
        part.add(housing, &revolve(&rounded(&pts, &corners, false), n));
        part.add(
            housing,
            &revolve(
                &[Vec2::new(ro + 1.0 * MM, front), Vec2::new(ro + 1.0 * MM, front - 2.0 * MM), Vec2::new(ro - 1.0 * MM, front - 2.0 * MM)],
                n,
            ),
        );
        part.add(seal, &tube(ro - 0.2 * MM, ro + 1.05 * MM, front - 2.4 * MM, front - 1.0 * MM, 0.2 * MM, n));
        if let Some(color) = self.led {
            let ring = if self.lit {
                Material { emission: color, emission_strength: 2.0, ..Material::plastic(Vec3::splat(0.85), 0.3) }
            } else {
                Material::plastic(Vec3::new(0.8, 0.82, 0.84), 0.25).clearcoat(0.5, 0.1)
            };
            let led = part.material(ring);
            let y = front - shoulder;
            part.add(led, &tube(r - 2.0 * MM, r - 0.25 * MM, y - band + 0.05 * MM, y - 0.05 * MM, 0.2 * MM, n));
        }
        let (mpcd, mcount, md) = self.mounting_holes();
        let mtap = tapped(md, 1.6 * md * MM);
        let mholes: Vec<(Vec2, &Bore)> = bolt_circle(mcount, mpcd, PI / mcount as f32).into_iter().map(|p| (p, &mtap)).collect();
        let (mrims, msurf) = bores(0.0, false, &mholes, 16);
        let pilot = 0.5 * self.pilot_diameter();
        let mut rear = mrims;
        rear.push(circle(pilot, n));
        part.add(housing, &cap(&circle(r - c, n), 0.0, 0.0, false, &rear));
        part.add(housing, &msurf);
        let pilot_h = (0.04 * r).max(1.5 * MM);
        let bore_r = 0.5 * self.bore * MM;
        let cover_r = pilot - pilot_h - 1.0 * MM;
        part.add(
            housing,
            &revolve(
                &[
                    Vec2::new(cover_r, -pilot_h),
                    Vec2::new(pilot - 0.3 * MM, -pilot_h),
                    Vec2::new(pilot, -pilot_h + 0.3 * MM),
                    Vec2::new(pilot, 0.0),
                ],
                n,
            ),
        );
        let cover = part.material(match self.finish {
            ActuatorFinish::Painted(_) => {
                let shade = rng.range(&(0.03..0.25));
                finish::paint(rng, Vec3::splat(shade))
            }
            _ => finish::anodized(rng, Some(Vec3::splat(0.03))),
        });
        let cover_t = (0.03 * r).max(1.0 * MM);
        let cover_in = if bore_r > 0.0 { bore_r + (0.04 * r).max(2.0 * MM) } else { 0.0 };
        part.add(cover, &tube(cover_in.max(0.001 * MM), cover_r + 0.2 * MM, -pilot_h - cover_t, -pilot_h + 0.2 * MM, 0.3 * MM, n));
        let screw = metric::Metric::of(if r > 0.05 { 3.0 } else { 2.5 });
        let head = CapScrew::black(screw, 1.5).shape(Detail::Plain, rng).transformed(Affine3A::from_rotation_x(PI));
        let screws = part.material(finish::black_oxide(rng));
        let cover_bc = cover_r - 0.5 * screw.socket_head * MM - 1.0 * MM;
        for p in bolt_circle(6, cover_bc, PI / 6.0) {
            part.add(screws, &head.clone().transformed(Affine3A::from_translation(Vec3::new(p.x, -pilot_h - cover_t + 0.05 * MM, -p.y))));
        }
        let connector_r = if self.diameter > 0.08 { 6.0 * MM } else { 4.0 * MM };
        let nickel = part.material(finish::nickel(rng));
        match self.style {
            ActuatorStyle::Hollow => {
                let y = 0.25 * front;
                for k in 0..self.connectors {
                    let z = (k as f32 - 0.5 * (self.connectors - 1) as f32) * 2.6 * connector_r;
                    let at = Affine3A::from_translation(Vec3::new(r - 0.3 * MM, y, z)) * Affine3A::from_rotation_z(-0.5 * PI);
                    part.add(nickel, &connector(connector_r).transformed(at));
                    part.add(dark, &cylinder(1.25 * connector_r, -0.6 * MM, 1.5 * MM, 0.3 * MM, 32).transformed(at));
                }
            }
            _ => {
                let at_r = (0.5 * (cover_in + cover_bc)).max(0.45 * cover_r);
                for k in 0..self.connectors {
                    let a = (k as f32 - 0.5 * (self.connectors - 1) as f32) * (2.8 * connector_r / at_r);
                    let p = Vec2::from_angle(a) * at_r;
                    let at =
                        Affine3A::from_translation(Vec3::new(p.x, -pilot_h - cover_t + 0.3 * MM, -p.y)) * Affine3A::from_rotation_x(PI);
                    part.add(nickel, &connector(connector_r).transformed(at));
                }
            }
        }
        if bore_r > 0.0 {
            part.add(
                dark,
                &tube(bore_r, cover_in + 0.1 * MM, -pilot_h - cover_t - 0.3 * MM, front - 1.0 * MM, 0.3 * MM, segments_for(bore_r)),
            );
        }
        part.hulls(hull::ring(bore_r.max(0.25 * r), r, 0.0, front, 12));
        let below = screw.socket_height * MM + if self.style == ActuatorStyle::Hollow { 0.0 } else { 1.25 * connector_r };
        part.hull(hull::cylinder(pilot, -pilot_h - cover_t - below, 0.0));
        if self.style == ActuatorStyle::Hollow {
            let w = 0.5 * self.connectors as f32 * 2.6 * connector_r + 1.3 * connector_r;
            part.hull(hull::cuboid(
                Vec3::new(0.6 * r, 0.25 * front - 1.3 * connector_r, -w),
                Vec3::new(r + 1.25 * connector_r, 0.25 * front + 1.3 * connector_r, w),
            ));
        }
        let out = part.joint("output", Joint::revolute("output", 0, 0, Vec3::Y, Vec3::ZERO, -PI..PI));
        let out_m = part.material_on(
            out,
            match self.finish {
                ActuatorFinish::Natural => finish::aluminium(rng, Grain::U),
                ActuatorFinish::Black => finish::anodized(rng, Some(Vec3::splat(0.03))),
                ActuatorFinish::Painted(_) if rng.chance(0.5) => finish::aluminium(rng, Grain::U),
                ActuatorFinish::Painted(_) => finish::anodized_named(rng).1,
            },
        );
        let (opcd, ocount, od) = self.output_holes();
        let tap = tapped(od, 1.6 * od * MM);
        let pin = Bore::blind(0.5 * od.min(5.0) * MM, 1.5 * od * MM, 0.2 * MM);
        let mut oholes: Vec<(Vec2, &Bore)> = bolt_circle(ocount, opcd, PI / ocount as f32).into_iter().map(|p| (p, &tap)).collect();
        oholes.push((Vec2::new(opcd, 0.0), &pin));
        let (orims, osurf) = bores(l, true, &oholes, 16);
        let mut oface = orims;
        let center = if bore_r > 0.0 { bore_r + 0.5 * MM } else { (opcd - 1.5 * od * MM).max(0.3 * ro) * 0.7 };
        oface.push(circle(center, segments_for(center)));
        let oc = 0.5 * MM;
        part.add(out_m, &cap(&circle(ro - oc, n), 0.0, l, true, &oface));
        part.add(out_m, &osurf);
        part.add(
            out_m,
            &revolve(
                &[
                    Vec2::new(ro - 0.5 * MM, front - 2.0 * MM),
                    Vec2::new(ro, front - 1.5 * MM),
                    Vec2::new(ro, l - oc),
                    Vec2::new(ro - oc, l),
                ],
                n,
            ),
        );
        let depth = if bore_r > 0.0 { proud + 0.8 * MM } else { (0.3 * proud).max(1.0 * MM) };
        part.add(
            out_m,
            &revolve(
                &[
                    Vec2::new(center, l),
                    Vec2::new(center, l - depth),
                    Vec2::new(if bore_r > 0.0 { bore_r + 0.2 * MM } else { 0.0 }, l - depth),
                ],
                segments_for(center),
            ),
        );
        part.hull_on(out, hull::cylinder(ro, front, l));
        part
    }
}

fn connector(r: f32) -> Shape {
    let hex = radial(4, 24, false, move |theta, i| {
        let pr = polygon_radius(6, 1.1 * r, 0.0, theta).min(1.22 * r);
        [Vec2::new(0.0, 0.0), Vec2::new(pr, 0.0), Vec2::new(pr, 0.25 * r), Vec2::new(0.0, 0.25 * r)][i]
    });
    let mut s = hex;
    let knurl = radial(4, 48, false, move |theta, i| {
        let k = 0.92 * r + 0.04 * r * (theta * 24.0).cos().signum();
        [Vec2::new(0.0, 0.2 * r), Vec2::new(k, 0.2 * r), Vec2::new(k, 1.1 * r), Vec2::new(0.0, 1.1 * r)][i]
    });
    s.append(&knurl);
    s.append(&tube(0.45 * r, 0.6 * r, 1.0 * r, 1.25 * r, 0.05 * r, 24));
    s
}

pub fn joint_actuator(rng: &mut Rng) -> Part {
    JointActuator::sample(rng).build(rng)
}
