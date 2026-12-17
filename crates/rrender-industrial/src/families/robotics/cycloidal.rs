use std::f32::consts::{PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::{bolt_circle, tapped};
use crate::detail::Detail;
use crate::families::screws::CapScrew;
use crate::families::transmission::involute::Involute;
use crate::families::transmission::tools::{clamped_turn, din6885};
use crate::finish::{self, Grain};
use crate::hole::{Bore, bores, exits};
use crate::mesh::{Corner, cap, circle, circle_at, gcd, plate, revolve, rounded, rounded_rect, segments_for, tube};
use crate::metric::MM;
use crate::{Joint, Part, hull, metric};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DiscStyle {
    Cyclo { pins: u32 },
    Rv { cranks: u32 },
}

#[derive(Clone, Copy, Debug)]
pub struct CycloidalDisc {
    pub pins: u32,
    pub pin_circle: f32,
    pub pin_radius: f32,
    pub eccentricity: f32,
    pub thickness: f32,
    pub style: DiscStyle,
}

impl CycloidalDisc {
    pub fn sample(rng: &mut Rng) -> Self {
        let pin_circle = rng.range(&(0.025..0.1));
        let style = if rng.chance(0.5) {
            DiscStyle::Cyclo { pins: *rng.choose(&[6u32, 8, 8, 10]) }
        } else {
            DiscStyle::Rv { cranks: *rng.choose(&[2u32, 3, 3]) }
        };
        let pins = match style {
            DiscStyle::Cyclo { .. } => rng.count(&(11..30)),
            DiscStyle::Rv { .. } => rng.count(&(30..41)),
        };
        Self::new(pin_circle, pins, style, rng)
    }

    pub fn new(pin_circle: f32, pins: u32, style: DiscStyle, rng: &mut Rng) -> Self {
        let spacing = TAU * pin_circle / pins as f32;
        let pin_radius = spacing * rng.range(&(0.22..0.3));
        let eccentricity = pin_circle / pins as f32 * rng.range(&(0.45..0.7));
        let thickness = pin_circle * rng.range(&(0.12..0.2));
        Self { pins, pin_circle, pin_radius, eccentricity, thickness, style }
    }

    pub fn lobes(&self) -> u32 {
        self.pins - 1
    }

    pub fn outline(&self, per_lobe: u32) -> Vec<Vec2> {
        let (r, rr, e, n) = (self.pin_circle, self.pin_radius, self.eccentricity, self.pins as f32);
        let count = per_lobe * self.lobes();
        (0..count)
            .map(|k| {
                let t = TAU * k as f32 / count as f32;
                let psi = (1.0 - n) * t;
                let phi = psi.sin().atan2(r / (e * n) - psi.cos());
                let p = Vec2::new(
                    r * t.cos() - rr * (t + phi).cos() - e * (n * t).cos(),
                    -r * t.sin() + rr * (t + phi).sin() + e * (n * t).sin(),
                );
                Vec2::new(p.x, -p.y)
            })
            .collect()
    }

    pub fn bore(&self) -> f32 {
        match self.style {
            DiscStyle::Cyclo { .. } => 0.3 * self.pin_circle,
            DiscStyle::Rv { .. } => 0.17 * self.pin_circle,
        }
    }

    pub fn holes(&self) -> (f32, u32, f32) {
        let r = self.pin_circle;
        match self.style {
            DiscStyle::Cyclo { pins } => (0.6 * r, pins, (0.55 * PI * 0.6 * r / pins as f32).min(0.11 * r) + self.eccentricity),
            DiscStyle::Rv { cranks } => (0.52 * r, cranks, if cranks == 2 { 0.17 * r } else { 0.14 * r }),
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let outline = self.outline(28);
        let (bc, count, hr) = self.holes();
        let r = self.pin_circle;
        let mut holes = vec![circle(self.bore(), segments_for(self.bore()))];
        holes.extend(bolt_circle(count, bc, 0.0).into_iter().map(|p| circle_at(p, hr, segments_for(hr).max(32))));
        if let DiscStyle::Rv { cranks } = self.style {
            for p in bolt_circle(cranks, bc, PI / cranks as f32) {
                let size = Vec2::new(0.16 * r, if cranks == 2 { 0.34 * r } else { 0.24 * r });
                let angle = p.to_angle();
                let window: Vec<Vec2> = rounded_rect(size, 0.06 * r).into_iter().map(|q| p + Vec2::from_angle(angle).rotate(q)).collect();
                holes.push(window);
            }
        }
        let name = match self.style {
            DiscStyle::Cyclo { pins } => {
                format!("Cycloid disc {} lobes, Ø{:.0}, {pins} output pin holes, 100Cr6", self.lobes(), self.outer_radius() * 2.0 / MM)
            }
            DiscStyle::Rv { cranks } => {
                format!("Cycloid disc {} lobes, Ø{:.0}, {cranks} crank bores, 100Cr6", self.lobes(), self.outer_radius() * 2.0 / MM)
            }
        };
        let mut part = Part::new("cycloidal_disc", name);
        let steel = part.material(if rng.chance(0.7) { finish::ground_steel(rng, Grain::U) } else { finish::black_oxide(rng) });
        let c = (0.04 * self.thickness).max(0.2 * MM);
        part.add(steel, &plate(&outline, &holes, 0.0, self.thickness, c));
        part.hulls(hull::ring(self.bore(), self.outer_radius(), 0.0, self.thickness, 12));
        let around = gcd(self.lobes(), count);
        part.symmetry(Symmetry::dihedral(Vec3::Y, around, Vec3::X).transformed(Affine3A::from_translation(Vec3::new(
            0.0,
            0.5 * self.thickness,
            0.0,
        ))));
        part
    }

    pub fn outer_radius(&self) -> f32 {
        self.pin_circle - self.pin_radius + self.eccentricity
    }
}

pub fn cycloidal_disc(rng: &mut Rng) -> Part {
    CycloidalDisc::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ReducerInput {
    Pinion { gears: u32 },
    Hollow { bore: f32 },
    Shaft { diameter: f32 },
}

#[derive(Clone, Copy, Debug)]
pub struct CycloidalReducer {
    pub diameter: f32,
    pub height: f32,
    pub flange: bool,
    pub input: ReducerInput,
    pub painted: bool,
}

impl CycloidalReducer {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::of_diameter(rng.range(&(0.06..0.22)), rng)
    }

    pub fn of_diameter(diameter: f32, rng: &mut Rng) -> Self {
        let input = match rng.below(5) {
            0 | 1 => ReducerInput::Pinion { gears: *rng.choose(&[2u32, 3]) },
            2 | 3 => ReducerInput::Hollow { bore: (diameter / MM * rng.range(&(0.25..0.35))).round() },
            _ => ReducerInput::Shaft { diameter: (diameter / MM * rng.range(&(0.12..0.17))).round().max(8.0) },
        };
        Self { diameter, height: diameter * rng.range(&(0.42..0.6)), flange: rng.chance(0.5), input, painted: rng.chance(0.35) }
    }

    fn screw(&self) -> f32 {
        let d = self.diameter / MM;
        if d < 80.0 {
            4.0
        } else if d < 110.0 {
            5.0
        } else if d < 150.0 {
            6.0
        } else if d < 190.0 {
            8.0
        } else {
            10.0
        }
    }

    pub fn flange_diameter(&self) -> f32 {
        if self.flange { self.diameter + 2.0 * (2.4 * self.screw() * MM + 2.0 * MM) } else { self.diameter }
    }

    pub fn output_diameter(&self) -> f32 {
        0.78 * self.diameter
    }

    pub fn mounting_holes(&self) -> (f32, u32, f32) {
        let d = self.screw();
        let count = if self.diameter > 0.15 { 16 } else { 12 };
        if self.flange {
            (0.5 * self.diameter + 1.2 * d * MM + 1.0 * MM, count, d)
        } else {
            (0.5 * self.diameter - 1.1 * d * MM - 2.0 * MM, count, d)
        }
    }

    pub fn output_pattern(&self) -> (f32, u32, f32) {
        let d = (self.screw() - 1.0).max(4.0);
        let d = if d >= 7.0 {
            8.0
        } else if d >= 5.5 {
            6.0
        } else if d >= 4.5 {
            5.0
        } else {
            4.0
        };
        (0.5 * self.output_diameter() - 1.1 * d * MM - 1.5 * MM, if self.diameter > 0.15 { 12 } else { 8 }, d)
    }

    pub fn case_height(&self) -> f32 {
        self.height - (0.07 * self.diameter).max(3.0 * MM)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (rc, h) = (0.5 * self.diameter, self.height);
        let rf = 0.5 * self.flange_diameter();
        let ro = 0.5 * self.output_diameter();
        let front = self.case_height();
        let gap = (0.008 * self.diameter).max(0.6 * MM);
        let gear_width = (0.08 * h).max(4.0 * MM);
        let rear_depth = (0.12 * h).max(gear_width + 2.0 * MM);
        let n = segments_for(rf);
        let c = 0.8 * MM;
        let name = match self.input {
            ReducerInput::Pinion { gears } => format!("Cycloidal reducer Ø{:.0}, {gears} crank gears", self.diameter / MM),
            ReducerInput::Hollow { bore } => format!("Hollow cycloidal reducer Ø{:.0}, bore {bore:.0}", self.diameter / MM),
            ReducerInput::Shaft { diameter } => format!("Cycloidal reducer Ø{:.0}, input shaft Ø{diameter:.0}", self.diameter / MM),
        };
        let mut part = Part::new("cycloidal_reducer", name);
        let case_m = if self.painted {
            let color = finish::machine_color(rng);
            finish::paint(rng, color)
        } else {
            finish::black_oxide(rng)
        };
        let case = part.material(case_m);
        let machined = part.material(finish::machined_steel(rng, Grain::U));
        let seal = part.material(finish::black_rubber(rng));
        let (pcd, count, screw) = self.mounting_holes();
        let m = metric::Metric::of(screw);
        let flange_t = (0.22 * h).max(5.0 * MM);
        let hole = if self.flange {
            Bore::drilled(0.5 * m.clearance_hole(metric::Fit::Medium), flange_t)
        } else {
            tapped(screw, 1.6 * screw * MM)
        };
        let holes: Vec<(Vec2, &Bore)> = bolt_circle(count, pcd, PI / count as f32).into_iter().map(|p| (p, &hole)).collect();
        if self.flange {
            part.add(
                case,
                &revolve(&[Vec2::new(rf - c, 0.0), Vec2::new(rf, c), Vec2::new(rf, flange_t - c), Vec2::new(rf - c, flange_t)], n),
            );
            let (rims, s) = bores(flange_t, true, &holes, 20);
            let mut fh = rims;
            fh.push(circle(rc + 1.5 * MM, n));
            part.add(case, &cap(&circle(rf - c, n), 0.0, flange_t, true, &fh));
            part.add(case, &s);
            let fillet = rounded(
                &[Vec2::new(rc + 1.5 * MM, flange_t), Vec2::new(rc, flange_t), Vec2::new(rc, front - c), Vec2::new(rc - c, front)],
                &[Corner::Sharp, Corner::Fillet(1.5 * MM), Corner::Sharp, Corner::Sharp],
                false,
            );
            part.add(case, &revolve(&fillet, n));
        } else {
            part.add(case, &revolve(&[Vec2::new(rc - c, 0.0), Vec2::new(rc, c), Vec2::new(rc, front - c), Vec2::new(rc - c, front)], n));
        }
        let rear_in = match self.input {
            ReducerInput::Hollow { bore } => 0.5 * bore * MM + (0.03 * self.diameter).max(2.0 * MM),
            _ => 0.62 * rc,
        };
        let (rims, s) = bores(0.0, false, &holes, 20);
        let mut rear = if self.flange { exits(&holes, 20) } else { rims };
        rear.push(circle(rear_in, n));
        part.add(case, &cap(&circle(if self.flange { rf } else { rc } - c, n), 0.0, 0.0, false, &rear));
        if !self.flange {
            part.add(case, &s);
        }
        let mut front_face = vec![circle(ro + gap, n)];
        let plug_r = (0.5 * (rc + ro + gap), 0.5 * metric::Metric::of(6.0).tap_drill());
        let plugs: Vec<Vec2> = bolt_circle(2, plug_r.0, 0.25 * PI);
        let plug_bore = tapped(6.0, 6.0 * MM);
        let plug_holes: Vec<(Vec2, &Bore)> =
            if rc - ro - gap > 9.0 * MM { plugs.iter().map(|&p| (p, &plug_bore)).collect() } else { Vec::new() };
        let (prims, psurf) = bores(front, true, &plug_holes, 16);
        front_face.extend(prims);
        part.add(case, &cap(&circle(rc - c, n), 0.0, front, true, &front_face));
        part.add(case, &psurf);
        let set = crate::families::screws::SetScrew::cup(metric::Metric::of(6.0), 5.0).shape(Detail::Hidden, rng);
        for (p, _) in &plug_holes {
            part.add(machined, &set.clone().transformed(Affine3A::from_translation(Vec3::new(p.x, front - 0.6 * MM, -p.y))));
        }
        part.add(
            case,
            &revolve(&[Vec2::new(ro + gap, front), Vec2::new(ro + gap, front - 2.5 * gap), Vec2::new(ro - 0.5 * MM, front - 2.5 * gap)], n),
        );
        part.add(seal, &tube(ro - 0.3 * MM, ro + gap + 0.05 * MM, front - 2.5 * gap - 0.3 * MM, front - 1.5 * gap, 0.15 * MM, n));
        part.add(case, &revolve(&[Vec2::new(0.6 * rear_in, rear_depth), Vec2::new(rear_in, rear_depth), Vec2::new(rear_in, 0.0)], n));
        part.hulls(hull::ring(rear_in, rc, 0.0, front, 12));
        if self.flange {
            part.hulls(hull::ring(rc, rf, 0.0, flange_t, 8));
        }
        let out = part.joint("output", Joint::revolute("output", 0, 0, Vec3::Y, Vec3::ZERO, -PI..PI));
        let out_m = part.material_on(out, finish::machined_steel(rng, Grain::U));
        let (opcd, ocount, od) = self.output_pattern();
        let tap = tapped(od, 1.5 * od * MM);
        let pin = Bore::blind(0.5 * od.min(10.0) * MM, 1.2 * od * MM, 0.2 * MM);
        let mut out_holes: Vec<(Vec2, &Bore)> = bolt_circle(ocount, opcd, PI / ocount as f32).into_iter().map(|p| (p, &tap)).collect();
        out_holes.push((Vec2::new(opcd, 0.0), &pin));
        out_holes.push((Vec2::new(-opcd, 0.0), &pin));
        let (orims, osurf) = bores(h, true, &out_holes, 16);
        let mut ofaces = orims;
        let center = match self.input {
            ReducerInput::Hollow { bore } => 0.5 * bore * MM + 1.0 * MM,
            ReducerInput::Pinion { .. } => 0.22 * rc,
            ReducerInput::Shaft { .. } => 0.32 * opcd,
        };
        ofaces.push(circle(center, segments_for(center)));
        let oc = 0.6 * MM;
        part.add(out_m, &cap(&circle(ro - oc, n), 0.0, h, true, &ofaces));
        part.add(out_m, &osurf);
        part.add(
            out_m,
            &revolve(
                &[
                    Vec2::new(ro - 0.5 * MM, front - 2.5 * gap),
                    Vec2::new(ro, front - 2.5 * gap + 0.5 * MM),
                    Vec2::new(ro, h - oc),
                    Vec2::new(ro - oc, h),
                ],
                n,
            ),
        );
        let depth = match self.input {
            ReducerInput::Hollow { .. } => h - rear_depth + 0.2 * MM,
            _ => 0.25 * h,
        };
        let floor = match self.input {
            ReducerInput::Hollow { bore } => 0.5 * bore * MM,
            _ => 0.0,
        };
        part.add(out_m, &revolve(&[Vec2::new(center, h), Vec2::new(center, h - depth), Vec2::new(floor, h - depth)], segments_for(center)));
        part.hull_on(out, hull::cylinder(ro, front, h));
        let carrier_m = part.material_on(out, finish::black_oxide(rng));
        match self.input {
            ReducerInput::Pinion { gears } => {
                let module = ((rear_in * 0.1) / MM).clamp(1.0, 2.0) * MM;
                let gear_r = 0.42 * rear_in;
                let teeth = ((2.0 * gear_r / module) as u32).max(18);
                let tooth = Involute::spur(teeth, module);
                let at = rear_in - tooth.outer_radius() - 1.0 * MM;
                let gw = gear_width;
                let pinion = (0.8 * (at - tooth.outer_radius())).max(2.0 * MM);
                part.add(carrier_m, &tube(pinion, rear_in + 0.2 * MM, rear_depth - 0.2 * MM, h - depth + 0.1 * MM, 0.3 * MM, n));
                let gm = part.material_on(out, finish::machined_steel(rng, Grain::U));
                let bolt = metric::Metric::of(if rc > 0.07 { 6.0 } else { 4.0 });
                let head = CapScrew::black(bolt, 2.0).shape(Detail::Plain, rng).transformed(Affine3A::from_rotation_x(PI));
                for (k, p) in bolt_circle(gears, at, PI / gears as f32).into_iter().enumerate() {
                    let hub = 0.5 * bolt.washer_outer * MM + 1.0 * MM;
                    let gear = plate(&tooth.outline(4), &[circle(hub, 32)], 0.0, gw, 0.25 * module);
                    let turn = TAU * k as f32 / gears as f32 / teeth as f32;
                    let place =
                        Affine3A::from_translation(Vec3::new(p.x, rear_depth - gw - 0.5 * MM, -p.y)) * Affine3A::from_rotation_y(turn);
                    part.add(gm, &gear.transformed(place));
                    part.add(
                        carrier_m,
                        &tube(0.5 * bolt.d * MM, hub + 0.1 * MM, rear_depth - gw - 0.4 * MM, rear_depth, 0.2 * MM, 32).transformed(place),
                    );
                    part.add(
                        carrier_m,
                        &head.clone().transformed(Affine3A::from_translation(Vec3::new(p.x, rear_depth - gw - 0.3 * MM, -p.y))),
                    );
                }
                part.hull_on(out, hull::cylinder(0.22 * rc, rear_depth - gw, rear_depth));
            }
            ReducerInput::Hollow { bore } => {
                let r = 0.5 * bore * MM;
                part.add(carrier_m, &tube(r, rear_in + 0.2 * MM, rear_depth - 1.0 * MM, rear_depth + 2.0 * MM, 0.3 * MM, n));
                part.add(seal, &tube(r + 0.3 * MM, rear_in + 0.1 * MM, 0.5 * rear_depth, rear_depth - 0.8 * MM, 0.2 * MM, n));
                part.hull_on(out, hull::cylinder(r + 2.0 * MM, h - 2.0 * MM, h));
            }
            ReducerInput::Shaft { diameter } => {
                part.add(
                    case,
                    &tube(0.5 * diameter * MM + 2.0 * MM, rear_in + 0.2 * MM, rear_depth - 0.5 * MM, rear_depth + 1.0 * MM, 0.3 * MM, n),
                );
                let input = part.joint("input", Joint::revolute("input", 0, 0, Vec3::Y, Vec3::ZERO, -PI..PI));
                let steel = part.material_on(input, finish::ground_steel(rng, Grain::U));
                let r = 0.5 * diameter * MM;
                let (kw, _, t1, _) = din6885(diameter);
                let y0 = -(diameter * MM * rng.range(&(1.5..2.2)));
                let profile = rounded(
                    &[Vec2::new(0.0, y0), Vec2::new(r, y0), Vec2::new(r, rear_depth), Vec2::new(0.0, rear_depth)],
                    &[Corner::Sharp, Corner::Chamfer(0.08 * r + 0.2 * MM), Corner::Sharp, Corner::Sharp],
                    false,
                );
                let key = super::strain_wave::keyed_shaft(r, kw * MM, t1 * MM);
                part.add(steel, &clamped_turn(&profile, false, None, Some(&key), |_| 0.0));
                part.add(seal, &tube(r + 0.05 * MM, r + 2.1 * MM, -0.5 * MM, rear_depth - 0.6 * MM, 0.2 * MM, segments_for(r)));
                part.hull_on(input, hull::cylinder(r, y0, 0.0));
            }
        }
        part
    }
}

pub fn cycloidal_reducer(rng: &mut Rng) -> Part {
    CycloidalReducer::sample(rng).build(rng)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_disc_rolls_on_its_pins() {
        let mut rng = Rng::new(4);
        for _ in 0..12 {
            let disc = CycloidalDisc::sample(&mut rng);
            let outline = disc.outline(64);
            let pins: Vec<Vec2> = (0..disc.pins).map(|k| Vec2::from_angle(TAU * k as f32 / disc.pins as f32) * disc.pin_circle).collect();
            let shift = Vec2::new(disc.eccentricity, 0.0);
            let mut nearest = vec![f32::MAX; pins.len()];
            for p in &outline {
                for (k, pin) in pins.iter().enumerate() {
                    nearest[k] = nearest[k].min((*p + shift).distance(*pin));
                }
            }
            let tolerance = 0.02 * disc.pin_radius;
            assert!(nearest.iter().all(|&d| d > disc.pin_radius - tolerance), "{disc:?}: a pin cuts in ({nearest:?})");
            assert!(
                nearest.iter().filter(|&&d| d < disc.pin_radius + tolerance).count() as u32 >= disc.pins / 3,
                "{disc:?}: pins off the disc"
            );
            let radii: Vec<f32> = outline.iter().map(|p| p.length()).collect();
            let peaks = (0..radii.len())
                .filter(|&i| radii[i] > radii[(i + radii.len() - 1) % radii.len()] && radii[i] >= radii[(i + 1) % radii.len()])
                .count();
            assert_eq!(peaks as u32, disc.lobes(), "{disc:?}");
        }
    }
}
