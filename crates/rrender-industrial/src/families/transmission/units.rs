use std::f32::consts::{FRAC_PI_2, PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::MM;
use super::involute::Involute;
use super::tools::{Polar, TurnSamples, din6885, keyed_bore, plate_hulls};
use super::wheel::{corners_to_profile_closed, dedup};
use crate::cabling::{Cable, CableExit, Outlet};
use crate::detail::Detail;
use crate::families::screws::CapScrew;
use crate::finish::{self, Grain};
use crate::mesh::{Corner, Shape, circle, circle_at, cuboid, cylinder, plate, polygon_radius, radial, rounded_rect, segments_for, tube};
use crate::metric::Metric;
use crate::{Joint, Part, hull};

pub fn keyed_outside(radius: f32, width: f32, depth: f32) -> Polar {
    let n = segments_for(radius).max(48);
    let w = 0.5 * width;
    let edge = (w / radius).asin();
    let floor = radius - depth;
    let mut outline = vec![Vec2::new(floor, 0.0), Vec2::new(floor, 0.5 * w), Vec2::new(floor, w)];
    outline.push(Vec2::new((radius * radius - w * w).sqrt(), w));
    let arc = ((TAU - 2.0 * edge) / TAU * n as f32).ceil() as u32;
    for k in 1..arc {
        outline.push(Vec2::from_angle(edge + (TAU - 2.0 * edge) * k as f32 / arc as f32) * radius);
    }
    outline.extend([Vec2::new((radius * radius - w * w).sqrt(), -w), Vec2::new(floor, -w), Vec2::new(floor, -0.5 * w)]);
    Polar::from_outline(&outline)
}

fn turned(section: &[(Vec2, Corner)], inner: Option<&Polar>, outer: Option<&Polar>) -> Shape {
    let profile = dedup(corners_to_profile_closed(section));
    let max_r = profile.iter().map(|p| p.x).fold(0.0, f32::max);
    TurnSamples::new(inner, outer, max_r).turn(&profile, true, |_| 0.0)
}

fn rect(r0: f32, r1: f32, y0: f32, y1: f32, e: f32) -> Vec<(Vec2, Corner)> {
    vec![
        (Vec2::new(r0, y0), Corner::Chamfer(e)),
        (Vec2::new(r1, y0), Corner::Chamfer(e)),
        (Vec2::new(r1, y1), Corner::Chamfer(e)),
        (Vec2::new(r0, y1), Corner::Chamfer(e)),
    ]
}

pub const FREEWHEELS: [(f32, f32, f32); 9] = [
    (8.0, 22.0, 9.0),
    (12.0, 32.0, 10.0),
    (15.0, 35.0, 11.0),
    (17.0, 40.0, 12.0),
    (20.0, 47.0, 14.0),
    (25.0, 52.0, 15.0),
    (30.0, 62.0, 16.0),
    (35.0, 72.0, 17.0),
    (40.0, 80.0, 22.0),
];

#[derive(Clone, Copy, Debug)]
pub struct Freewheel {
    pub bore: f32,
    pub keys: u32,
}

impl Freewheel {
    pub fn sample(rng: &mut Rng) -> Self {
        let (bore, ..) = FREEWHEELS[rng.below(FREEWHEELS.len())];
        Self { bore, keys: rng.below(3) as u32 }
    }

    pub fn with_bore(d: f32, keys: u32) -> Option<Self> {
        FREEWHEELS.iter().any(|r| r.0 == d).then_some(Self { bore: d, keys: keys.min(2) })
    }

    pub fn dimensions(&self) -> (f32, f32, f32) {
        let (d, big, b) = FREEWHEELS.iter().copied().find(|r| r.0 == self.bore).unwrap_or(FREEWHEELS[0]);
        (d * MM, big * MM, b * MM)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (d, big, b) = FREEWHEELS.iter().copied().find(|r| r.0 == self.bore).unwrap_or(FREEWHEELS[0]);
        let (r, rr, w) = (0.5 * d * MM, 0.5 * big * MM, b * MM);
        let keys = if d >= 12.0 { self.keys.min(2) } else { 0 };
        let r_in = r + 0.32 * (rr - r);
        let r_out = rr - 0.25 * (rr - r);
        let e = (0.04 * w).max(0.4 * MM);
        let bore = keyed_bore(r, (keys >= 1).then(|| (din6885(d).0 * MM, din6885(d).3 * MM)));
        let outside = (keys == 2).then(|| keyed_outside(rr, din6885(big * 0.6).0 * MM, din6885(big * 0.6).2 * MM * 0.6));
        let name = ["CSK", "CSK-P", "CSK-PP"][keys as usize];
        let mut part = Part::new("freewheel", format!("Sprag freewheel {name}{:.0} ({d:.0}×{big:.0}×{b:.0})", d));
        let ring_finish = finish::ground_steel(rng, Grain::U);
        let steel = part.material(ring_finish.clone());
        let seal = part.material(finish::rubber(rng, Vec3::splat(0.03)));
        part.add(steel, &turned(&rect(r_out, rr, 0.0, w, e), None, outside.as_ref()));
        part.add(seal, &tube(r_in - 0.01 * MM, r_out + 0.01 * MM, 0.35 * MM, w - 0.35 * MM, 0.15 * MM, segments_for(rr)));
        let inner = if outside.is_some() {
            let link = part.joint("inner_ring", Joint::revolute("inner_ring", 0, 0, Vec3::Y, Vec3::ZERO, -PI..PI));
            part.hulls(hull::ring(r_in, rr, 0.0, w, 10));
            for h in hull::ring(r, r_in, 0.0, w, 8) {
                part.hull_on(link, h);
            }
            part.material_on(link, ring_finish)
        } else {
            part.hulls(hull::ring(r, rr, 0.0, w, 10));
            steel
        };
        part.add(inner, &turned(&rect(r, r_in, 0.0, w, e), Some(&bore), None));
        part.symmetry(if keys == 0 {
            Symmetry::revolution_flip(Vec3::Y, Vec3::X).transformed(Affine3A::from_translation(Vec3::new(0.0, 0.5 * w, 0.0)))
        } else {
            Symmetry {
                continuous: Vec::new(),
                discrete: vec![
                    Affine3A::from_translation(Vec3::new(0.0, 0.5 * w, 0.0))
                        * Affine3A::from_rotation_x(PI)
                        * Affine3A::from_translation(Vec3::new(0.0, -0.5 * w, 0.0)),
                ],
            }
        });
        part
    }
}

pub fn freewheel(rng: &mut Rng) -> Part {
    Freewheel::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BrakeFinish {
    ZincPlated,
    Black,
    Painted,
}

#[derive(Clone, Copy, Debug)]
pub struct Brake {
    pub diameter: f32,
    pub height: f32,
    pub finish: BrakeFinish,
}

impl Brake {
    pub fn sample(rng: &mut Rng) -> Self {
        let rh = rng.range(&(30.0..75.0));
        let height = rh * rng.range(&(0.45..0.65));
        let finish = match rng.below(3) {
            0 => BrakeFinish::ZincPlated,
            1 => BrakeFinish::Black,
            _ => BrakeFinish::Painted,
        };
        Self { diameter: 2.0 * rh, height, finish }
    }

    fn spline(&self) -> Involute {
        let rc = 0.35 * 0.5 * self.diameter * MM;
        Involute {
            pressure_angle: 30f32.to_radians(),
            addendum: 0.45,
            dedendum: 0.6,
            backlash: 0.0,
            ..Involute::spur(((0.5 * rc / MM) as u32).max(10), 1.0 * MM)
        }
    }

    fn plates(&self) -> (f32, f32) {
        let hh = self.height * MM;
        ((0.12 * hh).max(3.0 * MM), (0.18 * hh).max(5.0 * MM))
    }

    pub fn hub(&self) -> (f32, (f32, f32), (f32, f32)) {
        let hh = self.height * MM;
        let (ta, tr) = self.plates();
        let y_r = -ta - 0.5 * MM - tr;
        let bore_r = (0.5 * self.spline().inner_radius()).max(4.0 * MM);
        let key = din6885(2.0 * bore_r / MM);
        let y0 = y_r - 0.3 * hh;
        (bore_r, (key.0 * MM, key.3 * MM), (y0, y0 + tr + 0.6 * hh))
    }

    pub fn screws(&self) -> (f32, [f32; 3]) {
        let rh = 0.5 * self.diameter * MM;
        let screw = Metric::of(if rh > 50.0 * MM { 6.0 } else { 5.0 });
        (rh - 0.55 * screw.socket_head * MM - 2.0 * MM, [0.5, 0.5 + TAU / 3.0, 0.5 + 2.0 * TAU / 3.0])
    }

    pub fn cable_exit(&self) -> CableExit {
        let (rh, hh) = (0.5 * self.diameter * MM, self.height * MM);
        let boss_r = (0.12 * rh).max(4.0 * MM);
        CableExit::new(Vec3::new(rh - 1.0 * MM + 0.25 * rh - 1.0 * MM, 0.5 * hh, 0.0), Vec3::X, 1.1 * boss_r)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let rh = 0.5 * self.diameter * MM;
        let hh = self.height * MM;
        let e = 0.8 * MM;
        let (housing_name, housing) = match self.finish {
            BrakeFinish::ZincPlated => ("zinc plated", finish::zinc_plated(rng)),
            BrakeFinish::Black => ("black", finish::paint(rng, Vec3::splat(0.03))),
            BrakeFinish::Painted => ("painted", finish::machine_paint(rng)),
        };
        let mut part = Part::new("brake", format!("Spring-applied brake Ø{:.0}, 24 V DC, {housing_name}", 2.0 * rh / MM));
        let body = part.material(housing);
        let steel_finish = finish::ground_steel(rng, Grain::U);
        let steel = part.material(steel_finish.clone());
        let rotor = part.joint("rotor", Joint::revolute("rotor", 0, 0, Vec3::Y, Vec3::ZERO, -PI..PI).held());
        let lining = part.material_on(rotor, Material::plastic(Vec3::new(0.06, 0.045, 0.035), 0.85));
        let rotor_steel = part.material_on(rotor, steel_finish);
        let black = part.material(finish::black_oxide(rng));
        let rc = 0.35 * rh;
        part.add(body, &turned(&rect(rc, rh, 0.0, hh, e), None, None));
        let (ta, tr) = self.plates();
        part.add(steel, &turned(&rect(rc + 1.0 * MM, rh - 0.6 * MM, -ta, -0.02 * MM, 0.3 * MM), None, None));
        let spline = self.spline();
        let internal = Polar::from_outline(&Involute { internal: true, ..spline }.outline(4));
        let y_r = -ta - 0.5 * MM - tr;
        part.add(lining, &turned(&rect(0.55 * rh, 0.95 * rh, y_r, y_r + tr, 0.4 * MM), None, None));
        part.add(
            rotor_steel,
            &turned(&rect(spline.outer_radius() - 0.01 * MM, 0.56 * rh, y_r + 0.25 * tr, y_r + 0.75 * tr, 0.2 * MM), Some(&internal), None),
        );
        let (bore_r, key, (hub_bottom, hub_top)) = self.hub();
        part.add(
            rotor_steel,
            &turned(
                &rect(bore_r, spline.outer_radius(), hub_bottom, hub_top, 0.4 * MM),
                Some(&keyed_bore(bore_r, Some(key))),
                Some(&spline.polar(4)),
            ),
        );
        let screw = Metric::of(if rh > 50.0 * MM { 6.0 } else { 5.0 });
        let (at, angles) = self.screws();
        for a in angles {
            part.add(
                black,
                &CapScrew::black(screw, (hh + ta + 10.0 * MM) / MM)
                    .shape(Detail::Hidden, rng)
                    .transformed(Affine3A::from_translation(Vec3::new(at * a.cos(), hh, -at * a.sin()))),
            );
        }
        let boss_r = (0.12 * rh).max(4.0 * MM);
        let boss = cylinder(boss_r, 0.0, 0.25 * rh, 0.5 * MM, 24);
        let side = Affine3A::from_translation(Vec3::new(rh - 1.0 * MM, 0.5 * hh, 0.0)) * Affine3A::from_rotation_z(-FRAC_PI_2);
        part.add(black, &boss.transformed(side));
        part.hulls(hull::ring(rc, rh, -ta, hh + screw.socket_height * MM, 10));
        for h in hull::ring(bore_r, 0.95 * rh, hub_bottom, y_r + tr, 10).into_iter().chain(hull::ring(
            bore_r,
            spline.outer_radius(),
            y_r + tr,
            hub_top,
            6,
        )) {
            part.hull_on(rotor, h);
        }
        part.hull(hull::cuboid(Vec3::new(rh - 1.0 * MM, 0.5 * hh - boss_r, -boss_r), Vec3::new(1.25 * rh, 0.5 * hh + boss_r, boss_r)));
        part.symmetry(Symmetry::none());
        part
    }
}

pub fn brake(rng: &mut Rng) -> Part {
    let s = Brake::sample(rng);
    let mut part = s.build(rng);
    let exit = s.cable_exit();
    let cable = Cable { diameter: exit.diameter, ..Cable::multicore(2, 0.5, rng) };
    part.outlet(Outlet::new(exit, cable).length(0.3..1.0).carried(0.75).cores(crate::cabling::power_cores(2, 0.5)));
    part
}

fn plug(at: Vec3, dir: Vec3, s: f32) -> Shape {
    let h = 0.55 * s;
    let profile = crate::mesh::densify(
        &[
            Vec2::new(0.0, 0.0),
            Vec2::new(0.62 * s, 0.0),
            Vec2::new(0.62 * s, 0.25 * h),
            Vec2::new(0.6 * s, h - 0.12 * s),
            Vec2::new(0.5 * s, h),
            Vec2::new(0.0, h),
        ],
        0.1 * s,
        false,
    );
    let shape = radial(profile.len(), 48, false, |theta, i| {
        let p = profile[i];
        let r = if p.y > 0.25 * h { p.x.min(polygon_radius(6, 0.5 * s, 0.0, theta)) } else { p.x };
        Vec2::new(r, p.y)
    });
    let rot = glam::Quat::from_rotation_arc(Vec3::Y, dir);
    shape.transformed(Affine3A::from_rotation_translation(rot, at))
}

struct Input {
    at: Vec3,
    dir: Vec3,
}

fn worm_gearbox(part: &mut Part, a: f32, housing: usize, steel: usize, black: usize, output: Material) -> Input {
    let (w, h, depth) = (2.1 * a, 2.5 * a, 1.45 * a);
    let y_mid = 0.25 * a;
    let body = rounded_rect(Vec2::new(w, h), 0.32 * a).into_iter().map(|p| p + Vec2::new(0.0, y_mid)).collect::<Vec<_>>();
    let bore_d = (0.5 * a / MM).round().clamp(9.0, 45.0);
    let (kb, _, _, t2) = din6885(bore_d);
    let mut bore = keyed_bore(0.5 * bore_d * MM, Some((kb * MM, t2 * MM))).outline();
    bore.iter_mut().for_each(|p| *p = Vec2::new(p.x, -p.y));
    let bore_r = 0.5 * bore_d * MM;
    let out_r = (bore_r + (t2 * MM + 1.2 * MM).max(0.07 * a)).min(bore_r + 0.16 * a);
    let mut holes = vec![circle(out_r + 0.3 * MM, segments_for(out_r))];
    for (sx, sy) in [(-1.0f32, -1.0f32), (1.0, -1.0), (-1.0, 1.0), (1.0, 1.0)] {
        holes.push(circle_at(Vec2::new(sx * 0.72 * a, y_mid + sy * 0.92 * a), 0.07 * a, 20));
    }
    let to_z = Affine3A::from_translation(Vec3::new(0.0, 0.0, -0.5 * depth));
    part.add(housing, &crate::mesh::prism(&body, &holes, 0.0, depth, 0.05 * a).transformed(to_z));
    let shaft = part.joint("output", Joint::revolute("output", 0, 0, Vec3::Z, Vec3::ZERO, -PI..PI).held());
    let shaft_slot = part.material_on(shaft, output);
    let reach = 0.5 * depth + 0.09 * a;
    part.add(shaft_slot, &crate::mesh::prism(&circle(out_r, segments_for(out_r)), &[bore], -reach, reach, 0.3 * MM));
    for h in hull::ring(bore_r, out_r, -reach, reach, 8) {
        part.hull_on(shaft, hull::transformed(&h, Affine3A::from_rotation_x(FRAC_PI_2)));
    }
    let along_z = |z: f32| Affine3A::from_translation(Vec3::new(0.0, 0.0, z)) * Affine3A::from_rotation_x(FRAC_PI_2);
    let boss_r = 0.55 * a;
    for (z, flip) in [(-0.5 * depth, true), (0.5 * depth, false)] {
        let (y0, y1) = if flip { (-0.12 * a, 0.02 * MM) } else { (-0.02 * MM, 0.12 * a) };
        part.add(housing, &tube(bore_r + 0.18 * a, boss_r, y0, y1, 0.04 * a, segments_for(boss_r)).transformed(along_z(z)));
        let (s0, s1) = if flip { (-0.1 * a, 0.0) } else { (0.0, 0.1 * a) };
        part.add(black, &tube(out_r + 0.01 * MM, bore_r + 0.18 * a, s0, s1, 0.02 * a, segments_for(boss_r)).transformed(along_z(z)));
    }
    let worm_y = y_mid + 0.62 * a;
    let worm_r = 0.42 * a;
    let along_x = |x: f32| Affine3A::from_translation(Vec3::new(x, worm_y, 0.0)) * Affine3A::from_rotation_z(-FRAC_PI_2);
    part.add(housing, &cylinder(worm_r, -0.02 * MM, 0.32 * a, 0.03 * a, segments_for(worm_r)).transformed(along_x(0.5 * w)));
    part.add(
        housing,
        &cylinder(0.85 * worm_r, -0.02 * MM, 0.12 * a, 0.03 * a, segments_for(worm_r))
            .transformed(Affine3A::from_translation(Vec3::new(-0.5 * w, worm_y, 0.0)) * Affine3A::from_rotation_z(FRAC_PI_2)),
    );
    let flange_r = 0.95 * a + 10.0 * MM;
    let flange_t = 0.11 * a;
    let mut flange_holes = vec![circle(0.12 * a, 24)];
    for k in 0..4 {
        flange_holes.push(circle_at(Vec2::from_angle(TAU * (k as f32 + 0.5) / 4.0) * (flange_r - 0.1 * a), 0.045 * a, 16));
    }
    part.add(
        housing,
        &plate(&circle(flange_r, segments_for(flange_r)), &flange_holes, 0.0, flange_t, 0.02 * a).transformed(along_x(0.5 * w + 0.32 * a)),
    );
    let s = (0.12 * a).max(8.0 * MM);
    part.add(steel, &plug(Vec3::new(-0.35 * a, y_mid + 0.5 * h, 0.0), Vec3::Y, s));
    part.add(steel, &plug(Vec3::new(-0.5 * w, y_mid - 0.4 * a, 0.0), Vec3::NEG_X, s));
    part.hull(hull::cuboid(
        Vec3::new(-0.5 * w - 0.12 * a, y_mid - 0.5 * h, -0.5 * depth - 0.12 * a),
        Vec3::new(0.5 * w, y_mid + 0.5 * h + 0.55 * s, 0.5 * depth + 0.12 * a),
    ));
    part.hull(hull::transformed(&hull::cylinder(flange_r, 0.0, 0.32 * a + flange_t), along_x(0.5 * w)));
    Input { at: Vec3::new(0.5 * w + 0.32 * a + flange_t, worm_y, 0.0), dir: Vec3::X }
}

fn planetary_gearbox(part: &mut Part, size: f32, length: f32, keyed: bool, housing: usize, steel: usize) -> Input {
    let rb = 0.5 * size;
    let flange = 1.06 * size;
    let ft = 0.14 * size;
    let n = 4;
    let mut holes = Vec::new();
    for k in 0..n {
        holes.push(circle_at(Vec2::from_angle(TAU * (k as f32 + 0.5) / n as f32) * (0.62 * flange), 0.045 * size, 16));
    }
    part.add(housing, &plate(&rounded_rect(Vec2::splat(flange), 0.08 * size), &holes, 0.0, ft, 0.012 * size));
    part.add(housing, &turned(&rect(0.0, 0.62 * rb, -0.04 * size, 0.01 * MM, 0.3 * MM), None, None));
    let shaft_r = (0.22 * rb).max(5.0 * MM);
    let shaft_len = 2.4 * shaft_r + 0.2 * size;
    let profile = dedup(crate::mesh::rounded(
        &[
            Vec2::new(0.0, -0.04 * size - shaft_len),
            Vec2::new(shaft_r, -0.04 * size - shaft_len),
            Vec2::new(shaft_r, -0.04 * size),
            Vec2::new(0.0, -0.04 * size),
        ],
        &[Corner::Sharp, Corner::Chamfer(0.6 * MM), Corner::Sharp, Corner::Sharp],
        false,
    ));
    let keyways = if keyed {
        let (b, _, t1, _) = din6885(2.0 * shaft_r / MM);
        let y1 = -0.04 * size - 2.0 * MM;
        vec![super::shafts::Keyway { radius: shaft_r, y0: y1 - 0.7 * shaft_len, y1, width: b * MM, depth: t1 * MM }]
    } else {
        Vec::new()
    };
    let (shaft_link, shaft_slot) = if keyed {
        let link = part.joint("output", Joint::revolute("output", 0, 0, Vec3::Y, Vec3::ZERO, -PI..PI).held());
        (link, part.material_on(link, part.pieces[steel].material.clone()))
    } else {
        (0, steel)
    };
    part.add(shaft_slot, &super::shafts::keyed_shaft(&profile, false, &keyways));
    part.add(housing, &turned(&rect(0.0, rb, ft - 0.02 * MM, ft + length, 0.02 * size), None, None));
    let adapter = 0.92 * size;
    let at = ft + length;
    let ah = 0.25 * size;
    part.add(housing, &plate(&rounded_rect(Vec2::splat(adapter), 0.06 * size), &[], at - 0.02 * MM, at + ah, 0.01 * size));
    part.add(steel, &plug(Vec3::new(0.5 * adapter, at + 0.5 * ah, 0.0), Vec3::X, (0.1 * size).max(6.0 * MM)));
    part.hull(hull::cuboid(Vec3::new(-0.5 * flange, 0.0, -0.5 * flange), Vec3::new(0.5 * flange, ft, 0.5 * flange)));
    part.hull(hull::cylinder(rb, ft, at));
    part.hull(hull::cuboid(Vec3::new(-0.5 * adapter, at, -0.5 * adapter), Vec3::new(0.5 * adapter + 0.05 * size, at + ah, 0.5 * adapter)));
    part.hull_on(shaft_link, hull::cylinder(shaft_r, -0.04 * size - shaft_len, 0.0));
    Input { at: Vec3::new(0.0, at + ah, 0.0), dir: Vec3::Y }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GearboxFinish {
    Painted,
    DieCastAluminium,
    BlackAnodized,
    NaturalAnodized,
}

impl GearboxFinish {
    pub fn name(self) -> &'static str {
        match self {
            Self::Painted => "painted",
            Self::DieCastAluminium => "die-cast aluminium",
            Self::BlackAnodized => "black anodized",
            Self::NaturalAnodized => "natural anodized",
        }
    }

    pub fn material(self, rng: &mut Rng) -> Material {
        match self {
            Self::Painted => finish::machine_paint(rng),
            Self::DieCastAluminium => finish::blasted_aluminium(rng),
            Self::BlackAnodized => finish::anodized(rng, Some(Vec3::splat(0.03))),
            Self::NaturalAnodized => finish::anodized(rng, None),
        }
    }
}

const WORM_RATIOS: [f32; 10] = [7.5, 10.0, 15.0, 20.0, 30.0, 40.0, 50.0, 60.0, 80.0, 100.0];

#[derive(Clone, Copy, Debug)]
pub struct WormGearbox {
    pub size: f32,
    pub ratio: f32,
    pub finish: GearboxFinish,
}

impl WormGearbox {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = *rng.choose(&[25.0f32, 30.0, 40.0, 50.0, 63.0]);
        let ratio = *rng.choose(&WORM_RATIOS);
        let finish = if rng.chance(0.6) { GearboxFinish::Painted } else { GearboxFinish::DieCastAluminium };
        Self { size, ratio, finish }
    }

    pub fn output_bore(&self) -> (f32, (f32, f32)) {
        let bore_d = (0.5 * self.size).round().clamp(9.0, 45.0);
        let (kb, _, _, t2) = din6885(bore_d);
        (0.5 * bore_d * MM, (kb * MM, t2 * MM))
    }

    pub fn depth(&self) -> f32 {
        1.45 * self.size * MM
    }

    pub fn mounting_holes(&self) -> ([Vec2; 4], f32) {
        let a = self.size * MM;
        let y_mid = 0.25 * a;
        let at = |sx: f32, sy: f32| Vec2::new(sx * 0.72 * a, y_mid + sy * 0.92 * a);
        ([at(-1.0, -1.0), at(1.0, -1.0), at(-1.0, 1.0), at(1.0, 1.0)], 0.07 * a)
    }

    pub fn input_flange(&self) -> (Vec3, f32, (f32, f32)) {
        let a = self.size * MM;
        let w = 2.1 * a;
        let flange_r = 0.95 * a + 10.0 * MM;
        (Vec3::new(0.5 * w + 0.32 * a + 0.11 * a, 0.25 * a + 0.62 * a, 0.0), flange_r, (flange_r - 0.1 * a, 0.045 * a))
    }

    fn add_to(&self, part: &mut Part, rng: &mut Rng) -> (Input, usize, usize) {
        let housing = part.material(self.finish.material(rng));
        let steel = part.material(finish::zinc_plated(rng));
        let black = part.material(finish::rubber(rng, Vec3::splat(0.03)));
        (worm_gearbox(part, self.size * MM, housing, steel, black, finish::machined_steel(rng, Grain::U)), housing, black)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let mut part = Part::new(
            "gearbox",
            format!("Worm gearbox size {:03.0}, i={}, hollow output, IEC flange, {}", self.size, self.ratio, self.finish.name()),
        );
        self.add_to(&mut part, rng);
        part.symmetry(Symmetry::none());
        part
    }
}

const PLANETARY_RATIOS: [f32; 10] = [3.0, 4.0, 5.0, 7.0, 10.0, 16.0, 20.0, 35.0, 50.0, 100.0];

#[derive(Clone, Copy, Debug)]
pub struct PlanetaryGearbox {
    pub size: f32,
    pub length: f32,
    pub ratio: f32,
    pub keyed: bool,
    pub finish: GearboxFinish,
}

impl PlanetaryGearbox {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = *rng.choose(&[40.0f32, 60.0, 80.0, 90.0, 115.0]);
        let ratio = *rng.choose(&PLANETARY_RATIOS);
        let finish = if rng.chance(0.6) { GearboxFinish::BlackAnodized } else { GearboxFinish::NaturalAnodized };
        Self::sized(size, ratio, finish, rng)
    }

    pub fn sized(size: f32, ratio: f32, finish: GearboxFinish, rng: &mut Rng) -> Self {
        Self { size, length: size * rng.range(&(1.1..1.6)), ratio, keyed: rng.chance(0.6), finish }
    }

    pub fn output_shaft(&self) -> (f32, (f32, f32)) {
        let size = self.size * MM;
        let shaft_r = (0.22 * 0.5 * size).max(5.0 * MM);
        let shaft_len = 2.4 * shaft_r + 0.2 * size;
        (shaft_r, (-0.04 * size - shaft_len, -0.04 * size))
    }

    pub fn flange(&self) -> (f32, f32, f32, [Vec2; 4]) {
        let size = self.size * MM;
        let flange = 1.06 * size;
        let at = |k: u32| {
            let p = Vec2::from_angle(TAU * (k as f32 + 0.5) / 4.0) * (0.62 * flange);
            Vec2::new(p.x, -p.y)
        };
        (flange, 0.14 * size, 0.045 * size, [at(0), at(1), at(2), at(3)])
    }

    pub fn input_face(&self) -> (f32, f32) {
        let size = self.size * MM;
        (0.14 * size + self.length * MM + 0.25 * size, 0.92 * size)
    }

    fn add_to(&self, part: &mut Part, housing: usize, rng: &mut Rng) -> Input {
        let steel = part.material(finish::ground_steel(rng, Grain::U));
        planetary_gearbox(part, self.size * MM, self.length * MM, self.keyed, housing, steel)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let mut part = Part::new("gearbox", format!("Planetary gearbox {:.0}, i={}, {}", self.size, self.ratio, self.finish.name()));
        let housing = part.material(self.finish.material(rng));
        self.add_to(&mut part, housing, rng);
        part.symmetry(Symmetry::none());
        part
    }
}

#[derive(Clone, Copy, Debug)]
pub enum Gearbox {
    Worm(WormGearbox),
    Planetary(PlanetaryGearbox),
}

impl Gearbox {
    pub fn sample(rng: &mut Rng) -> Self {
        if rng.chance(0.55) { Self::Worm(WormGearbox::sample(rng)) } else { Self::Planetary(PlanetaryGearbox::sample(rng)) }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        match self {
            Self::Worm(g) => g.build(rng),
            Self::Planetary(g) => g.build(rng),
        }
    }
}

pub fn gearbox(rng: &mut Rng) -> Part {
    Gearbox::sample(rng).build(rng)
}

fn ac_motor(part: &mut Part, at: Vec3, dir: Vec3, frame_r: f32, length: f32, paint: usize, black: usize) -> Vec<hull::Hull> {
    let fins = ((frame_r / MM) as u32 / 2).clamp(16, 40) & !1;
    let fin = 0.12 * frame_r;
    let mut outline = Vec::new();
    for k in 0..fins {
        let a = TAU * k as f32 / fins as f32;
        let half = 0.3 * PI / fins as f32;
        for (da, r) in [
            (-PI / fins as f32, frame_r - fin),
            (-half, frame_r - fin),
            (-half * 0.8, frame_r),
            (half * 0.8, frame_r),
            (half, frame_r - fin),
        ] {
            outline.push(Vec2::from_angle(a + da) * r);
        }
    }
    let finned = Polar::from_outline(&outline);
    let shield = 0.12 * length;
    let frame = turned(&rect(0.0, frame_r + 1.0 * MM, shield - 0.02 * MM, length - shield + 0.02 * MM, 0.0), None, Some(&finned));
    let place = Affine3A::from_rotation_translation(glam::Quat::from_rotation_arc(Vec3::Y, dir), at);
    let mut s = frame;
    s.append(&turned(&rect(0.0, frame_r - 0.6 * fin, 0.0, shield, 0.04 * frame_r), None, None));
    let cover = 0.3 * length;
    let (rc, top, groove) = (frame_r - 0.5 * fin, length + cover, 0.012 * frame_r);
    let mut grille = vec![
        (Vec2::new(0.0, length - shield), Corner::Sharp),
        (Vec2::new(rc, length - shield), Corner::Sharp),
        (Vec2::new(rc, top), Corner::Fillet(0.08 * frame_r)),
    ];
    let rings = 5;
    for k in (1..=rings).rev() {
        let r = rc * k as f32 / (rings + 1) as f32;
        for (x, y) in [(r + 0.03 * frame_r, top), (r + 0.03 * frame_r, top - groove), (r, top - groove), (r, top)] {
            grille.push((Vec2::new(x, y), Corner::Sharp));
        }
    }
    grille.push((Vec2::new(0.0, top), Corner::Sharp));
    s.append(&turned(&grille, None, None));
    part.add(paint, &s.transformed(place));
    let tb = 0.75 * frame_r;
    let tb_h = 0.55 * frame_r;
    let box_shape = cuboid(
        Vec3::new(-frame_r - tb_h, 0.4 * length - 0.5 * tb, -0.5 * tb),
        Vec3::new(-frame_r + 0.2 * fin, 0.4 * length + 0.5 * tb, 0.5 * tb),
    );
    part.add(paint, &box_shape.transformed(place));
    let gland = cylinder(0.14 * tb, 0.0, 0.22 * tb, 0.5 * MM, 24).transformed(
        Affine3A::from_translation(Vec3::new(-frame_r - 0.55 * tb_h, 0.4 * length, 0.5 * tb - 0.02 * MM))
            * Affine3A::from_rotation_x(FRAC_PI_2),
    );
    part.add(black, &gland.transformed(place));
    let mut hulls = vec![hull::transformed(&hull::cylinder(frame_r, 0.0, top), place)];
    hulls.push(hull::transformed(
        &hull::cuboid(
            Vec3::new(-frame_r - tb_h, 0.4 * length - 0.5 * tb, -0.5 * tb - 0.22 * tb),
            Vec3::new(-frame_r + fin, 0.4 * length + 0.5 * tb, 0.5 * tb + 0.22 * tb),
        ),
        place,
    ));
    hulls
}

#[derive(Clone, Copy, Debug)]
pub struct WormGearmotor {
    pub gearbox: WormGearbox,
    pub power: f32,
    pub motor_length: f32,
    pub own_paint: bool,
}

impl WormGearmotor {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = *rng.choose(&[25.0f32, 30.0, 40.0, 50.0]);
        let finish = if rng.chance(0.7) { GearboxFinish::Painted } else { GearboxFinish::DieCastAluminium };
        let power = *rng.choose(&[0.09f32, 0.12, 0.18, 0.25, 0.37, 0.55, 0.75]);
        let gearbox = WormGearbox { size, ratio: *rng.choose(&WORM_RATIOS), finish };
        let motor_length = gearbox_frame_radius(&gearbox) * rng.range(&(2.0..2.8)) / MM;
        Self { gearbox, power, motor_length, own_paint: !rng.chance(0.7) }
    }

    pub fn motor_radius(&self) -> f32 {
        gearbox_frame_radius(&self.gearbox)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let g = &self.gearbox;
        let mut part =
            Part::new("gearmotor", format!("Worm gearmotor size {:03.0}, i={}, {} kW, {}", g.size, g.ratio, self.power, g.finish.name()));
        let (input, housing, black) = g.add_to(&mut part, rng);
        let frame_r = self.motor_radius();
        let motor_paint = if self.own_paint { part.material(finish::machine_paint(rng)) } else { housing };
        let hulls = ac_motor(&mut part, input.at, input.dir, frame_r, self.motor_length * MM, motor_paint, black);
        part.hulls(hulls);
        part.symmetry(Symmetry::none());
        part
    }
}

fn gearbox_frame_radius(g: &WormGearbox) -> f32 {
    let a = g.size * MM;
    (0.85 * (0.95 * a + 10.0 * MM)).max(0.6 * a)
}

#[derive(Clone, Copy, Debug)]
pub struct ServoGearmotor {
    pub gearbox: PlanetaryGearbox,
    pub motor_length: f32,
}

impl ServoGearmotor {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = *rng.choose(&[40.0f32, 60.0, 80.0, 90.0]);
        let gearbox = PlanetaryGearbox::sized(size, *rng.choose(&PLANETARY_RATIOS), GearboxFinish::BlackAnodized, rng);
        Self { gearbox, motor_length: 0.9 * size * rng.range(&(1.0..1.6)) }
    }

    pub fn motor_side(&self) -> f32 {
        0.9 * self.gearbox.size * MM
    }

    fn connectors(&self) -> [(f32, f32, f32); 2] {
        let side = self.motor_side();
        let (y0, len) = (self.gearbox.input_face().0, self.motor_length * MM);
        [(0.35, 0.11), (0.7, 0.08)].map(|(along, share)| (y0 + len * along, share * side, 1.6 * share * side))
    }

    pub fn cable_exits(&self) -> [CableExit; 2] {
        let side = self.motor_side();
        self.connectors().map(|(y, _, s)| CableExit::new(Vec3::new(0.7 * side + 0.55 * s, y, 0.0), Vec3::X, 0.8 * s))
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let size = self.gearbox.size * MM;
        let mut part = Part::new("gearmotor", format!("Servo gearmotor, planetary {:.0}, {:.1} Nm", size / MM, size / MM * 0.04));
        let housing = part.material(self.gearbox.finish.material(rng));
        let steel = part.material(finish::ground_steel(rng, Grain::U));
        let motor = part.material(finish::machine_paint(rng));
        let input = planetary_gearbox(&mut part, size, self.gearbox.length * MM, self.gearbox.keyed, housing, steel);
        let side = self.motor_side();
        let len = self.motor_length * MM;
        let y0 = input.at.y;
        part.add(motor, &plate(&rounded_rect(Vec2::splat(side), 0.12 * side), &[], y0 - 0.02 * MM, y0 + len, 0.02 * side));
        part.add(
            motor,
            &plate(&rounded_rect(Vec2::splat(0.88 * side), 0.1 * side), &[], y0 + len - 0.02 * MM, y0 + len + 0.12 * side, 0.02 * side),
        );
        let black = part.material(finish::black_oxide(rng));
        for (y, r, s) in self.connectors() {
            let conn = cylinder(r, 0.0, 0.2 * side, 0.6 * MM, 24)
                .transformed(Affine3A::from_translation(Vec3::new(0.5 * side - 0.02 * MM, y, 0.0)) * Affine3A::from_rotation_z(-FRAC_PI_2));
            part.add(black, &conn);
            part.add(black, &plug(Vec3::new(0.5 * side + 0.2 * side, y, 0.0), Vec3::X, s));
        }
        part.hulls(plate_hulls(&rounded_rect(Vec2::splat(side), 0.12 * side), y0, y0 + len + 0.12 * side));
        part.hull(hull::cuboid(
            Vec3::new(0.5 * side, y0 + 0.2 * len, -0.12 * side),
            Vec3::new(0.5 * side + 0.2 * side + 0.9 * 0.11 * side * 1.6, y0 + 0.8 * len, 0.12 * side),
        ));
        part.symmetry(Symmetry::none());
        part
    }
}

#[derive(Clone, Copy, Debug)]
pub enum Gearmotor {
    Worm(WormGearmotor),
    Servo(ServoGearmotor),
}

impl Gearmotor {
    pub fn sample(rng: &mut Rng) -> Self {
        if rng.chance(0.6) { Self::Worm(WormGearmotor::sample(rng)) } else { Self::Servo(ServoGearmotor::sample(rng)) }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        match self {
            Self::Worm(g) => g.build(rng),
            Self::Servo(g) => g.build(rng),
        }
    }
}

pub fn gearmotor(rng: &mut Rng) -> Part {
    let g = Gearmotor::sample(rng);
    let mut part = g.build(rng);
    if let Gearmotor::Servo(s) = &g {
        for exit in s.cable_exits() {
            let cable = Cable { diameter: exit.diameter, min_bend: 7.5 * exit.diameter, ..Cable::servo(rng) };
            part.outlet(Outlet::new(exit, cable).length(0.4..1.5).carried(0.3));
        }
    }
    part
}
