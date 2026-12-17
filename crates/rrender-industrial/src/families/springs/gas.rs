use std::f32::consts::{FRAC_PI_2, PI};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::MM;
use crate::finish::{self, Grain};
use crate::hull::{self, Hull};
use crate::mesh::{Corner, Shape, circle_at, cylinder, densify, polygon_radius, prism, radial, revolve, rounded, segments_for, sphere};
use crate::metric::{self, Metric};
use crate::{Joint, Part};

fn stud(size: &Metric, length: f32) -> Shape {
    let (d, p) = (size.d * MM, size.pitch * MM);
    let minor = metric::external_minor(d, p);
    let tip_r = minor - 0.1 * p;
    let mut s = metric::external_thread(d, p, 0.0, length, |r, y| r.min(tip_r + (length - y)));
    s.append(&metric::annulus(0.0, tip_r, length, true, segments_for(0.5 * d)));
    s
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fitting {
    Thread,
    MetalEye,
    PlasticEye,
    BallSocket { stud: bool },
    Clevis,
}

impl Fitting {
    fn name(self) -> &'static str {
        match self {
            Fitting::Thread => "thread",
            Fitting::MetalEye => "steel eye",
            Fitting::PlasticEye => "plastic eye",
            Fitting::BallSocket { stud: true } => "ball socket with stud",
            Fitting::BallSocket { stud: false } => "ball socket",
            Fitting::Clevis => "clevis",
        }
    }

    pub fn mount(self, size: &Metric) -> (f32, f32) {
        let d = size.d * MM;
        let hole = 0.5 * (size.d + 0.1) * MM;
        match self {
            Fitting::Thread => ((1.4 * size.d + 2.0) * MM, 0.0),
            Fitting::MetalEye => (0.6 * d + hole + 0.8 * d, 0.0),
            Fitting::PlasticEye => (1.4 * d + hole + 1.0 * d, 0.0),
            Fitting::BallSocket { .. } => {
                let ball = Self::ball(size);
                (2.2 * ball + 0.6 * d, 0.15 * ball)
            }
            Fitting::Clevis => (d + 1.4 * (hole + 0.75 * d), 0.0),
        }
    }

    fn ball(size: &Metric) -> f32 {
        0.5 * if size.d <= 8.0 { 10.0 } else { 13.0 } * MM
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GasTube {
    Black,
    Stainless,
    BlackNitrided,
    Silver,
}

const GAS_SIZES: [(f32, f32, f32); 7] =
    [(6.0, 15.0, 6.0), (8.0, 18.0, 8.0), (8.0, 19.0, 8.0), (10.0, 22.0, 8.0), (10.0, 23.0, 10.0), (14.0, 28.0, 10.0), (20.0, 40.0, 14.0)];

const GAS_STROKES: [f32; 11] = [20.0, 30.0, 40.0, 50.0, 60.0, 80.0, 100.0, 120.0, 150.0, 200.0, 250.0];

#[derive(Clone, Debug)]
pub struct GasSpring {
    pub rod: f32,
    pub tube: f32,
    pub thread: &'static Metric,
    pub stroke: f32,
    pub force: f32,
    pub fittings: (Fitting, Fitting),
    pub finish: GasTube,
}

impl GasSpring {
    pub fn sample(rng: &mut Rng) -> Self {
        let &(rod, tube, thread) = rng.choose(&GAS_SIZES);
        let long = rng.chance(0.15);
        let strokes: Vec<f32> = GAS_STROKES.iter().copied().filter(|&s| s <= 8.0 * tube && (long || s <= 100.0)).collect();
        let stroke = *rng.choose(&strokes);
        Self::with(rod, tube, thread, stroke, rng)
    }

    pub fn new(rod: f32, tube: f32, stroke: f32, rng: &mut Rng) -> Option<Self> {
        let &(rod, tube, thread) = GAS_SIZES.iter().find(|s| s.0 == rod && s.1 == tube)?;
        (GAS_STROKES.contains(&stroke) && stroke <= 8.0 * tube).then(|| Self::with(rod, tube, thread, stroke, rng))
    }

    fn with(rod: f32, tube: f32, thread: f32, stroke: f32, rng: &mut Rng) -> Self {
        let force = (rng.range(&(0.15..1.0)) * tube * tube * 1.2 / 10.0).round() * 10.0;
        let thread = metric::size(thread).unwrap_or(&metric::SIZES[6]);
        let fittings = [
            Fitting::Thread,
            Fitting::MetalEye,
            Fitting::MetalEye,
            Fitting::PlasticEye,
            Fitting::BallSocket { stud: true },
            Fitting::BallSocket { stud: false },
            Fitting::Clevis,
        ];
        let bottom = *rng.choose(&fittings);
        let top = if rng.chance(0.6) { bottom } else { *rng.choose(&fittings) };
        let finish = match rng.below(10) {
            0..=5 => GasTube::Black,
            6..=7 => GasTube::Stainless,
            8 => GasTube::BlackNitrided,
            _ => GasTube::Silver,
        };
        Self { rod, tube, thread, stroke, force, fittings: (bottom, top), finish }
    }

    pub fn tube_length(&self) -> f32 {
        (self.stroke + 28.0 + self.tube) * MM
    }

    fn rod_length(&self) -> f32 {
        (self.stroke + 6.0) * MM
    }

    pub fn mount_points(&self) -> (Vec3, Vec3) {
        let (b, bx) = self.fittings.0.mount(self.thread);
        let (t, tx) = self.fittings.1.mount(self.thread);
        (Vec3::new(bx, -b, 0.0), Vec3::new(tx, self.tube_length() + self.rod_length() + t, 0.0))
    }

    pub fn extended_length(&self) -> f32 {
        let (a, b) = self.mount_points();
        b.y - a.y
    }
}

struct Finishes {
    steel: Material,
    plastic: Material,
    zinc: Material,
}

struct Slots {
    steel: usize,
    plastic: usize,
    zinc: usize,
}

impl Slots {
    fn on(part: &mut Part, link: usize, f: &Finishes) -> Self {
        Self {
            steel: part.material_on(link, f.steel.clone()),
            plastic: part.material_on(link, f.plastic.clone()),
            zinc: part.material_on(link, f.zinc.clone()),
        }
    }
}

fn fitting(part: &mut Part, finishes: &Finishes, kind: Fitting, size: &Metric, at: Affine3A, link: usize, rng: &mut Rng) {
    let slots = Slots::on(part, link, finishes);
    let d = size.d * MM;
    let mut hulls = Vec::new();
    let add = |part: &mut Part, slot: usize, shape: Shape| part.add(slot, &shape.transformed(at));
    let moved = |h: Hull| hull::transformed(&h, at);
    match kind {
        Fitting::Thread => {
            let length = (1.4 * size.d + 2.0) * MM;
            add(part, slots.steel, stud(size, length));
            hulls.push(moved(hull::cylinder(0.5 * d, 0.0, length)));
        }
        Fitting::MetalEye | Fitting::PlasticEye => {
            let plastic = kind == Fitting::PlasticEye;
            let hole = 0.5 * (size.d + 0.1) * MM;
            let r = hole + if plastic { 1.0 } else { 0.8 } * d;
            let thick = if plastic { 1.3 } else { 0.8 } * d * rng.range(&(0.9..1.1));
            let neck = if plastic { 1.4 * d } else { 0.6 * d };
            let center = neck + r;
            let slot = if plastic { slots.plastic } else { slots.zinc };
            let collar_r = if plastic { 0.75 * r } else { 0.6 * r };
            add(part, slot, cylinder(collar_r, -0.5 * MM, neck + 0.3 * r, 0.15 * collar_r, segments_for(collar_r)));
            let mut outline = vec![Vec2::new(r, 0.0)];
            outline.extend(crate::mesh::arc(Vec2::new(0.0, center), r, 0.0, PI, 32));
            outline.push(Vec2::new(-r, 0.0));
            let bore = circle_at(Vec2::new(0.0, center), hole, 32);
            add(part, slot, prism(&outline, &[bore], -0.5 * thick, 0.5 * thick, if plastic { 0.12 } else { 0.08 } * thick));
            let around = Affine3A::from_translation(Vec3::new(0.0, center, 0.0)) * Affine3A::from_rotation_x(FRAC_PI_2);
            hulls.extend(hull::ring(hole, r, -0.5 * thick, 0.5 * thick, 6).into_iter().map(|h| moved(hull::transformed(&h, around))));
            hulls.push(moved(hull::cuboid(Vec3::new(-r, 0.0, -0.5 * thick), Vec3::new(r, center - hole, 0.5 * thick))));
        }
        Fitting::BallSocket { stud: with_stud } => {
            let ball = Fitting::ball(size);
            let body_r = 1.45 * ball;
            let socket_y = 2.2 * ball + 0.6 * d;
            add(part, slots.plastic, cylinder(body_r * 0.9, -0.5 * MM, socket_y, 0.2 * body_r, segments_for(body_r)));
            let (half, open) = (1.1 * ball, 0.8 * ball);
            let center_offset = 0.15 * ball;
            let rim = Vec2::new(open, half);
            let c = Vec2::new(0.0, center_offset);
            let a_rim = (rim - c).to_angle();
            let mut profile = vec![Vec2::new(0.0, -half), Vec2::new(body_r, -half), Vec2::new(body_r, half), rim];
            let profile_corners = [Corner::Sharp, Corner::Fillet(0.3 * body_r), Corner::Fillet(0.15 * body_r), Corner::Fillet(0.05 * ball)];
            profile = rounded(&profile, &profile_corners, false);
            profile.extend(crate::mesh::arc(c, ball, a_rim, -FRAC_PI_2, 24));
            let to_x = Affine3A::from_translation(Vec3::new(0.0, socket_y, 0.0)) * Affine3A::from_rotation_z(-FRAC_PI_2);
            add(part, slots.plastic, revolve(&profile, segments_for(body_r) + 16).transformed(to_x));
            hulls.push(moved(hull::cylinder(body_r * 0.9, 0.0, socket_y)));
            hulls.push(moved(hull::transformed(&hull::cylinder(body_r, -half, half), to_x)));
            if with_stud {
                let ball_at = to_x * Affine3A::from_translation(Vec3::new(0.0, center_offset, 0.0));
                let stud_size = Metric::of(if ball < 6.0 * MM { 6.0 } else { 8.0 });
                let neck_r = 0.5 * open;
                let gap = 0.5 * ball;
                let collar_y = half - center_offset + gap;
                let s = stud_size.hex * MM;
                let rim_c = rim - c;
                let at_rim = rim_c.x.atan2(rim_c.y) - (neck_r / rim_c.length()).asin();
                let at_face = ((gap - 0.3 * MM) / (0.6 * s)).clamp(0.0, 1.0).asin();
                let tilt = at_rim.min(at_face) / std::f32::consts::SQRT_2;
                let center = at.transform_point3(ball_at.transform_point3(Vec3::ZERO));
                let lean = Joint::revolute("ball_lean", link, 0, at.transform_vector3(Vec3::Y), center, -tilt..tilt).held();
                let ball_link = part.joint("ball", lean);
                let swing = Joint::revolute("ball_swing", ball_link, 0, at.transform_vector3(Vec3::Z), center, -tilt..tilt).held();
                let stud_link = part.joint("ball_stud", swing);
                let ball_m = part.material_on(ball_link, finishes.zinc.clone());
                part.add(ball_m, &sphere(0.98 * ball, 32).transformed(at * ball_at));
                part.hull_on(ball_link, hull::transformed(&hull::cuboid(Vec3::splat(-0.6 * ball), Vec3::splat(0.6 * ball)), at * ball_at));
                let slots = Slots::on(part, stud_link, finishes);
                add(part, slots.zinc, cylinder(neck_r, 0.0, collar_y, 0.0, 24).transformed(ball_at));
                let k = 0.45 * stud_size.d * MM;
                let hex = densify(
                    &[
                        Vec2::new(0.0, collar_y),
                        Vec2::new(0.6 * s, collar_y),
                        Vec2::new(0.6 * s, collar_y + k),
                        Vec2::new(0.0, collar_y + k),
                    ],
                    0.05 * s,
                    false,
                );
                add(
                    part,
                    slots.zinc,
                    radial(hex.len(), 96, false, |theta, i| Vec2::new(hex[i].x.min(polygon_radius(6, 0.5 * s, 0.0, theta)), hex[i].y))
                        .transformed(ball_at),
                );
                let thread_at = ball_at * Affine3A::from_translation(Vec3::new(0.0, collar_y + k, 0.0));
                let length = 1.5 * stud_size.d * MM;
                add(part, slots.zinc, stud(stud_size, length).transformed(thread_at));
                part.hull_on(stud_link, moved(hull::transformed(&hull::cylinder(0.6 * s, collar_y, collar_y + k), ball_at)));
                part.hull_on(stud_link, moved(hull::transformed(&hull::cylinder(0.5 * stud_size.d * MM, 0.0, length), thread_at)));
            }
        }
        Fitting::Clevis => {
            let hole = 0.5 * (size.d + 0.1) * MM;
            let r = hole + 0.75 * d;
            let gap = 0.5 * (size.d + 0.2) * MM * 2.0;
            let thick = 0.5 * d;
            let base = 1.0 * d;
            let center = base + 1.4 * r;
            add(
                part,
                slots.zinc,
                crate::mesh::cuboid(Vec3::new(-r, -0.5 * MM, -(0.5 * gap + thick)), Vec3::new(r, base, 0.5 * gap + thick)),
            );
            let mut outline = vec![Vec2::new(r, base - 0.5 * MM)];
            outline.extend(crate::mesh::arc(Vec2::new(0.0, center), r, 0.0, PI, 24));
            outline.push(Vec2::new(-r, base - 0.5 * MM));
            let bore: Vec<Vec2> = circle_at(Vec2::new(0.0, center), hole, 24);
            for z in [0.5 * gap, -0.5 * gap - thick] {
                add(part, slots.zinc, prism(&outline, std::slice::from_ref(&bore), z, z + thick, 0.1 * thick));
                hulls.push(moved(hull::cuboid(Vec3::new(-r, 0.0, z), Vec3::new(r, center + r, z + thick))));
            }
            let pin_r = 0.97 * hole;
            let reach = 0.5 * gap + thick + 1.2 * MM;
            let pin = revolve(
                &rounded(
                    &[
                        Vec2::new(0.0, -reach - 1.2 * MM),
                        Vec2::new(1.5 * pin_r, -reach - 1.2 * MM),
                        Vec2::new(1.5 * pin_r, -reach),
                        Vec2::new(pin_r, -reach),
                        Vec2::new(pin_r, reach),
                        Vec2::new(0.0, reach),
                    ],
                    &[Corner::Sharp, Corner::Chamfer(0.3 * MM), Corner::Sharp, Corner::Sharp, Corner::Chamfer(0.3 * MM)],
                    false,
                ),
                32,
            );
            let pin_at = Affine3A::from_translation(Vec3::new(0.0, center, 0.0)) * Affine3A::from_rotation_x(FRAC_PI_2);
            add(part, slots.steel, pin.transformed(pin_at));
            hulls.push(moved(hull::cuboid(Vec3::new(-r, 0.0, -0.5 * gap - thick), Vec3::new(r, base, 0.5 * gap + thick))));
        }
    }
    for h in hulls {
        part.hull_on(link, h);
    }
}

pub(super) fn gas_spring(rng: &mut Rng) -> Part {
    GasSpring::sample(rng).build(rng)
}

impl GasSpring {
    pub fn build(&self, rng: &mut Rng) -> Part {
        let (rod, tube, stroke, force, size) = (self.rod, self.tube, self.stroke, self.force, self.thread);
        let (bottom, top) = self.fittings;
        let (tube_name, tube_material) = match self.finish {
            GasTube::Black => {
                let black = Vec3::splat(rng.range(&(0.015..0.04)));
                ("black", finish::paint(rng, black))
            }
            GasTube::Stainless => ("stainless", finish::stainless(rng, Grain::U)),
            GasTube::BlackNitrided => ("black nitrided", finish::black_oxide(rng)),
            GasTube::Silver => ("silver", finish::paint(rng, Vec3::splat(0.5))),
        };
        let ends = if top == bottom { format!("{} both ends", top.name()) } else { format!("{} / {}", bottom.name(), top.name()) };
        let mut part =
            Part::new("gas_spring", format!("Gas spring {}/{}, stroke {}, {} N, {ends}, tube {tube_name}", rod, tube, stroke, force));
        let tube_slot = part.material(tube_material);
        let rod_link = part.joint("rod", Joint::prismatic("stroke", 0, 0, Vec3::Y, -stroke * MM..0.0).spread(0.1).held());
        let chrome = part.material_on(rod_link, finish::chrome(rng));
        let seal = part.material(Material::plastic(Vec3::splat(0.02), 0.5));
        let finishes = Finishes {
            steel: finish::zinc_plated(rng),
            plastic: Material::plastic(Vec3::splat(rng.range(&(0.015..0.035))), rng.range(&(0.3..0.5))),
            zinc: finish::zinc_plated(rng),
        };

        let (rr, rt) = (0.5 * rod * MM, 0.5 * tube * MM);
        let (lt, lr) = (self.tube_length(), self.rod_length());
        let groove = rng.range(&(7.0..12.0)) * MM;
        let wall = (0.06 * rt).max(0.8 * MM);
        let profile = rounded(
            &[
                Vec2::new(0.0, 0.0),
                Vec2::new(rt, 0.0),
                Vec2::new(rt, lt - groove - 1.2 * MM),
                Vec2::new(rt - 0.6 * MM, lt - groove),
                Vec2::new(rt, lt - groove + 1.2 * MM),
                Vec2::new(rt, lt - 0.8 * MM),
                Vec2::new(rt - wall, lt),
                Vec2::new(rr + 1.2 * MM, lt),
                Vec2::new(rr + 1.2 * MM, lt - 1.5 * MM),
                Vec2::new(0.0, lt - 1.5 * MM),
            ],
            &[
                Corner::Sharp,
                Corner::Fillet(0.25 * rt),
                Corner::Fillet(0.8 * MM),
                Corner::Fillet(0.4 * MM),
                Corner::Fillet(0.8 * MM),
                Corner::Fillet(0.8 * wall),
                Corner::Fillet(0.5 * wall),
                Corner::Fillet(0.2 * MM),
            ],
            false,
        );
        part.add(tube_slot, &revolve(&profile, segments_for(rt) + 16));
        part.add(seal, &crate::mesh::tube(rr - 0.05 * MM, rr + 1.25 * MM, lt - 1.8 * MM, lt + 0.6 * MM, 0.2 * MM, segments_for(rr) + 16));
        part.add(chrome, &cylinder(rr, lt - 2.0 * MM, lt + lr, 0.4 * MM, segments_for(rr) + 16));

        part.hulls([hull::cylinder(rt, 0.0, lt), hull::cylinder(rr + 1.25 * MM, lt, lt + 0.6 * MM)]);
        part.hull_on(rod_link, hull::cylinder(rr, lt - 2.0 * MM, lt + lr));
        let down = Affine3A::from_rotation_x(PI);
        fitting(&mut part, &finishes, bottom, size, down, 0, rng);
        let top_link = if top != Fitting::Thread && bottom != Fitting::Thread {
            part.joint("rod_end", Joint::revolute("rod_turn", rod_link, 0, Vec3::Y, Vec3::ZERO, -PI..PI).held())
        } else {
            rod_link
        };
        fitting(&mut part, &finishes, top, size, Affine3A::from_translation(Vec3::new(0.0, lt + lr, 0.0)), top_link, rng);
        let round = |f: Fitting| f == Fitting::Thread;
        let flat = |f: Fitting| matches!(f, Fitting::Thread | Fitting::MetalEye | Fitting::PlasticEye);
        part.symmetry(if round(top) && round(bottom) {
            Symmetry::revolution(Vec3::Y)
        } else if flat(top) && flat(bottom) {
            Symmetry::cyclic(Vec3::Y, 2)
        } else {
            Symmetry::none()
        });
        part
    }
}

pub(super) fn spring_plunger(rng: &mut Rng) -> Part {
    SpringPlunger::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PlungerDrive {
    HexSocket,
    Slot,
    HexCollar,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PlungerNose {
    Ball,
    Pin,
    PomPin,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PlungerFinish {
    BlackOxide,
    Zinc,
    Stainless,
}

#[derive(Clone, Debug)]
pub struct SpringPlunger {
    pub size: &'static Metric,
    pub length: f32,
    pub drive: PlungerDrive,
    pub nose: PlungerNose,
    pub finish: PlungerFinish,
}

impl SpringPlunger {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = metric::sample_size(rng, 3.0, 20.0);
        Self::with(size, None, rng)
    }

    pub fn new(d: f32, length: f32, rng: &mut Rng) -> Option<Self> {
        metric::size(d).filter(|s| (3.0..=20.0).contains(&s.d)).map(|size| Self::with(size, Some(length), rng))
    }

    fn with(size: &'static Metric, length: Option<f32>, rng: &mut Rng) -> Self {
        let style = rng.below(10);
        let collar = style >= 8;
        let slot_drive = !collar && size.d <= 8.0 && style >= 6;
        let ball = !collar && rng.chance(0.65) || collar && rng.chance(0.3);
        let drawn = (size.d * rng.range(&(1.6..2.6))).round().max(5.0);
        let finish = match rng.below(10) {
            0..=3 => PlungerFinish::BlackOxide,
            4..=5 => PlungerFinish::Zinc,
            _ => PlungerFinish::Stainless,
        };
        let nose = if ball {
            PlungerNose::Ball
        } else if rng.chance(0.25) {
            PlungerNose::PomPin
        } else {
            PlungerNose::Pin
        };
        let drive = if collar {
            PlungerDrive::HexCollar
        } else if slot_drive {
            PlungerDrive::Slot
        } else {
            PlungerDrive::HexSocket
        };
        Self { size, length: length.unwrap_or(drawn), drive, nose, finish }
    }

    pub fn thread_length(&self) -> f32 {
        let collar = if self.drive == PlungerDrive::HexCollar { (0.55 * self.size.d).max(2.5) } else { 0.0 };
        (self.length - collar) * MM
    }

    pub fn nose_reach(&self) -> f32 {
        let d = self.size.d;
        if self.nose == PlungerNose::Ball { 0.6 * 0.5 * (0.55 * d).round().max(1.5) * MM } else { (0.35 * d).max(1.5) * MM }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let size = self.size;
        let collar = self.drive == PlungerDrive::HexCollar;
        let slot_drive = self.drive == PlungerDrive::Slot;
        let ball = self.nose == PlungerNose::Ball;
        let length = self.length;
        let (finish_name, body_material) = match self.finish {
            PlungerFinish::BlackOxide => ("steel black oxide", finish::black_oxide(rng)),
            PlungerFinish::Zinc => ("steel zinc plated", finish::zinc_plated(rng)),
            PlungerFinish::Stainless => ("stainless", finish::stainless(rng, Grain::None)),
        };
        let pin_name = match self.nose {
            PlungerNose::Ball => "ball",
            PlungerNose::PomPin => "POM pin",
            PlungerNose::Pin => "pin",
        };
        let what = if ball { "Ball plunger" } else { "Spring plunger" };
        let drive = if collar {
            "hex collar"
        } else if slot_drive {
            "slot"
        } else {
            "hex socket"
        };
        let mut part = Part::new("spring_plunger", format!("{what} {}×{}, {drive}, {finish_name}, {pin_name}", size.name(), length));
        let body = part.material(body_material);
        let nose_finish = match pin_name {
            "POM pin" => Material::plastic(*rng.choose(&[Vec3::new(0.82, 0.81, 0.77), Vec3::splat(0.02)]), 0.35),
            _ => finish::ground_steel(rng, Grain::None),
        };

        let (d, p) = (size.d * MM, size.pitch * MM);
        let l = length * MM;
        let minor = metric::external_minor(d, p);
        let tip_r = minor - 0.1 * p;
        let hex_s = 0.85 * size.hex * MM;
        let collar_h = if collar { (0.55 * size.d).max(2.5) * MM } else { 0.0 };
        let thread_top = l - collar_h;
        let shaped = |r: f32, y: f32| {
            let front = r.min(tip_r + y);
            if collar { front } else { front.min(tip_r + (thread_top - y)) }
        };
        part.add(body, &metric::external_thread(d, p, 0.0, thread_top, shaped));
        let segments = 96;
        let key = (0.5 * size.d).max(1.5) * MM;
        if collar {
            let corner = hex_s / 3f32.sqrt() * 1.05;
            let profile = densify(
                &[
                    Vec2::new(tip_r, thread_top),
                    Vec2::new(corner, thread_top),
                    Vec2::new(corner, l - 0.2 * collar_h),
                    Vec2::new(0.45 * hex_s, l),
                    Vec2::new(0.0, l),
                ],
                0.05 * hex_s,
                false,
            );
            part.add(
                body,
                &radial(profile.len(), segments, false, |theta, i| {
                    Vec2::new(profile[i].x.min(polygon_radius(6, 0.5 * hex_s, 0.0, theta)), profile[i].y)
                }),
            );
            part.hull(hull::cylinder(corner, thread_top, l));
        } else {
            let depth = if slot_drive { 0.35 * size.d * MM } else { 0.6 * size.d * MM };
            let width = (0.16 * size.d + 0.3) * MM;
            let recess = move |theta: f32| {
                if slot_drive {
                    (0.5 * width / theta.sin().abs().max(1e-3)).min(0.97 * tip_r)
                } else {
                    polygon_radius(6, 0.5 * key, 0.0, theta).min(0.97 * tip_r)
                }
            };
            let cone = if slot_drive { 0.0 } else { 0.3 * key };
            part.add(
                body,
                &radial(4, segments, false, |theta, i| match i {
                    0 => Vec2::new(tip_r, l),
                    1 => Vec2::new(recess(theta), l),
                    2 => Vec2::new(recess(theta), l - depth),
                    _ => Vec2::new(0.0, l - depth - cone),
                }),
            );
        }
        let ball_r = 0.5 * (0.55 * size.d).round().max(1.5) * MM;
        let (hole, nose_shape, nose_hull, travel) = if ball {
            let lip = 0.86 * ball_r;
            let center = ball_r - 0.6 * ball_r;
            let shape = sphere(ball_r, 32).transformed(Affine3A::from_translation(Vec3::new(0.0, center, 0.0)));
            (lip, shape, hull::frustum(0.5 * ball_r, -0.6 * ball_r, 0.92 * ball_r, 0.0), 0.5 * ball_r)
        } else {
            let pin_r = 0.5 * (0.5 * size.d).round().max(1.5) * MM;
            let out = (0.35 * size.d).max(1.5) * MM;
            let pin = revolve(
                &rounded(
                    &[Vec2::new(0.0, -out), Vec2::new(pin_r, -out), Vec2::new(pin_r, 0.25 * l), Vec2::new(0.0, 0.25 * l)],
                    &[Corner::Sharp, Corner::Fillet(0.4 * pin_r), Corner::Sharp],
                    false,
                ),
                segments_for(pin_r),
            );
            (pin_r * 1.04, pin, hull::cylinder(pin_r, -out, 0.0), 0.8 * out)
        };
        part.add(body, &metric::annulus(hole, tip_r, 0.0, false, segments));
        part.add(body, &revolve(&[Vec2::new(hole, 0.0), Vec2::new(hole, 0.3 * l), Vec2::new(0.0, 0.3 * l)], segments).flipped());
        let nose_link =
            part.joint(if ball { "ball" } else { "pin" }, Joint::prismatic("push", 0, 0, Vec3::Y, 0.0..travel).spread(0.1).held());
        let nose = part.material_on(nose_link, nose_finish);
        part.add(nose, &nose_shape);
        part.hull(hull::cylinder(0.5 * d, 0.0, thread_top));
        part.hull_on(nose_link, nose_hull);
        part.symmetry(if slot_drive { Symmetry::cyclic(Vec3::Y, 2) } else { Symmetry::cyclic(Vec3::Y, 6) });
        part
    }
}
