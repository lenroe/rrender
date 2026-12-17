use std::f32::consts::{FRAC_PI_2, PI};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::{MM, on_plane};
use crate::families::handling::shapes::{hex_prism, stud, thread_travel};
use crate::families::molded::split_by;
use crate::finish::{self, Grain};
use crate::mesh::{Corner, Shape, revolve, rounded, segments_for};
use crate::metric::{self, Metric, decimal};
use crate::sdf::{Axis, Mesher, Sdf, Sdf2};
use crate::{Part, hull};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RestHead {
    Flat,
    Spherical,
    Serrated,
}

#[derive(Clone, Copy, Debug)]
pub struct RestButton {
    pub head: RestHead,
    pub diameter: f32,
    pub height: f32,
    pub thread: Option<f32>,
}

impl RestButton {
    pub fn sample(rng: &mut Rng) -> Self {
        let diameter = *rng.choose(&[10.0f32, 12.0, 16.0, 20.0, 25.0, 32.0]);
        let head = rng.weighted(&[(RestHead::Flat, 3.0), (RestHead::Spherical, 2.0), (RestHead::Serrated, 1.5)]);
        let thread = rng.chance(0.4).then(|| metric::SIZES.iter().map(|s| s.d).filter(|&d| d <= 0.5 * diameter).fold(4.0, f32::max));
        Self { head, diameter, height: (diameter * rng.range(&(0.4..0.7))).round().max(5.0), thread }
    }

    pub fn shank(&self) -> (f32, f32) {
        let d = self.thread.unwrap_or((0.5 * self.diameter).round());
        (d, (1.6 * d).max(8.0).round())
    }

    pub fn top(&self) -> f32 {
        self.height * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let r = 0.5 * self.diameter * MM;
        let tooth = (0.12 * r).clamp(1.0 * MM, 2.0 * MM);
        let h = if self.head == RestHead::Serrated { self.top() - 0.4 * tooth } else { self.top() };
        let (sd, sl) = self.shank();
        let (rs, ls) = (0.5 * sd * MM, sl * MM);
        let c = 0.06 * r;
        let crown = if self.head == RestHead::Spherical { 0.3 * r } else { 0.0 };
        let mut pts = vec![Vec2::new(0.0, -ls)];
        if self.thread.is_none() {
            pts.extend([Vec2::new(rs - 0.3 * MM, -ls), Vec2::new(rs, -ls + 0.4 * MM), Vec2::new(rs, 0.0)]);
        } else {
            pts.push(Vec2::new(0.6 * rs, 0.0));
        }
        pts.extend([Vec2::new(r, 0.0), Vec2::new(r, h - crown)]);
        if crown > 0.0 {
            let radius = (r * r + crown * crown) / (2.0 * crown);
            for k in 1..=10 {
                let x = r * (1.0 - k as f32 / 10.0);
                pts.push(Vec2::new(x, h - radius + (radius * radius - x * x).sqrt()));
            }
        } else {
            pts.push(Vec2::new(0.0, h));
        }
        let mut corners = vec![Corner::Sharp; pts.len()];
        let rim = if self.thread.is_none() { 5 } else { 3 };
        corners[rim] = Corner::Chamfer(c);
        if crown == 0.0 {
            corners[rim + 1] = Corner::Chamfer(c);
        } else {
            corners[rim + 1] = Corner::Fillet(1.5 * c);
        }
        let profile = rounded(&pts, &corners, false);
        let (name, material) = if rng.chance(0.6) {
            ("hardened, ground", finish::ground_steel(rng, Grain::U))
        } else {
            ("black oxide", finish::black_oxide(rng))
        };
        let head = match self.head {
            RestHead::Flat => "flat",
            RestHead::Spherical => "spherical",
            RestHead::Serrated => "serrated",
        };
        let shank = match self.thread {
            Some(d) => Metric::of(d).name().to_string(),
            None => format!("press fit Ø{} m6", decimal(sd, 2)),
        };
        let mut part = Part::new(
            "rest_button",
            format!("Rest button Ø{}×{}, {head} head, {shank}, {name}", decimal(self.diameter, 2), decimal(self.height, 2)),
        );
        let steel = part.material(material);
        let mut body = revolve(&profile, segments_for(r).max(48));
        if self.thread.is_some() {
            let s = 0.82 * r;
            body = body.deform(|p| if p.y < 0.6 * h { Vec3::new(p.x.clamp(-s, s), p.y, p.z) } else { p });
            let m = Metric::of(sd);
            part.add(steel, &stud(m.d * MM, m.pitch * MM, ls, 0.5 * MM));
        }
        part.add(steel, &body);
        if self.head == RestHead::Serrated {
            part.add(steel, &serrated_disc(r - 1.5 * c, h, tooth));
        }
        part.hull(hull::cylinder(r, 0.0, self.top()));
        part.hull(hull::cylinder(rs, -ls, 0.0));
        part.symmetry(match (self.head, self.thread) {
            (RestHead::Serrated, _) | (_, Some(_)) => Symmetry::cyclic(Vec3::Y, 2),
            _ => Symmetry::revolution(Vec3::Y),
        });
        part
    }
}

fn serrated_disc(radius: f32, y: f32, pitch: f32) -> Shape {
    let mut s = Shape::new();
    let n = (radius / pitch) as i32 + 1;
    for i in -n..n {
        for j in -n..n {
            let (x, z) = (i as f32 * pitch, j as f32 * pitch);
            let corners = [Vec2::new(x, z), Vec2::new(x + pitch, z), Vec2::new(x + pitch, z + pitch), Vec2::new(x, z + pitch)];
            if corners.iter().any(|c| c.length() > radius) {
                continue;
            }
            let apex = s.vertex(Vec3::new(x + 0.5 * pitch, y + 0.4 * pitch, z + 0.5 * pitch), Vec2::new(x, z));
            let ids: Vec<u32> = corners.iter().map(|c| s.vertex(Vec3::new(c.x, y - 0.05 * MM, c.y), *c)).collect();
            for k in 0..4 {
                s.triangle(apex, ids[k], ids[(k + 1) % 4]);
            }
        }
    }
    s
}

#[derive(Clone, Copy, Debug)]
pub struct VBlock {
    pub locator: bool,
    pub length: f32,
    pub width: f32,
    pub height: f32,
    pub vee: f32,
}

impl VBlock {
    pub fn sample(rng: &mut Rng) -> Self {
        let locator = rng.chance(0.5);
        let width = *rng.choose(&[40.0f32, 50.0, 63.0, 80.0, 100.0]);
        Self {
            locator,
            length: (width * rng.range(&(0.6..1.2))).round(),
            width,
            height: (width * if locator { rng.range(&(0.45..0.6)) } else { rng.range(&(0.7..0.9)) }).round(),
            vee: (width * if locator { rng.range(&(0.4..0.5)) } else { rng.range(&(0.55..0.7)) }).round(),
        }
    }

    pub fn apex(&self) -> f32 {
        (self.height - 0.5 * self.vee - 2.0) * MM
    }

    pub fn axis_height(&self, d: f32) -> f32 {
        self.apex() + 0.5 * d * std::f32::consts::SQRT_2
    }

    pub fn fastening(&self) -> (f32, [Vec2; 2], f32, [Vec2; 2], f32) {
        let screw = if self.width <= 40.0 {
            5.0
        } else if self.width <= 63.0 {
            6.0
        } else {
            8.0
        };
        let x = 0.25 * (self.vee + self.width) * MM;
        let z = 0.25 * self.length * MM;
        let h = self.height * MM;
        (screw, [Vec2::new(-x, -z), Vec2::new(x, z)], screw, [Vec2::new(x, -z), Vec2::new(-x, z)], 0.4 * h)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (l, w, h) = (self.length * MM, self.width * MM, self.height * MM);
        let half_vee = 0.5 * self.vee * MM;
        let apex = self.apex();
        let edge = 0.6 * MM;
        let section = Sdf2::rect(Vec2::new(0.0, 0.5 * h), Vec2::new(w, h), edge)
            .subtract(Sdf2::polygon(&[
                Vec2::new(0.0, apex),
                Vec2::new(half_vee + 2.0 * MM + 5.0 * MM, h + 5.0 * MM),
                Vec2::new(-half_vee - 7.0 * MM, h + 5.0 * MM),
            ]))
            .subtract(Sdf2::circle(Vec2::new(0.0, apex), 1.2 * MM));
        let section = if self.locator {
            section
        } else {
            let bottom_vee = 0.35 * half_vee;
            section
                .subtract(Sdf2::polygon(&[
                    Vec2::new(0.0, bottom_vee),
                    Vec2::new(bottom_vee + 3.0 * MM, -3.0 * MM),
                    Vec2::new(-bottom_vee - 3.0 * MM, -3.0 * MM),
                ]))
                .subtract(Sdf2::rect(Vec2::new(0.5 * w, 0.45 * h), Vec2::new(0.12 * w, 0.12 * h), 0.3 * MM))
                .subtract(Sdf2::rect(Vec2::new(-0.5 * w, 0.45 * h), Vec2::new(0.12 * w, 0.12 * h), 0.3 * MM))
        };
        let mut solid = Sdf::extrude(section.offset(-edge), Axis::Z, -0.5 * l + edge, 0.5 * l - edge).offset(edge);
        if self.locator {
            let (screw, at, dowel, pins, seat) = self.fastening();
            let m = Metric::of(screw);
            let (cb_d, _) = m.counterbore();
            let mut cuts = vec![];
            for p in at {
                cuts.push(Sdf::cylinder(
                    Vec3::new(p.x, -MM, p.y),
                    Vec3::new(p.x, h + 1.0 * MM, p.y),
                    0.5 * m.clearance_hole(metric::Fit::Medium),
                ));
                cuts.push(Sdf::cylinder(Vec3::new(p.x, seat, p.y), Vec3::new(p.x, h + 1.0 * MM, p.y), 0.5 * cb_d + 0.3 * MM));
            }
            for p in pins {
                cuts.push(Sdf::cylinder(Vec3::new(p.x, -MM, p.y), Vec3::new(p.x, h + 1.0 * MM, p.y), 0.5 * dowel * MM));
            }
            solid = solid - Sdf::union_all(cuts);
        }
        let shape = Mesher { cell: (w / 110.0).clamp(0.4 * MM, 0.75 * MM), tolerance: 0.12 }.mesh(&solid);
        let (name, material, plain) = if self.locator {
            ("C45, black oxide", finish::black_oxide(rng), finish::black_oxide(rng))
        } else if rng.chance(0.5) {
            ("hardened, ground", finish::ground_steel(rng, Grain::U), finish::ground_steel(rng, Grain::U))
        } else {
            let color = finish::machine_color(rng);
            ("cast iron, ground", finish::machined_cast_iron(rng, Grain::U), finish::paint(rng, color))
        };
        let what = if self.locator { "Vee locator" } else { "Precision vee block" };
        let mut part = Part::new(
            "v_block",
            format!(
                "{what} {}×{}×{}, 90° vee {}, {name}",
                decimal(self.width, 2),
                decimal(self.length, 2),
                decimal(self.height, 2),
                decimal(self.vee, 2)
            ),
        );
        let ground = part.material(material);
        let other = part.material(plain);
        let faces = split_by(&shape, |c, n| {
            let in_vee = c.y > apex - 0.5 * MM && c.x.abs() < half_vee + 2.5 * MM && n.y > 0.5;
            in_vee
                || on_plane(c, n, Vec3::NEG_Y, 0.0)
                || on_plane(c, n, Vec3::Y, h)
                || on_plane(c, n, Vec3::Z, 0.5 * l)
                || on_plane(c, n, Vec3::NEG_Z, 0.5 * l)
        });
        part.add(other, &faces.0);
        part.add(ground, &faces.1);
        let hw = 0.5 * w;
        part.hull(hull::cuboid(Vec3::new(-hw, 0.0, -0.5 * l), Vec3::new(hw, apex, 0.5 * l)));
        for s in [-1.0f32, 1.0] {
            part.hull(
                [-0.5 * l, 0.5 * l]
                    .into_iter()
                    .flat_map(|z| {
                        [
                            Vec3::new(s * hw, apex, z),
                            Vec3::new(s * hw, h, z),
                            Vec3::new(s * (half_vee + 2.0 * MM), h, z),
                            Vec3::new(s * 2.0 * MM, apex, z),
                        ]
                    })
                    .collect(),
            );
        }
        part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
        part
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LocatorForm {
    Stop,
    Angle,
    Adjustable,
}

#[derive(Clone, Copy, Debug)]
pub struct LocatingBlock {
    pub form: LocatorForm,
    pub width: f32,
    pub height: f32,
    pub depth: f32,
    pub screw: f32,
}

impl LocatingBlock {
    pub fn sample(rng: &mut Rng) -> Self {
        let form = rng.weighted(&[(LocatorForm::Stop, 2.0), (LocatorForm::Angle, 2.0), (LocatorForm::Adjustable, 1.5)]);
        let width = *rng.choose(&[30.0f32, 40.0, 50.0, 60.0]);
        Self {
            form,
            width,
            height: (width * rng.range(&(0.6..1.1))).round(),
            depth: (width * if form == LocatorForm::Stop { rng.range(&(0.8..1.1)) } else { rng.range(&(0.9..1.3)) }).round(),
            screw: if width <= 40.0 { 5.0 } else { 6.0 },
        }
    }

    fn upright(&self) -> f32 {
        if self.form == LocatorForm::Stop { self.depth * MM } else { (0.3 * self.width).max(10.0) * MM }
    }

    pub fn base_height(&self) -> f32 {
        self.base()
    }

    fn base(&self) -> f32 {
        if self.form == LocatorForm::Stop { self.height * MM } else { (0.3 * self.width).max(10.0) * MM }
    }

    pub fn fastening(&self) -> (f32, [Vec2; 2], f32, [Vec2; 2]) {
        let (w, d) = (self.width * MM, self.depth * MM);
        let x = if self.form == LocatorForm::Stop { -0.5 * d } else { -0.5 * (d + self.upright()) };
        let (_, cb_h) = Metric::of(self.screw).counterbore();
        let seat = (self.base() - cb_h).max(0.4 * self.base());
        let along = if self.form == LocatorForm::Stop { 0.3 * d } else { 0.3 * (d - self.upright()) };
        (self.screw, [Vec2::new(x, -0.3 * w), Vec2::new(x, 0.3 * w)], seat, [Vec2::new(x - along, 0.0), Vec2::new(x + along, 0.0)])
    }

    pub fn adjusting_screw(&self) -> Option<(f32, f32)> {
        (self.form == LocatorForm::Adjustable).then_some((if self.width <= 40.0 { 8.0 } else { 10.0 }, 0.4 * self.width * MM))
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (w, h, d) = (self.width * MM, self.height * MM, self.depth * MM);
        let (up, base) = (self.upright(), self.base());
        let edge = 0.6 * MM;
        let outline = if self.form == LocatorForm::Stop {
            Sdf2::rect(Vec2::new(-0.5 * d, 0.5 * h), Vec2::new(d, h), edge)
        } else {
            Sdf2::rect(Vec2::new(-0.5 * d, 0.5 * base), Vec2::new(d, base), edge).union(Sdf2::rect(
                Vec2::new(-0.5 * up, 0.5 * h),
                Vec2::new(up, h),
                edge,
            ))
        };
        let mut solid = Sdf::extrude(outline.offset(-edge), Axis::Z, -0.5 * w + edge, 0.5 * w - edge).offset(edge);
        if self.form != LocatorForm::Stop {
            solid = solid.smooth_union(
                Sdf::cuboid(Vec3::new(-up, base - 0.1 * MM, -0.5 * w + edge), Vec3::new(-up + 0.1 * MM, base, 0.5 * w - edge)),
                0.15 * base,
            );
        }
        let (screw, at, seat, pins) = self.fastening();
        let m = Metric::of(screw);
        let (cb_d, _) = m.counterbore();
        let mut cuts = vec![];
        for p in at {
            cuts.push(Sdf::cylinder(
                Vec3::new(p.x, -MM, p.y),
                Vec3::new(p.x, h + 1.0 * MM, p.y),
                0.5 * m.clearance_hole(metric::Fit::Medium),
            ));
            cuts.push(Sdf::cylinder(Vec3::new(p.x, seat, p.y), Vec3::new(p.x, h + 1.0 * MM, p.y), 0.5 * cb_d + 0.3 * MM));
        }
        for p in pins {
            cuts.push(Sdf::cylinder(Vec3::new(p.x, -MM, p.y), Vec3::new(p.x, base + 1.0 * MM, p.y), 0.5 * screw * MM));
        }
        let mut threads = vec![];
        let adjust = self.adjusting_screw();
        let screw_y = 0.6 * h.max(base + 0.5 * (h - base));
        if let Some((sd, _)) = adjust {
            let sm = Metric::of(sd);
            cuts.push(Sdf::cylinder(Vec3::new(-up - 1.0 * MM, screw_y, 0.0), Vec3::new(1.0 * MM, screw_y, 0.0), 0.5 * sm.d * MM));
            threads.push(
                metric::thread_insert(sm.d * MM, sm.pitch * MM, 0.3 * MM, up - 0.3 * MM, 0.5 * MM)
                    .transformed(Affine3A::from_translation(Vec3::new(-up, screw_y, 0.0)) * Affine3A::from_rotation_z(-FRAC_PI_2)),
            );
        }
        solid = solid - Sdf::union_all(cuts);
        let shape = Mesher { cell: (w / 110.0).clamp(0.3 * MM, 0.55 * MM), tolerance: 0.12 }.mesh(&solid);
        let (name, material) = if rng.chance(0.6) {
            ("C45, black oxide", finish::black_oxide(rng))
        } else {
            ("16MnCr5, case hardened, ground", finish::ground_steel(rng, Grain::V))
        };
        let form = match self.form {
            LocatorForm::Stop => "stop block",
            LocatorForm::Angle => "angle stop",
            LocatorForm::Adjustable => "adjustable angle stop",
        };
        let mut part = Part::new(
            "locating_block",
            format!(
                "Locating {form} {}×{}×{}, {} screws, {name}",
                decimal(self.width, 2),
                decimal(self.height, 2),
                decimal(self.depth, 2),
                m.name()
            ),
        );
        let steel = part.material(material);
        let ground = part.material(finish::ground_steel(rng, Grain::V));
        let faces = split_by(&shape, |c, n| on_plane(c, n, Vec3::X, 0.0) || on_plane(c, n, Vec3::NEG_Y, 0.0));
        part.add(steel, &faces.0);
        part.add(ground, &faces.1);
        for t in &threads {
            part.add(steel, t);
        }
        part.hull(hull::cuboid(Vec3::new(-d, 0.0, -0.5 * w), Vec3::new(0.0, base, 0.5 * w)));
        if self.form != LocatorForm::Stop {
            part.hull(hull::cuboid(Vec3::new(-up, base, -0.5 * w), Vec3::new(0.0, h, 0.5 * w)));
        }
        if let Some((sd, tip)) = adjust {
            let sm = Metric::of(sd);
            let (dm, p) = (sm.d * MM, sm.pitch * MM);
            let travel = 0.6 * tip;
            let axis = Affine3A::from_translation(Vec3::new(0.0, screw_y, 0.0)) * Affine3A::from_rotation_z(-FRAC_PI_2);
            let nut_h = sm.thin_nut * MM;
            let head_x = -up - nut_h - 0.3 * tip - 1.0 * MM;
            part.add(
                steel,
                &hex_prism(sm.hex * MM, nut_h, 0.5 * dm, true, true)
                    .transformed(Affine3A::from_translation(Vec3::new(-up - nut_h, screw_y, 0.0)) * Affine3A::from_rotation_z(-FRAC_PI_2)),
            );
            part.hull(hull::transformed(
                &hull::cylinder(sm.hex * MM / 3f32.sqrt(), 0.0, nut_h),
                Affine3A::from_translation(Vec3::new(-up - nut_h, screw_y, 0.0)) * Affine3A::from_rotation_z(-FRAC_PI_2),
            ));
            let link = part.joint("screw", thread_travel("screw", 0, Vec3::X, Vec3::new(0.0, screw_y, 0.0), p, -travel..0.0));
            let bolt = part.material_on(link, finish::zinc_plated(rng));
            let length = tip - head_x;
            part.add(
                bolt,
                &stud(dm, p, length, 0.0)
                    .transformed(axis * Affine3A::from_translation(Vec3::new(0.0, head_x, 0.0)) * Affine3A::from_rotation_x(PI)),
            );
            part.add(
                bolt,
                &hex_prism(sm.hex * MM, sm.hex_head * MM, 0.0, true, true)
                    .transformed(axis * Affine3A::from_translation(Vec3::new(0.0, head_x - sm.hex_head * MM, 0.0))),
            );
            part.hull_on(link, hull::transformed(&hull::cylinder(0.5 * dm, head_x, tip), axis));
            part.hull_on(link, hull::transformed(&hull::cylinder(sm.hex * MM / 3f32.sqrt(), head_x - sm.hex_head * MM, head_x), axis));
        }
        part
    }
}

pub fn rest_button(rng: &mut Rng) -> Part {
    RestButton::sample(rng).build(rng)
}

pub fn v_block(rng: &mut Rng) -> Part {
    VBlock::sample(rng).build(rng)
}

pub fn locating_block(rng: &mut Rng) -> Part {
    LocatingBlock::sample(rng).build(rng)
}
