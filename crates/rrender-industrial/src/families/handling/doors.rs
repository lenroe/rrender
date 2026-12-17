use std::f32::consts::{FRAC_PI_2, PI, TAU};

use glam::{Affine3A, Vec2, Vec3, Vec3A};
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::shapes::{ChamferedHole, Finish, grip_plastic, hex_prism, plate, thread_travel};
use crate::finish::{self, Grain};
use crate::mesh::{Corner, LAY_FLAT, Shape, circle, revolve, rounded, rounded_rect, segments_for, sweep, tube};
use crate::metric::{self, MM};
use crate::{Joint, Part, hull};

fn frame(x: Vec3, y: Vec3, z: Vec3, at: Vec3) -> Affine3A {
    Affine3A::from_cols(Vec3A::from(x), Vec3A::from(y), Vec3A::from(z), Vec3A::from(at))
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum HingeForm {
    Butt,
    Block,
    Profile,
}

#[derive(Clone, Debug)]
pub struct Hinge {
    pub form: HingeForm,
    pub height: f32,
    pub width: f32,
    pub finish: Finish,
}

impl Hinge {
    pub fn sample(rng: &mut Rng) -> Self {
        if !rng.chance(0.45) {
            let height = *rng.choose(&[25.0f32, 30.0, 40.0, 50.0, 60.0, 80.0, 100.0, 120.0]);
            let width = (height * rng.range(&(0.3..0.55))).clamp(12.0, 45.0).round();
            let finish = match rng.below(10) {
                0..=4 => ("zinc plated steel", finish::zinc_plated(rng)),
                5..=7 => ("stainless steel", finish::stainless(rng, Grain::V)),
                8 => ("brass plated steel", finish::brass(rng, Grain::V)),
                _ => ("black steel", finish::black_paint(rng)),
            }
            .into();
            Self { form: HingeForm::Butt, height, width, finish }
        } else {
            let height = *rng.choose(&[30.0f32, 40.0, 40.0, 50.0, 60.0, 80.0]);
            let width = (height * rng.range(&(0.5..0.8))).round();
            let (form, finish) = match rng.below(10) {
                0..=3 => (HingeForm::Block, ("die-cast zinc, black", finish::black_paint(rng))),
                4..=6 => {
                    let c = if rng.chance(0.6) { None } else { Some(Vec3::splat(0.03)) };
                    (HingeForm::Profile, ("aluminium, anodized", finish::anodized(rng, c)))
                }
                7..=8 => (HingeForm::Block, ("PA", grip_plastic(rng).1)),
                _ => (HingeForm::Block, ("stainless steel", finish::stainless(rng, Grain::None))),
            };
            Self { form, height, width, finish: finish.into() }
        }
    }

    pub fn thickness(&self) -> f32 {
        let h = self.height;
        match self.form {
            HingeForm::Butt => (0.012 * h + 0.6).clamp(0.8, 2.5) * MM,
            _ => (0.17 * h + 2.0).clamp(6.0, 14.0).round() * MM,
        }
    }

    fn block(&self) -> (f32, f32, f32, f32) {
        let h = self.height;
        let cut = 0.5 * self.thickness() / MM + 0.4;
        let hole_r = (0.06 * h + 1.5).min(4.5);
        let hole_x = |w: f32| (0.6 * w).max(cut + 1.75 * hole_r + 1.0);
        let w = self.width.max((hole_x(self.width) + 1.75 * hole_r + 1.5).ceil());
        (cut, hole_r, hole_x(w), w)
    }

    pub fn leaf_width(&self) -> f32 {
        match self.form {
            HingeForm::Butt => self.width * MM,
            _ => self.block().3 * MM,
        }
    }

    fn knuckle(&self) -> (f32, f32) {
        let t = self.thickness();
        let pin_r = (0.9 * t).max(1.0 * MM);
        (pin_r, pin_r + t)
    }

    pub fn hole_diameter(&self) -> f32 {
        let w = self.width * MM;
        2.0 * match self.form {
            HingeForm::Butt => (0.06 * w + 1.2 * MM).min(3.0 * MM),
            _ => self.block().1 * MM,
        }
    }

    pub fn back(&self) -> f32 {
        match self.form {
            HingeForm::Butt => -self.knuckle().1,
            _ => -0.5 * self.thickness(),
        }
    }

    fn leaf_holes(&self) -> Vec<Vec2> {
        let h = self.height * MM;
        match self.form {
            HingeForm::Butt => {
                let w = self.width * MM;
                let n = if h >= 50.0 * MM { 3 } else { 2 };
                (0..n)
                    .map(|i| {
                        let y = (i as f32 - 0.5 * (n - 1) as f32) * h / n as f32 * 1.1;
                        let x = if n == 3 && i == 1 { 0.65 * w } else { 0.55 * w };
                        Vec2::new(x, y)
                    })
                    .collect()
            }
            _ => {
                let x = self.block().2 * MM;
                vec![Vec2::new(x, -0.27 * h), Vec2::new(x, 0.27 * h)]
            }
        }
    }

    pub fn holes(&self) -> Vec<Vec3> {
        let z = self.back();
        self.leaf_holes().into_iter().flat_map(|p| [Vec3::new(p.x, p.y, z), Vec3::new(-p.x, -p.y, z)]).collect()
    }

    pub fn build(&self, _rng: &mut Rng) -> Part {
        let block = self.form != HingeForm::Butt;
        let turn = Affine3A::from_axis_angle(Vec3::NEG_Z, PI);
        let mut part;
        let mut leaf = Shape::new();
        let mut leaf_hulls = Vec::new();
        let other;
        let (finish_name, material) = (self.finish.name, self.finish.material.clone());
        if !block {
            let (h, w) = (self.height, self.width);
            let t = self.thickness() / MM;
            part = Part::new("hinge", format!("Butt hinge {h:.0}×{:.0}×{t:.1}, {finish_name}", 2.0 * w));
            other = part.joint("leaf", Joint::revolute("pin", 0, 0, Vec3::Y, Vec3::ZERO, 0.0..PI - 0.05));
            let steel = part.material(material.clone());
            let other_slot = part.material_on(other, material);
            let (h, w, t) = (h * MM, w * MM, t * MM);
            let (pin_r, rk) = self.knuckle();
            let knuckles = if h >= 60.0 * MM { 5 } else { 3 };
            let gap = 0.3 * MM;
            let hole_r = 0.5 * self.hole_diameter();
            let holes: Vec<ChamferedHole> =
                self.leaf_holes().into_iter().map(|c| ChamferedHole::countersunk(c, hole_r, 0.1 * t, 0.9 * t)).collect();
            let outline = rounded(
                &[Vec2::new(0.0, -0.5 * h), Vec2::new(w, -0.5 * h), Vec2::new(w, 0.5 * h), Vec2::new(0.0, 0.5 * h)],
                &[Corner::Sharp, Corner::Fillet(0.08 * w), Corner::Fillet(0.08 * w), Corner::Sharp],
                true,
            );
            leaf.append(&plate(&outline, &holes, -rk, -rk + t, 0.15 * t, 0.15 * t));
            leaf_hulls.push(hull::cuboid(Vec3::new(0.0, -0.5 * h, -rk), Vec3::new(w, 0.5 * h, -rk + t)));
            let segment = (h - (knuckles - 1) as f32 * gap) / knuckles as f32;
            let segments = segments_for(rk).max(32);
            for k in 0..knuckles {
                let y0 = -0.5 * h + k as f32 * (segment + gap);
                let slot = if k % 2 == 0 { steel } else { other_slot };
                part.add(slot, &tube(pin_r, rk, y0, y0 + segment, 0.2 * t, segments));
                if k % 2 == 1 {
                    part.hull_on(other, hull::cylinder(rk, y0, y0 + segment));
                }
            }
            let head = 0.45 * pin_r;
            part.add(
                steel,
                &revolve(
                    &rounded(
                        &[
                            Vec2::new(0.0, -0.5 * h - head),
                            Vec2::new(rk * 0.9, -0.5 * h - head),
                            Vec2::new(rk * 0.9, 0.5 * h + head),
                            Vec2::new(0.0, 0.5 * h + head),
                        ],
                        &[Corner::Sharp, Corner::Fillet(0.8 * head), Corner::Fillet(0.8 * head)],
                        false,
                    )
                    .into_iter()
                    .map(|p| if p.y.abs() < 0.5 * h { Vec2::new(pin_r * 1.001, p.y) } else { p })
                    .collect::<Vec<_>>(),
                    segments,
                ),
            );
            part.add(steel, &leaf);
            part.add(other_slot, &leaf.clone().transformed(turn));
            part.hull(hull::cylinder(rk, -0.5 * h - head, 0.5 * h + head));
        } else {
            let h = self.height;
            let t = self.thickness() / MM;
            let r = 0.5 * t;
            let (cut, hole_r, _, w) = self.block();
            let profile = self.form == HingeForm::Profile;
            let what = if profile { "Profile hinge" } else { "Block hinge" };
            part = Part::new("hinge", format!("{what} {h:.0}×{:.0}×{t:.0}, {finish_name}", 2.0 * w));
            other = part.joint("leaf", Joint::revolute("pin", 0, 0, Vec3::Y, Vec3::ZERO, -FRAC_PI_2..FRAC_PI_2));
            let body = part.material(material.clone());
            let other_slot = part.material_on(other, material);
            let centers = self.leaf_holes();
            let hole_x = centers[0].x;
            let (h, w, t, r, cut, hole_r) = (h * MM, w * MM, t * MM, r * MM, cut * MM, hole_r * MM);
            let edge = 0.08 * t;
            let outline = rounded(
                &[Vec2::new(cut, -0.5 * h), Vec2::new(w, -0.5 * h), Vec2::new(w, 0.5 * h), Vec2::new(cut, 0.5 * h)],
                &[Corner::Sharp, Corner::Fillet(0.1 * w), Corner::Fillet(0.1 * w), Corner::Sharp],
                true,
            );
            let bore = 0.55 * t;
            let small: Vec<ChamferedHole> = centers.iter().map(|&c| ChamferedHole::round(c, hole_r, 0.3 * MM)).collect();
            let large: Vec<ChamferedHole> = centers.iter().map(|&c| ChamferedHole::countersunk(c, 1.75 * hole_r, 0.0, 0.4 * MM)).collect();
            leaf.append(&plate(&outline, &small, -r, -r + (t - bore), edge, 0.0));
            leaf.append(&plate(&outline, &large, -r + (t - bore), r, 0.0, edge));
            if profile {
                let key_w = (0.25 * w).clamp(5.0 * MM, 8.0 * MM);
                let key =
                    rounded_rect(Vec2::new(key_w, 0.9 * h), 0.3 * MM).into_iter().map(|p| p + Vec2::new(hole_x, 0.0)).collect::<Vec<_>>();
                leaf.append(&plate(&key, &[], -r - 1.8 * MM, -r + 0.1 * MM, 0.3 * MM, 0.0));
                leaf_hulls.push(hull::cuboid(
                    Vec3::new(hole_x - 0.5 * key_w, -0.45 * h, -r - 1.8 * MM),
                    Vec3::new(hole_x + 0.5 * key_w, 0.45 * h, -r),
                ));
            }
            leaf_hulls.push(hull::cuboid(Vec3::new(0.0, -0.5 * h, -r), Vec3::new(w, 0.5 * h, r)));
            part.add(body, &leaf);
            part.add(other_slot, &leaf.clone().transformed(turn));
            let rounds = if h >= 60.0 * MM { 4 } else { 2 };
            let seg_gap = 0.4 * MM;
            let seg = (h - (rounds - 1) as f32 * seg_gap) / rounds as f32;
            for k in 0..rounds {
                let y0 = -0.5 * h + k as f32 * (seg + seg_gap);
                let mut round = crate::mesh::cylinder(r, y0, y0 + seg, edge, segments_for(r).max(40));
                let (x0, x1, slot) = if k % 2 == 0 { (0.0, cut + 0.5 * MM, body) } else { (-cut - 0.5 * MM, 0.0, other_slot) };
                let web = [Vec2::new(x0, y0), Vec2::new(x1, y0), Vec2::new(x1, y0 + seg), Vec2::new(x0, y0 + seg)];
                round.append(&plate(&web, &[], -r, r, 0.0, 0.0));
                part.add(slot, &round);
            }
            part.hull(hull::cylinder(r, -0.5 * h, 0.5 * h));
        }
        for h in &leaf_hulls {
            part.hull(h.clone());
            part.hull_on(other, hull::transformed(h, turn));
        }
        part.symmetry(Symmetry::cyclic(Vec3::NEG_Z, 2));
        part
    }
}

pub fn hinge(rng: &mut Rng) -> Part {
    Hinge::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct DrawLatch {
    pub length: f32,
    pub width: f32,
    pub finish: Finish,
    pub wire: Finish,
}

impl DrawLatch {
    pub fn sample(rng: &mut Rng) -> Self {
        let length = *rng.choose(&[40.0f32, 50.0, 60.0, 75.0, 90.0, 110.0]);
        let width = (0.3 * length + rng.range(&(4.0..10.0))).round();
        let (finish, wire) = if rng.chance(0.65) {
            (("zinc plated steel", finish::zinc_plated(rng)), ("zinc plated steel", finish::zinc_plated(rng)))
        } else {
            (("stainless steel", finish::stainless(rng, Grain::None)), ("stainless steel", finish::stainless(rng, Grain::U)))
        };
        Self { length, width, finish: finish.into(), wire: wire.into() }
    }

    fn base(&self) -> (f32, f32) {
        (0.42 * self.length * MM, (0.016 * self.length + 0.4).clamp(0.8, 2.0) * MM)
    }

    pub fn hole_diameter(&self) -> f32 {
        2.0 * (0.05 * self.width + 1.2) * MM
    }

    pub fn holes(&self) -> [Vec3; 2] {
        let (base_l, _) = self.base();
        [Vec3::new(0.0, 0.0, 0.2 * base_l), Vec3::new(0.0, 0.0, 0.75 * base_l)]
    }

    pub fn hook(&self) -> Vec3 {
        let wire_r = (0.025 * self.length + 0.4).clamp(0.8, 2.0) * MM;
        Vec3::new(0.0, wire_r + 0.5 * MM, self.length * MM - wire_r - 0.12 * self.width * MM)
    }

    pub fn build(&self, _rng: &mut Rng) -> Part {
        let (length, width) = (self.length, self.width);
        let mut part = Part::new("draw_latch", format!("Draw latch {length:.0}×{width:.0}, {}", self.finish.name));
        let material = self.finish.material.clone();
        let steel = part.material(material.clone());
        let wire_material = self.wire.material.clone();

        let (l, w) = (length * MM, width * MM);
        let (base_l, t) = self.base();
        let ear_h = 0.32 * w + 2.0 * MM;
        let pivot = Vec2::new(0.18 * base_l, ear_h - 0.35 * ear_h);
        let lever_l = 0.68 * l;
        let lever_h = ear_h + 0.6 * MM + t;
        let bail_pivot = Vec2::new(0.45 * lever_l, 0.55 * lever_h);
        let at = |p: Vec2| Vec3::new(0.0, p.y, p.x);
        let lever = part.joint("lever", Joint::revolute("lever", 0, 0, Vec3::NEG_X, at(pivot), 0.0..1.4));
        let bail = part.joint("bail", Joint::revolute("bail", lever, 0, Vec3::NEG_X, at(bail_pivot), -0.25..2.4));
        let lever_steel = part.material_on(lever, material);
        let wire_slot = part.material_on(bail, wire_material);

        let hole_r = (0.05 * width + 1.2) * MM;
        let base_outline = rounded_rect(Vec2::new(w, base_l), 0.15 * w);
        let holes = vec![
            ChamferedHole::countersunk(Vec2::new(0.0, -0.25 * base_l), hole_r, 0.1 * t, 0.8 * t),
            ChamferedHole::countersunk(Vec2::new(0.0, 0.3 * base_l), hole_r, 0.1 * t, 0.8 * t),
        ];
        let flat = |z: f32, y: f32| Affine3A::from_translation(Vec3::new(0.0, y, z)) * LAY_FLAT;
        part.add(steel, &plate(&base_outline, &holes, 0.0, t, 0.2 * t, 0.2 * t).transformed(flat(0.5 * base_l, 0.0)));
        part.hull(hull::cuboid(Vec3::new(-0.5 * w, 0.0, 0.0), Vec3::new(0.5 * w, t, base_l)));
        let ear = rounded(
            &[
                Vec2::new(0.02 * base_l, 0.5 * t),
                Vec2::new(0.45 * base_l, 0.5 * t),
                Vec2::new(0.3 * base_l, ear_h),
                Vec2::new(0.02 * base_l, ear_h),
            ],
            &[Corner::Sharp, Corner::Sharp, Corner::Fillet(0.3 * ear_h), Corner::Fillet(0.3 * ear_h)],
            true,
        );
        let ear_x = 0.5 * w - 0.5 * t - 0.2 * w;
        let side = |x: f32| frame(Vec3::Z, Vec3::Y, Vec3::X, Vec3::new(x, 0.0, 0.0));
        let ear_shape = plate(&ear, &[], -0.5 * t, 0.5 * t, 0.15 * t, 0.15 * t);
        for s in [-1.0f32, 1.0] {
            part.add(steel, &ear_shape.clone().transformed(side(s * ear_x)));
        }
        part.hull(hull::transformed(&hull::prism(&ear, -ear_x - 0.5 * t, ear_x + 0.5 * t), side(0.0)));
        let lever_w = 2.0 * ear_x + 2.0 * t + 1.0 * MM;
        let lever_x = 0.5 * lever_w - 0.5 * t;
        let lever_side = rounded(
            &[
                Vec2::new(-0.05 * base_l, lever_h - 0.75 * ear_h),
                Vec2::new(lever_l - 0.1 * l, 0.6 * lever_h),
                Vec2::new(lever_l, 0.75 * lever_h),
                Vec2::new(lever_l, lever_h),
                Vec2::new(-0.05 * base_l, lever_h),
            ],
            &[
                Corner::Fillet(0.4 * ear_h),
                Corner::Fillet(0.2 * ear_h),
                Corner::Fillet(0.1 * ear_h),
                Corner::Fillet(0.1 * ear_h),
                Corner::Fillet(0.4 * ear_h),
            ],
            true,
        );
        let side_shape = plate(&lever_side, &[], -0.5 * t, 0.5 * t, 0.15 * t, 0.15 * t);
        for s in [-1.0f32, 1.0] {
            part.add(lever_steel, &side_shape.clone().transformed(side(s * lever_x)));
        }
        let top_outline = rounded(
            &[
                Vec2::new(-0.5 * lever_w, 0.0),
                Vec2::new(0.5 * lever_w, 0.0),
                Vec2::new(0.5 * lever_w, -lever_l - 0.05 * base_l),
                Vec2::new(-0.5 * lever_w, -lever_l - 0.05 * base_l),
            ],
            &[Corner::Sharp, Corner::Sharp, Corner::Fillet(0.2 * lever_w), Corner::Fillet(0.2 * lever_w)],
            true,
        );
        part.add(lever_steel, &plate(&top_outline, &[], 0.0, t, 0.2 * t, 0.2 * t).transformed(flat(-0.05 * base_l, lever_h - t)));
        part.hull_on(lever, hull::transformed(&hull::prism(&lever_side, -0.5 * lever_w, 0.5 * lever_w), side(0.0)));
        let rivet_r = (0.08 * width + 0.8).min(3.0) * MM;
        let rivet = revolve(
            &rounded(
                &[
                    Vec2::new(0.0, -lever_x - t),
                    Vec2::new(rivet_r * 1.4, -lever_x - t),
                    Vec2::new(rivet_r * 1.4, lever_x + t),
                    Vec2::new(0.0, lever_x + t),
                ],
                &[Corner::Sharp, Corner::Fillet(0.6 * rivet_r), Corner::Fillet(0.6 * rivet_r)],
                false,
            )
            .into_iter()
            .map(|p| if p.y.abs() < lever_x + 0.4 * t { Vec2::new(rivet_r, p.y) } else { p })
            .collect::<Vec<_>>(),
            24,
        );
        let to_x = Affine3A::from_rotation_z(-FRAC_PI_2);
        part.add(steel, &rivet.clone().transformed(Affine3A::from_translation(at(pivot)) * to_x));
        let wire_r = (0.025 * length + 0.4).clamp(0.8, 2.0) * MM;
        part.add(lever_steel, &rivet.transformed(Affine3A::from_translation(at(bail_pivot)) * to_x));
        let bx = lever_x + 0.5 * t + wire_r;
        let reach = l - wire_r;
        let low = wire_r + 0.5 * MM;
        let hook_r = 0.12 * w;
        let bend = 0.12 * w;
        let front = reach - hook_r;
        let mid = (low + 0.3 * (bail_pivot.y - low), 0.8 * lever_l);
        let mut path = vec![Vec3::new(-bx, bail_pivot.y, bail_pivot.x), Vec3::new(-bx, mid.0, mid.1), Vec3::new(-bx, low, front - bend)];
        path.extend((1..=6).map(|k| {
            let a = FRAC_PI_2 * k as f32 / 6.0;
            Vec3::new(-bx + bend * (1.0 - a.cos()), low, front - bend + bend * a.sin())
        }));
        path.extend((0..=6).map(|k| {
            let a = FRAC_PI_2 * k as f32 / 6.0;
            Vec3::new(bx - bend + bend * a.sin(), low, front - bend * (1.0 - a.cos()))
        }));
        path.extend([Vec3::new(bx, mid.0, mid.1), Vec3::new(bx, bail_pivot.y, bail_pivot.x)]);
        part.add(wire_slot, &sweep(&path, &circle(wire_r, 16), false, true, Vec3::Y));
        part.hull_on(
            bail,
            hull::cuboid(
                Vec3::new(-bx - wire_r, 0.0, lever_l - 0.2 * l),
                Vec3::new(bx + wire_r, low + wire_r + 0.3 * (bail_pivot.y - low), reach + wire_r),
            ),
        );
        for s in [-1.0f32, 1.0] {
            let legs = [path[0], path[1], path[2]];
            part.hull_on(
                bail,
                legs.iter()
                    .flat_map(|&p| {
                        let p = Vec3::new(s * bx, p.y, p.z);
                        [
                            Vec3::new(-wire_r, -wire_r, 0.0),
                            Vec3::new(wire_r, -wire_r, 0.0),
                            Vec3::new(-wire_r, wire_r, 0.0),
                            Vec3::new(wire_r, wire_r, 0.0),
                        ]
                        .map(|o| p + o)
                    })
                    .collect(),
            );
        }
        part.symmetry(Symmetry::none());
        part
    }
}

pub fn draw_latch(rng: &mut Rng) -> Part {
    DrawLatch::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum LockDrive {
    Slot,
    Triangle,
    Square,
    DoubleBit,
    Wing,
}

#[derive(Clone, Debug)]
pub struct QuarterTurnLock {
    pub drive: LockDrive,
    pub thread: f32,
    pub finish: Finish,
    flange: f32,
    flange_h: f32,
    body: f32,
}

impl QuarterTurnLock {
    pub fn sample(rng: &mut Rng) -> Self {
        let drive = *rng.choose(&[
            LockDrive::Slot,
            LockDrive::Triangle,
            LockDrive::Triangle,
            LockDrive::Square,
            LockDrive::DoubleBit,
            LockDrive::Wing,
        ]);
        let thread = *rng.choose(&[16.0f32, 20.0, 20.0, 24.0]);
        let finish = match rng.below(10) {
            0..=4 => ("zinc die-cast, black", finish::black_paint(rng)),
            5..=7 => ("zinc die-cast, chrome plated", finish::chrome(rng)),
            8 => ("zinc die-cast", finish::zinc_plated(rng)),
            _ => ("stainless steel", finish::stainless(rng, Grain::U)),
        }
        .into();
        Self { drive, thread, finish, flange: rng.range(&(1.35..1.6)), flange_h: rng.range(&(0.45..0.65)), body: rng.range(&(1.4..2.6)) }
    }

    pub fn cutout(&self) -> (f32, f32) {
        (self.thread * MM, 0.82 * self.thread * MM)
    }

    pub fn flange(&self) -> (f32, f32) {
        let rb = 0.5 * self.thread * MM;
        (rb * self.flange, rb * self.flange_h)
    }

    pub fn body_length(&self) -> f32 {
        0.5 * self.thread * MM * self.body
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (drive, thread) = (self.drive, self.thread);
        let (finish_name, material) = (self.finish.name, self.finish.material.clone());
        let drive_name = match drive {
            LockDrive::Slot => "slot",
            LockDrive::Triangle => "triangle 7",
            LockDrive::Square => "square 7",
            LockDrive::DoubleBit => "double bit 3",
            LockDrive::Wing => "wing knob",
        };
        let mut part = Part::new("quarter_turn_lock", format!("Quarter-turn lock M{thread:.0}, {drive_name}, {finish_name}"));
        let body = part.material(material.clone());
        let steel_material = finish::zinc_plated(rng);
        let cam = part.joint("cam", Joint::revolute("cam", 0, 0, Vec3::Y, Vec3::ZERO, -FRAC_PI_2..FRAC_PI_2).held());
        let cam_body = part.material_on(cam, material);
        let steel = part.material_on(cam, steel_material.clone());

        let rb = 0.5 * thread * MM;
        let (rf, hf) = self.flange();
        let body_l = self.body_length();
        let pocket_r = rb * 0.75;
        let pocket_d = 0.6 * hf;
        let segments = segments_for(rf).max(64);
        let pocket = drive != LockDrive::Wing;
        let mut pts = vec![Vec2::new(0.9 * rb, 0.0), Vec2::new(rf, 0.0), Vec2::new(rf, 0.35 * hf)];
        let mut corners = vec![Corner::Sharp, Corner::Chamfer(0.04 * rf), Corner::Fillet(0.3 * hf)];
        if pocket {
            pts.extend([
                Vec2::new(pocket_r + 0.15 * rf, hf),
                Vec2::new(pocket_r, hf),
                Vec2::new(pocket_r, hf - pocket_d),
                Vec2::new(0.0, hf - pocket_d),
            ]);
            corners.extend([Corner::Fillet(0.2 * rf), Corner::Chamfer(0.3 * MM), Corner::Sharp, Corner::Sharp]);
        } else {
            pts.extend([Vec2::new(0.5 * rf, hf), Vec2::new(0.0, hf)]);
            corners.extend([Corner::Fillet(0.3 * rf), Corner::Sharp]);
        }
        part.add(body, &revolve(&rounded(&pts, &corners, false), segments));
        let flat = 0.82 * rb;
        let pitch = 1.0 * MM;
        let flats = |p: Vec3| Vec3::new(p.x.clamp(-flat, flat), p.y, p.z);
        let thread_shape = metric::external_thread(2.0 * rb, pitch, -body_l, 0.0, |r, y| {
            (rb - (rb - r) * (-y / pitch).clamp(0.0, 1.0)).min(rb - 0.6 * pitch + (y + body_l))
        });
        part.add(body, &thread_shape.deform(flats));
        part.add(body, &metric::annulus(0.0, rb - 0.6 * pitch, -body_l, false, segments_for(rb)).deform(flats));
        part.add(body, &revolve(&[Vec2::new(rb, 0.0), Vec2::new(rb, 0.2 * MM), Vec2::new(0.0, 0.2 * MM)], segments_for(rb)).deform(flats));
        part.hull(hull::cylinder(rf, 0.0, hf));
        part.hull(hull::cylinder(rb, -body_l, 0.0));
        let nut_m = 0.25 * thread * MM;
        let nut_s = (1.25 * thread + 2.0).round() * MM;
        let nut_y = -body_l * rng.range(&(0.35..0.65));
        let travel = (-body_l + 0.6 * pitch + nut_m - nut_y)..(-0.5 * MM - nut_y);
        let nut = part.joint("nut", thread_travel("nut", 0, Vec3::Y, Vec3::new(0.0, nut_y, 0.0), pitch, travel));
        let nut_slot = part.material_on(nut, steel_material);
        part.add(
            nut_slot,
            &hex_prism(nut_s, nut_m, rb - 0.7 * pitch, true, true).transformed(
                Affine3A::from_translation(Vec3::new(0.0, nut_y - nut_m, 0.0)) * Affine3A::from_rotation_y(rng.range(&(0.0..1.0))),
            ),
        );
        part.hull_on(nut, hull::cylinder(nut_s / 3f32.sqrt(), nut_y - nut_m, nut_y));
        let sq = 0.42 * rb;
        let sq_l = 0.35 * rb;
        let bottom = -body_l - sq_l;
        part.add(
            cam_body,
            &plate(&rounded_rect(Vec2::splat(2.0 * sq), 0.1 * sq), &[], 0.0, sq_l + 0.2 * MM, 0.0, 0.0)
                .transformed(Affine3A::from_translation(Vec3::new(0.0, bottom, 0.0)) * LAY_FLAT),
        );
        let cam_t = (0.12 * thread).clamp(2.0, 3.0) * MM;
        let cam_w = 2.4 * sq + 4.0 * MM;
        let cam_l = rb * rng.range(&(2.2..3.4));
        let cam_outline = rounded(
            &[
                Vec2::new(-0.5 * cam_w, -0.5 * cam_w),
                Vec2::new(cam_l, -0.5 * cam_w),
                Vec2::new(cam_l, 0.5 * cam_w),
                Vec2::new(-0.5 * cam_w, 0.5 * cam_w),
            ],
            &[Corner::Fillet(0.5 * cam_w); 4],
            true,
        );
        let cam_at = Affine3A::from_translation(Vec3::new(0.0, bottom - cam_t, 0.0)) * LAY_FLAT;
        part.add(steel, &plate(&cam_outline, &[], 0.0, cam_t, 0.15 * cam_t, 0.15 * cam_t).transformed(cam_at));
        part.hull_on(
            cam,
            hull::transformed(&hull::cuboid(Vec3::new(-0.5 * cam_w, -0.5 * cam_w, 0.0), Vec3::new(cam_l, 0.5 * cam_w, cam_t)), cam_at),
        );
        part.hull_on(cam, hull::cylinder(sq * std::f32::consts::SQRT_2, bottom, -body_l));
        let head_r = 0.8 * sq + 1.0 * MM;
        let head_y = bottom - cam_t;
        part.add(
            steel,
            &revolve(
                &rounded(
                    &[
                        Vec2::new(0.0, head_y - 0.6 * head_r),
                        Vec2::new(head_r, head_y - 0.25 * head_r),
                        Vec2::new(head_r, head_y + 0.2 * MM),
                        Vec2::new(0.0, head_y + 0.2 * MM),
                    ],
                    &[Corner::Sharp, Corner::Fillet(0.3 * head_r)],
                    false,
                ),
                32,
            ),
        );
        part.hull_on(cam, hull::cylinder(head_r, head_y - 0.6 * head_r, head_y));

        let floor = hf - pocket_d;
        let boss_h = pocket_d - 0.4 * MM;
        let insert = |outline: &[Vec2], holes: &[ChamferedHole]| {
            plate(outline, holes, 0.0, boss_h, 0.0, 0.25 * MM)
                .transformed(Affine3A::from_translation(Vec3::new(0.0, floor, 0.0)) * LAY_FLAT)
        };
        match drive {
            LockDrive::Triangle => {
                let s = 7.0 * MM * if thread > 20.0 { 1.15 } else { 1.0 };
                let tri: Vec<Vec2> = (0..3).map(|k| Vec2::from_angle(TAU * k as f32 / 3.0 + FRAC_PI_2) * s / 3f32.sqrt()).collect();
                part.add(cam_body, &insert(&rounded(&tri, &[Corner::Fillet(0.08 * s); 3], true), &[]));
            }
            LockDrive::Square => {
                part.add(cam_body, &insert(&rounded_rect(Vec2::splat(7.0 * MM), 0.5 * MM), &[]));
            }
            LockDrive::Slot | LockDrive::DoubleBit => {
                let r = if drive == LockDrive::Slot { 0.85 * pocket_r } else { 0.55 * pocket_r };
                let slot = if drive == LockDrive::Slot { (0.12 * thread).clamp(1.6, 2.5) * MM } else { 3.0 * MM };
                for s in [-1.0f32, 1.0] {
                    let half: Vec<Vec2> = (0..=16)
                        .map(|k| Vec2::from_angle(PI * k as f32 / 16.0) * r)
                        .map(|p| Vec2::new(p.x, s * p.y.max(0.5 * slot)))
                        .collect();
                    part.add(cam_body, &insert(&half, &[]));
                }
            }
            LockDrive::Wing => {
                let wing_h = 1.6 * rf;
                let wing_w = 1.8 * rf;
                let thick = 0.32 * rf;
                let wing = rounded(
                    &[
                        Vec2::new(-0.35 * wing_w, 0.0),
                        Vec2::new(0.35 * wing_w, 0.0),
                        Vec2::new(0.5 * wing_w, 0.7 * wing_h),
                        Vec2::new(0.4 * wing_w, wing_h),
                        Vec2::new(-0.4 * wing_w, wing_h),
                        Vec2::new(-0.5 * wing_w, 0.7 * wing_h),
                    ],
                    &[
                        Corner::Sharp,
                        Corner::Sharp,
                        Corner::Fillet(0.3 * wing_w),
                        Corner::Fillet(0.15 * wing_w),
                        Corner::Fillet(0.15 * wing_w),
                        Corner::Fillet(0.3 * wing_w),
                    ],
                    true,
                );
                part.add(
                    cam_body,
                    &plate(&wing, &[], -0.5 * thick, 0.5 * thick, 0.25 * thick, 0.25 * thick)
                        .transformed(Affine3A::from_translation(Vec3::new(0.0, hf - 0.5 * MM, 0.0))),
                );
                part.hull_on(
                    cam,
                    hull::cuboid(Vec3::new(-0.5 * wing_w, hf, -0.5 * thick), Vec3::new(0.5 * wing_w, hf + wing_h, 0.5 * thick)),
                );
            }
        }
        part.symmetry(Symmetry::none());
        part
    }
}

pub fn quarter_turn_lock(rng: &mut Rng) -> Part {
    QuarterTurnLock::sample(rng).build(rng)
}
