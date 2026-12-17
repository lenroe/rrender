use glam::{Affine3A, Vec2, Vec3};
use rrender_model::{Material, Rng};

use super::hardware::{HANDLE_CELL, HandlePlan, add_hull_set, frame, rivet, screw_head, tube_handle, wall_plate};
use super::surface;
use crate::Part;
use crate::finish::{self, Grain};
use crate::metric::MM;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Grip {
    StampedSteel,
    TubeSteel,
    Phenolic,
    SoftTouch(Vec3),
    Wood,
    CastIron,
    Brass,
    FlatStrap,
}

#[derive(Clone, Debug)]
pub struct LongHandle {
    pub grip: Grip,
    pub length: f32,
    pub tilt: f32,
    pub root: f32,
    pub neck: f32,
    pub neck_at: f32,
    pub tail: f32,
    pub thick_root: f32,
    pub thick_tail: f32,
    pub arch: f32,
    pub hole: Option<Vec2>,
    pub rivets: u32,
    pub rivet_radius: f32,
    pub groove: f32,
}

impl LongHandle {
    pub fn sample(rng: &mut Rng, grip: Grip, body: f32) -> Self {
        let length = rng.range(&(0.72..0.98)) * body + rng.range(&(35.0..65.0)) * MM;
        let tilt = match grip {
            Grip::CastIron => rng.range(&(4.0..12.0)),
            Grip::FlatStrap => rng.range(&(14.0..26.0)),
            _ => rng.range(&(10.0..22.0)),
        };
        let (root, neck, tail, thick_root, thick_tail, hole_chance, groove) = match grip {
            Grip::StampedSteel => (
                rng.range(&(28.0..38.0)),
                rng.range(&(12.0..18.0)),
                rng.range(&(22.0..30.0)),
                rng.range(&(9.0..13.0)),
                rng.range(&(7.0..10.0)),
                0.8,
                rng.range(&(0.0..1.6)),
            ),
            Grip::TubeSteel => (rng.range(&(24.0..32.0)), rng.range(&(19.0..26.0)), rng.range(&(16.0..22.0)), 8.0, 8.0, 0.0, 0.0),
            Grip::Phenolic => (
                rng.range(&(26.0..34.0)),
                rng.range(&(19.0..25.0)),
                rng.range(&(28.0..36.0)),
                rng.range(&(17.0..22.0)),
                rng.range(&(19.0..26.0)),
                0.7,
                0.0,
            ),
            Grip::SoftTouch(_) => (
                rng.range(&(26.0..32.0)),
                rng.range(&(20.0..26.0)),
                rng.range(&(30.0..38.0)),
                rng.range(&(18.0..23.0)),
                rng.range(&(20.0..27.0)),
                0.6,
                0.0,
            ),
            Grip::Wood => (
                rng.range(&(24.0..30.0)),
                rng.range(&(20.0..26.0)),
                rng.range(&(26.0..33.0)),
                rng.range(&(18.0..22.0)),
                rng.range(&(20.0..26.0)),
                0.4,
                0.0,
            ),
            Grip::CastIron => (
                rng.range(&(42.0..56.0)),
                rng.range(&(16.0..22.0)),
                rng.range(&(26.0..36.0)),
                rng.range(&(12.0..17.0)),
                rng.range(&(7.0..10.0)),
                1.0,
                rng.range(&(1.2..2.6)),
            ),
            Grip::Brass => (
                rng.range(&(30.0..40.0)),
                rng.range(&(13.0..17.0)),
                rng.range(&(24.0..30.0)),
                rng.range(&(10.0..14.0)),
                rng.range(&(9.0..13.0)),
                0.9,
                0.0,
            ),
            Grip::FlatStrap => (
                rng.range(&(28.0..36.0)),
                rng.range(&(18.0..24.0)),
                rng.range(&(24.0..32.0)),
                rng.range(&(3.0..4.5)),
                rng.range(&(3.0..4.5)),
                1.0,
                0.0,
            ),
        };
        let hole = rng.chance(hole_chance).then(|| Vec2::new(rng.range(&(14.0..26.0)), rng.range(&(7.0..12.0))) * MM);
        Self {
            grip,
            length,
            tilt,
            root: root * MM,
            neck: neck * MM,
            neck_at: rng.range(&(0.24..0.42)),
            tail: tail * MM,
            thick_root: thick_root * MM,
            thick_tail: thick_tail * MM,
            arch: rng.range(&(0.0..14.0)) * MM,
            hole,
            rivets: *rng.choose(&[2, 2, 3]),
            rivet_radius: rng.range(&(3.0..4.8)) * MM,
            groove: groove * MM,
        }
    }

    fn plan(&self) -> HandlePlan {
        HandlePlan {
            length: self.length,
            root: self.root,
            neck: self.neck,
            neck_at: self.neck_at,
            tail: self.tail,
            thick_root: self.thick_root,
            thick_tail: self.thick_tail,
            arch: self.arch,
            hole: self.hole,
            groove: self.groove,
        }
    }

    pub fn name(&self) -> &'static str {
        match self.grip {
            Grip::StampedSteel => "stamped steel handle",
            Grip::TubeSteel => "tube handle",
            Grip::Phenolic => "phenolic handle",
            Grip::SoftTouch(_) => "soft-touch handle",
            Grip::Wood => "wooden handle",
            Grip::CastIron => "cast handle",
            Grip::Brass => "cast brass handle",
            Grip::FlatStrap => "riveted strap handle",
        }
    }

    pub fn material(&self, rng: &mut Rng, metal: &Material, iron: &Material) -> Material {
        match self.grip {
            Grip::StampedSteel | Grip::TubeSteel | Grip::FlatStrap => metal.clone(),
            Grip::Phenolic => surface::phenolic(rng),
            Grip::SoftTouch(c) => surface::soft_touch(rng, c),
            Grip::Wood => finish::wood(rng, Grain::V).1,
            Grip::CastIron => iron.clone(),
            Grip::Brass => finish::brass(rng, Grain::U),
        }
    }

    fn rivet_layout(&self) -> Vec<Vec2> {
        let x = self.rivet_radius * 2.4;
        let z = 0.28 * self.root;
        match self.rivets {
            3 => vec![Vec2::new(x, z), Vec2::new(x, -z), Vec2::new(x * 3.0, 0.0)],
            _ => vec![Vec2::new(x, z), Vec2::new(x, -z)],
        }
    }

    pub fn attach(&self, part: &mut Part, rng: &mut Rng, at: Vec3, wall: f32, slots: HandleSlots) {
        let place = frame(at, self.tilt);
        let plan = self.plan();
        match self.grip {
            Grip::TubeSteel => {
                let (shape, hulls) = tube_handle(self.length, 0.5 * self.neck, 0.82, place);
                part.add(slots.grip, &shape);
                for h in hulls {
                    part.hull(h);
                }
                self.add_plate_and_rivets(part, at, wall, slots.metal);
            }
            Grip::StampedSteel | Grip::CastIron | Grip::Brass | Grip::FlatStrap => {
                let cell = if self.grip == Grip::FlatStrap { 0.8 * MM } else { HANDLE_CELL };
                part.add(slots.grip, &plan.solid(cell).transformed(place));
                add_hull_set(part, plan.hulls(place, 5), Affine3A::IDENTITY);
                if self.grip != Grip::CastIron {
                    self.add_rivets(part, at, wall, slots.metal);
                }
            }
            Grip::Phenolic | Grip::SoftTouch(_) | Grip::Wood => {
                let collar_length = rng.range(&(0.2..0.3)) * self.length;
                let collar = HandlePlan {
                    length: collar_length,
                    root: self.root,
                    neck: 0.8 * self.neck,
                    neck_at: 0.5,
                    tail: 0.9 * self.neck,
                    thick_root: 0.7 * self.thick_root.max(4.0 * MM),
                    thick_tail: 0.5 * self.thick_root.max(4.0 * MM),
                    arch: 0.0,
                    hole: None,
                    groove: 0.0,
                };
                part.add(slots.metal, &collar.solid(HANDLE_CELL).transformed(place));
                let body = HandlePlan { length: self.length - collar_length, root: 0.9 * self.neck, neck_at: 0.3, ..plan.clone() };
                let shift = frame(place.transform_point3(Vec3::new(collar_length * 0.85, 0.0, 0.0)), self.tilt);
                part.add(slots.grip, &body.solid(HANDLE_CELL).transformed(shift));
                add_hull_set(part, body.hulls(shift, 4), Affine3A::IDENTITY);
                add_hull_set(part, collar.hulls(place, 1), Affine3A::IDENTITY);
                let screw = place.transform_point3(Vec3::new(collar_length * 0.7, -0.45 * self.thick_root, 0.0));
                part.add(slots.metal, &screw_head(0.3 * self.neck, screw, place.transform_vector3(Vec3::NEG_Y)));
                self.add_rivets(part, at, wall, slots.metal);
            }
        }
    }

    fn add_plate_and_rivets(&self, part: &mut Part, at: Vec3, wall: f32, metal: usize) {
        let plate = wall_plate(at.x, at.y, 1.7 * self.root, 1.2 * self.root, 1.4 * MM);
        part.add(metal, &plate);
        self.add_rivets(part, at, wall, metal);
    }

    fn add_rivets(&self, part: &mut Part, at: Vec3, wall: f32, metal: usize) {
        let inner = at.x - wall - 0.1 * MM;
        let around = |r: f32, z: f32, y: f32| Vec3::new((r * r - z * z).max(0.0).sqrt(), y, z);
        for p in self.rivet_layout() {
            let z = p.y;
            let y = at.y + 0.1 * self.root * (p.x / self.rivet_radius - 2.4);
            let inside = around(inner, z, y);
            let n = -Vec3::new(inside.x, 0.0, inside.z).normalize();
            part.add(metal, &rivet(self.rivet_radius, inside, n));
            let outside = frame(at, self.tilt).transform_point3(Vec3::new(p.x, 0.5 * self.thick_root.max(5.0 * MM), z));
            part.add(metal, &rivet(self.rivet_radius, outside, frame(at, self.tilt).transform_vector3(Vec3::Y)));
        }
    }
}

#[derive(Clone, Copy)]
pub struct HandleSlots {
    pub grip: usize,
    pub metal: usize,
}
