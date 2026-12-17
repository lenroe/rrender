use std::f32::consts::{FRAC_PI_2, PI};

use crate::stage::CameraSpace;
use glam::{Affine3A, Quat, Vec3};
use rrender::Result;
use rrender::scene::Scene;
use rrender_model::{Aabb, Rng};

use crate::parts::place::{Boxes, overlaps, world_boxes};
use crate::parts::shapes::{At, Kit};

#[derive(Clone, Debug)]
pub struct Item {
    pub name: &'static str,
    pub boxes: Vec<Aabb>,
    pub solid: bool,
    pub furnishing: bool,
}

pub fn wall_frame(size: Vec3, w: usize) -> Affine3A {
    let (hx, hz) = (size.x * 0.5, size.z * 0.5);
    let (yaw, origin) = match w % 4 {
        0 => (0.0, Vec3::new(0.0, 0.0, -hz)),
        1 => (-FRAC_PI_2, Vec3::new(hx, 0.0, 0.0)),
        2 => (PI, Vec3::new(0.0, 0.0, hz)),
        _ => (FRAC_PI_2, Vec3::new(-hx, 0.0, 0.0)),
    };
    Affine3A::from_rotation_translation(Quat::from_rotation_y(yaw), origin)
}

pub fn wall_length(size: Vec3, w: usize) -> f32 {
    if w.is_multiple_of(2) { size.x } else { size.z }
}

pub fn reserve(space: &mut CameraSpace, items: &mut Vec<Item>, name: &'static str, boxes: Vec<Aabb>, solid: bool) {
    if solid {
        space.blockers.extend(boxes.iter().copied());
    }
    items.push(Item { name, boxes, solid, furnishing: false });
}

pub(super) struct Layout {
    pub kit: Kit,
    pub items: Vec<Item>,
    pub keep_out: Vec<Aabb>,
    half: Vec3,
}

impl Layout {
    pub fn new(kit: Kit, items: Vec<Item>, size: Vec3, headroom: f32) -> Self {
        Self { kit, items, keep_out: Vec::new(), half: Vec3::new(size.x * 0.5, size.y - headroom, size.z * 0.5) }
    }

    pub fn fits(&self, boxes: &[Aabb], keep_out: bool) -> bool {
        let h = self.half;
        let inside = boxes.iter().all(|b| {
            b.min.x >= -h.x - 1e-3
                && b.max.x <= h.x + 1e-3
                && b.min.z >= -h.z - 1e-3
                && b.max.z <= h.z + 1e-3
                && b.min.y >= -1e-3
                && b.max.y <= h.y
        });
        let clear = |o: &Aabb| boxes.iter().all(|b| !overlaps(b, o, 0.0));
        inside && self.items.iter().flat_map(|i| &i.boxes).all(clear) && (!keep_out || self.keep_out.iter().all(clear))
    }

    pub fn keep(&mut self, name: &'static str, boxes: Vec<Aabb>, solid: bool) {
        self.items.push(Item { name, boxes, solid, furnishing: true });
    }

    pub fn add(&mut self, name: &'static str, pose: Affine3A, boxes: &Boxes, solid: bool) {
        self.keep(name, world_boxes(pose, boxes), solid);
    }

    pub fn force(&mut self, kit: Kit, name: &'static str, pose: Affine3A, boxes: &Boxes) {
        self.kit.absorb(kit);
        self.add(name, pose, boxes, true);
    }

    pub fn place(
        &mut self,
        draw: &mut dyn FnMut(&mut At, &mut Rng) -> Boxes,
        name: &'static str,
        pose: Affine3A,
        solid: bool,
        rng: &mut Rng,
    ) -> bool {
        let mut kit = Kit::new();
        let boxes = draw(&mut kit.at(pose), rng);
        let world = world_boxes(pose, &boxes);
        if !self.fits(&world, true) {
            return false;
        }
        self.kit.absorb(kit);
        self.keep(name, world, solid);
        true
    }

    pub fn finish(self, scene: &mut Scene, name: &str, space: &mut CameraSpace) -> Result<(Vec<Item>, usize)> {
        for item in &self.items {
            if item.solid && item.furnishing {
                space.blockers.extend(item.boxes.iter().copied());
            }
        }
        let triangles = self.kit.build(scene, name)?;
        Ok((self.items, triangles))
    }
}
