use glam::{Affine3A, EulerRot, Quat, Vec2, Vec3};
use rrender_model::{Aabb, Rng};

pub type Boxes = Vec<(Vec3, Vec3)>;

pub fn at(p: Vec3) -> Affine3A {
    Affine3A::from_translation(p)
}

pub fn at_yaw(p: Vec3, yaw: f32) -> Affine3A {
    Affine3A::from_rotation_translation(Quat::from_rotation_y(yaw), p)
}

pub fn at_ypr(p: Vec3, yaw: f32, pitch: f32, roll: f32) -> Affine3A {
    Affine3A::from_rotation_translation(Quat::from_euler(EulerRot::YXZ, yaw, pitch, roll), p)
}

pub fn on_wall(p: Vec3, out: Vec3) -> Affine3A {
    let y = Vec3::new(out.x, 0.0, out.z).normalize();
    Affine3A::from_cols(y.cross(Vec3::Y).into(), y.into(), Vec3::Y.into(), p.into())
}

pub fn yaw_of(frame: Affine3A) -> f32 {
    let (_, rotation, _) = frame.to_scale_rotation_translation();
    rotation.to_euler(EulerRot::YXZ).0
}

pub fn world_boxes(pose: Affine3A, boxes: &Boxes) -> Vec<Aabb> {
    boxes.iter().map(|&(min, max)| Aabb { min, max }.transform(&pose)).collect()
}

pub fn standing(size: Vec3) -> (Vec3, Vec3) {
    (Vec3::new(-size.x * 0.5, 0.0, -size.z * 0.5), Vec3::new(size.x * 0.5, size.y, size.z * 0.5))
}

pub fn overlaps(a: &Aabb, b: &Aabb, tolerance: f32) -> bool {
    (0..3).all(|k| a.min[k] + tolerance < b.max[k] && b.min[k] + tolerance < a.max[k])
}

pub fn obstacle(min: Vec3, max: Vec3) -> (Affine3A, Vec3) {
    (at((min + max) * 0.5), (max - min) * 0.5)
}

pub fn turned(half: Vec2, yaw: f32) -> Vec2 {
    let (s, c) = (yaw.sin().abs(), yaw.cos().abs());
    Vec2::new(half.x * c + half.y * s, half.x * s + half.y * c)
}

pub fn keep(reserved: &mut Vec<Aabb>, blockers: &mut Vec<Aabb>, world: Vec<Aabb>, solid: bool) {
    if solid {
        blockers.extend(world.iter().copied());
    }
    reserved.extend(world);
}

pub fn askew(rng: &mut Rng, amount: f32) -> f32 {
    rng.range(&(-amount..amount))
}

pub struct HashRng {
    state: u32,
    row: i32,
    salt: u32,
}

impl HashRng {
    pub fn new(start: u32, row: i32, salt: u32) -> Self {
        Self { state: start, row, salt }
    }

    pub fn f(&mut self) -> f32 {
        self.state = self.state.wrapping_add(1);
        crate::parts::noise::hash(self.state as i32, self.row, self.salt)
    }

    pub fn range(&mut self, a: f32, b: f32) -> f32 {
        a + (b - a) * self.f()
    }
}
