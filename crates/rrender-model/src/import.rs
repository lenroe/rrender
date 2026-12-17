use glam::{Affine3A, Vec3};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Camera {
    pub pose: Affine3A,
    pub yfov: f32,
    pub aspect: Option<f32>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Light {
    pub kind: LightKind,
    pub position: Vec3,
    pub direction: Vec3,
    pub color: Vec3,
    pub intensity: f32,
    pub radius: f32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum LightKind {
    Directional,
    Point,
    Spot { inner_angle: f32, outer_angle: f32 },
}
