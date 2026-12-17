use std::f32::consts::{PI, TAU};

use glam::{Affine3A, Vec3};

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Symmetry {
    pub continuous: Vec<(Vec3, Vec3)>,
    pub discrete: Vec<Affine3A>,
}

impl Symmetry {
    pub fn none() -> Self {
        Self::default()
    }

    pub fn revolution(axis: Vec3) -> Self {
        Self { continuous: vec![(axis.normalize(), Vec3::ZERO)], discrete: Vec::new() }
    }

    pub fn revolution_flip(axis: Vec3, flip: Vec3) -> Self {
        Self { continuous: vec![(axis.normalize(), Vec3::ZERO)], discrete: vec![Affine3A::from_axis_angle(flip.normalize(), PI)] }
    }

    pub fn cyclic(axis: Vec3, n: u32) -> Self {
        let discrete = (1..n).map(|k| Affine3A::from_axis_angle(axis.normalize(), TAU * k as f32 / n as f32)).collect();
        Self { continuous: Vec::new(), discrete }
    }

    pub fn dihedral(axis: Vec3, n: u32, flip: Vec3) -> Self {
        let mut s = Self::cyclic(axis, n);
        let f = Affine3A::from_axis_angle(flip.normalize(), PI);
        s.discrete.push(f);
        for k in 1..n {
            s.discrete.push(Affine3A::from_axis_angle(axis.normalize(), TAU * k as f32 / n as f32) * f);
        }
        s
    }

    pub fn transformed(&self, transform: Affine3A) -> Self {
        let inverse = transform.inverse();
        Self {
            continuous: self
                .continuous
                .iter()
                .map(|&(axis, at)| (transform.transform_vector3(axis).normalize(), transform.transform_point3(at)))
                .collect(),
            discrete: self.discrete.iter().map(|&d| transform * d * inverse).collect(),
        }
    }

    pub fn is_empty(&self) -> bool {
        self.continuous.is_empty() && self.discrete.is_empty()
    }
}
