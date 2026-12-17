pub mod bundle;
pub mod dress;
pub mod kinds;
pub mod layout;
pub mod path;

use glam::{Affine3A, Mat3, Vec3};

pub use kinds::Cable;
pub use layout::{Lay, Via};
pub use path::End;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CableExit {
    pub at: Affine3A,
    pub diameter: f32,
}

impl CableExit {
    pub fn new(at: Vec3, dir: Vec3, diameter: f32) -> Self {
        Self::framed(at, dir, Vec3::NEG_Y, diameter)
    }

    pub fn framed(at: Vec3, dir: Vec3, x: Vec3, diameter: f32) -> Self {
        let z = dir.normalize_or(Vec3::Z);
        let x = (x - z * x.dot(z)).normalize_or(z.any_orthonormal_vector());
        Self { at: Affine3A::from_mat3_translation(Mat3::from_cols(x, z.cross(x), z), at), diameter }
    }

    pub fn at_end(path: &[Vec3], up: Vec3, diameter: f32) -> Self {
        let frames = crate::mesh::path_frames(path, false, up);
        let (t, n) = frames[frames.len() - 1];
        Self::framed(path[path.len() - 1], -t, n.cross(-t), diameter)
    }

    pub fn placed(self, pose: Affine3A) -> Self {
        Self { at: pose * self.at, ..self }
    }

    pub fn point(&self) -> Vec3 {
        self.at.translation.into()
    }

    pub fn dir(&self) -> Vec3 {
        self.at.transform_vector3(Vec3::Z).normalize_or(Vec3::Z)
    }

    pub fn end(&self, inside: f32) -> End {
        End::new(self.point() - self.dir() * inside, self.dir())
    }

    pub fn mate(&self, own: &CableExit, roll: f32) -> Affine3A {
        self.at * Affine3A::from_rotation_z(roll) * own.at.inverse()
    }
}

#[derive(Clone, Debug)]
pub struct Outlet {
    pub exit: CableExit,
    pub link: usize,
    pub cable: Cable,
    pub length: std::ops::Range<f32>,
    pub carried: f32,
    pub mate: Option<&'static str>,
    pub cores: Vec<Cable>,
    pub pieces: Vec<usize>,
}

impl Outlet {
    pub fn new(exit: CableExit, cable: Cable) -> Self {
        Self { exit, link: 0, cable, length: 0.3..2.0, carried: 0.5, mate: None, cores: Vec::new(), pieces: Vec::new() }
    }

    pub fn length(self, length: std::ops::Range<f32>) -> Self {
        Self { length, ..self }
    }

    pub fn carried(self, carried: f32) -> Self {
        Self { carried, ..self }
    }

    pub fn mate(self, kind: &'static str) -> Self {
        Self { mate: Some(kind), ..self }
    }

    pub fn cores(self, cores: Vec<Cable>) -> Self {
        Self { cores, ..self }
    }

    pub fn on_link(self, link: usize) -> Self {
        Self { link, ..self }
    }

    pub fn placed(self, t: Affine3A) -> Self {
        Self { exit: self.exit.placed(t), ..self }
    }
}

pub fn sensor_cores(count: usize) -> Vec<Cable> {
    let colors = [kinds::WIRE_COLORS[6].1, Vec3::splat(0.75), kinds::WIRE_COLORS[3].1, kinds::WIRE_COLORS[0].1, kinds::WIRE_COLORS[5].1];
    colors.iter().take(count).map(|&c| Cable::lead(1.3 * crate::metric::MM, c)).collect()
}

pub fn power_cores(count: usize, section: f32) -> Vec<Cable> {
    let mut cores: Vec<Cable> = kinds::CORE_COLORS.iter().take(count.saturating_sub(1)).map(|&c| Cable::wire(section, c)).collect();
    if count == 3 {
        cores[1] = Cable::wire(section, kinds::CORE_COLORS[3]);
    }
    cores.push(Cable::earth(section));
    cores
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn exits_lead_along_their_direction_and_mate_parts_onto_them() {
        let exit = CableExit::new(Vec3::new(0.0, 0.0, 0.03), Vec3::Z, 0.006);
        let placed = exit.placed(Affine3A::from_rotation_x(std::f32::consts::FRAC_PI_2));
        assert!(placed.dir().abs_diff_eq(Vec3::NEG_Y, 1e-6) && placed.point().abs_diff_eq(Vec3::new(0.0, -0.03, 0.0), 1e-6));
        let end = placed.end(0.002);
        assert!(end.at.abs_diff_eq(Vec3::new(0.0, -0.028, 0.0), 1e-6));
        let free = CableExit::new(Vec3::new(0.5, 0.2, 0.1), Vec3::X, 0.006);
        let pose = free.mate(&exit, 0.7);
        assert!(exit.placed(pose).point().abs_diff_eq(free.point(), 1e-5));
        assert!(exit.placed(pose).dir().abs_diff_eq(Vec3::X, 1e-5));
    }
}
