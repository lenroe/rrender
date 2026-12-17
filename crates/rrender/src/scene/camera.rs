use glam::{Affine3A, Mat3, Vec2, Vec3};

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum Distortion {
    #[default]
    None,
    BrownConrady {
        k1: f32,
        k2: f32,
        p1: f32,
        p2: f32,
        k3: f32,
    },
}

impl Distortion {
    fn distort(&self, p: Vec3) -> Option<Vec2> {
        match *self {
            Distortion::None | Distortion::BrownConrady { .. } if p.z <= 0.0 => None,
            Distortion::None => Some(Vec2::new(p.x, p.y) / p.z),
            Distortion::BrownConrady { k1, k2, p1, p2, k3 } => {
                let (x, y) = (p.x / p.z, p.y / p.z);
                let r2 = x * x + y * y;
                let radial = 1.0 + r2 * (k1 + r2 * (k2 + r2 * k3));
                Some(Vec2::new(
                    x * radial + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x),
                    y * radial + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y,
                ))
            }
        }
    }

    fn undistort(&self, d: Vec2) -> Vec3 {
        match *self {
            Distortion::None => d.extend(1.0).normalize(),
            Distortion::BrownConrady { k1, k2, p1, p2, k3 } => {
                let mut u = d;
                for _ in 0..8 {
                    let (x, y) = (u.x, u.y);
                    let r2 = x * x + y * y;
                    let radial = 1.0 + r2 * (k1 + r2 * (k2 + r2 * k3));
                    let dradial = k1 + r2 * (2.0 * k2 + r2 * 3.0 * k3);
                    let fx = x * radial + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x) - d.x;
                    let fy = y * radial + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y - d.y;
                    let jxx = radial + 2.0 * x * x * dradial + 2.0 * p1 * y + 6.0 * p2 * x;
                    let jxy = 2.0 * x * y * dradial + 2.0 * p1 * x + 2.0 * p2 * y;
                    let jyy = radial + 2.0 * y * y * dradial + 6.0 * p1 * y + 2.0 * p2 * x;
                    let det = jxx * jyy - jxy * jxy;
                    if det.abs() < 1e-12 {
                        break;
                    }
                    u -= Vec2::new(jyy * fx - jxy * fy, jxx * fy - jxy * fx) / det;
                }
                u.extend(1.0).normalize()
            }
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Camera {
    pub transform: Affine3A,
    pub width: u32,
    pub height: u32,
    pub fx: f32,
    pub fy: f32,
    pub cx: f32,
    pub cy: f32,
    pub aperture_radius: f32,
    pub focus_distance: f32,
    pub distortion: Distortion,
}

impl Camera {
    pub fn perspective(vfov: f32, width: u32, height: u32) -> Self {
        let f = 0.5 * height as f32 / (0.5 * vfov).tan();
        Self::from_intrinsics(f, f, width as f32 * 0.5, height as f32 * 0.5, width, height)
    }

    pub fn look_at(eye: Vec3, target: Vec3, up: Vec3, vfov: f32, width: u32, height: u32) -> Self {
        let mut cam = Self::perspective(vfov, width, height);
        cam.set_look_at(eye, target, up);
        cam.focus_distance = (target - eye).length();
        cam
    }

    pub fn from_intrinsics(fx: f32, fy: f32, cx: f32, cy: f32, width: u32, height: u32) -> Self {
        Self {
            transform: Affine3A::IDENTITY,
            width,
            height,
            fx,
            fy,
            cx,
            cy,
            aperture_radius: 0.0,
            focus_distance: 1.0,
            distortion: Distortion::None,
        }
    }

    pub fn set_look_at(&mut self, eye: Vec3, target: Vec3, up: Vec3) {
        let forward = (target - eye).normalize();
        let right = forward.cross(up).normalize();
        let up = right.cross(forward);
        self.transform = Affine3A::from_mat3_translation(Mat3::from_cols(right, up, -forward), eye);
    }

    #[must_use]
    pub fn with_distortion(mut self, distortion: Distortion) -> Self {
        self.distortion = distortion;
        self
    }

    #[must_use]
    pub fn with_depth_of_field(mut self, aperture_radius: f32, focus_distance: f32) -> Self {
        self.aperture_radius = aperture_radius;
        self.focus_distance = focus_distance;
        self
    }

    pub fn position(&self) -> Vec3 {
        self.transform.translation.into()
    }

    pub fn vfov(&self) -> f32 {
        2.0 * (0.5 * self.height as f32 / self.fy).atan()
    }

    pub fn world_to_camera_cv(&self) -> Affine3A {
        Affine3A::from_scale(Vec3::new(1.0, -1.0, -1.0)) * self.transform.inverse()
    }

    pub fn project(&self, world: Vec3) -> Option<Vec2> {
        let p = self.world_to_camera_cv().transform_point3(world);
        let d = self.distortion.distort(p)?;
        Some(Vec2::new(self.fx * d.x + self.cx, self.fy * d.y + self.cy))
    }

    pub fn pixel_ray(&self, pixel: Vec2) -> Vec3 {
        let d = Vec2::new((pixel.x - self.cx) / self.fx, (pixel.y - self.cy) / self.fy);
        let cv = self.distortion.undistort(d);
        self.transform.transform_vector3(Vec3::new(cv.x, -cv.y, -cv.z)).normalize()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn project_and_pixel_ray_are_inverse() {
        let distortions = [Distortion::None, Distortion::BrownConrady { k1: -0.28, k2: 0.07, p1: 0.001, p2: -0.0005, k3: -0.01 }];
        for distortion in distortions {
            let mut cam = Camera::look_at(Vec3::new(1.0, 2.0, 3.0), Vec3::ZERO, Vec3::Y, 1.0, 640, 480).with_distortion(distortion);
            cam.cx = 330.0;
            for (u, v) in [(320.5, 240.5), (10.0, 15.0), (600.0, 470.0), (100.0, 400.0)] {
                let ray = cam.pixel_ray(Vec2::new(u, v));
                let p = cam.position() + ray * 4.0;
                let back = cam.project(p).expect("in view");
                assert!((back - Vec2::new(u, v)).length() < 1e-3, "{distortion:?}: ({u},{v}) -> {back}");
            }
        }
    }
}
