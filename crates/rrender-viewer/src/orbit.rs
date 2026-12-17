use glam::Vec3;
use rrender::Camera;

pub(crate) struct Orbit {
    pub(crate) target: Vec3,
    pub(crate) distance: f32,
    pub(crate) yaw: f32,
    pub(crate) pitch: f32,
    pub(crate) vfov: f32,
}

impl Orbit {
    pub(crate) fn from_camera(cam: &Camera, target: Vec3) -> Self {
        let offset = cam.position() - target;
        let distance = offset.length().max(1e-3);
        Self { target, distance, yaw: offset.x.atan2(offset.z), pitch: (offset.y / distance).clamp(-1.0, 1.0).asin(), vfov: cam.vfov() }
    }

    pub(crate) fn camera(&self, width: u32, height: u32) -> Camera {
        let dir = Vec3::new(self.pitch.cos() * self.yaw.sin(), self.pitch.sin(), self.pitch.cos() * self.yaw.cos());
        Camera::look_at(self.target + dir * self.distance, self.target, Vec3::Y, self.vfov, width, height)
    }

    pub(crate) fn pan(&mut self, dx: f32, dy: f32, viewport_height: f32) {
        let cam = self.camera(1, 1);
        let scale = 2.0 * self.distance * (0.5 * self.vfov).tan() / viewport_height;
        let right = Vec3::from(cam.transform.matrix3.x_axis);
        let up = Vec3::from(cam.transform.matrix3.y_axis);
        self.target += (-right * dx + up * dy) * scale;
    }
}
