use glam::Vec3;

use super::{Params, Pass, Renderer, ViewMode};

impl Renderer {
    pub fn resolve(&mut self, mode: ViewMode, exposure: f32) {
        if self.target.is_none() {
            return;
        }
        let params = Params { view_mode: mode as u32, exposure, depth_reference: self.depth_reference(), ..self.accumulation_params() };
        self.run(&params, &[Pass::Resolve], |_, _| {});
    }

    pub fn depth_reference(&self) -> f32 {
        let bounds = self.scene.bounds;
        if bounds.is_empty() { 1.0 } else { (Vec3::from(self.params.cam_origin) - bounds.center()).length().max(1e-3) }
    }

    pub fn display_texture(&self) -> Option<(&wgpu::Texture, &wgpu::TextureView)> {
        self.target.as_ref().map(|t| (&t.display, &t.display_view))
    }
}
