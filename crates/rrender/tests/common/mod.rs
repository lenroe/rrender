#![allow(dead_code)]

use glam::{Affine3A, Quat, Vec3};
use rrender::{Camera, Context, Environment, RenderSettings, Renderer, Scene};
use rrender_model::{Material, Mesh};

pub fn context() -> Option<Context> {
    Context::headless().map_err(|e| eprintln!("skipping GPU test: {e}")).ok()
}

pub fn hardware_and_software() -> Option<(Context, Context)> {
    let hw = Context::headless_with(true).map_err(|e| eprintln!("skipping GPU test: {e}")).ok()?;
    if !hw.hardware_ray_tracing() {
        eprintln!("skipping: no hardware ray tracing on {}", hw.adapter_name());
        return None;
    }
    Some((hw, Context::headless_with(false).ok()?))
}

pub fn facing_camera(z: f32, size: f32) -> Affine3A {
    Affine3A::from_scale_rotation_translation(Vec3::splat(size), Quat::from_rotation_x(std::f32::consts::FRAC_PI_2), Vec3::new(0.0, 0.0, z))
}

pub fn furnace(r: &mut Renderer, material: Material, multiscatter: bool) -> f32 {
    let mut scene = Scene::new();
    let m = scene.add_mesh(Mesh::uv_sphere(1.0, 128, 64)).unwrap();
    let mat = scene.add_material(material);
    scene.add_instance(m, mat, Affine3A::IDENTITY);
    scene.set_environment(Environment::Color(Vec3::ONE));
    let cam = Camera::look_at(Vec3::new(0.0, 0.0, 3.0), Vec3::ZERO, Vec3::Y, 0.5, 64, 64);
    let settings = RenderSettings { multiscatter, ..RenderSettings::final_quality().spp(256).bounces(32) };
    let f = r.render(&scene, &cam, &settings).unwrap();
    let px: Vec<f32> = (24..40).flat_map(|y| (24..40).map(move |x| (y, x))).map(|(y, x)| f.color[y * 64 + x][1]).collect();
    px.iter().sum::<f32>() / px.len() as f32
}
