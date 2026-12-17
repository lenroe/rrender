mod common;

use glam::Vec3;
use rrender::{Camera, Context, Environment, Outputs, RenderSettings, Renderer, Scene};
use rrender_model::{AlphaMode, Material, Mesh};

fn sky_behind_veils(ctx: &Context, veils: usize) -> f64 {
    let mut scene = Scene::new();
    let sheet = scene.add_mesh(Mesh::plane(1.0, 1.0)).unwrap();
    let veil = scene.add_material(Material { alpha: 0.5, alpha_mode: AlphaMode::Blend, ior: 1.0, ..Material::diffuse(Vec3::ZERO) });
    for k in 0..veils {
        scene.add_instance(sheet, veil, common::facing_camera(-0.1 * k as f32, 1.0));
    }
    scene.set_environment(Environment::Color(Vec3::ONE));
    let camera = Camera::look_at(Vec3::new(0.0, 0.0, 2.0), Vec3::ZERO, Vec3::Y, 0.2, 32, 32);
    let settings = RenderSettings::final_quality().spp(1024).bounces(1).outputs(Outputs::COLOR);
    let frame = Renderer::new(ctx).render(&scene, &camera, &settings).unwrap();
    frame.color.iter().map(|c| c[1] as f64).sum::<f64>() / frame.color.len() as f64
}

#[test]
fn stacked_blended_surfaces_each_pass_their_own_share_of_light() {
    let Some(ctx) = common::context() else { return };
    let mut contexts = vec![ctx];
    contexts.extend(common::hardware_and_software().map(|(_, software)| software));
    for ctx in &contexts {
        for veils in 1..=3 {
            let (seen, expected) = (sky_behind_veils(ctx, veils), 0.5f64.powi(veils as i32));
            assert!((seen - expected).abs() < 0.01, "{veils} veils on {}: {seen}, expected {expected}", ctx.adapter_name());
        }
    }
}
