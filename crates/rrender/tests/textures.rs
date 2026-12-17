mod common;

use glam::{Affine3A, Vec3};
use rrender::{Camera, Outputs, RenderSettings, Renderer, Scene};
use rrender_model::color::srgb8_to_linear;
use rrender_model::{Material, Mesh, Texture};

fn albedo_from_afar(ctx: &rrender::Context, texture: Texture) -> f32 {
    let mut scene = Scene::new();
    let checker = scene.add_texture(texture).unwrap();
    let plane = scene.add_mesh(Mesh::plane(1.0, 1.0)).unwrap();
    let mat = scene.add_material(Material::diffuse(Vec3::ONE).base_texture(checker));
    scene.add_instance(plane, mat, Affine3A::IDENTITY);
    let camera = Camera::look_at(Vec3::new(0.0, 4.0, 0.0), Vec3::ZERO, Vec3::NEG_Z, 0.2, 24, 24);
    let f = Renderer::new(ctx).render(&scene, &camera, &RenderSettings::ground_truth().outputs(Outputs::ALBEDO)).unwrap();
    f.albedo.iter().map(|a| a[1]).sum::<f32>() / f.albedo.len() as f32
}

#[test]
fn a_minified_color_texture_averages_light_not_code_values() {
    let Some(ctx) = common::context() else { return };
    let (light, dark) = (200, 60);
    let expected = 0.5 * (srgb8_to_linear(light) + srgb8_to_linear(dark));
    for (size, checks) in [(256, 128), (200, 100)] {
        let seen = albedo_from_afar(&ctx, Texture::checker(size, checks, [light; 3], [dark; 3]));
        assert!((seen - expected).abs() < 0.01, "{size} px texture: {seen}, expected {expected}");
    }
}
