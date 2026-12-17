mod common;

use glam::{Affine3A, Vec3};
use std::sync::Arc;

use rrender::{Camera, Environment, Outputs, RenderSettings, Renderer, Scene};
use rrender_model::{Material, Mesh, Texture};

#[test]
fn incremental_updates_match_a_fresh_upload() {
    let Some(ctx) = common::context() else { return };
    let mut scene = Scene::new();
    let plane = scene.add_mesh(Mesh::plane(0.9, 1.0)).unwrap();
    let camera = Camera::look_at(Vec3::new(0.0, 0.0, 6.0), Vec3::ZERO, Vec3::Y, 0.9, 96, 64);
    let settings = RenderSettings::final_quality().spp(4).outputs(Outputs::COLOR | Outputs::IDS);
    let mut incremental = Renderer::new(&ctx);

    let mut materials = Vec::new();
    for i in 0..10u8 {
        let c = [25 * i, 255 - 20 * i, 120];
        let tex = scene.add_texture(Texture::checker(256, 4, c, [c[2], c[0], c[1]])).unwrap();
        let mat = scene.add_material(Material::diffuse(Vec3::ONE).base_texture(tex));
        materials.push(mat);
        let (x, y) = ((i % 5) as f32 - 2.0, (i / 5) as f32 - 0.5);
        scene.add_instance(plane, mat, Affine3A::from_translation(Vec3::new(x, y, 0.0)) * common::facing_camera(0.0, 1.0));
        incremental.render(&scene, &camera, &settings).unwrap();
    }
    scene.material_mut(materials[3]).base_color = Vec3::new(1.0, 0.2, 0.2);
    incremental.render(&scene, &camera, &settings).unwrap();
    scene.instance_mut(rrender::InstanceId(7)).visible = false;
    let a = incremental.render(&scene, &camera, &settings).unwrap();

    let b = Renderer::new(&ctx).render(&scene, &camera, &settings).unwrap();
    assert_eq!(a.instance_id, b.instance_id);
    assert_eq!(a.color, b.color, "textures appended incrementally must match a fresh upload");
    assert!(!a.instance_id.contains(&8), "hidden instance is gone");
}

#[test]
fn environment_changes_match_a_fresh_upload() {
    let Some(ctx) = common::context() else { return };
    let (mut scene, camera) = rrender::demo::sphere_test(64, 48);
    let settings = RenderSettings::final_quality().spp(4).outputs(Outputs::COLOR);
    let first = rrender::demo::sky(256, Vec3::new(0.5, 0.6, -0.4), 500.0);
    let tinted = first.data.iter().map(|&c| c * Vec3::new(1.0, 0.4, 0.2)).collect();
    let second = Arc::new(rrender::HdrImage { data: tinted, ..first.clone() });
    let first = Arc::new(first);
    let mut incremental = Renderer::new(&ctx);
    let mut check = |scene: &Scene, what: &str| {
        let a = incremental.render(scene, &camera, &settings).unwrap();
        let b = Renderer::new(&ctx).render(scene, &camera, &settings).unwrap();
        assert_eq!(a.color, b.color, "{what}");
    };

    scene.set_environment(Environment::Hdri { image: first.clone(), intensity: 1.0, rotation: 0.0 });
    check(&scene, "first image");
    scene.set_environment(Environment::Hdri { image: first.clone(), intensity: 2.5, rotation: 1.3 });
    check(&scene, "rotated and scaled");
    scene.set_environment(Environment::Hdri { image: second, intensity: 1.0, rotation: 0.4 });
    check(&scene, "new image");
    scene.set_environment(Environment::Color(Vec3::splat(0.3)));
    check(&scene, "constant color");
    scene.set_environment(Environment::Hdri { image: first, intensity: 0.7, rotation: 2.0 });
    check(&scene, "back to the first image");
}

#[test]
fn truncating_a_scene_matches_building_what_remains_from_scratch() {
    let Some(ctx) = common::context() else { return };
    let camera = Camera::look_at(Vec3::new(0.0, 0.0, 6.0), Vec3::ZERO, Vec3::Y, 0.9, 96, 64);
    let settings = RenderSettings::final_quality().spp(4).outputs(Outputs::COLOR | Outputs::IDS);
    let add = |scene: &mut Scene, first: u8, count: u8, hue: u8| {
        let plane = scene.add_mesh(Mesh::plane(0.9, 1.0)).unwrap();
        for i in first..first + count {
            let c = [hue, 25 * i, 255 - 20 * i];
            let tex = scene.add_texture(Texture::checker(256, 4, c, [c[2], c[0], c[1]])).unwrap();
            let mat = scene.add_material(Material::diffuse(Vec3::ONE).base_texture(tex));
            let (x, y) = ((i % 5) as f32 - 2.0, (i / 5) as f32 - 0.5);
            scene.add_instance(plane, mat, Affine3A::from_translation(Vec3::new(x, y, 0.0)) * common::facing_camera(0.0, 1.0));
        }
        scene.add_light(rrender::Light::Point { position: Vec3::new(0.0, 0.0, 2.0), color: Vec3::ONE, intensity: 2.0, radius: 0.0 });
    };
    let mut scene = Scene::new();
    scene.set_environment(Environment::Color(Vec3::splat(0.2)));
    add(&mut scene, 0, 4, 40);
    let base = scene.checkpoint();
    add(&mut scene, 4, 6, 200);
    let mut incremental = Renderer::new(&ctx);
    incremental.render(&scene, &camera, &settings).unwrap();
    scene.truncate(base);
    add(&mut scene, 4, 6, 90);
    let a = incremental.render(&scene, &camera, &settings).unwrap();

    let mut fresh = Scene::new();
    fresh.set_environment(Environment::Color(Vec3::splat(0.2)));
    add(&mut fresh, 0, 4, 40);
    add(&mut fresh, 4, 6, 90);
    let b = Renderer::new(&ctx).render(&fresh, &camera, &settings).unwrap();
    assert_eq!(a.instance_id, b.instance_id);
    assert_eq!(a.color, b.color, "after a truncation the scene renders like one built without the removed part");
}
