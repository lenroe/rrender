mod common;

use glam::{Affine3A, Vec3};
use std::sync::Arc;

use rrender::{Camera, Environment, Error, HdrImage, InstanceId, MaterialId, Outputs, RenderSettings, Renderer, Scene};
use rrender_model::{Material, Mesh};

fn cube_scene() -> (Scene, InstanceId, Camera) {
    let mut scene = Scene::new();
    let cube = scene.add_mesh(Mesh::cuboid(Vec3::ONE)).unwrap();
    let material = scene.add_material(Material::diffuse(Vec3::splat(0.5)));
    let instance = scene.add_instance(cube, material, Affine3A::IDENTITY);
    scene.set_environment(Environment::Color(Vec3::ONE));
    (scene, instance, Camera::look_at(Vec3::new(0.0, 0.0, 4.0), Vec3::ZERO, Vec3::Y, 0.6, 32, 32))
}

fn rejected<T>(result: rrender::Result<T>, what: &str) {
    assert!(matches!(result, Err(Error::InvalidInput(_))), "{what} must be rejected as invalid input");
}

#[test]
fn scenes_and_cameras_that_cannot_be_rendered_are_errors_not_panics() {
    let Some(ctx) = common::context() else { return };
    let mut r = Renderer::new(&ctx);
    let settings = RenderSettings::final_quality().spp(1);
    let (mut scene, instance, camera) = cube_scene();
    assert!(r.render(&scene, &camera, &settings).is_ok());

    scene.instance_mut(instance).material = MaterialId(9);
    rejected(r.render(&scene, &camera, &settings), "an unknown material");
    rejected(r.submit(&scene, &camera, &settings), "an unknown material");
    rejected(r.instance_masks(&scene, &camera, &[vec![instance]]), "an unknown material");
    scene.instance_mut(instance).material = MaterialId(0);

    let truncated = HdrImage { width: 8, height: 4, data: vec![Vec3::ONE; 5] };
    scene.set_environment(Environment::Hdri { image: Arc::new(truncated), intensity: 1.0, rotation: 0.0 });
    rejected(r.render(&scene, &camera, &settings), "an environment image with missing texels");
    scene.set_environment(Environment::Color(Vec3::ONE));

    for (width, height) in [(0, 32), (32, 0), (1 << 20, 1 << 20)] {
        let unusable = Camera { width, height, ..camera };
        rejected(r.render(&scene, &unusable, &settings), "an unusable resolution");
        rejected(r.instance_masks(&scene, &unusable, &[vec![instance]]), "an unusable resolution");
    }
    rejected(r.instance_masks(&scene, &camera, &[vec![InstanceId(5)]]), "an unknown instance");
    assert!(r.render(&scene, &camera, &settings).is_ok());
}

#[test]
fn masks_follow_labels_of_any_value() {
    let Some(ctx) = common::context() else { return };
    let mut r = Renderer::new(&ctx);
    let (mut scene, instance, camera) = cube_scene();
    let expected = r.instance_masks(&scene, &camera, &[vec![instance]]).unwrap();
    assert!(expected[0].iter().filter(|&&covered| covered).count() > 100);
    scene.instance_mut(instance).label = 3_000_000_000;
    assert_eq!(r.instance_masks(&scene, &camera, &[vec![instance]]).unwrap(), expected);
    let ids = r.render(&scene, &camera, &RenderSettings::ground_truth().outputs(Outputs::IDS)).unwrap().instance_id;
    let labelled: Vec<bool> = ids.iter().map(|&id| id == 3_000_000_000).collect();
    assert_eq!(labelled, expected[0]);
}

#[test]
fn an_instance_flattened_to_nothing_is_left_out_on_every_backend() {
    let Some(ctx) = common::context() else { return };
    let mut contexts = vec![ctx];
    contexts.extend(common::hardware_and_software().map(|(_, software)| software));
    for ctx in &contexts {
        let (mut scene, instance, camera) = cube_scene();
        let plain = Renderer::new(ctx).render(&scene, &camera, &RenderSettings::final_quality().spp(4)).unwrap();
        assert!(plain.instance_id.contains(&1));

        let cube = scene.instance(instance).mesh;
        let material = scene.instance(instance).material;
        let flat = scene.add_instance(cube, material, Affine3A::from_scale(Vec3::new(1.0, 0.0, 1.0)));
        let with_flat = Renderer::new(ctx).render(&scene, &camera, &RenderSettings::final_quality().spp(4)).unwrap();
        assert_eq!(with_flat.instance_id, plain.instance_id, "{}", ctx.adapter_name());
        assert_eq!(with_flat.color, plain.color, "{}", ctx.adapter_name());
        assert_eq!(scene.instance(flat).label, 2);
    }
}
