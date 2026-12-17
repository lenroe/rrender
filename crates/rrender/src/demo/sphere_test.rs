use glam::{Affine3A, Quat, Vec3};

use super::default_sky;
use crate::scene::{Camera, Scene};
use rrender_model::{Material, Mesh, Texture};

pub fn sphere_test(width: u32, height: u32) -> (Scene, Camera) {
    let mut scene = Scene::new();
    let sphere = scene.add_mesh(Mesh::uv_sphere(1.0, 96, 48)).expect("built-in assets are valid");
    let floor = scene.add_mesh(Mesh::plane(400.0, 200.0)).expect("built-in assets are valid");
    let cube = scene.add_mesh(Mesh::cuboid(Vec3::ONE)).expect("built-in assets are valid");

    let checker = scene.add_texture(Texture::checker(512, 2, [200, 200, 200], [60, 60, 66])).expect("built-in assets are valid");
    let floor_mat = scene.add_material(Material::plastic(Vec3::ONE, 0.6).base_texture(checker));
    scene.add_instance(floor, floor_mat, Affine3A::IDENTITY);

    let materials = [
        Material::glass(1.5),
        Material::metal(Vec3::new(1.0, 0.78, 0.34), 0.25),
        Material::plastic(Vec3::new(0.8, 0.1, 0.08), 0.35),
        Material::glass(1.45).absorption(Vec3::new(0.2, 0.7, 0.4), 0.6).roughness(0.15),
        Material::metal(Vec3::splat(0.95), 0.02),
    ];
    for (i, m) in materials.into_iter().enumerate() {
        let id = scene.add_material(m);
        let x = (i as f32 - 2.0) * 2.3;
        let inst = scene.add_instance(sphere, id, Affine3A::from_translation(Vec3::new(x, 1.0, 0.0)));
        scene.instance_mut(inst).semantic = 1;
    }

    let light = scene.add_material(Material::emissive(Vec3::new(1.0, 0.85, 0.7), 12.0));
    scene.add_instance(
        cube,
        light,
        Affine3A::from_scale_rotation_translation(Vec3::new(1.5, 0.08, 1.5), Quat::IDENTITY, Vec3::new(-3.5, 3.6, 3.0)),
    );
    let box_mat = scene.add_material(Material::plastic(Vec3::new(0.2, 0.35, 0.8), 0.5));
    let b = scene.add_instance(
        cube,
        box_mat,
        Affine3A::from_scale_rotation_translation(Vec3::splat(1.2), Quat::from_rotation_y(0.6), Vec3::new(3.2, 0.6, -3.0)),
    );
    scene.instance_mut(b).semantic = 2;

    scene.set_environment(default_sky());

    let camera = Camera::look_at(Vec3::new(0.0, 3.2, 9.5), Vec3::new(0.0, 0.8, 0.0), Vec3::Y, 0.75, width, height);
    (scene, camera)
}
