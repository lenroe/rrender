mod common;

use glam::{Affine3A, Quat, Vec3};
use rrender::{Camera, Environment, Outputs, RenderSettings, Renderer, Scene};
use rrender_model::{Material, Mesh};

#[test]
fn subsurface_conserves_energy() {
    let Some(ctx) = common::context() else { return };
    let mut r = Renderer::new(&ctx);
    for (roughness, radius) in [(0.5, 2.0), (0.2, 0.5), (1.0, 8.0)] {
        let e = common::furnace(&mut r, Material::plastic(Vec3::ONE, roughness).subsurface(1.0, Vec3::splat(radius)), true);
        assert!((0.97..=1.02).contains(&e), "roughness {roughness}, radius {radius}: {e}");
    }
}

fn mean(frame: &rrender::Frame) -> f64 {
    frame.color.iter().map(|c| (c[0] + c[1] + c[2]) as f64 / 3.0).sum::<f64>() / frame.color.len() as f64
}

fn panels(scene: &mut Scene, positions: &[Vec3], strength: f32, textured: bool) {
    let panel = scene.add_mesh(Mesh::plane(0.5, 1.0)).unwrap();
    let mut glow = Material::emissive(Vec3::new(1.0, 0.9, 0.8), strength);
    if textured {
        glow.emission_texture = Some(scene.add_texture(rrender_model::Texture::from_rgba8(1, 1, vec![255; 4]).unwrap()).unwrap());
    }
    let glow = scene.add_material(glow);
    for &p in positions {
        let facing = Quat::from_rotation_arc(Vec3::Y, -p.normalize());
        scene.add_instance(panel, glow, Affine3A::from_rotation_translation(facing, p));
    }
}

#[test]
fn subsurface_lights_as_much_through_light_sampling_as_without() {
    let Some(ctx) = common::context() else { return };
    let r = &mut Renderer::new(&ctx);
    let mut brightness = |material: &Material, textured: bool| {
        let mut scene = Scene::new();
        let cube = scene.add_mesh(Mesh::cuboid(Vec3::splat(0.3))).unwrap();
        let m = scene.add_material(material.clone());
        scene.add_instance(cube, m, Affine3A::from_rotation_y(0.5));
        panels(&mut scene, &[Vec3::new(0.0, 0.6, -1.0), Vec3::new(-0.9, 1.0, 0.8), Vec3::new(1.0, -0.2, 0.3)], 6.0, textured);
        scene.set_environment(Environment::Color(Vec3::ZERO));
        let camera = Camera::look_at(Vec3::new(0.2, 0.4, 1.2), Vec3::ZERO, Vec3::Y, 0.4, 64, 48);
        let settings = RenderSettings::final_quality().spp(2048).bounces(1);
        mean(&r.render(&scene, &camera, &settings.outputs(Outputs::COLOR)).unwrap())
    };
    let wax = Material::plastic(Vec3::new(0.85, 0.6, 0.4), 0.4).subsurface(1.0, Vec3::new(0.1, 0.05, 0.03));
    for (name, material) in
        [("subsurface", wax.clone()), ("half subsurface, coated", Material { subsurface: 0.5, ..wax.clearcoat(1.0, 0.1) })]
    {
        let sampled = brightness(&material, false);
        let bsdf_only = brightness(&material, true);
        assert!(sampled > 0.01, "{name} lit: {sampled}");
        assert!((sampled / bsdf_only - 1.0).abs() < 0.01, "{name}: light sampling {sampled:.5}, BSDF sampling only {bsdf_only:.5}");
    }
}

#[test]
fn light_shines_through_thin_subsurface_objects() {
    let Some(ctx) = common::context() else { return };
    let r = &mut Renderer::new(&ctx);
    let mut front = |material: Material| {
        let mut scene = Scene::new();
        let slab = scene.add_mesh(Mesh::cuboid(Vec3::new(0.4, 0.4, 0.02))).unwrap();
        let m = scene.add_material(material);
        scene.add_instance(slab, m, Affine3A::IDENTITY);
        panels(&mut scene, &[Vec3::new(0.0, 0.0, -0.3)], 10.0, false);
        scene.set_environment(Environment::Color(Vec3::ZERO));
        let camera = Camera::look_at(Vec3::new(0.0, 0.0, 1.0), Vec3::ZERO, Vec3::Y, 0.2, 32, 32);
        mean(&r.render(&scene, &camera, &RenderSettings::final_quality().spp(256).outputs(Outputs::COLOR)).unwrap())
    };
    let diffuse = front(Material::plastic(Vec3::splat(0.8), 0.5));
    let shallow = front(Material::plastic(Vec3::splat(0.8), 0.5).subsurface(1.0, Vec3::splat(0.01)));
    let deep = front(Material::plastic(Vec3::splat(0.8), 0.5).subsurface(1.0, Vec3::splat(0.1)));
    assert!(diffuse < 1e-4, "{diffuse}");
    assert!(shallow > 0.01 && deep > 2.0 * shallow, "shallow {shallow}, deep {deep}");
    assert_eq!(front(Material::plastic(Vec3::splat(0.8), 0.5)), diffuse);
}
