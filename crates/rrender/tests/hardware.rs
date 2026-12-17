mod common;

use glam::Vec3;
use rrender::{Camera, Frame, RenderSettings, Renderer, Scene};
use rrender_model::{AlphaMode, Material, Mesh, Texture};

fn agreement(a: &Frame, b: &Frame) -> f64 {
    a.instance_id.iter().zip(&b.instance_id).filter(|(x, y)| x == y).count() as f64 / a.instance_id.len() as f64
}

#[test]
fn hardware_and_software_ray_tracing_agree() {
    let Some((hw, sw)) = common::hardware_and_software() else { return };
    let (scene, camera) = rrender::demo::sphere_test(320, 180);
    let gt = RenderSettings::ground_truth();
    let (a, b) = (Renderer::new(&hw).render(&scene, &camera, &gt).unwrap(), Renderer::new(&sw).render(&scene, &camera, &gt).unwrap());
    assert!(agreement(&a, &b) > 0.999, "{}", agreement(&a, &b));
    let close = a.depth.iter().zip(&b.depth).filter(|(x, y)| (*x - *y).abs() <= 1e-4 * x.max(1.0)).count();
    assert!(close as f64 / a.depth.len() as f64 > 0.999);

    let color = RenderSettings::final_quality().spp(32);
    let mean = |f: &Frame| f.color.iter().map(|c| (c[0] + c[1] + c[2]) as f64).sum::<f64>() / f.color.len() as f64;
    let (a, b) = (Renderer::new(&hw).render(&scene, &camera, &color).unwrap(), Renderer::new(&sw).render(&scene, &camera, &color).unwrap());
    assert!((mean(&a) / mean(&b) - 1.0).abs() < 0.02, "{} vs {}", mean(&a), mean(&b));
}

#[test]
fn alpha_cutout_matches_between_hardware_and_software() {
    let Some((hw, sw)) = common::hardware_and_software() else { return };
    let mut scene = Scene::new();
    let mut data = Vec::new();
    for y in 0..64u32 {
        for x in 0..64u32 {
            let solid = ((x / 8) + (y / 8)) % 2 == 0;
            data.extend([200, 200, 200, if solid { 255 } else { 0 }]);
        }
    }
    let tex = scene.add_texture(Texture::from_rgba8(64, 64, data).unwrap()).unwrap();
    let cutout = scene.add_material(Material { alpha_mode: AlphaMode::Mask(0.5), ..Material::default().base_texture(tex) });
    let wall = scene.add_material(Material::default());
    let plane = scene.add_mesh(Mesh::plane(2.0, 1.0)).unwrap();
    scene.add_instance(plane, cutout, common::facing_camera(-3.0, 1.0));
    scene.add_instance(plane, wall, common::facing_camera(-6.0, 10.0));
    let camera = Camera::look_at(Vec3::ZERO, Vec3::NEG_Z, Vec3::Y, 0.6, 128, 128);
    let gt = RenderSettings::ground_truth();
    let (a, b) = (Renderer::new(&hw).render(&scene, &camera, &gt).unwrap(), Renderer::new(&sw).render(&scene, &camera, &gt).unwrap());
    let cutout_pixels = a.instance_id.iter().filter(|&&i| i == 1).count();
    assert!(cutout_pixels > 1000, "the cutout plane is visible");
    let behind = a.instance_id[..].iter().zip(&a.depth).filter(|(i, d)| **i == 2 && (**d - 6.0).abs() < 1e-3).count();
    assert!(behind > 1000, "the wall shows through the holes");
    assert!(agreement(&a, &b) > 0.995, "{}", agreement(&a, &b));
}
