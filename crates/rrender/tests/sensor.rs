mod common;

use glam::{Affine3A, Quat, Vec2, Vec3};
use rrender::sensor::{DepthSensor, SensorResponse};
use rrender::{Camera, Distortion, Outputs, RenderSettings, Renderer, Scene};
use rrender_model::{Material, Mesh};

fn wall(scene: &mut Scene, z: f32, material: rrender::MaterialId) {
    let plane = scene.add_mesh(Mesh::plane(100.0, 1.0)).unwrap();
    scene.add_instance(plane, material, common::facing_camera(z, 1.0));
}

#[test]
fn distorted_cameras_trace_the_same_rays_as_pixel_ray() {
    let Some(ctx) = common::context() else { return };
    let mut scene = Scene::new();
    let mat = scene.add_material(Material::default());
    wall(&mut scene, -5.0, mat);
    let mut r = Renderer::new(&ctx);
    for (distortion, f) in [(Distortion::BrownConrady { k1: -0.3, k2: 0.08, p1: 0.002, p2: -0.001, k3: -0.01 }, 110.0)] {
        let cam = Camera::from_intrinsics(f, f, 66.0, 47.0, 128, 96).with_distortion(distortion);
        let f = r.render(&scene, &cam, &RenderSettings::ground_truth()).unwrap();
        for y in (0..96).step_by(7) {
            for x in (0..128).step_by(7) {
                let i = (y * 128 + x) as usize;
                assert!((f.depth[i] - 5.0).abs() < 1e-3, "{distortion:?} depth {} at ({x},{y})", f.depth[i]);
                let ray = cam.pixel_ray(Vec2::new(x as f32 + 0.5, y as f32 + 0.5));
                let expected = 5.0 / -ray.z;
                assert!((f.distance[i] - expected).abs() < 2e-3 * expected, "{distortion:?} ({x},{y})");
            }
        }
    }
}

fn sensor_settings(sensor: DepthSensor) -> RenderSettings {
    RenderSettings { depth_sensor: Some(sensor), ..RenderSettings::ground_truth() }.outputs(Outputs::DEPTH | Outputs::SENSOR_DEPTH)
}

#[test]
fn second_viewpoint_casts_occlusion_shadows_on_one_side() {
    let Some(ctx) = common::context() else { return };
    let mut scene = Scene::new();
    let mat = scene.add_material(Material::default());
    wall(&mut scene, -6.0, mat);
    let cube = scene.add_mesh(Mesh::cuboid(Vec3::ONE)).unwrap();
    scene.add_instance(cube, mat, Affine3A::from_translation(Vec3::new(0.0, 0.0, -3.0)));
    let cam = Camera::look_at(Vec3::ZERO, Vec3::NEG_Z, Vec3::Y, 0.8, 128, 64);
    let sensor = DepthSensor { emitter_offset: Vec3::new(0.3, 0.0, 0.0), ..DepthSensor::active_stereo() };
    let f = Renderer::new(&ctx).render(&scene, &cam, &sensor_settings(sensor)).unwrap();

    let row = 32 * 128;
    let column = |wx: f32| cam.project(Vec3::new(wx, 0.0, -6.0)).unwrap().x as usize;
    let hole = column(-1.4);
    let lit_left = column(-2.0);
    let lit_right = column(1.5);
    assert_eq!(f.sensor_depth[row + hole], 0.0, "occlusion shadow left of the box");
    assert!((f.sensor_depth[row + lit_left] - 6.0).abs() < 1e-3);
    assert!((f.sensor_depth[row + lit_right] - 6.0).abs() < 1e-3, "no shadow on the right side");
    assert!((f.sensor_depth[row + 64] - 2.5).abs() < 1e-3, "box front face");
    assert!((f.depth[row + hole] - 6.0).abs() < 1e-3);
}

#[test]
fn glass_dark_surfaces_and_mirrors_follow_their_response() {
    let Some(ctx) = common::context() else { return };
    let cam = Camera::look_at(Vec3::ZERO, Vec3::NEG_Z, Vec3::Y, 0.4, 32, 32);
    let center = 16 * 32 + 16;
    let no_shadow = DepthSensor { emitter_offset: Vec3::ZERO, ..DepthSensor::active_stereo() };
    let mut r = Renderer::new(&ctx);
    let sensor_at_center = |r: &mut Renderer, scene: &Scene, sensor: DepthSensor| {
        r.render(scene, &cam, &sensor_settings(sensor)).unwrap().sensor_depth[center]
    };

    let mut scene = Scene::new();
    let wall_mat = scene.add_material(Material::default());
    let glass = scene.add_material(Material::glass(1.5));
    wall(&mut scene, -6.0, wall_mat);
    let cube = scene.add_mesh(Mesh::cuboid(Vec3::ONE)).unwrap();
    scene.add_instance(cube, glass, Affine3A::from_translation(Vec3::new(0.0, 0.0, -3.0)));
    for (response, expected) in [(SensorResponse::Follow, 6.0), (SensorResponse::Surface, 2.5), (SensorResponse::Invalid, 0.0)] {
        let d = sensor_at_center(&mut r, &scene, DepthSensor { transparent: response, ..no_shadow.clone() });
        assert!((d - expected).abs() < 1e-3, "glass {response:?}: {d}");
    }

    let mut scene = Scene::new();
    let dark = scene.add_material(Material::diffuse(Vec3::splat(0.01)));
    wall(&mut scene, -6.0, dark);
    assert_eq!(sensor_at_center(&mut r, &scene, no_shadow.clone()), 0.0);

    let mut scene = Scene::new();
    let wall_mat = scene.add_material(Material::default());
    let mirror = scene.add_material(Material::metal(Vec3::splat(0.95), 0.0));
    let plane = scene.add_mesh(Mesh::plane(1.0, 1.0)).unwrap();
    let n = Vec3::new(1.0, 0.0, 1.0).normalize();
    scene.add_instance(plane, mirror, Affine3A::from_rotation_translation(Quat::from_rotation_arc(Vec3::Y, n), Vec3::new(0.0, 0.0, -3.0)));
    let big = scene.add_mesh(Mesh::plane(20.0, 1.0)).unwrap();
    scene.add_instance(
        big,
        wall_mat,
        Affine3A::from_rotation_translation(Quat::from_rotation_arc(Vec3::Y, Vec3::NEG_X), Vec3::new(2.0, 0.0, -3.0)),
    );
    let d = cam.pixel_ray(Vec2::new(16.5, 16.5));
    let t = n.dot(Vec3::new(0.0, 0.0, -3.0)) / n.dot(d);
    let reflected = d - 2.0 * d.dot(n) * n;
    let s = (2.0 - t * d.x) / reflected.x;
    let (surface, virtual_image) = (t * -d.z, (t + s) * -d.z);
    for (response, expected) in
        [(SensorResponse::Follow, virtual_image), (SensorResponse::Surface, surface), (SensorResponse::Invalid, 0.0)]
    {
        let d = sensor_at_center(&mut r, &scene, DepthSensor { mirror: response, ..no_shadow.clone() });
        assert!((d - expected).abs() < 1e-3, "mirror {response:?}: {d}");
    }
}

#[test]
fn sensor_depth_is_only_returned_with_a_sensor() {
    let Some(ctx) = common::context() else { return };
    let (scene, camera) = rrender::demo::sphere_test(32, 32);
    let f = Renderer::new(&ctx).render(&scene, &camera, &RenderSettings::ground_truth()).unwrap();
    assert!(f.sensor_depth.is_empty() && !f.depth.is_empty());
}
