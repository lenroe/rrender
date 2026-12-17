mod common;

use glam::{Affine3A, Vec2, Vec3};
use rrender::{Camera, RenderSettings, Renderer, Scene};
use rrender_model::{Material, Mesh};

#[test]
fn plane_depth_is_constant_and_distance_follows_ray_angle() {
    let Some(ctx) = common::context() else { return };
    let mut scene = Scene::new();
    let plane = scene.add_mesh(Mesh::plane(100.0, 1.0)).unwrap();
    let mat = scene.add_material(Material::default());
    scene.add_instance(plane, mat, common::facing_camera(-5.0, 1.0));
    let cam = Camera::look_at(Vec3::ZERO, Vec3::NEG_Z, Vec3::Y, 1.2, 160, 120);
    let frame = Renderer::new(&ctx).render(&scene, &cam, &RenderSettings::ground_truth()).unwrap();

    for y in 0..cam.height {
        for x in 0..cam.width {
            let i = (y * cam.width + x) as usize;
            assert_eq!(frame.instance_id[i], 1);
            assert!((frame.depth[i] - 5.0).abs() < 1e-4, "z at ({x},{y}) = {}", frame.depth[i]);
            let cos = -cam.pixel_ray(Vec2::new(x as f32 + 0.5, y as f32 + 0.5)).z;
            assert!((frame.distance[i] - 5.0 / cos).abs() < 1e-3);
            let n = Vec3::from(frame.normal[i]);
            assert!((n - Vec3::Z).length() < 1e-4, "normal {n}");
        }
    }
}

#[test]
fn sphere_depth_matches_analytic_intersection() {
    let Some(ctx) = common::context() else { return };
    let (center, radius) = (Vec3::new(0.3, -0.2, -4.0), 1.0);
    let mut scene = Scene::new();
    let sphere = scene.add_mesh(Mesh::uv_sphere(radius, 512, 256)).unwrap();
    let mat = scene.add_material(Material::default());
    scene.add_instance(sphere, mat, Affine3A::from_translation(center));
    let cam = Camera::look_at(Vec3::ZERO, Vec3::NEG_Z, Vec3::Y, 0.8, 128, 128);
    let frame = Renderer::new(&ctx).render(&scene, &cam, &RenderSettings::ground_truth()).unwrap();

    let mut checked = 0;
    let mut max_err: f32 = 0.0;
    for y in 0..cam.height {
        for x in 0..cam.width {
            let i = (y * cam.width + x) as usize;
            let d = cam.pixel_ray(Vec2::new(x as f32 + 0.5, y as f32 + 0.5));
            let b = d.dot(center);
            let disc = b * b - (center.length_squared() - radius * radius);
            if disc > 0.05 {
                let t = b - disc.sqrt();
                let z = t * -d.z;
                assert_eq!(frame.instance_id[i], 1, "miss at ({x},{y})");
                max_err = max_err.max((frame.depth[i] - z).abs());
                checked += 1;
            } else if disc < -0.05 {
                assert_eq!(frame.instance_id[i], 0, "unexpected hit at ({x},{y})");
                assert_eq!(frame.depth[i], 0.0);
            }
        }
    }
    assert!(checked > 1000);
    assert!(max_err < 1e-3, "max depth error {max_err}");
}

#[test]
fn intrinsics_and_object_transforms_place_geometry_correctly() {
    let Some(ctx) = common::context() else { return };
    let mut scene = Scene::new();
    let cube = scene.add_mesh(Mesh::cuboid(Vec3::splat(0.2))).unwrap();
    let mat = scene.add_material(Material::default());
    let mut cam = Camera::from_intrinsics(200.0, 200.0, 70.0, 50.0, 160, 120);
    cam.set_look_at(Vec3::new(1.0, 2.0, 3.0), Vec3::new(1.0, 2.0, 0.0), Vec3::Y);
    let pos = Vec3::new(1.5, 1.75, 0.0);
    scene.add_instance(cube, mat, Affine3A::from_scale_rotation_translation(Vec3::ONE, glam::Quat::IDENTITY, pos));
    let frame = Renderer::new(&ctx).render(&scene, &cam, &RenderSettings::ground_truth()).unwrap();

    let front = 3.0 - 0.1;
    let (u, v) = (200.0 * 0.5 / front + 70.0, 200.0 * 0.25 / front + 50.0);
    let i = (v as u32 * cam.width + u as u32) as usize;
    assert_eq!(frame.instance_id[i], 1);
    assert!((frame.depth[i] - front).abs() < 1e-4, "depth {}", frame.depth[i]);
    let p_cv = cam.world_to_camera_cv().transform_point3(pos);
    assert!((p_cv - Vec3::new(0.5, 0.25, 3.0)).length() < 1e-5, "{p_cv}");
}

#[test]
fn depth_can_look_through_transmissive_surfaces() {
    let Some(ctx) = common::context() else { return };
    let mut scene = Scene::new();
    let wall = scene.add_mesh(Mesh::plane(100.0, 1.0)).unwrap();
    let cube = scene.add_mesh(Mesh::cuboid(Vec3::ONE)).unwrap();
    let wall_mat = scene.add_material(Material::default());
    let glass = scene.add_material(Material::glass(1.5));
    scene.add_instance(wall, wall_mat, common::facing_camera(-6.0, 1.0));
    scene.add_instance(cube, glass, Affine3A::from_translation(Vec3::new(0.0, 0.0, -3.0)));
    let cam = Camera::look_at(Vec3::ZERO, Vec3::NEG_Z, Vec3::Y, 0.5, 64, 64);
    let mut r = Renderer::new(&ctx);
    let center = (32 * 64 + 32) as usize;

    let surface = r.render(&scene, &cam, &RenderSettings::ground_truth()).unwrap();
    assert!((surface.depth[center] - 2.5).abs() < 1e-4, "{}", surface.depth[center]);
    assert_eq!(surface.instance_id[center], 2);

    let mut settings = RenderSettings::ground_truth();
    settings.depth_through_transmissive = true;
    let through = r.render(&scene, &cam, &settings).unwrap();
    assert!((through.depth[center] - 6.0).abs() < 1e-4, "{}", through.depth[center]);
    assert_eq!(through.instance_id[center], 1, "IDs follow the surface the depth belongs to");
    assert!((Vec3::from(through.normal[center]) - Vec3::Z).length() < 1e-4);
    assert_eq!(surface.depth[0], through.depth[0]);
}
