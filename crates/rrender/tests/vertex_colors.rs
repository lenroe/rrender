mod common;

use glam::{Vec3, Vec4};
use rrender::{Camera, Context, Environment, Frame, RenderSettings, Renderer, Scene};
use rrender_model::{AlphaMode, Material, Mesh, Texture};

fn halves(alpha: f32) -> Mesh {
    let mut m = Mesh::default();
    for (x, color) in [(-0.5, Vec4::new(1.0, 0.0, 0.0, 1.0)), (0.5, Vec4::new(0.0, 1.0, 0.0, alpha))] {
        let half = Mesh::plane(1.0, 1.0).with_colors(vec![color; 4]);
        let at = glam::Affine3A::from_scale_rotation_translation(
            Vec3::new(1.0, 1.0, 2.0),
            glam::Quat::from_rotation_x(std::f32::consts::FRAC_PI_2),
            Vec3::new(x, 0.0, 0.0),
        );
        m.append_transformed(&half, at);
    }
    m
}

fn mean(frame: &Frame, x: std::ops::Range<usize>, f: impl Fn(usize) -> Vec3) -> Vec3 {
    let w = frame.width as usize;
    let pixels: Vec<usize> = (24..40).flat_map(|y| x.clone().map(move |x| y * w + x)).collect();
    pixels.iter().map(|&i| f(i)).sum::<Vec3>() / pixels.len() as f32
}

fn scene(material: impl FnOnce(&mut Scene) -> Material, alpha: f32) -> (Scene, Camera) {
    let mut scene = Scene::new();
    let mesh = scene.add_mesh(halves(alpha)).unwrap();
    let mat = material(&mut scene);
    let mat = scene.add_material(mat);
    scene.add_instance(mesh, mat, glam::Affine3A::from_translation(Vec3::new(0.0, 0.0, -2.0)));
    scene.set_environment(Environment::Color(Vec3::ONE));
    (scene, Camera::look_at(Vec3::ZERO, Vec3::NEG_Z, Vec3::Y, 0.4, 64, 64))
}

fn check(ctx: &Context) {
    let mut r = Renderer::new(ctx);
    let lambert = |c: Vec3| Material { roughness: 1.0, ior: 1.0, ..Material::diffuse(c) };
    let gt = RenderSettings::ground_truth();
    let color = RenderSettings::final_quality().spp(64).bounces(1);

    let (s, camera) = scene(|_| lambert(Vec3::new(0.5, 1.0, 1.0)), 1.0);
    let f = r.render(&s, &camera, &gt).unwrap();
    let albedo = |i: usize| Vec3::from(f.albedo[i]);
    let (left, right) = (mean(&f, 4..28, albedo), mean(&f, 36..60, albedo));
    assert!(left.abs_diff_eq(Vec3::new(0.5, 0.0, 0.0), 1e-3) && right.abs_diff_eq(Vec3::Y, 1e-3), "{left} {right}");
    let f = r.render(&s, &camera, &color).unwrap();
    let rgb = |i: usize| Vec3::from_slice(&f.color[i][..3]);
    let (left, right) = (mean(&f, 4..28, rgb), mean(&f, 36..60, rgb));
    assert!((left.x - 0.5).abs() < 0.05 && left.y < 0.01 && left.z < 0.01, "{left}");
    assert!((right.y - 1.0).abs() < 0.08 && right.x < 0.01 && right.z < 0.01, "{right}");

    let (s, camera) = scene(
        |s| {
            let gray = s.add_texture(Texture::from_rgba8(2, 2, [188, 188, 188, 255].repeat(4)).unwrap()).unwrap();
            lambert(Vec3::ONE).base_texture(gray)
        },
        1.0,
    );
    let f = r.render(&s, &camera, &gt).unwrap();
    let albedo = |i: usize| Vec3::from(f.albedo[i]);
    let (left, right) = (mean(&f, 4..28, albedo), mean(&f, 36..60, albedo));
    assert!(left.abs_diff_eq(Vec3::new(0.5, 0.0, 0.0), 0.01) && right.abs_diff_eq(Vec3::new(0.0, 0.5, 0.0), 0.01), "{left} {right}");

    let (s, camera) = scene(|_| Material { alpha_mode: AlphaMode::Mask(0.5), ..lambert(Vec3::ONE) }, 0.0);
    let f = r.render(&s, &camera, &gt).unwrap();
    let hits = |x: std::ops::Range<usize>| x.filter(|&x| f.instance_id[32 * 64 + x] == 1).count();
    assert_eq!((hits(4..28), hits(36..60)), (24, 0));
}

#[test]
fn vertex_colors_multiply_the_base_color_and_texture() {
    let Some(ctx) = common::context() else { return };
    check(&ctx);
    if ctx.hardware_ray_tracing() {
        check(&Context::headless_with(false).unwrap());
    }
}
