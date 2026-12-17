mod common;

use glam::{Affine3A, Vec3};
use rrender::{Camera, Environment, Light, Outputs, RenderSettings, Renderer, Scene};
use rrender_model::{Material, Mesh};

fn mean(frame: &rrender::Frame) -> f64 {
    frame.color.iter().map(|c| (c[0] + c[1] + c[2]) as f64 / 3.0).sum::<f64>() / frame.color.len() as f64
}

fn floor_under(r: &mut Renderer, light: Light) -> rrender::Frame {
    let mut scene = Scene::new();
    let floor = scene.add_mesh(Mesh::plane(4.0, 1.0)).unwrap();
    let white = scene.add_material(Material::diffuse(Vec3::splat(0.8)));
    scene.add_instance(floor, white, Affine3A::IDENTITY);
    scene.add_light(light);
    scene.set_environment(Environment::Color(Vec3::ZERO));
    let camera = Camera::look_at(Vec3::new(0.0, 2.5, 2.5), Vec3::new(0.0, 0.0, 1.5), Vec3::Y, 0.5, 64, 48);
    let settings = RenderSettings::final_quality().spp(512).bounces(1).outputs(Outputs::COLOR);
    r.render(&scene, &camera, &settings).unwrap()
}

#[test]
fn sphere_lights_light_like_points_of_the_same_intensity() {
    let Some(ctx) = common::context() else { return };
    let r = &mut Renderer::new(&ctx);
    let (position, color, intensity) = (Vec3::new(0.0, 0.8, 0.0), Vec3::new(1.0, 0.9, 0.8), 2.0);
    let point = mean(&floor_under(r, Light::Point { position, color, intensity, radius: 0.0 }));
    let sphere = mean(&floor_under(r, Light::Point { position, color, intensity, radius: 0.25 }));
    assert!(point > 0.05, "lit: {point}");
    assert!((sphere / point - 1.0).abs() < 0.01, "point {point:.5} sphere {sphere:.5}");

    let spot = |radius| Light::Spot { position, direction: Vec3::NEG_Y, color, intensity, inner_angle: 0.9, outer_angle: 1.1, radius };
    let (spot_point, spot_sphere) = (mean(&floor_under(r, spot(0.0))), mean(&floor_under(r, spot(0.25))));
    assert!(spot_point < point, "the cone cuts off light");
    assert!((spot_sphere / spot_point - 1.0).abs() < 0.01, "spot point {spot_point:.5} sphere {spot_sphere:.5}");
}

#[test]
fn the_camera_sees_a_sphere_light_with_its_radiance() {
    let Some(ctx) = common::context() else { return };
    let mut scene = Scene::new();
    let (intensity, radius) = (3.0, 0.5);
    scene.add_light(Light::Point { position: Vec3::ZERO, color: Vec3::ONE, intensity, radius });
    scene.set_environment(Environment::Color(Vec3::ZERO));
    let camera = Camera::look_at(Vec3::new(0.0, 0.0, 4.0), Vec3::ZERO, Vec3::Y, 0.3, 33, 33);
    let settings = RenderSettings::final_quality().spp(16).outputs(Outputs::COLOR);
    let frame = Renderer::new(&ctx).render(&scene, &camera, &settings).unwrap();
    let center = frame.color[16 * 33 + 16];
    let expected = intensity / (std::f32::consts::PI * radius * radius);
    assert!((center[0] - expected).abs() < 1e-3 * expected, "center {center:?}, expected {expected}");
    assert_eq!(frame.color[0][0], 0.0, "corner sees the black background");
}

#[test]
fn hidden_lights_and_spots_seen_from_behind_show_the_background() {
    let Some(ctx) = common::context() else { return };
    let gray = Vec3::splat(0.5);
    let camera = Camera::look_at(Vec3::new(0.0, 0.0, 4.0), Vec3::ZERO, Vec3::Y, 0.3, 33, 33);
    let center = |light: Light, show_lights: bool| {
        let mut scene = Scene::new();
        scene.add_light(light);
        scene.set_environment(Environment::Color(gray));
        let settings = RenderSettings { show_lights, ..RenderSettings::final_quality().spp(4).outputs(Outputs::COLOR) };
        Renderer::new(&ctx).render(&scene, &camera, &settings).unwrap().color[16 * 33 + 16]
    };
    let ball = Light::Point { position: Vec3::ZERO, color: Vec3::ONE, intensity: 3.0, radius: 0.5 };
    assert!(center(ball.clone(), true)[0] > 1.0, "visible");
    assert!((center(ball, false)[0] - 0.5).abs() < 1e-4, "hidden: the camera sees the background");
    let spot = Light::Spot {
        position: Vec3::ZERO,
        direction: Vec3::NEG_Z,
        color: Vec3::ONE,
        intensity: 3.0,
        inner_angle: 0.3,
        outer_angle: 0.5,
        radius: 0.5,
    };
    assert!((center(spot, true)[0] - 0.5).abs() < 1e-4, "spot from behind is not a black ball");
}

fn quarters(frame: &rrender::Frame) -> [f64; 4] {
    let (w, h) = (frame.width as usize, frame.height as usize);
    let mut q = [0.0; 4];
    for (i, c) in frame.color.iter().enumerate() {
        let (x, y) = (i % w, i / w);
        q[(x * 2 / w) + 2 * (y * 2 / h)] += (c[0] + c[1] + c[2]) as f64 / 3.0;
    }
    q.map(|v| v / (w * h / 4) as f64)
}

#[test]
fn many_lights_add_up_like_each_light_alone() {
    let Some(ctx) = common::context() else { return };
    let r = &mut Renderer::new(&ctx);
    enum Source {
        Light(Light),
        Panel(Vec3, f32),
    }
    let mut sources = Vec::new();
    for k in 0..6 {
        let x = -1.5 + 0.6 * k as f32;
        let position = Vec3::new(x, 0.3 + 0.2 * (k % 3) as f32, 1.0 + 0.4 * (k % 2) as f32);
        let color = Vec3::new(1.0, 0.5 + 0.1 * k as f32, 0.4);
        sources.push(Source::Light(Light::Point { position, color, intensity: 0.3 + 0.2 * k as f32, radius: 0.05 * (k % 2) as f32 }));
    }
    let spot = Light::Spot {
        position: Vec3::new(0.5, 1.0, 2.0),
        direction: Vec3::new(0.2, -1.0, -0.3),
        color: Vec3::ONE,
        intensity: 2.0,
        inner_angle: 0.4,
        outer_angle: 0.6,
        radius: 0.0,
    };
    sources.push(Source::Light(spot));
    sources.push(Source::Light(Light::Directional {
        direction: Vec3::new(0.3, -1.0, -0.2).normalize(),
        color: Vec3::new(1.0, 0.9, 0.8),
        irradiance: 0.3,
        angular_radius: 0.02,
    }));
    sources.push(Source::Light(Light::Point { position: Vec3::new(0.0, -0.5, 1.5), color: Vec3::ONE, intensity: 5.0, radius: 0.0 }));
    sources.push(Source::Panel(Vec3::new(-0.8, 0.5, 1.8), 4.0));
    sources.push(Source::Panel(Vec3::new(0.9, 0.35, 0.9), 2.0));

    let render = |r: &mut Renderer, chosen: &[usize]| {
        let mut scene = Scene::new();
        let floor = scene.add_mesh(Mesh::plane(6.0, 1.0)).unwrap();
        let white = scene.add_material(Material::diffuse(Vec3::splat(0.8)));
        scene.add_instance(floor, white, Affine3A::IDENTITY);
        let panel = scene.add_mesh(Mesh::plane(0.3, 1.0)).unwrap();
        for (k, s) in sources.iter().enumerate() {
            let on = chosen.contains(&k);
            match s {
                Source::Light(l) if on => scene.add_light(l.clone()),
                Source::Light(_) => {}
                Source::Panel(p, strength) => {
                    let emission_strength = if on { *strength } else { 0.0 };
                    let glow = scene.add_material(Material { emission: Vec3::ONE, emission_strength, ..Material::diffuse(Vec3::ZERO) });
                    let t = Affine3A::from_rotation_translation(glam::Quat::from_rotation_x(2.6), *p);
                    scene.add_instance(panel, glow, t);
                }
            }
        }
        scene.set_environment(Environment::Color(Vec3::ZERO));
        let camera = Camera::look_at(Vec3::new(0.0, 2.5, 3.5), Vec3::new(0.0, 0.0, 1.0), Vec3::Y, 0.6, 64, 48);
        let settings = RenderSettings { show_lights: false, ..RenderSettings::final_quality().spp(4096).bounces(1) };
        quarters(&r.render(&scene, &camera, &settings.outputs(Outputs::COLOR)).unwrap())
    };
    let all = render(r, &(0..sources.len()).collect::<Vec<_>>());
    let mut sum = [0.0; 4];
    for k in 0..sources.len() {
        for (acc, v) in sum.iter_mut().zip(render(r, &[k])) {
            *acc += v;
        }
    }
    for (a, s) in all.iter().zip(sum) {
        assert!(*a > 0.01, "lit: {all:?}");
        assert!((a / s - 1.0).abs() < 0.003, "together {all:?}, sum of each alone {sum:?}");
    }
}

fn torus(center: Vec3, major: f32, minor: f32) -> Mesh {
    let (around, across) = (64u32, 8u32);
    let mut positions = Vec::new();
    for i in 0..around {
        let (s, c) = (std::f32::consts::TAU * i as f32 / around as f32).sin_cos();
        for j in 0..across {
            let (ts, tc) = (std::f32::consts::TAU * j as f32 / across as f32).sin_cos();
            let r = major + minor * tc;
            positions.push(center + Vec3::new(r * c, minor * ts, r * s));
        }
    }
    let at = |i: u32, j: u32| (i % around) * across + j % across;
    let mut indices = Vec::new();
    for i in 0..around {
        for j in 0..across {
            indices.extend([at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j), at(i + 1, j + 1), at(i, j + 1)]);
        }
    }
    Mesh::new(positions, indices)
}

#[test]
fn nearby_emitters_light_as_much_through_light_sampling_as_without() {
    let Some(ctx) = common::context() else { return };
    let r = &mut Renderer::new(&ctx);
    let mut plate_brightness = |textured: bool| {
        let mut scene = Scene::new();
        let plate = scene.add_mesh(Mesh::plane(1.0, 1.0)).unwrap();
        let white = scene.add_material(Material::diffuse(Vec3::splat(0.8)));
        scene.add_instance(plate, white, Affine3A::IDENTITY);
        let tube = scene.add_mesh(torus(Vec3::new(0.0, 0.035, 0.0), 0.3, 0.0075)).unwrap();
        let mut neon = Material::emissive(Vec3::new(1.0, 0.1, 0.4), 45.0);
        if textured {
            neon.emission_texture = Some(scene.add_texture(rrender_model::Texture::from_rgba8(1, 1, vec![255; 4]).unwrap()).unwrap());
        }
        let neon = scene.add_material(neon);
        scene.add_instance(tube, neon, Affine3A::IDENTITY);
        scene.set_environment(Environment::Color(Vec3::ZERO));
        let camera = Camera::look_at(Vec3::new(0.0, 1.2, 0.01), Vec3::ZERO, Vec3::Y, 0.8, 64, 64);
        let settings = RenderSettings::final_quality().spp(4096).bounces(1);
        let frame = r.render(&scene, &camera, &settings.outputs(Outputs::COLOR)).unwrap();
        let plate: Vec<f64> = frame.color.iter().map(|c| (c[0] + c[1] + c[2]) as f64 / 3.0).filter(|&v| v < 5.0).collect();
        plate.iter().sum::<f64>() / plate.len() as f64
    };
    let sampled = plate_brightness(false);
    let bsdf_only = plate_brightness(true);
    assert!(sampled > 0.1, "lit: {sampled}");
    assert!((sampled / bsdf_only - 1.0).abs() < 0.01, "light sampling {sampled:.4}, BSDF sampling only {bsdf_only:.4}");
}

#[test]
fn an_environment_map_lights_a_floor_with_its_irradiance_however_bright_its_sun() {
    let Some(ctx) = common::context() else { return };
    let (width, height) = (64usize, 32usize);
    let mut data = vec![Vec3::ZERO; width * height];
    for (i, texel) in data.iter_mut().enumerate() {
        let (x, y) = (i % width, i / width);
        if y < height / 2 {
            *texel = Vec3::splat(0.2 + 0.05 * (x % 8) as f32);
        }
        if (20..23).contains(&x) && (5..8).contains(&y) {
            *texel = Vec3::splat(4.0e5);
        }
    }
    let image = rrender::HdrImage { width: width as u32, height: height as u32, data };
    let (albedo, intensity) = (0.5, 1.5);
    let expected = (albedo * intensity * image.upward_irradiance() / std::f32::consts::PI) as f64;

    let mut scene = Scene::new();
    let floor = scene.add_mesh(Mesh::plane(4.0, 1.0)).unwrap();
    let matte = scene.add_material(Material { ior: 1.0, ..Material::diffuse(Vec3::splat(albedo)) });
    scene.add_instance(floor, matte, Affine3A::IDENTITY);
    scene.set_environment(Environment::Hdri { image: std::sync::Arc::new(image), intensity, rotation: 0.8 });
    let camera = Camera::look_at(Vec3::new(0.0, 1.0, 0.0), Vec3::ZERO, Vec3::NEG_Z, 0.5, 32, 32);
    let settings = RenderSettings::final_quality().spp(4096).bounces(1).outputs(Outputs::COLOR);
    let seen = mean(&Renderer::new(&ctx).render(&scene, &camera, &settings).unwrap());
    assert!((seen / expected - 1.0).abs() < 0.02, "floor radiance {seen}, expected {expected}");

    let up = Camera::look_at(Vec3::new(0.0, 1.0, 0.0), Vec3::new(0.0, 2.0, 0.0), Vec3::Z, 2.0, 96, 96);
    let sky = Renderer::new(&ctx).render(&scene, &up, &settings.spp(16)).unwrap();
    let brightest = sky.color.iter().map(|c| c[1]).fold(0.0, f32::max);
    assert!((brightest / (intensity * 4.0e5) - 1.0).abs() < 0.01, "the sun is seen at {brightest}");
}
