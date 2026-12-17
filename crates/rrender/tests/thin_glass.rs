mod common;

use glam::{Affine3A, Quat, Vec3};
use rrender::{Camera, Environment, Light, Outputs, RenderSettings, Renderer, Scene};
use rrender_model::{Material, Mesh};

fn channel_means(frame: &rrender::Frame, cutoff: f32) -> [f64; 3] {
    let lit: Vec<&[f32; 4]> = frame.color.iter().filter(|c| c[0] + c[1] + c[2] < 3.0 * cutoff).collect();
    let mut sum = [0.0; 3];
    for c in &lit {
        for (s, v) in sum.iter_mut().zip(c.iter()) {
            *s += *v as f64;
        }
    }
    sum.map(|s| s / lit.len() as f64)
}

fn mean(c: [f64; 3]) -> f64 {
    (c[0] + c[1] + c[2]) / 3.0
}

fn fresnel(cos_i: f64, ior: f64) -> f64 {
    let sin2_t = (1.0 - cos_i * cos_i) / (ior * ior);
    let cos_t = (1.0 - sin2_t).sqrt();
    let rs = (cos_i - ior * cos_t) / (cos_i + ior * cos_t);
    let rp = (ior * cos_i - cos_t) / (ior * cos_i + cos_t);
    0.5 * (rs * rs + rp * rp)
}

fn pane_transmittance(cos_i: f64, ior: f64) -> f64 {
    let f = fresnel(cos_i, ior);
    1.0 - 2.0 * f / (1.0 + f)
}

#[derive(Clone, Copy)]
enum Source {
    Panel { textured: bool },
    Sun { angle: f32 },
}

fn window(r: &mut Renderer, pane: Option<Material>, source: Source, extra: impl FnOnce(&mut Scene)) -> rrender::Frame {
    window_with_bounces(r, 1, pane, source, extra)
}

fn window_with_bounces(
    r: &mut Renderer,
    bounces: u32,
    pane: Option<Material>,
    source: Source,
    extra: impl FnOnce(&mut Scene),
) -> rrender::Frame {
    let mut scene = Scene::new();
    let floor = scene.add_mesh(Mesh::plane(4.0, 1.0)).unwrap();
    let white = scene.add_material(Material::diffuse(Vec3::splat(0.8)));
    scene.add_instance(floor, white, Affine3A::IDENTITY);
    if let Some(pane) = pane {
        let sheet = scene.add_mesh(Mesh::plane(40.0, 1.0)).unwrap();
        let glass = scene.add_material(pane);
        scene.add_instance(sheet, glass, Affine3A::from_translation(Vec3::new(0.0, 0.8, 0.0)));
    }
    match source {
        Source::Panel { textured } => {
            let panel = scene.add_mesh(Mesh::plane(0.6, 1.0)).unwrap();
            let mut glow = Material::emissive(Vec3::new(1.0, 0.9, 0.8), 6.0);
            if textured {
                glow.emission_texture = Some(scene.add_texture(rrender_model::Texture::from_rgba8(1, 1, vec![255; 4]).unwrap()).unwrap());
            }
            let glow = scene.add_material(glow);
            let t = Affine3A::from_rotation_translation(Quat::from_rotation_x(std::f32::consts::PI - 0.4), Vec3::new(0.3, 1.5, -0.2));
            scene.add_instance(panel, glow, t);
        }
        Source::Sun { angle } => scene.add_light(Light::Directional {
            direction: Vec3::new(angle.sin(), -angle.cos(), 0.0),
            color: Vec3::ONE,
            irradiance: 2.0,
            angular_radius: 0.0,
        }),
    }
    extra(&mut scene);
    scene.set_environment(Environment::Color(Vec3::ZERO));
    let camera = Camera::look_at(Vec3::new(0.0, 0.6, 1.6), Vec3::new(0.0, 0.0, 0.0), Vec3::Y, 0.9, 64, 48);
    let settings = RenderSettings::final_quality().spp(4096).bounces(bounces);
    r.render(&scene, &camera, &settings.outputs(Outputs::COLOR)).unwrap()
}

fn stack_of_panes(count: usize, pane: Material) -> impl FnOnce(&mut Scene) {
    move |scene: &mut Scene| {
        let sheet = scene.add_mesh(Mesh::plane(40.0, 1.0)).unwrap();
        let glass = scene.add_material(pane);
        for k in 0..count {
            scene.add_instance(sheet, glass, Affine3A::from_translation(Vec3::new(0.0, 0.8 + 0.02 * k as f32, 0.0)));
        }
    }
}

#[test]
fn light_sampling_and_bsdf_sampling_light_a_floor_through_a_window_alike() {
    let Some(ctx) = common::context() else { return };
    let r = &mut Renderer::new(&ctx);
    let pane = Material::thin_glass(Vec3::new(0.9, 0.95, 0.85));
    let sampled = mean(channel_means(&window(r, Some(pane.clone()), Source::Panel { textured: false }, |_| {}), 5.0));
    let bsdf_only = mean(channel_means(&window(r, Some(pane), Source::Panel { textured: true }, |_| {}), 5.0));
    assert!(sampled > 0.05, "lit: {sampled}");
    assert!((sampled / bsdf_only - 1.0).abs() < 0.005, "light sampling {sampled:.5}, BSDF sampling only {bsdf_only:.5}");
}

#[test]
fn a_pane_passes_its_tint_and_fresnel_transmittance() {
    let Some(ctx) = common::context() else { return };
    let r = &mut Renderer::new(&ctx);
    let tint = Vec3::new(0.9, 0.6, 0.3);
    let open = channel_means(&window(r, None, Source::Panel { textured: false }, |_| {}), 5.0);
    let clear = Material { ior: 1.0, ..Material::thin_glass(tint) };
    let tinted = channel_means(&window(r, Some(clear), Source::Panel { textured: false }, |_| {}), 5.0);
    for k in 0..3 {
        let expected = open[k] * tint[k] as f64;
        assert!((tinted[k] / expected - 1.0).abs() < 0.003, "channel {k}: {tinted:?} vs open {open:?} × {tint}");
    }
    for angle in [0.0f32, 0.7, 1.2] {
        let sun = Source::Sun { angle };
        let open = mean(channel_means(&window(r, None, sun, |_| {}), 5.0));
        let through = mean(channel_means(&window(r, Some(Material::thin_glass(Vec3::ONE)), sun, |_| {}), 5.0));
        let expected = open * pane_transmittance(angle.cos() as f64, 1.5);
        assert!(open > 0.05, "lit: {open}");
        assert!((through / expected - 1.0).abs() < 0.001, "sun at {angle}: {through:.5}, expected {expected:.5}");
    }
}

#[test]
fn panes_in_a_row_multiply_and_opaque_surfaces_behind_them_still_shadow() {
    let Some(ctx) = common::context() else { return };
    let r = &mut Renderer::new(&ctx);
    let sun = Source::Sun { angle: 0.5 };
    let pane = || Material::thin_glass(Vec3::new(0.8, 0.8, 0.8));
    let add_pane = |height: f32| {
        move |scene: &mut Scene| {
            let sheet = scene.add_mesh(Mesh::plane(40.0, 1.0)).unwrap();
            let glass = scene.add_material(pane());
            scene.add_instance(sheet, glass, Affine3A::from_translation(Vec3::new(0.0, height, 0.0)));
        }
    };
    let one = mean(channel_means(&window(r, Some(pane()), sun, |_| {}), 5.0));
    let two = mean(channel_means(&window(r, Some(pane()), sun, add_pane(1.2)), 5.0));
    let t = 0.8 * pane_transmittance(0.5f64.cos(), 1.5);
    assert!((two / (one * t) - 1.0).abs() < 0.001, "one pane {one:.5}, two {two:.5}, expected ratio {t:.4}");
    let roofed = mean(channel_means(
        &window(r, Some(pane()), sun, |scene| {
            let roof = scene.add_mesh(Mesh::plane(40.0, 1.0)).unwrap();
            let black = scene.add_material(Material::diffuse(Vec3::ZERO));
            scene.add_instance(roof, black, Affine3A::from_translation(Vec3::new(0.0, 2.0, 0.0)));
        }),
        5.0,
    ));
    assert_eq!(roofed, 0.0);
}

#[test]
fn thin_glass_creates_no_energy() {
    let Some(ctx) = common::context() else { return };
    let mut r = Renderer::new(&ctx);
    let clear = common::furnace(&mut r, Material::thin_glass(Vec3::ONE), true);
    assert!((clear - 1.0).abs() < 0.005, "clear: {clear}");
    let tint = 0.5;
    let tinted = common::furnace(&mut r, Material::thin_glass(Vec3::splat(tint as f32)), true) as f64;
    let reflected = 1.0 - pane_transmittance(1.0, 1.5);
    let expected = reflected + (1.0 - reflected) * tint * tint;
    assert!((tinted - expected).abs() < 0.01, "tinted: {tinted}, expected {expected}");

    let mut scene = Scene::new();
    let sheet = scene.add_mesh(Mesh::plane(1.0, 1.0)).unwrap();
    let glass = scene.add_material(Material::thin_glass(Vec3::ONE));
    scene.add_instance(sheet, glass, common::facing_camera(0.0, 1.0));
    scene.set_environment(Environment::Color(Vec3::splat(0.7)));
    let camera = Camera::look_at(Vec3::new(0.0, 0.0, 2.0), Vec3::ZERO, Vec3::Y, 0.3, 32, 32);
    let f = r.render(&scene, &camera, &RenderSettings::final_quality().spp(256).outputs(Outputs::COLOR)).unwrap();
    let center = channel_means(&f, 10.0);
    assert!((mean(center) / 0.7 - 1.0).abs() < 0.002, "{center:?}");
}

#[test]
fn subsurface_renders_see_through_windows_like_plain_ones() {
    let Some(ctx) = common::context() else { return };
    let r = &mut Renderer::new(&ctx);
    let wax = |scene: &mut Scene| {
        let block = scene.add_mesh(Mesh::cuboid(Vec3::new(0.3, 0.2, 0.3))).unwrap();
        let m = scene.add_material(Material::plastic(Vec3::new(0.9, 0.6, 0.4), 0.4).subsurface(1.0, Vec3::new(0.08, 0.04, 0.02)));
        scene.add_instance(block, m, Affine3A::from_translation(Vec3::new(0.0, 0.1, 0.0)));
    };
    let pane = Material::thin_glass(Vec3::new(0.95, 0.9, 0.85));
    let sampled = mean(channel_means(&window(r, Some(pane.clone()), Source::Panel { textured: false }, wax), 5.0));
    let bsdf_only = mean(channel_means(&window(r, Some(pane.clone()), Source::Panel { textured: true }, wax), 5.0));
    assert!((sampled / bsdf_only - 1.0).abs() < 0.01, "subsurface: light sampling {sampled:.5}, BSDF only {bsdf_only:.5}");
}

#[test]
fn the_sky_behind_a_tinted_pane_is_tinted_whether_or_not_the_sky_itself_is_shown() {
    let Some(ctx) = common::context() else { return };
    let mut r = Renderer::new(&ctx);
    let (sky, tint) = (0.7, Vec3::new(0.9, 0.6, 0.3));
    let reflected = 1.0 - pane_transmittance(1.0, 1.5);
    let behind = |pane: Material, show_environment: bool, r: &mut Renderer| {
        let mut scene = Scene::new();
        let sheet = scene.add_mesh(Mesh::plane(1.0, 1.0)).unwrap();
        let glass = scene.add_material(pane);
        scene.add_instance(sheet, glass, common::facing_camera(0.0, 1.0));
        scene.set_environment(Environment::Color(Vec3::splat(sky)));
        let camera = Camera::look_at(Vec3::new(0.0, 0.0, 2.0), Vec3::ZERO, Vec3::Y, 0.3, 32, 32);
        let settings = RenderSettings { show_environment, ..RenderSettings::final_quality().spp(1024).outputs(Outputs::COLOR) };
        let f = r.render(&scene, &camera, &settings).unwrap();
        assert!(f.color.iter().all(|c| c[3] == 1.0), "the pane covers every pixel");
        channel_means(&f, 10.0)
    };
    for show_environment in [true, false] {
        let seen = behind(Material::thin_glass(tint), show_environment, &mut r);
        for k in 0..3 {
            let expected = sky as f64 * (reflected + (1.0 - reflected) * tint[k] as f64);
            assert!((seen[k] / expected - 1.0).abs() < 0.01, "shown {show_environment}, channel {k}: {seen:?}, expected {expected:.4}");
        }
    }
    let thick = behind(Material::glass(1.0001), false, &mut r);
    assert!((mean(thick) / sky as f64 - 1.0).abs() < 0.01, "thick glass shows the hidden sky as well: {thick:?}");
}

#[test]
fn more_panes_than_pass_for_free_cost_bounces_instead_of_light() {
    let Some(ctx) = common::context() else { return };
    let r = &mut Renderer::new(&ctx);
    let (panes, tint) = (12, 0.9f64);
    let pane = || Material { ior: 1.0, ..Material::thin_glass(Vec3::splat(tint as f32)) };
    let expected = tint.powi(panes as i32);

    let sun = Source::Sun { angle: 0.3 };
    let open = mean(channel_means(&window_with_bounces(r, 16, None, sun, |_| {}), 5.0));
    let stacked = mean(channel_means(&window_with_bounces(r, 16, None, sun, stack_of_panes(panes, pane())), 5.0));
    assert!((stacked / (open * expected) - 1.0).abs() < 0.002, "sun: open {open:.5}, behind the stack {stacked:.5}");

    let behind_stack = |textured: bool, r: &mut Renderer| {
        mean(channel_means(&window_with_bounces(r, 16, None, Source::Panel { textured }, stack_of_panes(panes, pane())), 5.0))
    };
    let open = mean(channel_means(&window_with_bounces(r, 16, None, Source::Panel { textured: false }, |_| {}), 5.0));
    let (sampled, bsdf_only) = (behind_stack(false, r), behind_stack(true, r));
    assert!((sampled / (open * expected) - 1.0).abs() < 0.003, "panel: open {open:.5}, behind the stack {sampled:.5}");
    assert!((sampled / bsdf_only - 1.0).abs() < 0.005, "light sampling {sampled:.5}, BSDF sampling only {bsdf_only:.5}");

    let too_few_bounces = mean(channel_means(&window_with_bounces(r, 2, None, sun, stack_of_panes(panes, pane())), 5.0));
    assert_eq!(too_few_bounces, 0.0, "8 panes pass for free and 2 bounces buy one more");
}

#[test]
fn a_finish_on_a_pane_dims_or_blocks_the_light_behind_it() {
    let Some(ctx) = common::context() else { return };
    let r = &mut Renderer::new(&ctx);
    let sun = Source::Sun { angle: 0.3 };
    let everywhere = |scene: &mut Scene| scene.add_texture(rrender_model::Texture::from_rgba8(1, 1, vec![255; 4]).unwrap()).unwrap();
    let floor = |frame: &rrender::Frame| -> f64 {
        let rows_below_the_horizon = &frame.color[frame.color.len() / 2..];
        rows_below_the_horizon.iter().map(|c| (c[0] + c[1] + c[2]) as f64 / 3.0).sum::<f64>() / rows_below_the_horizon.len() as f64
    };
    let coated = |layer: fn(rrender_model::FinishLayer) -> rrender_model::FinishLayer, r: &mut Renderer| {
        let mut finished = None;
        let frame = window(r, None, sun, |scene| {
            let mask = rrender_model::Mask::Texture(everywhere(scene));
            let base = rrender_model::FinishLayer { threshold: 0.5, softness: 0.01, ..rrender_model::FinishLayer::new(mask, 1.0) };
            let pane = Material { ior: 1.0, ..Material::thin_glass(Vec3::ONE) }.with_finish(layer(base));
            finished = Some(pane.clone());
            stack_of_panes(1, pane)(scene);
        });
        assert!(finished.is_some_and(|m| m.is_thin_glass()));
        floor(&frame)
    };
    let open = floor(&window(r, None, sun, |_| {}));
    let dusty = coated(|l| rrender_model::FinishLayer { color: Some(Vec3::splat(0.5)), ..l }, r);
    assert!((dusty / (0.5 * open) - 1.0).abs() < 0.002, "open {open:.5}, behind dust {dusty:.5}");
    let frosted = coated(|l| rrender_model::FinishLayer { roughness: Some(0.5), ..l }, r);
    assert_eq!(frosted, 0.0, "a rough pane scatters the sun, so no shadow ray passes straight through");
}
