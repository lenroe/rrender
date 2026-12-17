mod common;

use glam::{Affine3A, Quat, Vec3};
use rrender::{Camera, Environment, Outputs, RenderSettings, Renderer, Scene};
use rrender_model::{Material, Mesh};

#[test]
fn clear_coat_conserves_energy_and_reflects() {
    let Some(ctx) = common::context() else { return };
    let mut r = Renderer::new(&ctx);
    for (base, name) in [(Material::plastic(Vec3::ONE, 0.5), "plastic"), (Material::metal(Vec3::ONE, 0.3), "metal")] {
        for roughness in [0.0, 0.1, 0.5] {
            let e = common::furnace(&mut r, base.clone().clearcoat(1.0, roughness), true);
            assert!((0.85..=1.01).contains(&e), "coated {name}, coat roughness {roughness}: {e}");
        }
    }
    let black = common::furnace(&mut r, Material::plastic(Vec3::ZERO, 1.0).clearcoat(1.0, 0.05), true);
    let uncoated = common::furnace(&mut r, Material::plastic(Vec3::ZERO, 1.0), true);
    assert!((0.03..0.12).contains(&(black - uncoated)), "coat adds {:.4}", black - uncoated);
}

fn lambert(color: Vec3) -> Material {
    Material { ior: 1.0001, ..Material::diffuse(color) }
}

#[test]
fn sheen_conserves_energy_and_takes_its_light_from_the_layers_below() {
    let Some(ctx) = common::context() else { return };
    let mut r = Renderer::new(&ctx);
    for roughness in [0.1, 0.3, 0.6, 1.0] {
        let white = Material::plastic(Vec3::ONE, 0.5).sheen(Vec3::ONE, roughness);
        let e = common::furnace(&mut r, white.clone(), true);
        assert!((0.97..=1.02).contains(&e), "sheen roughness {roughness}: {e}");
        let coated = common::furnace(&mut r, white.clearcoat(1.0, 0.1), true);
        assert!((0.85..=1.01).contains(&coated), "coated, sheen roughness {roughness}: {coated}");
    }
    let smooth = common::furnace(&mut r, lambert(Vec3::ZERO).sheen(Vec3::ONE, 0.5), true);
    let rough = common::furnace(&mut r, lambert(Vec3::ZERO).sheen(Vec3::ONE, 1.0), true);
    assert!((0.017..0.03).contains(&smooth), "{smooth}");
    assert!((0.34..0.37).contains(&rough), "{rough}");
}

#[test]
fn sheen_reflects_as_much_light_through_light_sampling_as_without() {
    let Some(ctx) = common::context() else { return };
    let r = &mut Renderer::new(&ctx);
    let mut brightness = |material: &Material, textured: bool| {
        let mut scene = Scene::new();
        let plate = scene.add_mesh(Mesh::plane(1.0, 1.0)).unwrap();
        let m = scene.add_material(material.clone());
        scene.add_instance(plate, m, Affine3A::IDENTITY);
        let panel = scene.add_mesh(Mesh::plane(0.5, 1.0)).unwrap();
        let mut glow = Material::emissive(Vec3::new(1.0, 0.9, 0.8), 8.0);
        if textured {
            glow.emission_texture = Some(scene.add_texture(rrender_model::Texture::from_rgba8(1, 1, vec![255; 4]).unwrap()).unwrap());
        }
        let glow = scene.add_material(glow);
        for p in [Vec3::new(0.0, 0.7, -1.0), Vec3::new(0.0, 1.2, 1.3), Vec3::new(1.2, 0.15, 0.0)] {
            let facing = Quat::from_rotation_arc(Vec3::Y, -p.normalize());
            scene.add_instance(panel, glow, Affine3A::from_rotation_translation(facing, p));
        }
        scene.set_environment(Environment::Color(Vec3::ZERO));
        let camera = Camera::look_at(Vec3::new(0.0, 0.3, 1.5), Vec3::ZERO, Vec3::Y, 0.5, 64, 48);
        let settings = RenderSettings::final_quality().spp(4096).bounces(1);
        let frame = r.render(&scene, &camera, &settings.outputs(Outputs::COLOR)).unwrap();
        frame.color.iter().map(|c| (c[0] + c[1] + c[2]) as f64 / 3.0).sum::<f64>() / frame.color.len() as f64
    };
    for (name, material) in [
        ("sheen over black", lambert(Vec3::ZERO).sheen(Vec3::ONE, 0.3)),
        ("rough sheen", lambert(Vec3::ZERO).sheen(Vec3::ONE, 0.9)),
        (
            "tinted sheen over coated plastic",
            Material::plastic(Vec3::splat(0.6), 0.5).clearcoat(1.0, 0.2).sheen(Vec3::new(1.0, 0.6, 0.3), 0.6),
        ),
    ] {
        let sampled = brightness(&material, false);
        let bsdf_only = brightness(&material, true);
        assert!(sampled > 0.005, "{name} lit: {sampled}");
        assert!((sampled / bsdf_only - 1.0).abs() < 0.01, "{name}: light sampling {sampled:.5}, BSDF sampling only {bsdf_only:.5}");
    }
}

#[test]
fn wear_is_deterministic_per_instance_and_leaves_ground_truth_normals() {
    let Some(ctx) = common::context() else { return };
    let mut scene = Scene::new();
    let plane = scene.add_mesh(Mesh::plane(0.2, 1.0)).unwrap();
    let clean = Material::metal(Vec3::splat(0.9), 0.05);
    let worn = scene.add_material(clean.clone().worn(1.0, 1.0, 0.0));
    let left = Affine3A::from_translation(Vec3::new(-0.11, 0.0, 0.0));
    let right = Affine3A::from_translation(Vec3::new(0.11, 0.0, 0.0));
    scene.add_instance(plane, worn, left);
    scene.add_instance(plane, worn, right);
    scene.set_environment(Environment::Hdri {
        image: std::sync::Arc::new(rrender::demo::sky(512, Vec3::new(0.2, 1.0, 0.3), 200.0)),
        intensity: 1.0,
        rotation: 0.0,
    });
    let camera = Camera::look_at(Vec3::new(0.0, 0.35, 0.05), Vec3::ZERO, Vec3::Y, 1.2, 128, 64);
    let settings = RenderSettings::final_quality().spp(16).outputs(Outputs::COLOR | Outputs::NORMAL);
    let mut r = Renderer::new(&ctx);
    let a = r.render(&scene, &camera, &settings).unwrap();
    let b = r.render(&scene, &camera, &settings).unwrap();
    assert_eq!(a.color, b.color, "deterministic");

    let half = |f: &rrender::Frame, x0: usize| -> Vec<f32> {
        (8..56).flat_map(|y| (x0..x0 + 48).map(move |x| (y, x))).map(|(y, x)| f.color[y * 128 + x][1]).collect()
    };
    let (l, rr) = (half(&a, 8), half(&a, 72));
    let diff = l.iter().zip(&rr).map(|(x, y)| (x - y).abs()).sum::<f32>() / l.len() as f32;
    assert!(diff > 1e-3, "copies look identical: {diff}");

    let clean_id = scene.add_material(clean);
    for i in [rrender::InstanceId(0), rrender::InstanceId(1)] {
        scene.instance_mut(i).material = clean_id;
    }
    let c = r.render(&scene, &camera, &settings).unwrap();
    assert_eq!(a.normal, c.normal);
    assert_ne!(a.color, c.color, "wear changes the image");
}

#[test]
fn texture_masks_are_projected_in_object_space() {
    let Some(ctx) = common::context() else { return };
    let mut scene = Scene::new();
    let data: Vec<u8> = (0..64 * 64).flat_map(|i| if i % 64 < 32 { [255u8; 4] } else { [0, 0, 0, 255] }).collect();
    let mask = scene.add_texture(rrender_model::Texture::from_rgba8(64, 64, data).unwrap()).unwrap();
    let layer = rrender_model::FinishLayer {
        threshold: 0.5,
        softness: 0.01,
        color: Some(Vec3::X),
        ..rrender_model::FinishLayer::new(rrender_model::Mask::Texture(mask), 0.2)
    };
    let mat = scene.add_material(Material::diffuse(Vec3::ONE).with_finish(layer));
    let plane = scene.add_mesh(Mesh::plane(1.0, 1.0)).unwrap();
    scene.add_instance(plane, mat, Affine3A::IDENTITY);
    let height = 0.2 / 0.25f32.tan();
    let camera = Camera::look_at(Vec3::new(0.0, height, 0.0), Vec3::ZERO, Vec3::NEG_Z, 0.5, 64, 64);
    let f = Renderer::new(&ctx).render(&scene, &camera, &RenderSettings::ground_truth().outputs(Outputs::ALBEDO)).unwrap();
    let red = |a: [f32; 3]| a[0] > 0.9 && a[1] < 0.1;
    let row = |y: usize| -> Vec<bool> { (0..64).map(|x| red(f.albedo[y * 64 + x])).collect() };
    assert_eq!(row(10), row(50));
    let fraction = f.albedo.iter().filter(|&&a| red(a)).count() as f32 / f.albedo.len() as f32;
    assert!((0.3..0.7).contains(&fraction), "red fraction {fraction}");
}

#[test]
fn anisotropic_metal_conserves_energy_and_turns_with_its_tangent() {
    let Some(ctx) = common::context() else { return };
    let mut r = Renderer::new(&ctx);
    for (roughness, anisotropy, min) in [(0.3, 0.5, 0.97), (0.5, 1.0, 0.95), (0.7, 0.8, 0.95)] {
        let e = common::furnace(&mut r, Material::metal(Vec3::ONE, roughness).anisotropic(anisotropy, 0.0), true);
        assert!((min..=1.02).contains(&e), "roughness {roughness}, anisotropy {anisotropy}: {e}");
    }

    let mut highlight = |rotation: f32| {
        let mut scene = Scene::new();
        let plate = scene.add_mesh(Mesh::plane(1.0, 1.0)).unwrap();
        let m = scene.add_material(Material::metal(Vec3::ONE, 0.3).anisotropic(1.0, rotation));
        scene.add_instance(plate, m, Affine3A::IDENTITY);
        scene.add_light(rrender::Light::Point { position: Vec3::new(0.0, 0.6, 0.0), color: Vec3::ONE, intensity: 1.0, radius: 0.0 });
        scene.set_environment(Environment::Color(Vec3::ZERO));
        let camera = Camera::look_at(Vec3::new(0.0, 1.5, 0.0), Vec3::ZERO, Vec3::NEG_Z, 0.6, 48, 48);
        let f = r.render(&scene, &camera, &RenderSettings::final_quality().spp(64).bounces(1).outputs(Outputs::COLOR)).unwrap();
        let (mut wx, mut wy, mut total) = (0.0, 0.0, 0.0);
        for (i, c) in f.color.iter().enumerate() {
            let (x, y) = ((i % 48) as f32 - 23.5, (i / 48) as f32 - 23.5);
            (wx, wy, total) = (wx + c[1] * x * x, wy + c[1] * y * y, total + c[1]);
        }
        (wx / total, wy / total)
    };
    let (ax, ay) = highlight(0.0);
    let (bx, by) = highlight(0.25);
    assert!(ax > 1.5 * ay || ay > 1.5 * ax, "stretched: {ax} {ay}");
    assert!((ax > ay) != (bx > by), "turned: {ax} {ay} -> {bx} {by}");
}

#[test]
fn anisotropic_metal_reflects_as_much_light_through_light_sampling_as_without() {
    let Some(ctx) = common::context() else { return };
    let r = &mut Renderer::new(&ctx);
    let mut brightness = |textured: bool| {
        let mut scene = Scene::new();
        let plate = scene.add_mesh(Mesh::plane(1.0, 1.0)).unwrap();
        let m = scene.add_material(Material::metal(Vec3::new(0.9, 0.7, 0.5), 0.35).anisotropic(0.8, 0.1).clearcoat(0.5, 0.2));
        scene.add_instance(plate, m, Affine3A::IDENTITY);
        let panel = scene.add_mesh(Mesh::plane(0.5, 1.0)).unwrap();
        let mut glow = Material::emissive(Vec3::new(1.0, 0.9, 0.8), 8.0);
        if textured {
            glow.emission_texture = Some(scene.add_texture(rrender_model::Texture::from_rgba8(1, 1, vec![255; 4]).unwrap()).unwrap());
        }
        let glow = scene.add_material(glow);
        for p in [Vec3::new(0.0, 0.7, -1.0), Vec3::new(0.0, 1.2, 1.3), Vec3::new(1.2, 0.15, 0.0)] {
            let facing = Quat::from_rotation_arc(Vec3::Y, -p.normalize());
            scene.add_instance(panel, glow, Affine3A::from_rotation_translation(facing, p));
        }
        scene.set_environment(Environment::Color(Vec3::ZERO));
        let camera = Camera::look_at(Vec3::new(0.0, 0.3, 1.5), Vec3::ZERO, Vec3::Y, 0.5, 64, 48);
        let settings = RenderSettings::final_quality().spp(4096).bounces(1);
        let frame = r.render(&scene, &camera, &settings.outputs(Outputs::COLOR)).unwrap();
        frame.color.iter().map(|c| (c[0] + c[1] + c[2]) as f64 / 3.0).sum::<f64>() / frame.color.len() as f64
    };
    let sampled = brightness(false);
    let bsdf_only = brightness(true);
    assert!(sampled > 0.005, "lit: {sampled}");
    assert!((sampled / bsdf_only - 1.0).abs() < 0.01, "light sampling {sampled:.5}, BSDF sampling only {bsdf_only:.5}");
}

fn red_where(mask: rrender_model::Mask, scale: f32) -> rrender_model::FinishLayer {
    rrender_model::FinishLayer { threshold: 0.5, softness: 0.01, color: Some(Vec3::X), ..rrender_model::FinishLayer::new(mask, scale) }
}

fn albedo_from_above(ctx: &rrender::Context, material: Material) -> Vec<[f32; 3]> {
    let mut scene = Scene::new();
    let plane = scene.add_mesh(Mesh::plane(1.0, 1.0)).unwrap();
    let m = scene.add_material(material);
    scene.add_instance(plane, m, Affine3A::IDENTITY);
    let camera = Camera::look_at(Vec3::new(0.0, 0.5 / 0.25f32.tan(), 0.0), Vec3::ZERO, Vec3::NEG_Z, 0.5, 64, 64);
    Renderer::new(ctx).render(&scene, &camera, &RenderSettings::ground_truth().outputs(Outputs::ALBEDO)).unwrap().albedo
}

#[test]
fn groove_masks_run_along_the_grain() {
    let Some(ctx) = common::context() else { return };
    let red = |a: [f32; 3]| a[0] > 0.9 && a[1] < 0.1;
    for (rotation, along_x) in [(0.0, false), (0.25, true)] {
        let material = Material::diffuse(Vec3::ONE).anisotropic(0.0, rotation).with_finish(red_where(rrender_model::Mask::Grooves, 0.02));
        let a = albedo_from_above(&ctx, material);
        let row = |y: usize| -> Vec<bool> { (0..64).map(|x| red(a[y * 64 + x])).collect() };
        let column = |x: usize| -> Vec<bool> { (0..64).map(|y| red(a[y * 64 + x])).collect() };
        let (along, across) =
            if along_x { (column(10) == column(50), row(10) == row(50)) } else { (row(10) == row(50), column(10) == column(50)) };
        assert!(along && !across, "rotation {rotation}: lines along x {along_x}");
        let fraction = a.iter().filter(|&&c| red(c)).count() as f32 / a.len() as f32;
        assert!((0.1..0.9).contains(&fraction), "rotation {rotation}: red fraction {fraction}");
    }
}

#[test]
fn cell_masks_pick_whole_cells() {
    let Some(ctx) = common::context() else { return };
    let red = |a: [f32; 3]| a[0] > 0.9 && a[1] < 0.1;
    let a = albedo_from_above(&ctx, Material::diffuse(Vec3::ONE).with_finish(red_where(rrender_model::Mask::Cells, 0.2)));
    let fraction = a.iter().filter(|&&c| red(c)).count() as f32 / a.len() as f32;
    assert!((0.2..0.8).contains(&fraction), "red fraction {fraction}");
    let changes = (0..64 * 63).filter(|&i| red(a[i]) != red(a[i + 64])).count() as f32 / (64.0 * 63.0);
    assert!(changes < 0.08, "cell edges in {changes} of pixel pairs");
}

#[test]
fn bumps_tilt_normals_without_adding_energy() {
    let Some(ctx) = common::context() else { return };
    let mut r = Renderer::new(&ctx);
    for mask in [rrender_model::Mask::Noise, rrender_model::Mask::Cells, rrender_model::Mask::Grooves] {
        let layer = rrender_model::FinishLayer { bump: 0.3, ..rrender_model::FinishLayer::new(mask, 0.05) };
        let e = common::furnace(&mut r, Material::metal(Vec3::ONE, 0.3).anisotropic(0.5, 0.25).with_finish(layer), true);
        assert!((0.95..=1.02).contains(&e), "{mask:?}: {e}");
    }
    let mut lit = |bump: f32| {
        let mut scene = Scene::new();
        let plate = scene.add_mesh(Mesh::plane(1.0, 1.0)).unwrap();
        let layer = rrender_model::FinishLayer { bump, ..rrender_model::FinishLayer::new(rrender_model::Mask::Noise, 0.1) };
        let m = scene.add_material(Material::metal(Vec3::ONE, 0.25).with_finish(layer));
        scene.add_instance(plate, m, Affine3A::IDENTITY);
        scene.add_light(rrender::Light::Point { position: Vec3::new(0.0, 1.0, 0.0), color: Vec3::ONE, intensity: 1.0, radius: 0.0 });
        scene.set_environment(Environment::Color(Vec3::ZERO));
        let camera = Camera::look_at(Vec3::new(0.3, 1.5, 0.0), Vec3::ZERO, Vec3::NEG_Z, 0.6, 64, 64);
        let f = r.render(&scene, &camera, &RenderSettings::final_quality().spp(64).bounces(1).outputs(Outputs::COLOR)).unwrap();
        let g: Vec<f32> = f.color.iter().map(|c| c[1]).collect();
        let variation: f32 = (0..64 * 64).filter(|i| i % 64 != 63).map(|i| (g[i + 1] - g[i]).abs()).sum();
        variation / g.iter().sum::<f32>()
    };
    let (smooth, bumpy) = (lit(0.0), lit(0.3));
    assert!(bumpy > 2.0 * smooth, "relative variation: {smooth} smooth, {bumpy} bumpy");
}

#[derive(Clone, Copy)]
struct C(f64, f64);

impl C {
    fn add(self, o: C) -> C {
        C(self.0 + o.0, self.1 + o.1)
    }
    fn sub(self, o: C) -> C {
        C(self.0 - o.0, self.1 - o.1)
    }
    fn mul(self, o: C) -> C {
        C(self.0 * o.0 - self.1 * o.1, self.0 * o.1 + self.1 * o.0)
    }
    fn div(self, o: C) -> C {
        let d = o.0 * o.0 + o.1 * o.1;
        C((self.0 * o.0 + self.1 * o.1) / d, (self.1 * o.0 - self.0 * o.1) / d)
    }
    fn norm2(self) -> f64 {
        self.0 * self.0 + self.1 * self.1
    }
}

fn film_reflectance(n2: f64, d: f64, n3: C, lambda: f64) -> f64 {
    let one = C(1.0, 0.0);
    let r12 = C((1.0 - n2) / (1.0 + n2), 0.0);
    let r23 = C(n2, 0.0).sub(n3).div(C(n2, 0.0).add(n3));
    let phase = 4.0 * std::f64::consts::PI * n2 * d / lambda;
    let e = r23.mul(C(phase.cos(), phase.sin()));
    r12.add(e).div(one.add(r12.mul(e))).norm2()
}

fn shader_table(name: &str) -> Vec<f64> {
    let source = include_str!("../shaders/bsdf.wgsl");
    let declared = &source[source.find(&format!("const {name} = array")).expect("table in bsdf.wgsl")..];
    let values = &declared[declared.find('(').unwrap()..declared.find(';').unwrap()];
    values.replace("vec3f", "").split(|c: char| !(c.is_ascii_digit() || c == '.' || c == '-')).filter_map(|v| v.parse().ok()).collect()
}

fn cie_1931_observer(lambda: f64) -> [f64; 3] {
    let lobe = |center: f64, below: f64, above: f64| {
        let width = if lambda < center { below } else { above };
        (-0.5 * ((lambda - center) / width).powi(2)).exp()
    };
    [
        1.056 * lobe(599.8, 37.9, 31.0) + 0.362 * lobe(442.0, 16.0, 26.7) - 0.065 * lobe(501.1, 20.4, 26.2),
        0.821 * lobe(568.8, 46.9, 40.5) + 0.286 * lobe(530.9, 16.3, 31.1),
        1.217 * lobe(437.0, 11.8, 36.0) + 0.681 * lobe(459.0, 26.0, 13.8),
    ]
}

fn color_of_spectrum(reflectance: impl Fn(f64) -> f64) -> Vec3 {
    let (mut seen, mut white) = ([0.0; 3], [0.0; 3]);
    for nm in 360..=830 {
        let observer = cie_1931_observer(nm as f64);
        for k in 0..3 {
            seen[k] += reflectance(nm as f64) * observer[k];
            white[k] += observer[k];
        }
    }
    let d65 = [0.95047, 1.0, 1.08883];
    let xyz: Vec<f64> = (0..3).map(|k| seen[k] / white[k] * d65[k]).collect();
    let to_srgb = [[3.2404542, -1.5371385, -0.4985314], [-0.9692660, 1.8760108, 0.0415560], [0.0556434, -0.2040259, 1.0572252]];
    let rgb = to_srgb.map(|row| (row[0] * xyz[0] + row[1] * xyz[1] + row[2] * xyz[2]) as f32);
    Vec3::from(rgb).clamp(Vec3::ZERO, Vec3::ONE)
}

#[test]
fn thin_films_color_metals_by_their_thickness() {
    let Some(ctx) = common::context() else { return };
    let mut r = Renderer::new(&ctx);
    let mut head_on = |material: Material| -> Vec3 {
        let mut scene = Scene::new();
        let plate = scene.add_mesh(Mesh::plane(1.0, 1.0)).unwrap();
        let m = scene.add_material(material);
        scene.add_instance(plate, m, Affine3A::IDENTITY);
        scene.set_environment(Environment::Color(Vec3::ONE));
        let camera = Camera::look_at(Vec3::new(0.0, 2.0, 0.0), Vec3::ZERO, Vec3::NEG_Z, 0.05, 8, 8);
        let f = r.render(&scene, &camera, &RenderSettings::final_quality().spp(4).bounces(1).outputs(Outputs::COLOR)).unwrap();
        f.color.iter().map(|c| Vec3::new(c[0], c[1], c[2])).sum::<Vec3>() / f.color.len() as f32
    };
    let base = Vec3::splat(0.6);
    let bare = head_on(Material::metal(base, 0.0));
    assert!((bare - base).abs().max_element() < 1e-3, "bare {bare}");
    assert_eq!(head_on(Material::metal(base, 0.0).thin_film(0.0, 1.8)), bare, "a film 0 nm thick is none");

    let lambdas = shader_table("FILM_LAMBDA");
    let weights = shader_table("FILM_RGB");
    let weights = weights.as_chunks::<3>().0;
    assert_eq!((lambdas.len(), weights.len()), (8, 8));
    for k in 0..3 {
        let flat: f64 = weights.iter().map(|w| w[k]).sum();
        assert!((flat - 1.0).abs() < 1e-4, "a flat spectrum keeps its value in channel {k}: {flat}");
    }
    let rf: f64 = 0.6;
    let n = rf * (1.0 - rf) / (1.0 + rf) + (1.0 - rf) * (1.0 + rf.sqrt()) / (1.0 - rf.sqrt());
    let k = ((rf * (n + 1.0).powi(2) - (n - 1.0).powi(2)) / (1.0 - rf)).sqrt();
    let n3 = C(n, k);
    assert!((film_reflectance(1.8, 0.0, n3, 550.0) - rf).abs() < 1e-9, "the conductor reflects {rf}");
    let expected = |d: f64| -> Vec3 {
        let mut c = [rf; 3];
        for (lambda, w) in lambdas.iter().zip(weights) {
            let delta = film_reflectance(1.8, d, n3, *lambda) - rf;
            for (ch, wc) in c.iter_mut().zip(w) {
                *ch += wc * delta;
            }
        }
        Vec3::new(c[0] as f32, c[1] as f32, c[2] as f32).clamp(Vec3::ZERO, Vec3::ONE)
    };
    for d in [50.0, 100.0, 200.0, 300.0, 400.0] {
        let got = head_on(Material::metal(base, 0.0).thin_film(d, 1.8));
        let want = expected(d as f64);
        assert!((got - want).abs().max_element() < 0.01, "{d} nm: {got} against {want}");
        let spectral = color_of_spectrum(|lambda| film_reflectance(1.8, d as f64, n3, lambda));
        assert!((got - spectral).abs().max_element() < 0.07, "{d} nm: {got} against the full spectrum's {spectral}");
    }
    let straw = expected(50.0);
    let blue = expected(100.0);
    assert!(straw.x > straw.z + 0.05, "50 nm: {straw}");
    assert!(blue.z > blue.x + 0.1, "100 nm: {blue}");

    for d in [0.0, 120.0, 350.0, 900.0] {
        let e = common::furnace(&mut r, Material::metal(Vec3::ONE, 0.3).thin_film(d, 1.6), true);
        assert!((0.97..=1.02).contains(&e), "{d} nm: {e}");
    }
}
