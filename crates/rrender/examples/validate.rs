mod common;

use std::path::Path;

use glam::{Affine3A, Quat, Vec3};
use rrender::{Camera, Context, Environment, Outputs, RenderSettings, Renderer, Scene};
use rrender_model::{Material, Mesh};

use common::{Args, lambert, write_obj};

struct Object {
    obj: String,
    bsdf: String,
    emitter: Option<Vec3>,
}

struct TestScene {
    name: &'static str,
    scene: Scene,
    objects: Vec<Object>,
}

impl TestScene {
    fn new(name: &'static str) -> Self {
        let mut scene = Scene::new();
        scene.set_environment(Environment::Color(Vec3::splat(0.6)));
        Self { name, scene, objects: Vec::new() }
    }

    fn add(&mut self, out: &Path, mesh: Mesh, material: Material, transform: Affine3A, bsdf: String) {
        let radiance = material.radiance();
        let emitter = (radiance != Vec3::ZERO).then_some(radiance);
        let obj = format!("{}_{}.obj", self.name, self.objects.len());
        write_obj(&out.join(&obj), &mesh, &transform, false).expect("write obj");
        let m = self.scene.add_mesh(mesh).expect("valid test mesh");
        let mat = self.scene.add_material(material);
        self.scene.add_instance(m, mat, transform);
        self.objects.push(Object { obj, bsdf, emitter });
    }

    fn base(name: &'static str, out: &Path) -> Self {
        let mut t = Self::new(name);
        t.add(out, Mesh::plane(8.0, 1.0), lambert(Vec3::splat(0.5)), Affine3A::IDENTITY, diffuse_bsdf(Vec3::splat(0.5)));
        let light = Affine3A::from_rotation_translation(Quat::from_rotation_x(std::f32::consts::PI), Vec3::new(0.5, 3.0, 1.0));
        t.add(
            out,
            Mesh::plane(1.0, 1.0),
            Material::emissive(Vec3::ONE, 12.0),
            light,
            r#"{"type": "diffuse", "reflectance": {"type": "rgb", "value": [0, 0, 0]}}"#.into(),
        );
        t
    }
}

fn rgb(c: Vec3) -> String {
    format!(r#"{{"type": "rgb", "value": [{}, {}, {}]}}"#, c.x, c.y, c.z)
}

fn diffuse_bsdf(c: Vec3) -> String {
    format!(r#"{{"type": "twosided", "bsdf": {{"type": "diffuse", "reflectance": {}}}}}"#, rgb(c))
}

fn sphere_at(x: f32, z: f32) -> Affine3A {
    Affine3A::from_translation(Vec3::new(x, 0.6, z))
}

fn scenes(out: &Path) -> Vec<TestScene> {
    let sphere = || Mesh::uv_sphere(0.6, 128, 64);

    let mut diffuse = TestScene::base("diffuse", out);
    diffuse.add(out, sphere(), lambert(Vec3::new(0.8, 0.2, 0.1)), sphere_at(-0.7, 0.0), diffuse_bsdf(Vec3::new(0.8, 0.2, 0.1)));
    diffuse.add(out, sphere(), lambert(Vec3::new(0.2, 0.6, 0.8)), sphere_at(0.7, 0.0), diffuse_bsdf(Vec3::new(0.2, 0.6, 0.8)));

    let mut conductor = TestScene::base("conductor", out);
    for (x, roughness) in [(-0.7f32, 0.3f32), (0.7, 0.7)] {
        let alpha = roughness * roughness;
        conductor.add(
            out,
            sphere(),
            Material::metal(Vec3::ONE, roughness),
            sphere_at(x, 0.0),
            format!(r#"{{"type": "roughconductor", "material": "none", "distribution": "ggx", "alpha": {alpha}}}"#),
        );
    }

    let mut glass = TestScene::base("glass", out);
    glass.add(
        out,
        sphere(),
        Material::glass(1.5),
        sphere_at(-0.7, 0.0),
        r#"{"type": "dielectric", "int_ior": 1.5, "ext_ior": 1.0}"#.into(),
    );
    glass.add(
        out,
        sphere(),
        Material::glass(1.5).roughness(0.4),
        sphere_at(0.7, 0.0),
        r#"{"type": "roughdielectric", "int_ior": 1.5, "ext_ior": 1.0, "distribution": "ggx", "alpha": 0.16}"#.into(),
    );

    let mut plastic = TestScene::base("plastic", out);
    for (x, roughness) in [(-0.7f32, 0.2f32), (0.7, 0.6)] {
        let color = Vec3::new(0.7, 0.3, 0.1);
        plastic.add(
            out,
            sphere(),
            Material::plastic(color, roughness),
            sphere_at(x, 0.0),
            format!(
                r#"{{"type": "twosided", "bsdf": {{"type": "roughplastic", "distribution": "ggx", "alpha": {}, "int_ior": 1.5, "ext_ior": 1.0, "diffuse_reflectance": {}}}}}"#,
                roughness * roughness,
                rgb(color)
            ),
        );
    }
    vec![diffuse, conductor, glass, plastic]
}

fn main() -> rrender::Result<()> {
    let Args { out, spp, bench } = Args::parse("out/validate");
    std::fs::create_dir_all(&out)?;

    let (eye, target, vfov, (width, height)) = (Vec3::new(0.0, 1.6, 4.2), Vec3::new(0.0, 0.5, 0.0), 0.7f32, (320u32, 240u32));
    let camera = Camera::look_at(eye, target, Vec3::Y, vfov, width, height);
    let bounces = 16;
    let settings =
        RenderSettings { multiscatter: false, ..RenderSettings::final_quality().spp(spp).bounces(bounces).outputs(Outputs::COLOR) };

    let ctx = Context::headless()?;
    let mut renderer = Renderer::new(&ctx);

    if let Some(name) = bench {
        let t = scenes(&out).into_iter().find(|t| t.name == name).expect("unknown scene");
        return common::bench(&mut renderer, &t.scene, &camera, settings, |seed, frame| {
            frame.save_exr(out.join(format!("{name}_rrender_s{seed}.exr")))
        });
    }

    for t in scenes(&out) {
        renderer.render(&t.scene, &camera, &settings)?.save_exr(out.join(format!("{}_rrender.exr", t.name)))?;

        let objects: Vec<String> = t
            .objects
            .iter()
            .map(|o| {
                let emitter = o.emitter.map_or("null".into(), |e| format!("[{}, {}, {}]", e.x, e.y, e.z));
                format!(r#"{{"obj": "{}", "bsdf": {}, "emitter": {}}}"#, o.obj, o.bsdf, emitter)
            })
            .collect();
        let description = format!(
            r#"{{"width": {width}, "height": {height}, "vfov_deg": {}, "eye": [{}, {}, {}], "target": [{}, {}, {}], "spp": {spp}, "max_depth": {}, "env": [0.6, 0.6, 0.6], "objects": [{}]}}"#,
            vfov.to_degrees(),
            eye.x,
            eye.y,
            eye.z,
            target.x,
            target.y,
            target.z,
            bounces + 1,
            objects.join(", ")
        );
        std::fs::write(out.join(format!("{}.json", t.name)), description)?;
        println!("{}: rendered {spp} spp", t.name);
    }
    Ok(())
}
