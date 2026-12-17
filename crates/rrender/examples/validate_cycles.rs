mod common;

use std::fmt::Write as _;
use std::path::Path;

use glam::{Affine3A, Quat, Vec3};
use rrender::{Camera, Context, Environment, Outputs, RenderSettings, Renderer, Scene};
use rrender_model::{Material, Mesh};

use common::{Args, lambert, write_obj};

struct TestScene {
    name: &'static str,
    scene: Scene,
    objects: Vec<String>,
    env: f32,
}

impl TestScene {
    fn new(name: &'static str, env: f32) -> Self {
        let mut scene = Scene::new();
        scene.set_environment(Environment::Color(Vec3::splat(env)));
        Self { name, scene, objects: Vec::new(), env }
    }

    fn add(&mut self, out: &Path, mesh: Mesh, material: Material, transform: Affine3A) {
        let obj = format!("{}_{}.obj", self.name, self.objects.len());
        write_obj(&out.join(&obj), &mesh, &transform, true).expect("write obj");
        let radiance = material.radiance();
        self.objects.push(format!(r#"{{"obj": "{obj}", "principled": {}, "emission": {}}}"#, principled(&material), vec3(radiance)));
        let m = self.scene.add_mesh(mesh).expect("valid test mesh");
        let mat = self.scene.add_material(material);
        self.scene.add_instance(m, mat, transform);
    }

    fn panel(&mut self, out: &Path, position: Vec3, target: Vec3, size: f32, strength: f32) {
        let facing = Quat::from_rotation_arc(Vec3::Y, (target - position).normalize());
        self.add(
            out,
            Mesh::plane(size, 1.0),
            Material::emissive(Vec3::ONE, strength),
            Affine3A::from_rotation_translation(facing, position),
        );
    }
}

fn vec3(v: Vec3) -> String {
    format!("[{}, {}, {}]", v.x, v.y, v.z)
}

fn principled(m: &Material) -> String {
    let c = m.base_color;
    let mut s = format!(
        r#"{{"Base Color": [{}, {}, {}, 1.0], "Metallic": {}, "Roughness": {}, "IOR": {}, "Transmission Weight": {}"#,
        c.x, c.y, c.z, m.metallic, m.roughness, m.ior, m.transmission
    );
    if m.ior < 1.01 {
        s.push_str(r#", "Specular IOR Level": 0.0"#);
    }
    if m.sheen_color != Vec3::ZERO {
        let t = m.sheen_color;
        let _ =
            write!(s, r#", "Sheen Weight": 1.0, "Sheen Tint": [{}, {}, {}, 1.0], "Sheen Roughness": {}"#, t.x, t.y, t.z, m.sheen_roughness);
    }
    if m.anisotropy > 0.0 {
        let _ = write!(s, r#", "Anisotropic": {}, "Anisotropic Rotation": {}"#, m.anisotropy, m.anisotropic_rotation);
    }
    if m.subsurface > 0.0 {
        let _ = write!(
            s,
            r#", "Subsurface Weight": {}, "Subsurface Radius": {}, "Subsurface Scale": {}, "Subsurface Anisotropy": {}"#,
            m.subsurface,
            vec3(m.subsurface_radius),
            m.subsurface_scale,
            m.subsurface_anisotropy
        );
    }
    s.push('}');
    s
}

fn scenes(out: &Path) -> Vec<TestScene> {
    let sphere = || Mesh::uv_sphere(0.5, 128, 64);
    let at = |x: f32| Affine3A::from_translation(Vec3::new(x, 0.5, 0.0));

    let mut sheen = TestScene::new("sheen", 0.05);
    sheen.add(out, sphere(), lambert(Vec3::new(0.3, 0.05, 0.05)).sheen(Vec3::ONE, 0.3), at(-1.15));
    sheen.add(out, sphere(), lambert(Vec3::new(0.1, 0.15, 0.4)).sheen(Vec3::new(1.0, 0.8, 0.5), 0.6), at(0.0));
    sheen.add(out, sphere(), lambert(Vec3::ZERO).sheen(Vec3::ONE, 1.0), at(1.15));
    sheen.panel(out, Vec3::new(0.0, 1.6, -2.5), Vec3::new(0.0, 0.5, 0.0), 1.5, 15.0);
    sheen.panel(out, Vec3::new(-2.0, 1.5, 2.5), Vec3::new(0.0, 0.5, 0.0), 1.0, 8.0);

    let mut subsurface = TestScene::new("subsurface", 0.05);
    let sss = |color: Vec3, radius: f32| Material { ior: 1.0001, ..Material::plastic(color, 0.5) }.subsurface(1.0, Vec3::splat(radius));
    let wax = Material { subsurface_radius: Vec3::new(0.2, 0.1, 0.05), ..sss(Vec3::new(0.8, 0.45, 0.25), 0.0) };
    subsurface.add(out, sphere(), wax, at(-1.15));
    let cube = Affine3A::from_rotation_translation(Quat::from_rotation_y(0.6), Vec3::new(0.0, 0.4, 0.0));
    subsurface.add(out, Mesh::cuboid(Vec3::splat(0.7)), sss(Vec3::new(0.35, 0.55, 0.75), 0.1), cube);
    subsurface.add(out, sphere(), Material { subsurface_anisotropy: 0.6, ..sss(Vec3::splat(0.7), 0.15) }, at(1.15));
    subsurface.panel(out, Vec3::new(0.0, 1.6, -2.5), Vec3::new(0.0, 0.5, 0.0), 1.5, 15.0);
    subsurface.panel(out, Vec3::new(2.5, 1.0, 1.5), Vec3::new(0.0, 0.5, 0.0), 1.0, 8.0);

    let mut anisotropic = TestScene::new("anisotropic", 0.05);
    anisotropic.add(out, sphere(), Material::metal(Vec3::splat(0.9), 0.3).anisotropic(0.8, 0.0), at(-1.15));
    anisotropic.add(out, sphere(), Material::metal(Vec3::new(1.0, 0.75, 0.4), 0.4).anisotropic(1.0, 0.25), at(0.0));
    anisotropic.add(out, sphere(), Material::metal(Vec3::new(0.6, 0.8, 0.9), 0.2).anisotropic(0.5, 0.1), at(1.15));
    anisotropic.panel(out, Vec3::new(0.0, 1.6, -2.5), Vec3::new(0.0, 0.5, 0.0), 1.5, 15.0);
    anisotropic.panel(out, Vec3::new(-2.0, 1.5, 2.5), Vec3::new(0.0, 0.5, 0.0), 1.0, 8.0);
    vec![sheen, subsurface, anisotropic]
}

fn main() -> rrender::Result<()> {
    let Args { out, spp, bench } = Args::parse("out/cycles");
    std::fs::create_dir_all(&out)?;

    let (eye, target, vfov, (width, height)) = (Vec3::new(0.0, 0.9, 3.4), Vec3::new(0.0, 0.5, 0.0), 0.45f32, (384u32, 192u32));
    let camera = Camera::look_at(eye, target, Vec3::Y, vfov, width, height);
    let bounces = 16;
    let settings = RenderSettings {
        multiscatter: false,
        ..RenderSettings::final_quality().spp(spp).bounces(bounces).outputs(Outputs::COLOR | Outputs::IDS)
    };
    let ctx = Context::headless()?;
    let mut renderer = Renderer::new(&ctx);

    if let Some(name) = bench {
        let t = scenes(&out).into_iter().find(|t| t.name == name).expect("unknown scene");
        return common::bench(&mut renderer, &t.scene, &camera, settings, |seed, frame| {
            std::fs::write(out.join(format!("{name}_rrender_s{seed}.f32")), bytemuck::cast_slice(&frame.color))?;
            Ok(())
        });
    }

    for t in scenes(&out) {
        let frame = renderer.render(&t.scene, &camera, &settings)?;
        std::fs::write(out.join(format!("{}_rrender.f32", t.name)), bytemuck::cast_slice(&frame.color))?;
        std::fs::write(out.join(format!("{}_ids.u32", t.name)), bytemuck::cast_slice(&frame.instance_id))?;
        let description = format!(
            r#"{{"width": {width}, "height": {height}, "vfov": {vfov}, "eye": {}, "target": {}, "max_bounces": {bounces}, "env": {}, "objects": [{}]}}"#,
            vec3(eye),
            vec3(target),
            t.env,
            t.objects.join(", ")
        );
        std::fs::write(out.join(format!("{}.json", t.name)), description)?;
        println!("{}: rendered {spp} spp", t.name);
    }
    Ok(())
}
