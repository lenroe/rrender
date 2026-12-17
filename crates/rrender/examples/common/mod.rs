use std::fmt::Write as _;
use std::path::{Path, PathBuf};

use glam::{Affine3A, Vec3};
use rrender::{Camera, Frame, Outputs, RenderSettings, Renderer, Scene};
use rrender_model::{Material, Mesh};

pub struct Args {
    pub out: PathBuf,
    pub spp: u32,
    pub bench: Option<String>,
}

impl Args {
    pub fn parse(default_out: &str) -> Self {
        let mut args = std::env::args().skip(1);
        let out = PathBuf::from(args.next().unwrap_or_else(|| default_out.into()));
        let spp = args.next().and_then(|s| s.parse().ok()).unwrap_or(4096);
        let bench = match args.next().as_deref() {
            Some("--bench") => Some(args.next().expect("--bench needs a scene name")),
            _ => None,
        };
        Self { out, spp, bench }
    }
}

pub fn lambert(color: Vec3) -> Material {
    Material { ior: 1.0001, ..Material::diffuse(color) }
}

pub fn bench(
    renderer: &mut Renderer,
    scene: &Scene,
    camera: &Camera,
    settings: RenderSettings,
    mut save: impl FnMut(u32, &Frame) -> rrender::Result<()>,
) -> rrender::Result<()> {
    let settings = settings.outputs(Outputs::COLOR);
    renderer.render(scene, camera, &settings.clone().spp(16))?;
    let mut times = Vec::new();
    for seed in [1, 2] {
        let start = std::time::Instant::now();
        let frame = renderer.render(scene, camera, &settings.clone().seed(seed))?;
        times.push(start.elapsed().as_secs_f64());
        save(seed, &frame)?;
    }
    println!("BENCH {} {}", times[0], times[1]);
    Ok(())
}

pub fn write_obj(path: &Path, mesh: &Mesh, transform: &Affine3A, with_uvs: bool) -> std::io::Result<()> {
    let normal_matrix = transform.matrix3.inverse().transpose();
    let mut s = String::new();
    for p in &mesh.positions {
        let p = transform.transform_point3(*p);
        let _ = writeln!(s, "v {} {} {}", p.x, p.y, p.z);
    }
    let normals = if mesh.normals.len() == mesh.positions.len() {
        mesh.normals.clone()
    } else {
        Mesh::new(mesh.positions.clone(), mesh.indices.clone()).normals
    };
    for n in normals {
        let n = (normal_matrix * glam::Vec3A::from(n)).normalize();
        let _ = writeln!(s, "vn {} {} {}", n.x, n.y, n.z);
    }
    if with_uvs {
        for uv in &mesh.uvs {
            let _ = writeln!(s, "vt {} {}", uv.x, uv.y);
        }
    }
    let uv = |i: u32| if with_uvs { (i + 1).to_string() } else { String::new() };
    for t in mesh.indices.as_chunks::<3>().0 {
        let [a, b, c] = t.map(|i| format!("{0}/{1}/{0}", i + 1, uv(i)));
        let _ = writeln!(s, "f {a} {b} {c}");
    }
    std::fs::write(path, s)
}
