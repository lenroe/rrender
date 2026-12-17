use std::sync::mpsc;
use std::thread;
use std::time::Instant;

use glam::{Affine3A, Vec3};
use rrender::{Context, Frame, InstanceId, Outputs, RenderSettings, Renderer, Scene};
use rrender_model::Rng;

fn main() -> rrender::Result<()> {
    let mut args = std::env::args().skip(1);
    match args.next().as_deref() {
        Some("batch") => batch(args),
        Some("paths") | None => paths(),
        Some(other) => {
            eprintln!("unknown mode {other:?}; use `paths` or `batch`");
            std::process::exit(2);
        }
    }
}

fn paths() -> rrender::Result<()> {
    let ctx = Context::headless()?;
    let (scene, camera) = rrender::demo::sphere_test(1280, 720);
    let mut r = Renderer::new(&ctx);
    let pixels = (camera.width * camera.height) as f64;

    r.render(&scene, &camera, &RenderSettings::ground_truth())?;

    let t = Instant::now();
    let n = 50;
    for _ in 0..n {
        r.prepare(&scene, &camera, &RenderSettings::ground_truth());
        r.reset_accumulation();
        while r.step() {}
    }
    r.wait()?;
    let dt = t.elapsed().as_secs_f64() / n as f64;
    println!("ground truth  : {:6.2} ms/frame  {:7.1} Mrays/s", dt * 1e3, pixels / dt / 1e6);

    for bounces in [0, 1, 2, 4, 8, 16] {
        let spp = 32;
        let settings = RenderSettings::final_quality().spp(spp).bounces(bounces);
        r.prepare(&scene, &camera, &settings);
        r.reset_accumulation();
        let t = Instant::now();
        while r.step() {}
        r.wait()?;
        let dt = t.elapsed().as_secs_f64();
        println!("bounces {bounces:2}    : {:6.2} ms/spp     {:7.1} Msamples/s", dt * 1e3 / spp as f64, pixels * spp as f64 / dt / 1e6);
    }
    Ok(())
}

fn batch(mut args: impl Iterator<Item = String>) -> rrender::Result<()> {
    let frames: u32 = args.next().and_then(|s| s.parse().ok()).unwrap_or(200);
    let spp: u32 = args.next().and_then(|s| s.parse().ok()).unwrap_or(0);
    let out = std::path::PathBuf::from(args.next().unwrap_or_else(|| "out/batch".into()));
    std::fs::create_dir_all(&out)?;

    let ctx = Context::headless()?;
    let (mut scene, camera) = rrender::demo::sphere_test(640, 480);
    let spheres: Vec<InstanceId> = (1..=5).map(InstanceId).collect();
    let settings = if spp == 0 {
        RenderSettings::ground_truth().outputs(Outputs::DEPTH)
    } else {
        RenderSettings::final_quality().spp(spp).outputs(Outputs::COLOR | Outputs::DEPTH)
    };
    let mut renderer = Renderer::new(&ctx);
    renderer.render(&scene, &camera, &settings)?;

    let report = |name: &str, t: Instant| {
        let dt = t.elapsed().as_secs_f64();
        println!("{name:<28} {frames} frames in {dt:5.2} s = {:6.1} frames/s", frames as f64 / dt);
    };

    let mut rng = Rng::new(7);
    let t = Instant::now();
    for i in 0..frames {
        randomize(&mut scene, &spheres, &mut rng);
        let mut frame = renderer.render(&scene, &camera, &settings.clone().seed(i))?;
        frame.index = i as u64;
        save(&frame, &out)?;
    }
    report("sequential", t);

    let mut rng = Rng::new(7);
    let t = Instant::now();
    for i in 0..frames {
        randomize(&mut scene, &spheres, &mut rng);
        if let Some(frame) = renderer.submit(&scene, &camera, &settings.clone().seed(i))? {
            save(&frame, &out)?;
        }
    }
    for frame in renderer.flush()? {
        save(&frame, &out)?;
    }
    report("pipelined", t);

    let writers = Writers::new(4, out.clone());
    let mut rng = Rng::new(7);
    let t = Instant::now();
    for i in 0..frames {
        randomize(&mut scene, &spheres, &mut rng);
        if let Some(frame) = renderer.submit(&scene, &camera, &settings.clone().seed(i))? {
            writers.push(frame);
        }
    }
    for frame in renderer.flush()? {
        writers.push(frame);
    }
    writers.finish();
    report("pipelined + 4 writer threads", t);
    Ok(())
}

fn randomize(scene: &mut Scene, spheres: &[InstanceId], rng: &mut Rng) {
    for &id in spheres {
        let p = Vec3::new(rng.f32() * 10.0 - 5.0, 1.0, rng.f32() * 6.0 - 4.0);
        scene.instance_mut(id).transform = Affine3A::from_translation(p);
    }
}

fn save(frame: &Frame, out: &std::path::Path) -> rrender::Result<()> {
    frame.save_depth_png16(out.join(format!("{:05}_depth.png", frame.index)), 1000.0)?;
    if !frame.color.is_empty() {
        frame.save_png(out.join(format!("{:05}_color.png", frame.index)))?;
    }
    Ok(())
}

struct Writers {
    tx: Option<mpsc::SyncSender<Frame>>,
    handles: Vec<thread::JoinHandle<()>>,
}

impl Writers {
    fn new(threads: usize, out: std::path::PathBuf) -> Self {
        let (tx, rx) = mpsc::sync_channel::<Frame>(threads * 2);
        let rx = std::sync::Arc::new(std::sync::Mutex::new(rx));
        let handles = (0..threads)
            .map(|_| {
                let (rx, out) = (rx.clone(), out.clone());
                thread::spawn(move || {
                    loop {
                        let next = rx.lock().unwrap().recv();
                        let Ok(frame) = next else { break };
                        save(&frame, &out).expect("write frame");
                    }
                })
            })
            .collect();
        Self { tx: Some(tx), handles }
    }

    fn push(&self, frame: Frame) {
        self.tx.as_ref().unwrap().send(frame).expect("writer threads alive");
    }

    fn finish(mut self) {
        drop(self.tx.take());
        for h in self.handles.drain(..) {
            h.join().unwrap();
        }
    }
}
