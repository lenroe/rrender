use std::process::ExitCode;
use std::time::Instant;

use rrender::{Context, RenderSettings, Renderer};
use rrender_scenes::assets::assets_dir;
use rrender_scenes::tools::{Args, UsageError, image_size};

const USAGE: &str = "cargo render [spp] [out] [scene] [WxH]
       cargo render list";

fn main() -> ExitCode {
    rrender_scenes::tools::run(USAGE, run)
}

fn run() -> Result<(), Box<dyn std::error::Error>> {
    let mut args = Args::from_env(&[], &[])?;
    if args.peek() == Some("list") {
        args.next_text();
        args.finish()?;
        for s in rrender_scenes::SCENES {
            println!("  {:12} {}", s.name, s.description);
        }
        return Ok(());
    }
    let spp: u32 = args.next("spp", 256)?;
    let out = std::path::PathBuf::from(args.next_text().unwrap_or_else(|| "out".into()));
    let name = args.next_text().unwrap_or_else(|| "sphere_test".into());
    let (width, height) = args.next_text().map_or(Ok((1280, 720)), |size| image_size(&size))?;
    args.finish()?;
    let Some(demo) = rrender_scenes::find(&name) else {
        let names: Vec<_> = rrender_scenes::SCENES.iter().map(|s| s.name).collect();
        return Err(UsageError(format!("unknown scene {name:?}; scenes: {}", names.join(", "))).into());
    };
    std::fs::create_dir_all(&out)?;

    let ctx = Context::headless()?;
    println!("GPU: {}", ctx.adapter_name());
    let t = Instant::now();
    let (scene, camera) = (demo.build)(&assets_dir(), width, height)?;
    println!("{name}: built in {:.2} s, {} instances", t.elapsed().as_secs_f64(), scene.instances().len());
    let mut renderer = Renderer::new(&ctx);

    let t = Instant::now();
    let gt = renderer.render(&scene, &camera, &RenderSettings::ground_truth())?;
    println!("ground truth: {:.1} ms (incl. upload + readback)", t.elapsed().as_secs_f64() * 1e3);
    gt.save_depth_png16(out.join("depth_mm.png"), 1000.0)?;
    gt.save_instance_png16(out.join("instance.png"))?;

    let t = Instant::now();
    let settings = RenderSettings { denoise: cfg!(feature = "oidn"), ..RenderSettings::final_quality().spp(spp).bounces(8) };
    let frame = renderer.render(&scene, &camera, &settings)?;
    let dt = t.elapsed().as_secs_f64();
    println!("{spp} spp: {:.2} s ({:.1} Msamples/s)", dt, (width as f64 * height as f64 * spp as f64) / dt / 1e6);
    frame.save_png(out.join("beauty.png"))?;
    #[cfg(feature = "exr")]
    frame.save_exr(out.join("frame.exr"))?;
    println!("wrote {}", out.display());
    Ok(())
}
