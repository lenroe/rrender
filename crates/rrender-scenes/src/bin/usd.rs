use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::time::Instant;

use rrender::{Context, RenderSettings, Renderer};
use rrender_scenes::stage::metered_exposure;
use rrender_scenes::tools::{Args, UsageError, image_size, save_rgba};

const USAGE: &str =
    "cargo usd <file.usd[a|c|z]> [--out DIR] [--frames START:END] [--step N] [--spp N] [--px WxH] [--camera N] [--still] [--info]";

fn main() -> ExitCode {
    rrender_scenes::tools::run(USAGE, run)
}

const MOST_DECIMALS: usize = 6;

fn frame_times(first: f64, last: f64, step: f64) -> Vec<f64> {
    let frames = ((last - first) / step + 1e-9).floor().max(0.0) as usize + 1;
    (0..frames).map(|k| first + k as f64 * step).collect()
}

fn frame_names(stem: &str, times: &[f64]) -> Vec<String> {
    let exact = |t: f64, decimals: usize| {
        let scaled = t * 10f64.powi(decimals as i32);
        (scaled - scaled.round()).abs() < 1e-6
    };
    let decimals = (0..MOST_DECIMALS).find(|&d| times.iter().all(|&t| exact(t, d))).unwrap_or(MOST_DECIMALS);
    times
        .iter()
        .map(|t| match decimals {
            0 => format!("{stem}_{:04}.png", t.round() as i64),
            d => format!("{stem}_{:0width$.d$}.png", t, width = 5 + d),
        })
        .collect()
}

fn run() -> Result<(), Box<dyn std::error::Error>> {
    let mut args = Args::from_env(&["out", "frames", "step", "spp", "px", "camera"], &["still", "info"])?;
    let path = args.required("the USD file")?;
    args.finish()?;
    let (width, height) = args.text("px").map_or(Ok((1280, 720)), image_size)?;
    let stem = Path::new(&path).file_stem().and_then(|s| s.to_str()).unwrap_or("usd").to_string();
    let out = PathBuf::from(args.text("out").map_or_else(|| format!("out/usd/{stem}"), str::to_string));
    let range = match args.text("frames") {
        Some(range) => {
            let ends = range.split_once(':').and_then(|(a, b)| Some((a.parse::<f64>().ok()?, b.parse::<f64>().ok()?)));
            Some(
                ends.filter(|(a, b)| a.is_finite() && b.is_finite())
                    .ok_or_else(|| UsageError(format!("--frames {range:?} is not START:END")))?,
            )
        }
        None => None,
    };
    let step: f64 = args.get("step", 1.0)?;
    let spp: u32 = args.get("spp", 64)?;
    let chosen_camera: Option<usize> = args.optional("camera")?;
    if !(step > 0.0 && step.is_finite()) {
        return Err(UsageError("--step must be positive".into()).into());
    }

    let t = Instant::now();
    let mut loaded = rrender_scenes::usd::open(&path, width, height)?;
    let animation = &loaded.playback.animation;
    let (start, end) = (animation.start, animation.end);
    println!(
        "{path}: {} instances, time {start}..{end} at {} codes/s, {}, loaded in {:.2} s",
        loaded.scene.instances().len(),
        animation.time_codes_per_second,
        if animation.is_animated() { "animated" } else { "static" },
        t.elapsed().as_secs_f64()
    );
    for w in loaded.playback.warnings.iter().take(20) {
        println!("  warning: {w}");
    }
    let cameras = loaded.playback.cameras.len();
    if args.has("info") {
        for (k, c) in loaded.playback.cameras.iter().enumerate() {
            println!("  camera {k}: {}", c.name);
        }
        return Ok(());
    }
    if let Some(index) = chosen_camera.filter(|&index| index >= cameras) {
        return Err(format!("--camera {index}: the file has {cameras} cameras (--info lists them)").into());
    }
    let camera_index = chosen_camera.or((cameras > 0).then_some(0));

    let (first, last) = range.unwrap_or(if args.has("still") { (start, start) } else { (start, end) });
    std::fs::create_dir_all(&out)?;

    let ctx = Context::headless()?;
    let mut renderer = Renderer::new(&ctx);
    let settings = RenderSettings { denoise: cfg!(feature = "oidn"), ..RenderSettings::final_quality().spp(spp).bounces(8) };
    let camera_at = |playback: &rrender_scenes::usd::Playback, time: f64| {
        camera_index.and_then(|i| playback.camera(i, time, width, height)).unwrap_or(loaded.camera)
    };
    loaded.playback.set_time(&mut loaded.scene, first)?;
    let exposure = metered_exposure(&mut renderer, &loaded.scene, &camera_at(&loaded.playback, first))?;
    let times = frame_times(first, last, step);
    let t = Instant::now();
    for (&time, name) in times.iter().zip(frame_names(&stem, &times)) {
        loaded.playback.set_time(&mut loaded.scene, time)?;
        let frame = renderer.render(&loaded.scene, &camera_at(&loaded.playback, time), &settings)?;
        let file = out.join(name);
        save_rgba(&file, &frame.color_rgba8(exposure), frame.width, frame.height)?;
        println!("frame {time} -> {}", file.display());
    }
    println!("{} frames in {:.1} s", times.len(), t.elapsed().as_secs_f64());
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn whole_time_codes_keep_their_number_and_fractional_ones_stay_apart() {
        assert_eq!(frame_names("a", &frame_times(1.0, 3.0, 1.0)), ["a_0001.png", "a_0002.png", "a_0003.png"]);
        assert_eq!(frame_names("a", &frame_times(0.0, 1.0, 0.5)), ["a_0000.0.png", "a_0000.5.png", "a_0001.0.png"]);
        assert_eq!(frame_names("a", &frame_times(0.0, 0.5, 0.25)), ["a_0000.00.png", "a_0000.25.png", "a_0000.50.png"]);
        let names = frame_names("a", &frame_times(0.0, 1.0, 0.1));
        assert_eq!((names.len(), names[3].as_str()), (11, "a_0000.3.png"));
        assert_eq!(frame_names("a", &[0.0, 1.0 / 3.0]), ["a_0000.000000.png", "a_0000.333333.png"]);
        assert_eq!(frame_times(5.0, 2.0, 1.0), [5.0]);
    }
}
