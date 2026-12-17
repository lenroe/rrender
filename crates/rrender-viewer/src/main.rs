//! Interactive viewer: progressive rendering, picking, depth-sensor preview and scene randomization.

mod denoise;
mod orbit;
mod panel;
mod pick;
mod scenes;
mod viewer;

use std::process::ExitCode;
use std::sync::Arc;

use eframe::egui;
use eframe::egui_wgpu;
use glam::Affine3A;
use rrender::{Context, Environment, HdrImage, ViewMode};
use rrender_scenes::tools::{Args, UsageError};

use scenes::{Error, Loaded};
use viewer::Viewer;

const USAGE: &str = "cargo viewer [file ...] [--scene <name|list>] [--count n] [--z-up] [--hdri path] [--view beauty|depth|normal|albedo|instance] [--sensor]
  files: one .obj, .gltf, .glb or .usd[a|c|z], or several .obj to scatter on a table";

struct Options {
    files: Vec<String>,
    count: Option<usize>,
    z_up: bool,
    scene: Option<String>,
    hdri: Option<String>,
    view: Option<ViewMode>,
    sensor: bool,
}

fn view_mode(name: &str) -> Result<ViewMode, UsageError> {
    match name {
        "beauty" => Ok(ViewMode::Beauty),
        "depth" => Ok(ViewMode::Depth),
        "normal" => Ok(ViewMode::Normal),
        "albedo" => Ok(ViewMode::Albedo),
        "instance" => Ok(ViewMode::Instance),
        other => Err(UsageError(format!("unknown view {other:?}"))),
    }
}

fn parse_args(args: impl IntoIterator<Item = String>) -> Result<Options, UsageError> {
    let mut args = Args::parse(args, &["hdri", "view", "count", "scene"], &["sensor", "z-up"])?;
    let options = Options {
        files: args.rest(),
        count: args.optional("count")?,
        z_up: args.has("z-up"),
        scene: args.text("scene").map(str::to_string),
        hdri: args.text("hdri").map(str::to_string),
        view: args.text("view").map(view_mode).transpose()?,
        sensor: args.has("sensor"),
    };
    if options.scene.is_some() && !options.files.is_empty() {
        return Err(UsageError("--scene cannot be combined with files".into()));
    }
    if options.files.is_empty() && (options.z_up || options.count.is_some()) {
        return Err(UsageError("--z-up and --count apply to files".into()));
    }
    if options.z_up && options.files.iter().any(rrender_scenes::usd::is_usd) {
        return Err(UsageError("--z-up does not apply to USD files, which state their up axis".into()));
    }
    Ok(options)
}

fn load_scene(options: &Options) -> Result<Loaded, Error> {
    let up = if options.z_up { Affine3A::from_rotation_x(-std::f32::consts::FRAC_PI_2) } else { Affine3A::IDENTITY };
    let mut loaded = match (options.files.as_slice(), options.scene.as_deref()) {
        ([], scene) => scenes::named(scene.unwrap_or(scenes::DEFAULT))?,
        ([path], _) if options.count.is_none() => scenes::single_file(path, up, options.hdri.is_none())?,
        (files, _) => scenes::obj_table(files, options.count.unwrap_or(files.len()), up)?,
    };
    if let Some(path) = &options.hdri {
        loaded.scene.set_environment(Environment::Hdri { image: Arc::new(HdrImage::load(path)?), intensity: 1.0, rotation: 0.0 });
    }
    Ok(loaded)
}

fn main() -> ExitCode {
    rrender_scenes::tools::run(USAGE, run)
}

fn run() -> Result<(), Box<dyn std::error::Error>> {
    let options = parse_args(std::env::args().skip(1))?;
    if options.scene.as_deref() == Some("list") {
        for (name, description) in scenes::names() {
            println!("  {name:12} {description}");
        }
        return Ok(());
    }
    let name = if options.files.is_empty() { options.scene.clone().unwrap_or_else(|| scenes::DEFAULT.into()) } else { String::new() };
    let loaded = load_scene(&options).map_err(|e| -> Box<dyn std::error::Error> { e })?;
    let native = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default().with_inner_size([1400.0, 820.0]).with_title("rrender"),
        wgpu_options: egui_wgpu::WgpuConfiguration {
            wgpu_setup: egui_wgpu::WgpuSetup::CreateNew(egui_wgpu::WgpuSetupCreateNew {
                device_descriptor: Arc::new(Context::device_descriptor),
                power_preference: wgpu::PowerPreference::HighPerformance,
                ..egui_wgpu::WgpuSetupCreateNew::without_display_handle()
            }),
            ..Default::default()
        },
        ..Default::default()
    };
    eframe::run_native(
        "rrender",
        native,
        Box::new(move |cc| {
            let mut viewer = Viewer::new(cc, name, loaded);
            viewer.sensor_enabled = options.sensor;
            viewer.view = options.view.unwrap_or(if options.sensor { ViewMode::Depth } else { ViewMode::Beauty });
            Ok(Box::new(viewer))
        }),
    )?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn parsed(args: &[&str]) -> Result<Options, UsageError> {
        parse_args(args.iter().map(|a| a.to_string()))
    }

    #[test]
    fn arguments_are_read_and_mistakes_are_errors() {
        let options = parsed(&["a.obj", "--count", "5", "b.obj", "--z-up", "--view", "depth"]).unwrap();
        assert_eq!((options.files, options.count, options.z_up), (vec!["a.obj".to_string(), "b.obj".to_string()], Some(5), true));
        assert!(matches!(options.view, Some(ViewMode::Depth)));
        assert_eq!(parsed(&["--scene", "kitchen", "--sensor"]).unwrap().scene.as_deref(), Some("kitchen"));
        for bad in [
            &["--view"][..],
            &["--view", "pretty"],
            &["--count", "few", "a.obj"],
            &["--scene"],
            &["--fast"],
            &["--scene", "kitchen", "a.obj"],
            &["--z-up"],
            &["--z-up", "a.usdz"],
        ] {
            assert!(parsed(bad).is_err(), "{bad:?}");
        }
    }
}
