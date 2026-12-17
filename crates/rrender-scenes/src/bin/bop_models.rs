use std::path::PathBuf;
use std::process::ExitCode;
use std::time::Instant;

use rrender_scenes::tools::Args;

const USAGE: &str = "cargo bop-models [dataset]";

fn main() -> ExitCode {
    rrender_scenes::tools::run(USAGE, run)
}

fn run() -> Result<(), Box<dyn std::error::Error>> {
    let mut args = Args::from_env(&[], &[])?;
    let dir = PathBuf::from(args.next_text().unwrap_or_else(|| "out/bop".into()));
    args.finish()?;
    let start = Instant::now();
    let models = dir.join("models");
    if !models.join("models_info.json").is_file() {
        return Err(format!("{} has no models_info.json; `cargo bop` writes it", models.display()).into());
    }
    let done = rrender_scenes::bop::complete_models(&models)?;
    println!(
        "{} model and {} link PLYs written in {:.1} s -> {}",
        done.models,
        done.links,
        start.elapsed().as_secs_f64(),
        models.display()
    );
    Ok(())
}
