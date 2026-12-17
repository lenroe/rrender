use std::time::Instant;

use rrender_model::usd::{Layer, Package, read_crate, read_text};

fn read_layer(bytes: &[u8]) -> Result<Layer, Box<dyn std::error::Error>> {
    if bytes.starts_with(b"PXR-USDC") { Ok(read_crate(bytes)?) } else { Ok(read_text(std::str::from_utf8(bytes)?)?) }
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let quiet = args.iter().any(|a| a == "--quiet");
    let path = args.iter().find(|a| !a.starts_with("--")).ok_or("usage: usd_dump [--quiet] <file.usda|file.usdc|file.usdz>")?;
    let bytes = std::fs::read(path)?;
    let start = Instant::now();
    let layer = if bytes.starts_with(b"PK") {
        let package = Package::open(bytes)?;
        read_layer(package.first_layer().and_then(|root| package.get(root)).ok_or("the package has no layer")?)?
    } else {
        read_layer(&bytes)?
    };
    eprintln!("read {path} in {:.3} s", start.elapsed().as_secs_f64());
    if quiet {
        eprintln!("{} specs", layer.specs.len());
    } else {
        print!("{}", layer.dump());
    }
    Ok(())
}
