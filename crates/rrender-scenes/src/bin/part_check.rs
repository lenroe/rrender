use std::process::ExitCode;

use rrender_industrial::Part;
use rrender_industrial::check::parallel_map;
use rrender_scenes::tools::{Args, Source, UsageError, size_text};
use serde_json::json;

const USAGE: &str = "cargo part-check <kind|family|parts|assemblies|all> [--variants n] [--json]
  `cargo sheet list` lists the kinds; the exit code is 1 when a kind has a problem";

struct Report {
    kind: &'static str,
    variants: Vec<Part>,
    problems: Vec<String>,
}

fn main() -> ExitCode {
    rrender_scenes::tools::run(USAGE, run)
}

fn run() -> Result<(), Box<dyn std::error::Error>> {
    let mut args = Args::from_env(&["variants"], &["json"])?;
    let target = args.required("the kind to check")?;
    args.finish()?;
    let sources = Source::resolve(&target).ok_or_else(|| UsageError(format!("{target}: no such kind")))?;
    let variants: Option<u64> = args.optional("variants")?;
    let reports = parallel_map(&sources, |source| {
        let (parts, problems) = source.inspect(variants.unwrap_or_else(|| source.default_variants()));
        Report { kind: source.name(), variants: parts, problems }
    });
    if args.has("json") {
        println!("{}", serde_json::to_string_pretty(&reports.iter().map(as_json).collect::<Vec<_>>())?);
    } else {
        print_text(&reports);
    }
    match reports.iter().filter(|r| !r.problems.is_empty()).count() {
        0 => Ok(()),
        bad => Err(format!("{bad} of {} kinds have problems", reports.len()).into()),
    }
}

fn print_text(reports: &[Report]) {
    for r in reports {
        println!("{}: {}", r.kind, if r.problems.is_empty() { "ok".to_string() } else { format!("{} problems", r.problems.len()) });
        if reports.len() == 1 {
            for (v, part) in r.variants.iter().enumerate() {
                println!(
                    "  #{v:<2} {}: {}, {} tris, {} hulls, {} joints",
                    part.name,
                    size_text(part),
                    part.triangle_count(),
                    part.hulls.len(),
                    part.articulation.joints.len()
                );
            }
        }
        for p in &r.problems {
            println!("  PROBLEM {p}");
        }
    }
    let bad = reports.iter().filter(|r| !r.problems.is_empty()).count();
    println!("{} of {} kinds ok", reports.len() - bad, reports.len());
}

fn as_json(r: &Report) -> serde_json::Value {
    let variants: Vec<_> = r
        .variants
        .iter()
        .enumerate()
        .map(|(v, part)| {
            let b = part.bounds();
            let size = ((b.max - b.min) * 1000.0).to_array().map(|mm| (f64::from(mm) * 100.0).round() / 100.0);
            json!({
                "variant": v,
                "name": part.name,
                "size_mm": size,
                "triangles": part.triangle_count(),
                "pieces": part.pieces.len(),
                "hulls": part.hulls.len(),
                "joints": part.articulation.joints.iter().map(|j| j.name.as_str()).collect::<Vec<_>>(),
            })
        })
        .collect();
    json!({ "kind": r.kind, "ok": r.problems.is_empty(), "problems": r.problems, "variants": variants })
}
