use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::path::{Path, PathBuf};
use std::process::ExitCode;

use rrender_scenes::tools::{Args, UsageError};
use serde_json::Value;

const STATS: &[(&str, &str)] = &[
    ("distance", "distance to the camera, mm (objects ≥10% visible)"),
    ("depth", "depth along the optical axis, mm (objects ≥10% visible)"),
    ("apparent_size", "visible box diagonal / image diagonal (objects ≥10% visible)"),
    ("angular_size", "diameter / distance (objects ≥10% visible)"),
    ("diameter", "object diameter, mm (objects ≥10% visible)"),
    ("off_center", "box center's distance from the image center / half diagonal (objects ≥10% visible)"),
    ("visib_fract", "visible fraction (all objects)"),
    ("objects", "objects annotated per image"),
    ("visible_objects", "objects ≥10% visible per image"),
    ("fov", "horizontal field of view, degrees"),
    ("brightness", "mean luminance, 0-1 as stored"),
    ("contrast", "standard deviation of luminance"),
    ("clipped", "share of pixels at white (luminance ≥ 0.98)"),
    ("black", "share of pixels at black (luminance ≤ 0.02)"),
    ("saturation", "mean HSV saturation (color images)"),
    ("colorfulness", "Hasler-Süsstrunk colorfulness, 0-255 scale (color images)"),
    ("sharpness", "mean gradient magnitude at 640 px across, gray levels of 255"),
    ("noise", "Immerkær noise estimate at 640 px across, gray levels of 255"),
    ("depth_valid", "share of pixels with a depth"),
    ("depth_median", "median depth of the pixels with one, mm"),
];

type Values = BTreeMap<&'static str, Vec<f64>>;

const USAGE: &str = "cargo bop-stats <name=split dir> ... [--json out.json]
  the first dataset is the reference the others are compared with";

fn main() -> ExitCode {
    rrender_scenes::tools::run(USAGE, run)
}

fn named_dataset(arg: &str) -> Result<(String, PathBuf), UsageError> {
    match arg.split_once('=') {
        Some((name, dir)) if !name.is_empty() && !dir.is_empty() => Ok((name.into(), dir.into())),
        _ => Err(UsageError(format!("expected name=split dir, not {arg:?}"))),
    }
}

fn run() -> Result<(), Box<dyn std::error::Error>> {
    let mut args = Args::from_env(&["json"], &[])?;
    let datasets = args.rest().iter().map(|a| named_dataset(a)).collect::<Result<Vec<_>, _>>()?;
    if datasets.is_empty() {
        return Err(UsageError("no dataset given".into()).into());
    }
    let mut measured: Vec<(String, Values)> = Vec::new();
    let mut references = 0;
    for (k, (name, dir)) in datasets.iter().enumerate() {
        let groups = measure(dir)?;
        if groups.len() == 1 {
            measured.push((name.clone(), groups.into_values().next().expect("one")));
        } else {
            for (group, values) in groups {
                measured.push((format!("{name} ({group})"), values));
            }
        }
        if k == 0 {
            references = measured.len();
        }
    }

    print!("{}{}", quantile_tables(&measured), coverage_tables(&measured, references));
    if let Some(path) = args.text("json") {
        write_json(Path::new(path), &measured)?;
    }
    Ok(())
}

fn quantile_tables(measured: &[(String, Values)]) -> String {
    let mut report = String::new();
    for &(stat, about) in STATS {
        let _ = writeln!(
            report,
            "\n{stat}: {about}\n{:<26} {:>7} {:>10} {:>10} {:>10} {:>10} {:>10}",
            "", "n", "p5", "p25", "p50", "p75", "p95"
        );
        for (name, values) in measured {
            let Some(v) = values.get(stat).filter(|v| !v.is_empty()) else { continue };
            let q = quantiles(v, &[0.05, 0.25, 0.5, 0.75, 0.95]);
            let _ = writeln!(report, "{name:<26} {:>7} {}", v.len(), q.iter().map(|x| format!("{:>10}", fmt(*x))).collect::<String>());
        }
    }
    report
}

fn coverage_tables(measured: &[(String, Values)], references: usize) -> String {
    let mut report = String::new();
    let (references, benchmarks) = measured.split_at(references);
    for (reference, rv) in references {
        let _ = writeln!(report, "\nShare of each benchmark's values within {reference}'s 1st-99th percentile:");
        let _ = write!(report, "{:<16}", "");
        for (b, _) in benchmarks {
            let _ = write!(report, " {:>9}", truncate(b, 9));
        }
        let _ = writeln!(report);
        for &(stat, _) in STATS {
            let Some(r) = rv.get(stat).filter(|v| v.len() >= 20) else { continue };
            let q = quantiles(r, &[0.01, 0.99]);
            let _ = write!(report, "{stat:<16}");
            for (_, bv) in benchmarks {
                match bv.get(stat).filter(|v| !v.is_empty()) {
                    Some(v) => {
                        let inside = v.iter().filter(|&&x| x >= q[0] && x <= q[1]).count() as f64 / v.len() as f64;
                        let _ = write!(report, " {:>8.0}%", inside * 100.0);
                    }
                    None => {
                        let _ = write!(report, " {:>9}", "-");
                    }
                }
            }
            let _ = writeln!(report);
        }
    }
    report
}

fn write_json(path: &Path, measured: &[(String, Values)]) -> Result<(), Box<dyn std::error::Error>> {
    let mut out = serde_json::Map::new();
    for (name, values) in measured {
        let stats: serde_json::Map<String, Value> = values
            .iter()
            .filter(|(_, v)| !v.is_empty())
            .map(|(&stat, v)| {
                let q = quantiles(v, &[0.01, 0.05, 0.25, 0.5, 0.75, 0.95, 0.99]);
                (stat.to_string(), serde_json::json!({ "n": v.len(), "quantiles": q, "values": sample(v, 4000) }))
            })
            .collect();
        out.insert(name.clone(), Value::Object(stats));
    }
    std::fs::write(path, serde_json::to_string(&Value::Object(out))?)?;
    println!("\n-> {}", path.display());
    Ok(())
}

fn measure(dir: &Path) -> Result<BTreeMap<String, Values>, Box<dyn std::error::Error>> {
    let diameters = models_info(dir);
    let mut scenes: Vec<PathBuf> = std::fs::read_dir(dir)?.filter_map(|e| e.ok().map(|e| e.path())).filter(|p| p.is_dir()).collect();
    scenes.sort();
    let mut groups: BTreeMap<String, Values> = BTreeMap::new();
    for scene in scenes {
        let mut files: Vec<PathBuf> = std::fs::read_dir(&scene)?.filter_map(|e| e.ok().map(|e| e.path())).collect();
        files.sort();
        for gt_path in files.iter().filter(|p| {
            p.file_name()
                .and_then(|n| n.to_str())
                .is_some_and(|n| n.starts_with("scene_gt") && !n.starts_with("scene_gt_info") && n.ends_with(".json"))
        }) {
            let name = gt_path.file_name().and_then(|n| n.to_str()).unwrap_or_default();
            let sensor = name.trim_start_matches("scene_gt").trim_end_matches(".json").to_string();
            let read = |file: String| -> Option<Value> { serde_json::from_str(&std::fs::read_to_string(scene.join(file)).ok()?).ok() };
            let (Some(gt), Some(info), Some(camera)) = (
                read(format!("scene_gt{sensor}.json")),
                read(format!("scene_gt_info{sensor}.json")),
                read(format!("scene_camera{sensor}.json")),
            ) else {
                continue;
            };
            let parts = gt
                .as_object()
                .into_iter()
                .flat_map(|o| o.values())
                .flat_map(|v| v.as_array().into_iter().flatten())
                .filter(|o| o["obj_id"].as_u64().unwrap_or(0) >= 100_000)
                .count();
            let all = gt.as_object().into_iter().flat_map(|o| o.values()).flat_map(|v| v.as_array().into_iter().flatten()).count();
            let group = if all > 0 && parts * 2 > all {
                "parts"
            } else if parts > 0 || is_ours(&camera) {
                "scans"
            } else {
                "all"
            };
            let values = groups.entry(group.to_string()).or_default();
            let images: Vec<(String, PathBuf, Option<PathBuf>)> = gt
                .as_object()
                .into_iter()
                .flat_map(|o| o.keys())
                .map(|im| {
                    let id: u32 = im.parse().unwrap_or(0);
                    let find = |folders: &[&str]| -> Option<PathBuf> {
                        folders
                            .iter()
                            .flat_map(|f| ["png", "jpg", "tif"].map(|ext| scene.join(format!("{f}{sensor}/{id:06}.{ext}"))))
                            .find(|p| p.exists())
                    };
                    (im.clone(), find(&["rgb", "gray"]).unwrap_or_default(), find(&["depth"]))
                })
                .collect();
            let measured = rrender_model::par_map(&images, |(im, image, depth)| {
                measure_image(&gt[im], &info[im], &camera[im], image, depth.as_deref(), &diameters)
            });
            for m in measured {
                for (stat, v) in m {
                    values.entry(stat).or_default().extend(v);
                }
            }
        }
    }
    Ok(groups)
}

fn is_ours(camera: &Value) -> bool {
    camera.as_object().and_then(|o| o.values().next()).is_some_and(|c| c.get("exposure").is_some())
}

fn models_info(dir: &Path) -> BTreeMap<u64, f64> {
    let found = dir.ancestors().take(5).flat_map(|a| [a.join("models_info.json"), a.join("models/models_info.json")]).find(|p| p.exists());
    let Some(info) = found.and_then(|p| std::fs::read_to_string(p).ok()).and_then(|s| serde_json::from_str::<Value>(&s).ok()) else {
        return BTreeMap::new();
    };
    info.as_object().into_iter().flatten().filter_map(|(id, m)| Some((id.parse().ok()?, m["diameter"].as_f64()?))).collect()
}

fn measure_image(
    gt: &Value,
    info: &Value,
    camera: &Value,
    image: &Path,
    depth: Option<&Path>,
    diameters: &BTreeMap<u64, f64>,
) -> Vec<(&'static str, Vec<f64>)> {
    let mut out: Vec<(&'static str, Vec<f64>)> = Vec::new();
    let k: Vec<f64> = camera["cam_K"].as_array().map(|a| a.iter().filter_map(Value::as_f64).collect()).unwrap_or_default();
    let decoded = image::open(image).ok();
    let (w, h) = decoded
        .as_ref()
        .map(|i| (i.width() as f64, i.height() as f64))
        .unwrap_or_else(|| (2.0 * k.get(2).copied().unwrap_or(320.0), 2.0 * k.get(5).copied().unwrap_or(240.0)));
    let diagonal = (w * w + h * h).sqrt();
    let (objects, infos) = (gt.as_array().cloned().unwrap_or_default(), info.as_array().cloned().unwrap_or_default());
    let mut per = BTreeMap::<&'static str, Vec<f64>>::new();
    let mut visible = 0;
    for (o, i) in objects.iter().zip(&infos) {
        let fract = i["visib_fract"].as_f64().unwrap_or(0.0);
        per.entry("visib_fract").or_default().push(fract);
        if fract < 0.1 {
            continue;
        }
        visible += 1;
        let t: Vec<f64> = o["cam_t_m2c"].as_array().map(|a| a.iter().filter_map(Value::as_f64).collect()).unwrap_or_default();
        if t.len() == 3 {
            let distance = (t[0] * t[0] + t[1] * t[1] + t[2] * t[2]).sqrt();
            per.entry("distance").or_default().push(distance);
            per.entry("depth").or_default().push(t[2]);
            if let Some(&d) = o["obj_id"].as_u64().and_then(|id| diameters.get(&id)) {
                per.entry("diameter").or_default().push(d);
                per.entry("angular_size").or_default().push(d / distance);
            }
        }
        let b: Vec<f64> = i["bbox_visib"].as_array().map(|a| a.iter().filter_map(Value::as_f64).collect()).unwrap_or_default();
        if b.len() == 4 && b[2] > 0.0 {
            per.entry("apparent_size").or_default().push((b[2] * b[2] + b[3] * b[3]).sqrt() / diagonal);
            let (cx, cy) = (b[0] + 0.5 * b[2] - 0.5 * w, b[1] + 0.5 * b[3] - 0.5 * h);
            per.entry("off_center").or_default().push((cx * cx + cy * cy).sqrt() / (0.5 * diagonal));
        }
    }
    per.entry("objects").or_default().push(objects.len() as f64);
    per.entry("visible_objects").or_default().push(visible as f64);
    if let Some(&fx) = k.first() {
        per.entry("fov").or_default().push(2.0 * (0.5 * w / fx).atan().to_degrees());
    }
    if let Some(img) = decoded {
        let color = img.color().has_color();
        let rgb = img.to_rgb32f();
        let (iw, ih) = (rgb.width() as usize, rgb.height() as usize);
        let px = rgb.as_raw().as_chunks::<3>().0;
        let lum: Vec<f32> = px.iter().map(|p| 0.299 * p[0] + 0.587 * p[1] + 0.114 * p[2]).collect();
        let n = lum.len() as f64;
        let mean = lum.iter().map(|&l| l as f64).sum::<f64>() / n;
        let var = lum.iter().map(|&l| (l as f64 - mean).powi(2)).sum::<f64>() / n;
        per.insert("brightness", vec![mean]);
        per.insert("contrast", vec![var.sqrt()]);
        per.insert("clipped", vec![lum.iter().filter(|&&l| l >= 0.98).count() as f64 / n]);
        per.insert("black", vec![lum.iter().filter(|&&l| l <= 0.02).count() as f64 / n]);
        if color {
            let saturation = px.iter().map(|p| {
                let (max, min) = (p[0].max(p[1]).max(p[2]), p[0].min(p[1]).min(p[2]));
                if max > 0.0 { ((max - min) / max) as f64 } else { 0.0 }
            });
            per.insert("saturation", vec![saturation.sum::<f64>() / n]);
            let (rg, yb): (Vec<f64>, Vec<f64>) =
                px.iter().map(|p| ((p[0] - p[1]) as f64 * 255.0, (0.5 * (p[0] + p[1]) - p[2]) as f64 * 255.0)).unzip();
            let stats = |v: &[f64]| {
                let m = v.iter().sum::<f64>() / n;
                (m, (v.iter().map(|x| (x - m).powi(2)).sum::<f64>() / n).sqrt())
            };
            let ((mrg, srg), (myb, syb)) = (stats(&rg), stats(&yb));
            per.insert("colorfulness", vec![(srg * srg + syb * syb).sqrt() + 0.3 * (mrg * mrg + myb * myb).sqrt()]);
        }
        let scale = (iw as f64 / 640.0).max(1.0);
        let (sw, sh) = ((iw as f64 / scale) as usize, (ih as f64 / scale) as usize);
        let small: Vec<f64> = (0..sh * sw)
            .map(|i| {
                let (x, y) = (i % sw, i / sw);
                let (x0, x1) =
                    ((x as f64 * scale) as usize, (((x + 1) as f64 * scale) as usize).min(iw).max((x as f64 * scale) as usize + 1));
                let (y0, y1) =
                    ((y as f64 * scale) as usize, (((y + 1) as f64 * scale) as usize).min(ih).max((y as f64 * scale) as usize + 1));
                let mut s = 0.0;
                for yy in y0..y1 {
                    for xx in x0..x1 {
                        s += lum[yy * iw + xx] as f64;
                    }
                }
                255.0 * s / ((x1 - x0) * (y1 - y0)) as f64
            })
            .collect();
        let at = |x: usize, y: usize| small[y * sw + x];
        let (mut gradient, mut laplace, mut count) = (0.0, 0.0, 0.0);
        for y in 1..sh.saturating_sub(1) {
            for x in 1..sw.saturating_sub(1) {
                let (gx, gy) = (at(x + 1, y) - at(x - 1, y), at(x, y + 1) - at(x, y - 1));
                gradient += 0.5 * (gx * gx + gy * gy).sqrt();
                let m = at(x - 1, y - 1) + at(x + 1, y - 1) + at(x - 1, y + 1) + at(x + 1, y + 1)
                    - 2.0 * (at(x, y - 1) + at(x - 1, y) + at(x + 1, y) + at(x, y + 1))
                    + 4.0 * at(x, y);
                laplace += m.abs();
                count += 1.0;
            }
        }
        if count > 0.0 {
            per.insert("sharpness", vec![gradient / count]);
            per.insert("noise", vec![(std::f64::consts::PI / 2.0).sqrt() / 6.0 * laplace / count]);
        }
    }
    if let Some(depth) = depth.and_then(|d| image::open(d).ok()) {
        let scale = camera["depth_scale"].as_f64().unwrap_or(1.0);
        let d = depth.to_luma16();
        let mut valid: Vec<f64> = d.as_raw().iter().filter(|&&v| v > 0).map(|&v| v as f64 * scale).collect();
        per.insert("depth_valid", vec![valid.len() as f64 / d.as_raw().len() as f64]);
        if !valid.is_empty() {
            valid.sort_by(f64::total_cmp);
            per.insert("depth_median", vec![valid[valid.len() / 2]]);
        }
    }
    out.extend(per);
    out
}

fn quantiles(v: &[f64], q: &[f64]) -> Vec<f64> {
    let mut s = v.to_vec();
    s.sort_by(f64::total_cmp);
    q.iter().map(|&q| s[((s.len() - 1) as f64 * q).round() as usize]).collect()
}

fn sample(v: &[f64], n: usize) -> Vec<f64> {
    let step = v.len().div_ceil(n).max(1);
    v.iter().step_by(step).map(|x| (x * 1e4).round() / 1e4).collect()
}

fn fmt(x: f64) -> String {
    if x.abs() >= 100.0 {
        format!("{x:.0}")
    } else if x.abs() >= 1.0 {
        format!("{x:.2}")
    } else {
        format!("{x:.3}")
    }
}

fn truncate(s: &str, n: usize) -> String {
    s.chars().take(n).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_the_first_dataset_is_the_reference_even_when_names_share_a_start() {
        let values = |x: f64| Values::from([("fov", (0..40).map(|k| x + f64::from(k)).collect::<Vec<f64>>())]);
        let measured = [("ycb".to_string(), values(0.0)), ("ycbv".to_string(), values(20.0)), ("tless".to_string(), values(100.0))];
        let report = coverage_tables(&measured, 1);
        assert_eq!(report.matches("Share of each benchmark's values within").count(), 1);
        let header = report.lines().nth(2).unwrap();
        assert!(header.contains("ycbv") && header.contains("tless"), "{report}");
        let row = report.lines().find(|l| l.starts_with("fov")).unwrap();
        assert_eq!(row.split_whitespace().collect::<Vec<_>>(), ["fov", "50%", "0%"]);
    }

    #[test]
    fn a_dataset_is_named() {
        assert_eq!(named_dataset("mine=out/bop/train_pbr"), Ok(("mine".into(), "out/bop/train_pbr".into())));
        assert!(named_dataset("out/bop/train_pbr").is_err() && named_dataset("=x").is_err() && named_dataset("x=").is_err());
    }
}
