fn main() -> Result<(), Box<dyn std::error::Error>> {
    for path in std::env::args().skip(1) {
        let t = std::time::Instant::now();
        let scene = rrender_model::usd::load(&path)?;
        let loaded = t.elapsed();
        let a = &scene.animation;
        println!(
            "{path}: {} pieces, {} meshes, {} materials, {} textures, time {}..{} at {} codes/s, animated {}, deforming {}, load {loaded:.2?}",
            scene.model.pieces.len(),
            scene.model.pieces.iter().map(|p| std::sync::Arc::as_ptr(&p.mesh)).collect::<std::collections::HashSet<_>>().len(),
            scene.model.materials.len(),
            scene.model.textures.len(),
            a.start,
            a.end,
            a.time_codes_per_second,
            a.is_animated(),
            a.has_deforming_meshes()
        );
        let t = std::time::Instant::now();
        let pose = a.pose(0.5 * (a.start + a.end), true);
        println!(
            "  pose {:.2?}: {} visible, {} rebuilt meshes",
            t.elapsed(),
            pose.visible.iter().filter(|v| **v).count(),
            pose.meshes.len()
        );
        for w in scene.warnings.iter().take(10) {
            println!("  warning: {w}");
        }
    }
    Ok(())
}
