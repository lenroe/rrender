use std::process::Command;

fn tree(package: &str, depth: Option<u32>) -> Vec<String> {
    let mut cmd = Command::new(env!("CARGO"));
    cmd.args(["tree", "--offline", "--all-features", "-e", "normal,build,dev", "--prefix", "none", "-p", package]);
    if let Some(d) = depth {
        cmd.args(["--depth", &d.to_string()]);
    }
    let out = cmd.output().expect("cargo runs");
    assert!(out.status.success(), "cargo tree -p {package}: {}", String::from_utf8_lossy(&out.stderr));
    String::from_utf8_lossy(&out.stdout).lines().skip(1).map(|l| l.split(' ').next().unwrap_or_default().to_string()).collect()
}

fn assert_without(package: &str, depth: Option<u32>, forbidden: &[&str]) {
    let deps = tree(package, depth);
    for f in forbidden {
        assert!(!deps.iter().any(|d| d == f), "{package} depends on {f}");
    }
}

#[test]
fn model_depends_on_no_other_crate_of_the_workspace() {
    assert_without("rrender-model", None, &["rrender", "rrender-industrial", "rrender-scenes", "wgpu", "rapier3d", "eframe"]);
}

#[test]
fn renderer_knows_nothing_of_parts_physics_or_scene_building() {
    assert_without("rrender", None, &["rrender-industrial", "rrender-scenes", "rapier3d", "eframe"]);
}

#[test]
fn parts_know_nothing_of_rendering_or_physics() {
    assert_without("rrender-industrial", None, &["rrender", "rrender-scenes", "wgpu", "eframe", "rapier3d"]);
}

#[test]
fn scene_building_builds_on_model_rendering_and_parts() {
    let deps = tree("rrender-scenes", Some(1));
    for d in ["rrender-model", "rrender", "rrender-industrial", "rapier3d"] {
        assert!(deps.iter().any(|p| p == d), "rrender-scenes does not depend on {d}: {deps:?}");
    }
}

#[test]
fn viewer_uses_parts_only_through_scene_building() {
    assert_without("rrender-viewer", Some(1), &["rrender-industrial"]);
}
