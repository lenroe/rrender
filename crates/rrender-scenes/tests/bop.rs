mod common;

use glam::{Affine3A, Quat, Vec3};
use rrender::scene::ModelPart;
use rrender::{Camera, Context, Distortion, Environment, InstanceId, Outputs, RenderSettings, Renderer, Scene};
use rrender_model::{AlphaMode, Material, Mesh, Texture};
use rrender_scenes::bop;
use rrender_scenes::bop::{BopObject, BopScene};
use rrender_scenes::tools::ScratchDir;
use serde_json::Value;

fn read_json(path: std::path::PathBuf) -> Value {
    serde_json::from_str(&std::fs::read_to_string(&path).unwrap()).unwrap_or_else(|e| panic!("{}: {e}", path.display()))
}

fn full_mask(scene_dir: &std::path::Path, im: u32, g: usize) -> Vec<bool> {
    let entry = &read_json(scene_dir.join("scene_mask.json"))[im.to_string()][g];
    let (h, w) = (entry["size"][0].as_u64().unwrap() as u32, entry["size"][1].as_u64().unwrap() as u32);
    bop::decode_rle(entry["counts"].as_str().unwrap(), w, h)
}

fn visible_mask(scene_dir: &std::path::Path, im: u32, g: usize) -> Vec<bool> {
    let gt = &read_json(scene_dir.join("scene_gt.json"))[im.to_string()];
    let gt = gt.as_array().unwrap();
    let labels: Vec<u16> = (0..gt.len()).filter(|&k| k == g || gt[k]["assembly"]["gt_id"] == g).map(|k| k as u16 + 1).collect();
    let image = image::open(scene_dir.join(format!("label_visib/{im:06}.png"))).unwrap().into_luma16();
    image.as_raw().iter().map(|l| labels.contains(l)).collect()
}

fn numbers(v: &Value) -> Vec<f32> {
    v.as_array().unwrap().iter().map(|x| x.as_f64().unwrap() as f32).collect()
}

fn pose(rotation: &Value, translation_mm: &Value) -> Affine3A {
    let (r, t) = (numbers(rotation), numbers(translation_mm));
    let rows: [f32; 9] = r.try_into().unwrap();
    Affine3A::from_mat3_translation(glam::Mat3::from_cols_array(&rows).transpose(), Vec3::new(t[0], t[1], t[2]) / 1000.0)
}

fn assert_same_pose(written: Affine3A, expected: Affine3A, what: &str) {
    let turn =
        (glam::Mat3::from(written.matrix3) - glam::Mat3::from(expected.matrix3)).to_cols_array().iter().fold(0.0f32, |m, d| m.max(d.abs()));
    let shift = (written.translation - expected.translation).length();
    assert!(turn < 1e-4 && shift < 1e-4, "{what}: {written:?} is not {expected:?}");
}

#[test]
fn bop_scene_matches_the_geometry() {
    let Some(ctx) = common::context() else { return };
    let tmp = ScratchDir::new("bop").unwrap();
    let dir = tmp.path();

    let mut scene = Scene::new();
    let (small, big) = (scene.add_mesh(Mesh::cuboid(Vec3::splat(0.2))).unwrap(), scene.add_mesh(Mesh::cuboid(Vec3::splat(0.3))).unwrap());
    let gray = scene.add_material(Material::diffuse(Vec3::splat(0.5)));
    let front = scene.add_instance(small, gray, Affine3A::from_translation(Vec3::new(0.0, 0.0, 0.3)));
    let back =
        scene.add_instance(big, gray, Affine3A::from_rotation_translation(glam::Quat::from_rotation_y(0.4), Vec3::new(-0.1, 0.0, -0.3)));
    scene.set_environment(Environment::Color(Vec3::splat(0.5)));
    bop::write_models(dir.join("models"), &scene, &[(1, &[ModelPart::new(small, gray)]), (2, &[ModelPart::new(big, gray)])]).unwrap();

    let camera = Camera::look_at(Vec3::new(0.0, 0.0, 1.5), Vec3::ZERO, Vec3::Y, 0.6, 160, 120);
    let mut renderer = Renderer::new(&ctx);
    let mut s = BopScene::create(dir.join("train_pbr"), 0).unwrap();
    let objects = [
        BopObject { obj_id: 1, instances: vec![front], ..Default::default() },
        BopObject { obj_id: 2, instances: vec![back], ..Default::default() },
    ];
    let frame = s.add_image(&mut renderer, &mut scene, &camera, &RenderSettings::final_quality().spp(4), &objects).unwrap();
    s.finish().unwrap();
    bop::write_camera(dir, &camera).unwrap();

    let scene_dir = dir.join("train_pbr/000000");
    let cam = &read_json(scene_dir.join("scene_camera.json"))["0"];
    let gt = &read_json(scene_dir.join("scene_gt.json"))["0"];
    let info = &read_json(scene_dir.join("scene_gt_info.json"))["0"];
    let k: Vec<f64> = cam["cam_K"].as_array().unwrap().iter().map(|v| v.as_f64().unwrap()).collect();
    assert_eq!(gt.as_array().unwrap().len(), 2);

    assert_eq!(gt[0]["obj_id"], 1);
    assert_eq!(info[0]["visib_fract"].as_f64().unwrap(), 1.0);
    let t: Vec<f64> = gt[0]["cam_t_m2c"].as_array().unwrap().iter().map(|v| v.as_f64().unwrap()).collect();
    assert!((t[2] - 1200.0).abs() < 0.1, "1.5 m - 0.3 m in mm: {t:?}");
    let (u, v) = (k[0] * t[0] / t[2] + k[2], k[4] * t[1] / t[2] + k[5]);
    let (mut sx, mut sy, mut n) = (0.0, 0.0, 0.0);
    for (px, _) in visible_mask(&scene_dir, 0, 0).iter().enumerate().filter(|(_, m)| **m) {
        (sx, sy, n) = (sx + (px % 160) as f64, sy + (px / 160) as f64, n + 1.0);
    }
    assert!((sx / n - u).abs() < 0.1 && (sy / n - v).abs() < 0.1, "centroid ({}, {}) vs projection ({u}, {v})", sx / n, sy / n);

    let world_to_camera = camera.world_to_camera_cv();
    assert_same_pose(pose(&cam["cam_R_w2c"], &cam["cam_t_w2c"]), world_to_camera, "camera");
    let back_pose = pose(&gt[1]["cam_R_m2c"], &gt[1]["cam_t_m2c"]);
    assert_same_pose(back_pose, world_to_camera * scene.instance(back).transform, "the turned cube");
    for corner in [Vec3::splat(0.15), Vec3::new(-0.15, 0.15, 0.15), Vec3::new(0.15, -0.15, -0.15)] {
        let seen = back_pose.transform_point3(corner);
        let pixel = glam::Vec2::new(k[0] as f32 * seen.x / seen.z + k[2] as f32, k[4] as f32 * seen.y / seen.z + k[5] as f32) + 0.5;
        let expected = camera.project(scene.instance(back).transform.transform_point3(corner)).unwrap();
        assert!((pixel - expected).length() < 1e-2, "corner {corner}: {pixel} vs {expected}");
    }

    let fract = info[1]["visib_fract"].as_f64().unwrap();
    assert!((0.2..0.9).contains(&fract), "back cube visible fraction {fract}");
    let (full, visib) = (full_mask(&scene_dir, 0, 1), visible_mask(&scene_dir, 0, 1));
    assert!(full.iter().zip(&visib).all(|(f, v)| f >= v));
    assert_eq!(info[1]["px_count_all"].as_u64().unwrap() as usize, full.iter().filter(|&&m| m).count());
    assert_eq!(info[1]["px_count_visib"].as_u64().unwrap() as usize, visib.iter().filter(|&&m| m).count());
    assert!(!scene_dir.join("mask").exists() && !scene_dir.join("mask_visib").exists());

    for (id, masks) in [(2, bop::MaskFormat::Compact), (3, bop::MaskFormat::PerObject)] {
        let mut s = BopScene::create(dir.join("train_pbr"), id).unwrap();
        s.masks = masks;
        s.add_image(&mut renderer, &mut scene, &camera, &RenderSettings::ground_truth(), &objects).unwrap();
        s.finish().unwrap();
    }
    let (compact, per_object) = (dir.join("train_pbr/000002"), dir.join("train_pbr/000003"));
    assert!(!per_object.join("scene_mask.json").exists() && !per_object.join("label_visib").exists());
    let png =
        |path: std::path::PathBuf| -> Vec<bool> { image::open(path).unwrap().into_luma8().as_raw().iter().map(|&p| p == 255).collect() };
    for g in 0..2 {
        assert_eq!(full_mask(&compact, 0, g), png(per_object.join(format!("mask/000000_{g:06}.png"))), "full mask {g}");
        assert_eq!(visible_mask(&compact, 0, g), png(per_object.join(format!("mask_visib/000000_{g:06}.png"))), "visible mask {g}");
    }

    let depth = image::open(scene_dir.join("depth/000000.png")).unwrap().into_luma16();
    let center = (60 * 160 + 80) as usize;
    let z = depth.as_raw()[center] as f32 * bop::DEPTH_SCALE / 1000.0;
    assert!((z - frame.depth[center]).abs() < 1e-4, "{z} vs {}", frame.depth[center]);
    assert!(image::open(scene_dir.join("rgb/000000.png")).is_ok());

    assert_eq!(cam["exposure"].as_f64().unwrap(), 1.0);
    #[cfg(feature = "exr")]
    {
        use exr::prelude::*;
        let hdr = read_first_rgba_layer_from_file(
            scene_dir.join("rgb_hdr/000000.exr"),
            |size, _| vec![[0f32; 3]; size.area()],
            |px: &mut Vec<[f32; 3]>, pos, (r, g, b, _): (f32, f32, f32, f32)| px[pos.y() * 160 + pos.x()] = [r, g, b],
        )
        .unwrap();
        let pixels = &hdr.layer_data.channel_data.pixels;
        assert_eq!(pixels.len(), frame.color.len());
        assert!(pixels.iter().zip(&frame.color).all(|(h, c)| (0..3).all(|i| (h[i] - c[i]).abs() <= 1e-3 * c[i].abs().max(1.0))));
    }

    let models = read_json(dir.join("models/models_info.json"));
    let d = models["2"]["diameter"].as_f64().unwrap();
    assert!((d - 300.0 * 3f64.sqrt()).abs() < 0.01, "diameter {d}");
    assert_eq!(models["1"]["size_x"].as_f64().unwrap(), 200.0);
    let (vertices, faces) = read_ply(&dir.join("models/obj_000001.ply"));
    assert_eq!((vertices.len(), faces.len()), (24, 12));
    assert!(vertices.iter().all(|p| p.abs().max_element() == 100.0), "the 0.2 m cube's corners in mm");
    assert_eq!(read_json(dir.join("camera.json"))["width"], 160);
    assert!(!dir.join("train_pbr/camera.json").exists(), "the BOP toolkit reads camera.json from the dataset root");

    scene.instance_mut(front).transform = Affine3A::from_scale(Vec3::splat(2.0));
    let mut s = BopScene::create(dir.join("train_pbr"), 1).unwrap();
    assert!(s.add_image(&mut renderer, &mut scene, &camera, &RenderSettings::ground_truth(), &objects).is_err());
}

#[test]
fn sensor_depth_goes_to_depth_and_exact_depth_to_depth_gt() {
    let Some(ctx) = common::context() else { return };
    let tmp = ScratchDir::new("bop-sensor").unwrap();
    let dir = tmp.path();
    let mut scene = Scene::new();
    let cube = scene.add_mesh(Mesh::cuboid(Vec3::splat(0.2))).unwrap();
    let wall = scene.add_mesh(Mesh::cuboid(Vec3::new(2.0, 2.0, 0.02))).unwrap();
    let gray = scene.add_material(Material::diffuse(Vec3::splat(0.5)));
    let front = scene.add_instance(cube, gray, Affine3A::from_translation(Vec3::new(0.0, 0.0, 0.5)));
    scene.add_instance(wall, gray, Affine3A::from_translation(Vec3::new(0.0, 0.0, -0.3)));
    scene.set_environment(Environment::Color(Vec3::splat(0.5)));
    let camera = Camera::look_at(Vec3::new(0.0, 0.0, 1.5), Vec3::ZERO, Vec3::Y, 0.6, 160, 120);
    let settings =
        RenderSettings { depth_sensor: Some(rrender::sensor::DepthSensor::active_stereo()), ..RenderSettings::final_quality().spp(2) };
    let mut s = BopScene::create(dir, 0).unwrap();
    s.exact_depth = true;
    let mut renderer = Renderer::new(&ctx);
    let frame = s
        .add_image(&mut renderer, &mut scene, &camera, &settings, &[BopObject { obj_id: 1, instances: vec![front], ..Default::default() }])
        .unwrap();
    s.finish().unwrap();
    assert!(!frame.sensor_depth.is_empty(), "sensor depth was rendered");

    let scene_dir = dir.join("000000");
    let load = |name: &str| image::open(scene_dir.join(name)).unwrap().into_luma16().into_raw();
    let (sensor, exact) = (load("depth/000000.png"), load("depth_gt/000000.png"));
    let to_m = |v: u16| v as f32 * bop::DEPTH_SCALE / 1000.0;
    assert!(exact.iter().zip(&frame.depth).all(|(&e, &d)| (to_m(e) - d).abs() < 1e-4));
    let holes = sensor.iter().zip(&exact).filter(|&(&s, &e)| s == 0 && e > 0).count();
    let changed = sensor.iter().zip(&exact).filter(|&(&s, &e)| s > 0 && s != e).count();
    assert!(holes > 50, "occlusion shadow: {holes} pixels");
    assert_eq!(changed, 0, "valid sensor depth is exact");
    let info = &read_json(scene_dir.join("scene_gt_info.json"))["0"][0];
    assert!(info["px_count_valid"].as_u64().unwrap() <= info["px_count_all"].as_u64().unwrap());
}

#[test]
fn articulated_models_get_a_urdf_and_joint_values() {
    use rrender_model::articulation::{Articulation, Joint, Links};
    let Some(ctx) = common::context() else { return };
    let tmp = ScratchDir::new("bop-articulated").unwrap();
    let dir = tmp.path();
    let mut scene = Scene::new();
    let gray = scene.add_material(Material::diffuse(Vec3::splat(0.5)));
    let body = scene.add_mesh(Mesh::cuboid(Vec3::new(0.2, 0.1, 0.2))).unwrap();
    let mut lid = Mesh::cuboid(Vec3::new(0.2, 0.02, 0.2));
    for p in &mut lid.positions {
        p.y += 0.06;
    }
    let lid = scene.add_mesh(lid).unwrap();
    let articulation = Articulation {
        links: vec!["body".into(), "lid".into()],
        joints: vec![Joint::revolute("hinge", 0, 1, Vec3::NEG_X, Vec3::new(0.0, 0.05, -0.1), 0.0..1.5)],
    };
    let links = Links { articulation, of_part: vec![0, 1], of_hull: Vec::new() };
    let parts = [ModelPart::new(body, gray), ModelPart::new(lid, gray)];
    let mut infos = bop::write_models(dir.join("models"), &scene, &[(7, &parts)]).unwrap();
    bop::write_articulation(dir.join("models"), 7, &scene, &parts, &links).unwrap();
    infos[0].links = Some(links.articulation.clone());
    bop::write_models_info(dir.join("models"), &infos).unwrap();

    let base = Affine3A::from_translation(Vec3::new(0.0, -0.05, 0.0));
    let t = links.articulation.link_transforms(&[0.6]);
    let instances = vec![scene.add_instance(body, gray, base * t[0]), scene.add_instance(lid, gray, base * t[1])];
    scene.set_environment(Environment::Color(Vec3::splat(0.5)));
    let camera = Camera::look_at(Vec3::new(0.3, 0.5, 1.0), Vec3::ZERO, Vec3::Y, 0.6, 160, 120);
    let mut renderer = Renderer::new(&ctx);
    let mut s = BopScene::create(dir.join("train_pbr"), 0).unwrap();
    let objects = [BopObject { obj_id: 7, instances, joints: vec![("hinge".into(), 0.6)], ..Default::default() }];
    s.add_image(&mut renderer, &mut scene, &camera, &RenderSettings::ground_truth(), &objects).unwrap();
    s.finish().unwrap();

    let gt = &read_json(dir.join("train_pbr/000000/scene_gt.json"))["0"][0];
    assert!((gt["joints"]["hinge"].as_f64().unwrap() - 0.6).abs() < 1e-6);
    let info = &read_json(dir.join("models/models_info.json"))["7"];
    assert_eq!(info["urdf"], "obj_000007.urdf");
    assert_eq!(info["joints"][0]["type"], "revolute");
    assert_eq!(info["joints"][0]["origin"][1].as_f64().unwrap(), 50.0);
    let urdf = std::fs::read_to_string(dir.join("models/obj_000007.urdf")).unwrap();
    assert!(urdf.contains("obj_000007/link_1.ply") && urdf.contains("<axis xyz=\"-1 0 0\"/>"));
    let (lid, _) = read_ply(&dir.join("models/obj_000007/link_1.ply"));
    assert!(lid.len() == 24 && lid.iter().all(|p| (-1e-3..=200.001).contains(&p.z)), "{lid:?}");
}

#[test]
fn assembly_members_are_annotated_with_their_part_poses() {
    let Some(ctx) = common::context() else { return };
    let tmp = ScratchDir::new("bop-assembly").unwrap();
    let dir = tmp.path();
    let mut scene = Scene::new();
    let gray = scene.add_material(Material::diffuse(Vec3::splat(0.5)));
    let plate = scene.add_mesh(Mesh::cuboid(Vec3::new(0.3, 0.02, 0.3))).unwrap();
    let pin_at = Affine3A::from_translation(Vec3::new(0.05, 0.1, 0.0));
    let pin = scene.add_mesh(Mesh::cuboid(Vec3::new(0.04, 0.18, 0.04))).unwrap();
    let placed = ModelPart { local: pin_at, ..ModelPart::new(pin, gray) };
    let members = |parts: &[usize]| {
        vec![
            bop::AssemblyMember { index: 0, obj_id: 1, link: 0, at: Affine3A::IDENTITY, parts: vec![parts[0]], joints: Vec::new() },
            bop::AssemblyMember { index: 1, obj_id: 2, link: 0, at: pin_at, parts: vec![parts[1]], joints: Vec::new() },
        ]
    };
    let assembly = bop::Assembly { kind: "test".into(), complete: 3, members: members(&[0, 1]) };
    let (plate_part, pin_part) = (ModelPart::new(plate, gray), ModelPart::new(pin, gray));
    let mut infos =
        bop::write_models(dir.join("models"), &scene, &[(1, &[plate_part]), (2, &[pin_part]), (3, &[plate_part, placed])]).unwrap();
    infos[2].assembly = Some(assembly.clone());
    bop::write_models_info(dir.join("models"), &infos).unwrap();

    let base = Affine3A::from_rotation_translation(glam::Quat::from_rotation_y(0.5), Vec3::new(0.0, -0.1, 0.0));
    let instances = vec![scene.add_instance(plate, gray, base), scene.add_instance(pin, gray, base)];
    scene.instance_mut(instances[1]).local = pin_at;
    scene.set_environment(Environment::Color(Vec3::splat(0.5)));
    let mut objects = vec![BopObject { obj_id: 3, instances: instances.clone(), ..Default::default() }];
    for m in &assembly.members {
        objects.push(BopObject {
            obj_id: m.obj_id,
            instances: m.parts.iter().map(|&p| instances[p]).collect(),
            frame: m.at,
            part_of: Some((0, m.index)),
            ..Default::default()
        });
    }
    let camera = Camera::look_at(Vec3::new(0.4, 0.6, 1.0), Vec3::ZERO, Vec3::Y, 0.6, 160, 120);
    let mut renderer = Renderer::new(&ctx);
    let mut s = BopScene::create(dir.join("train_pbr"), 0).unwrap();
    s.add_image(&mut renderer, &mut scene, &camera, &RenderSettings::ground_truth(), &objects).unwrap();
    s.finish().unwrap();

    let gt = read_json(dir.join("train_pbr/000000/scene_gt.json"));
    let gt = gt["0"].as_array().unwrap();
    assert_eq!(gt.len(), 3);
    assert!(gt[0].get("assembly").is_none());
    assert_eq!(gt[2]["obj_id"], 2);
    assert_eq!(gt[2]["assembly"]["gt_id"], 0);
    assert_eq!(gt[2]["assembly"]["member"], 1);
    let expected = camera.world_to_camera_cv() * base * pin_at;
    let t: Vec<f64> = gt[2]["cam_t_m2c"].as_array().unwrap().iter().map(|v| v.as_f64().unwrap()).collect();
    for (a, b) in t.iter().zip(Vec3::from(expected.translation).to_array()) {
        assert!((a - b as f64 * 1000.0).abs() < 0.01, "{t:?} vs {expected:?}");
    }
    let info = read_json(dir.join("train_pbr/000000/scene_gt_info.json"));
    let count = |g: usize| info["0"][g]["px_count_visib"].as_u64().unwrap();
    assert!(count(1) > 0 && count(2) > 0);
    assert_eq!(count(0), count(1) + count(2));
    let scene_dir = dir.join("train_pbr/000000");
    for g in 0..3 {
        assert_eq!(visible_mask(&scene_dir, 0, g).iter().filter(|&&m| m).count() as u64, count(g), "object {g}");
    }
    let models = read_json(dir.join("models/models_info.json"));
    assert_eq!(models["3"]["assembly"]["complete"], 3);
    assert_eq!(models["3"]["assembly"]["members"][1]["obj_id"], 2);
    assert!((models["3"]["assembly"]["members"][1]["t_p2m"][1].as_f64().unwrap() - 100.0).abs() < 1e-3);
    let (points, faces) = read_ply(&dir.join("models/obj_000003.ply"));
    assert_eq!((points.len(), faces.len()), (48, 24));
    let top = points.iter().map(|p| p.y).fold(f32::MIN, f32::max);
    assert!((top - 190.0).abs() < 1e-3 && (models["3"]["size_y"].as_f64().unwrap() - 200.0).abs() < 1e-3, "{top}");
}

#[test]
fn dressing_renders_and_hides_but_is_no_object() {
    let Some(ctx) = common::context() else { return };
    let tmp = ScratchDir::new("bop-dressing").unwrap();
    let dir = tmp.path();
    let mut scene = Scene::new();
    let pin_at = Affine3A::from_translation(Vec3::new(0.0, 0.1, 0.0));
    let cable_at = Affine3A::from_translation(Vec3::new(-0.15, 0.1, 0.06));
    let model = rrender_model::Model {
        pieces: vec![
            rrender_model::Piece::new(Mesh::cuboid(Vec3::new(0.3, 0.02, 0.3)), 0),
            rrender_model::Piece { local: pin_at, ..rrender_model::Piece::new(Mesh::cuboid(Vec3::new(0.04, 0.18, 0.04)), 0) },
            rrender_model::Piece {
                local: cable_at,
                dressing: true,
                ..rrender_model::Piece::new(Mesh::cuboid(Vec3::new(0.4, 0.03, 0.03)), 1)
            },
        ],
        materials: vec![Material::diffuse(Vec3::splat(0.5)), Material::diffuse(Vec3::new(0.8, 0.02, 0.02))],
        ..Default::default()
    };
    let id = scene.add_model(&model).unwrap();
    let instances = scene.instantiate(id, Affine3A::IDENTITY, 3, "dressed");
    assert_eq!(scene.instance(instances[2]).semantic, 0, "the cable is unclassified");
    assert_eq!(scene.instance(instances[1]).semantic, 3);
    scene.set_environment(Environment::Color(Vec3::splat(0.5)));
    let infos = bop::write_models(dir.join("models"), &scene, &[(3, scene.model_parts(id))]).unwrap();
    let (points, faces) = read_ply(&dir.join("models/obj_000003.ply"));
    assert_eq!((points.len(), faces.len()), (48, 24), "the plate and the pin, not the cable");
    assert!((infos[0].size.x - 300.0).abs() < 1e-3, "measured without the cable: {}", infos[0].size.x);

    let object = BopObject::object_instances(&scene, id, &instances);
    assert_eq!(object, instances[..2]);
    let objects = vec![
        BopObject { obj_id: 3, instances: object, ..Default::default() },
        BopObject { obj_id: 2, instances: vec![instances[1]], frame: pin_at, part_of: Some((0, 1)), ..Default::default() },
    ];
    let camera = Camera::look_at(Vec3::new(0.0, 0.15, 1.0), Vec3::new(0.0, 0.08, 0.0), Vec3::Y, 0.6, 160, 120);
    let mut renderer = Renderer::new(&ctx);
    let mut s = BopScene::create(dir.join("train_pbr"), 0).unwrap();
    let frame = s.add_image(&mut renderer, &mut scene, &camera, &RenderSettings::final_quality().spp(4), &objects).unwrap();
    s.finish().unwrap();
    let left = camera.project(Vec3::new(-0.32, 0.1, 0.06)).unwrap();
    let px = left.y as usize * 160 + left.x as usize;
    let c = frame.color[px];
    assert!(c[0] > 2.0 * c[1] && c[0] > 2.0 * c[2], "red cable: {c:?}");
    let front = camera.world_to_camera_cv().transform_point3(Vec3::new(-0.32, 0.1, 0.075)).z;
    assert!((frame.depth[px] - front).abs() < 0.01, "depth {} vs {front}", frame.depth[px]);
    let scene_dir = dir.join("train_pbr/000000");
    for g in 0..2 {
        assert!(!full_mask(&scene_dir, 0, g)[px], "object {g}'s full mask holds the cable");
    }
    let info = read_json(scene_dir.join("scene_gt_info.json"));
    let pin = &info["0"][1];
    let (all, visib) = (pin["px_count_all"].as_u64().unwrap(), pin["px_count_visib"].as_u64().unwrap());
    assert!(all > 200 && visib < all * 9 / 10 && visib > all / 4, "pin: {visib} of {all} visible");
}

fn read_ply(path: &std::path::Path) -> (Vec<Vec3>, Vec<[u32; 3]>) {
    let bytes = std::fs::read(path).unwrap();
    let end = bytes.windows(11).position(|w| w == b"end_header\n").unwrap() + 11;
    let header = std::str::from_utf8(&bytes[..end]).unwrap();
    assert!(header.starts_with("ply\nformat binary_little_endian 1.0\n"), "{header}");
    let count = |e: &str| header.lines().find_map(|l| l.strip_prefix(&format!("element {e} "))).unwrap().parse::<usize>().unwrap();
    let (nv, nf) = (count("vertex"), count("face"));
    let stride = if header.contains("texture_u") { 32 } else { 27 };
    let f = |b: &[u8], i: usize| f32::from_le_bytes(b[4 * i..4 * i + 4].try_into().unwrap());
    let body = &bytes[end..];
    let vertices = (0..nv).map(|k| &body[k * stride..]).map(|b| Vec3::new(f(b, 0), f(b, 1), f(b, 2))).collect();
    let faces = (0..nf)
        .map(|k| &body[nv * stride + 13 * k..])
        .map(|b| {
            assert_eq!(b[0], 3);
            std::array::from_fn(|i| u32::from_le_bytes(b[1 + 4 * i..5 + 4 * i].try_into().unwrap()))
        })
        .collect();
    assert_eq!(body.len(), nv * stride + 13 * nf);
    (vertices, faces)
}

fn rendered_alone(renderer: &mut Renderer, scene: &mut Scene, camera: &Camera, instances: &[InstanceId]) -> Vec<bool> {
    let original: Vec<bool> = scene.instances().iter().map(|i| i.visible).collect();
    for k in 0..original.len() {
        let id = InstanceId(k as u32);
        scene.instance_mut(id).visible = instances.contains(&id);
    }
    let frame = renderer.render(scene, camera, &RenderSettings::ground_truth().outputs(Outputs::IDS)).unwrap();
    for (k, &v) in original.iter().enumerate() {
        scene.instance_mut(InstanceId(k as u32)).visible = v;
    }
    let labels: Vec<u32> = instances.iter().map(|&i| scene.instance(i).label).collect();
    frame.instance_id.iter().map(|id| labels.contains(id)).collect()
}

#[test]
fn amodal_masks_match_rendering_each_object_alone() {
    let contexts: Vec<Context> = match common::hardware_and_software() {
        Some((hw, sw)) => vec![hw, sw],
        None => common::context().into_iter().collect(),
    };
    let mut scene = Scene::new();
    let gray = scene.add_material(Material::diffuse(Vec3::splat(0.5)));
    let glass = scene.add_material(Material::glass(1.5));
    let mut hole = Vec::new();
    for y in 0..32i32 {
        for x in 0..32i32 {
            hole.extend([200, 200, 200, if (x - 16).pow(2) + (y - 16).pow(2) < 100 { 0 } else { 255 }]);
        }
    }
    let tex = scene.add_texture(Texture::from_rgba8(32, 32, hole).unwrap()).unwrap();
    let perforated = Material::default().base_texture(tex).uv_scale(glam::Vec2::splat(6.0));
    let cutout = scene.add_material(Material { alpha_mode: AlphaMode::Mask(0.5), ..perforated });
    let cube = |s: f32, scene: &mut Scene| scene.add_mesh(Mesh::cuboid(Vec3::splat(s))).unwrap();
    let (small, big, tiny) = (cube(0.2, &mut scene), cube(0.3, &mut scene), cube(0.08, &mut scene));
    let sphere = |r: f32, scene: &mut Scene| scene.add_mesh(Mesh::uv_sphere(r, 48, 24)).unwrap();
    let (dot, shell_mesh, ball_mesh) = (sphere(0.04, &mut scene), sphere(0.15, &mut scene), sphere(0.08, &mut scene));
    let plane = scene.add_mesh(Mesh::plane(0.25, 1.0)).unwrap();
    let turned =
        |angle: f32, at: Vec3| Affine3A::from_rotation_translation(Quat::from_euler(glam::EulerRot::YXZ, angle, 0.3 * angle, 0.0), at);
    let front = scene.add_instance(small, gray, turned(0.3, Vec3::new(0.0, 0.0, 0.3)));
    let back = scene.add_instance(big, gray, turned(0.7, Vec3::new(-0.1, 0.05, -0.3)));
    let hidden = scene.add_instance(dot, gray, Affine3A::IDENTITY);
    let shell = scene.add_instance(shell_mesh, gray, Affine3A::from_translation(Vec3::new(0.3, 0.1, -0.1)));
    let nested = scene.add_instance(tiny, gray, turned(1.0, Vec3::new(0.3, 0.1, -0.1)));
    let facing = Quat::from_rotation_x(std::f32::consts::FRAC_PI_2);
    let cut = scene.add_instance(plane, cutout, Affine3A::from_rotation_translation(facing, Vec3::new(-0.2, -0.15, 0.35)));
    let lens = scene.add_instance(ball_mesh, glass, Affine3A::from_translation(Vec3::new(0.2, -0.18, 0.25)));
    scene.add_instance(big, gray, Affine3A::from_translation(Vec3::new(-0.45, -0.1, 0.6)));
    let plate = scene.add_instance(big, gray, turned(-0.4, Vec3::new(-0.25, 0.25, -0.5)));
    let pin = scene.add_instance(tiny, gray, turned(0.2, Vec3::new(-0.1, 0.25, -0.35)));
    scene.set_environment(Environment::Color(Vec3::splat(0.5)));
    let groups = vec![
        vec![front],
        vec![back],
        vec![hidden],
        vec![shell],
        vec![nested],
        vec![cut],
        vec![lens],
        vec![plate, pin],
        vec![plate],
        vec![pin],
    ];

    let camera = Camera::look_at(Vec3::new(0.05, 0.1, 1.5), Vec3::ZERO, Vec3::Y, 0.6, 200, 150);
    let cameras = [
        camera,
        camera.with_distortion(Distortion::BrownConrady { k1: -0.25, k2: 0.08, p1: 0.002, p2: -0.001, k3: 0.0 }),
        camera.with_depth_of_field(0.02, 1.4),
    ];
    for ctx in &contexts {
        let mut renderer = Renderer::new(ctx);
        for camera in &cameras {
            let masks = renderer.instance_masks(&scene, camera, &groups).unwrap();
            for (g, instances) in groups.iter().enumerate() {
                let alone = rendered_alone(&mut renderer, &mut scene, camera, instances);
                let differ = masks[g].iter().zip(&alone).filter(|(a, b)| a != b).count();
                assert_eq!(differ, 0, "group {g}: {differ} pixels differ (hardware ray tracing: {})", ctx.hardware_ray_tracing());
            }
        }
        let frame = renderer.render(&scene, &camera, &RenderSettings::ground_truth()).unwrap();
        let masks = renderer.instance_masks(&scene, &camera, &groups).unwrap();
        for g in [2, 4] {
            let label = scene.instance(groups[g][0]).label;
            assert!(masks[g].iter().filter(|&&m| m).count() > 50 && !frame.instance_id.contains(&label), "group {g}");
        }
        assert!(masks[7].iter().zip(&masks[9]).filter(|(_, p)| **p).all(|(a, _)| *a));
    }

    let tmp = ScratchDir::new("bop-amodal").unwrap();
    let mut renderer = Renderer::new(&contexts[0]);
    scene.instance_mut(pin).visible = false;
    let objects: Vec<BopObject> = groups
        .iter()
        .enumerate()
        .map(|(g, instances)| BopObject { obj_id: g as u32 + 1, instances: instances.clone(), ..Default::default() })
        .collect();
    let mut s = BopScene::create(tmp.path(), 0).unwrap();
    s.add_image(&mut renderer, &mut scene, &camera, &RenderSettings::ground_truth(), &objects).unwrap();
    s.finish().unwrap();
    let kept: Vec<&Vec<InstanceId>> = groups.iter().filter(|g| **g != [pin]).collect();
    let scene_dir = tmp.path().join("000000");
    assert_eq!(read_json(scene_dir.join("scene_mask.json"))["0"].as_array().unwrap().len(), kept.len());
    for (g, instances) in kept.iter().enumerate() {
        let alone = rendered_alone(&mut renderer, &mut scene, &camera, instances);
        assert_eq!(full_mask(&scene_dir, 0, g), alone, "object {g}");
    }
    assert!(!scene.instance(pin).visible);
}

#[test]
fn many_overlapping_objects_take_several_mask_passes() {
    let Some(ctx) = common::context() else { return };
    let mut scene = Scene::new();
    let gray = scene.add_material(Material::diffuse(Vec3::splat(0.5)));
    let cube = scene.add_mesh(Mesh::cuboid(Vec3::splat(0.03))).unwrap();
    let mut groups = Vec::new();
    let mut rows = Vec::new();
    for y in 0..30 {
        let mut row = Vec::new();
        for x in 0..40 {
            let at = Vec3::new(x as f32 * 0.025 - 0.5, y as f32 * 0.025 - 0.37, ((x * 7 + y * 3) % 5) as f32 * 0.01);
            let i = scene.add_instance(cube, gray, Affine3A::from_rotation_translation(Quat::from_rotation_y(x as f32 * 0.3), at));
            groups.push(vec![i]);
            row.push(i);
        }
        rows.push(row);
    }
    groups.extend(rows);
    let camera = Camera::look_at(Vec3::new(0.0, 0.0, 1.5), Vec3::ZERO, Vec3::Y, 0.8, 160, 120);
    let mut renderer = Renderer::new(&ctx);
    let masks = renderer.instance_masks(&scene, &camera, &groups).unwrap();
    for (g, group) in groups.iter().enumerate() {
        assert_eq!(masks[g], renderer.instance_masks(&scene, &camera, std::slice::from_ref(group)).unwrap()[0], "group {g}");
    }
    assert!(masks.iter().all(|m| m.contains(&true)));
}

#[test]
fn rle_is_coco_compressed_and_round_trips() {
    assert_eq!(bop::rle(&[false; 4], 2, 2), "4");
    assert_eq!(bop::rle(&[true; 4], 2, 2), "04");
    assert_eq!(bop::rle(&[false, true, true, true], 2, 2), "13");
    let mut rng = rrender_model::Rng::new(5);
    for (w, h) in [(1, 1), (7, 3), (64, 48), (200, 150)] {
        let mut mask = vec![false; (w * h) as usize];
        let mut set = false;
        for m in &mut mask {
            if rng.chance(if set { 0.3 } else { 0.02 }) {
                set = !set;
            }
            *m = set;
        }
        assert_eq!(bop::decode_rle(&bop::rle(&mask, w, h), w, h), mask, "{w}×{h}");
    }
    let (w, h) = (40u32, 30u32);
    for (x0, y0, x1, y1) in [(10, 5, 20, 12), (30, 20, 39, 29), (0, 0, 0, 0)] {
        let mask: Vec<bool> = (0..w * h).map(|i| (x0..=x1).contains(&(i % w)) && (y0..=y1).contains(&(i / w))).collect();
        assert_eq!(bop::decode_rle(&bop::rle(&mask, w, h), w, h), mask, "box {x0},{y0} to {x1},{y1}");
    }
}

#[test]
fn completed_models_are_the_models_written_whole() {
    let tmp = ScratchDir::new("bop-complete").unwrap();
    let (full, compact) = (tmp.path().join("full"), tmp.path().join("compact"));
    let mut scene = Scene::new();
    let mut next_id = 100_000;
    let mut rng = rrender_model::Rng::new(3);
    let models: Vec<_> = (0..6).flat_map(|_| rrender_scenes::stages::industrial::assembly_group(&mut next_id, &mut rng)).collect();
    let models: Vec<_> = models.iter().map(|m| m.add_to(&mut scene).unwrap()).collect();
    let parts: Vec<(u32, &[ModelPart])> = models.iter().map(|m| (m.obj_id, scene.model_parts(m.model))).collect();
    let held = |m: &rrender_scenes::random_scene::SceneModel| m.links.is_some() || m.assembly.is_some();
    assert!(models.iter().any(|m| m.assembly.is_some() && m.links.is_some()), "an articulated assembly");
    assert!(
        models.iter().filter_map(|m| m.assembly.as_ref()).flat_map(|a| &a.members).any(|m| !m.joints.is_empty()),
        "a member with joints"
    );

    for (dir, compact) in [(&full, false), (&compact, true)] {
        let (rigid, rest): (Vec<_>, Vec<_>) = models.iter().zip(&parts).partition(|(m, _)| !compact || !held(m));
        let rigid: Vec<(u32, &[ModelPart])> = rigid.into_iter().map(|(_, p)| *p).collect();
        let rest: Vec<(u32, &[ModelPart])> = rest.into_iter().map(|(_, p)| *p).collect();
        let mut infos = bop::write_models(dir, &scene, &rigid).unwrap();
        infos.extend(bop::measure_models(&scene, &rest).unwrap());
        for (info, (m, (_, p))) in infos.iter_mut().zip(
            models
                .iter()
                .zip(&parts)
                .filter(|(m, _)| !compact || !held(m))
                .chain(models.iter().zip(&parts).filter(|(m, _)| compact && held(m))),
        ) {
            assert_eq!(info.obj_id, m.obj_id);
            if let Some(links) = &m.links {
                if compact && m.assembly.is_some() {
                    bop::write_urdf(dir, m.obj_id, &links.articulation).unwrap();
                } else {
                    bop::write_articulation(dir, m.obj_id, &scene, p, links).unwrap();
                }
                info.links = Some(links.articulation.clone());
            }
            info.assembly = m.assembly.as_ref().map(|a| (**a).clone());
        }
        bop::write_models_info(dir, &infos).unwrap();
    }
    let completed = bop::complete_models(&compact).unwrap();
    assert_eq!(completed.models, models.iter().filter(|m| held(m)).count());
    assert!(completed.links > 0);
    assert_eq!(bop::complete_models(&compact).unwrap(), bop::Completed::default(), "nothing left to write");

    let mut files: Vec<std::path::PathBuf> = Vec::new();
    for entry in std::fs::read_dir(&full).unwrap() {
        let path = entry.unwrap().path();
        if path.is_dir() {
            files.extend(std::fs::read_dir(&path).unwrap().map(|e| e.unwrap().path()));
        } else if path.extension().is_some_and(|e| e == "ply") {
            files.push(path);
        }
    }
    assert!(files.len() > models.len());
    for path in files {
        let other = compact.join(path.strip_prefix(&full).unwrap());
        let (a, b) = (ply_summary(&path), ply_summary(&other));
        assert_eq!((a.0, a.1), (b.0, b.1), "{}: vertex and triangle counts", path.display());
        assert!(
            a.2.abs_diff_eq(b.2, 1e-3) && a.3.abs_diff_eq(b.3, 1e-3),
            "{}: bounds {:?} vs {:?}",
            path.display(),
            (a.2, a.3),
            (b.2, b.3)
        );
        assert!(a.4.abs_diff_eq(b.4, 1e-3 * a.0 as f64), "{}: vertex sum {} vs {}", path.display(), a.4, b.4);
        assert!(a.5.abs_diff_eq(b.5, 1e-3 * a.0 as f64), "{}: normal sum {} vs {}", path.display(), a.5, b.5);
        assert_eq!(a.6, b.6, "{}: colors", path.display());
    }
}

fn ply_summary(path: &std::path::Path) -> (usize, usize, Vec3, Vec3, glam::DVec3, glam::DVec3, std::collections::BTreeMap<[u8; 3], usize>) {
    let bytes = std::fs::read(path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    let end = bytes.windows(11).position(|w| w == b"end_header\n").unwrap() + 11;
    let header = std::str::from_utf8(&bytes[..end]).unwrap();
    assert!(header.contains("property uchar blue"), "{}", path.display());
    let count = |e: &str| header.lines().find_map(|l| l.strip_prefix(&format!("element {e} "))).unwrap().parse::<usize>().unwrap();
    let (nv, nf) = (count("vertex"), count("face"));
    let f = |b: &[u8], i: usize| f32::from_le_bytes(b[4 * i..4 * i + 4].try_into().unwrap());
    let (mut lo, mut hi, mut sum, mut normals) = (Vec3::INFINITY, Vec3::NEG_INFINITY, glam::DVec3::ZERO, glam::DVec3::ZERO);
    let mut colors = std::collections::BTreeMap::new();
    for v in bytes[end..end + 27 * nv].as_chunks::<27>().0 {
        let p = Vec3::new(f(v, 0), f(v, 1), f(v, 2));
        (lo, hi, sum, normals) = (lo.min(p), hi.max(p), sum + p.as_dvec3(), normals + Vec3::new(f(v, 3), f(v, 4), f(v, 5)).as_dvec3());
        *colors.entry([v[24], v[25], v[26]]).or_insert(0) += 1;
    }
    (nv, nf, lo, hi, sum, normals, colors)
}

fn ply_colors(path: &std::path::Path) -> Vec<[u8; 3]> {
    let bytes = std::fs::read(path).unwrap();
    let end = bytes.windows(11).position(|w| w == b"end_header\n").unwrap() + 11;
    let header = std::str::from_utf8(&bytes[..end]).unwrap();
    let nv: usize = header.lines().find_map(|l| l.strip_prefix("element vertex ")).unwrap().parse().unwrap();
    bytes[end..end + 27 * nv].as_chunks::<27>().0.iter().map(|v| [v[24], v[25], v[26]]).collect()
}

#[test]
fn model_files_carry_vertex_colors_and_bake_textures_they_cannot_hold() {
    let tmp = ScratchDir::new("bop-colors").unwrap();
    let dir = tmp.path();
    let mut scene = Scene::new();
    let red = glam::Vec4::new(1.0, 0.0, 0.0, 1.0);
    let colored = scene.add_mesh(Mesh::plane(0.1, 1.0).with_colors(vec![red, red, glam::Vec4::ONE, glam::Vec4::ONE])).unwrap();
    let half = scene.add_material(Material::diffuse(Vec3::splat(0.5)));
    let checker: Vec<u8> = (0..64u32).flat_map(|i| if (i % 8 + i / 8) % 2 == 0 { [255, 255, 255, 255] } else { [0, 0, 0, 255] }).collect();
    let checker = scene.add_texture(Texture::from_rgba8(8, 8, checker).unwrap()).unwrap();
    let blue = scene.add_texture(Texture::from_rgba8(1, 1, vec![0, 0, 255, 255]).unwrap()).unwrap();
    let tiled = scene.add_mesh(Mesh::plane(0.1, 8.0)).unwrap();
    let plain = scene.add_mesh(Mesh::plane(0.1, 1.0)).unwrap();
    let white = Material::diffuse(Vec3::ONE);
    let (checkered, blue) = (scene.add_material(white.clone().base_texture(checker)), scene.add_material(white.base_texture(blue)));
    let parts = [ModelPart::new(tiled, checkered), ModelPart::new(plain, blue)];
    bop::write_models(dir, &scene, &[(1, &[ModelPart::new(colored, half)]), (2, &parts)]).unwrap();

    let gray = rrender_model::color::linear_to_srgb8(Vec3::splat(0.5));
    let c = ply_colors(&dir.join("obj_000001.ply"));
    assert_eq!(c, vec![[gray[0], 0, 0], [gray[0], 0, 0], gray, gray]);
    assert!(!dir.join("obj_000002.png").exists(), "two textures: no texture file");
    let c = ply_colors(&dir.join("obj_000002.ply"));
    let mid = rrender_model::color::linear_to_srgb8(Vec3::splat(0.5));
    assert!(c[..4].iter().all(|v| v.iter().zip(mid).all(|(&a, b)| a.abs_diff(b) <= 2)), "{c:?}");
    assert_eq!(&c[4..], &[[0, 0, 255]; 4]);
}

#[test]
fn poses_are_those_of_the_model_root_for_plain_and_jointed_parts() {
    use rrender_model::articulation::{Articulation, Joint, Links};
    use rrender_model::{Model, Piece, Rng};
    use rrender_scenes::random_scene::{RandomScene, SceneModel};
    let Some(ctx) = common::context() else { return };
    let tmp = ScratchDir::new("bop-root-pose").unwrap();
    let mut scene = Scene::new();
    let mut lid = Mesh::cuboid(Vec3::new(0.2, 0.02, 0.2));
    for p in &mut lid.positions {
        p.y += 0.06;
    }
    let gray = vec![Material::diffuse(Vec3::splat(0.5))];
    let boxed = Model {
        pieces: vec![Piece::new(lid, 0), Piece::new(Mesh::cuboid(Vec3::new(0.2, 0.1, 0.2)), 0)],
        materials: gray.clone(),
        ..Default::default()
    };
    let block = Model { pieces: vec![Piece::new(Mesh::cuboid(Vec3::new(0.1, 0.05, 0.15)), 0)], materials: gray, ..Default::default() };
    let articulation = Articulation {
        links: vec!["body".into(), "lid".into()],
        joints: vec![Joint::revolute("hinge", 0, 1, Vec3::NEG_X, Vec3::new(0.0, 0.05, -0.1), 0.4..1.5)],
    };
    let links = std::sync::Arc::new(Links { articulation, of_part: vec![1, 0], of_hull: Vec::new() });
    let model = |obj_id: u32, model: &Model, links: Option<std::sync::Arc<Links>>, scene: &mut Scene| SceneModel {
        obj_id,
        name: format!("model {obj_id}"),
        model: scene.add_model(model).unwrap(),
        symmetry: rrender_model::Symmetry::none(),
        hulls: None,
        copies: 3,
        own_materials: true,
        outlets: Vec::new(),
        links,
        assembly: None,
        weight: 1.0,
        mount: None,
    };
    let models = vec![model(1, &block, None, &mut scene), model(2, &boxed, Some(links.clone()), &mut scene)];
    let mut table = RandomScene::with_models(&mut scene, models, tmp.path()).unwrap();
    (table.at_rest, table.sparse_probability) = (6..7, 0.0);
    table.composition = rrender_scenes::random_scene::Composition { single_model_probability: 0.0, models: 2..3 };
    table.randomize(&mut scene, &mut Rng::new(5)).unwrap();
    let objects = table.bop_objects(&scene);
    let center = table.support().center;
    let camera = Camera::look_at(center + Vec3::new(0.3, 0.9, 1.1), center, Vec3::Y, 0.7, 160, 120);
    let mut renderer = Renderer::new(&ctx);
    let mut s = BopScene::create(tmp.path().join("train_pbr"), 0).unwrap();
    s.add_image(&mut renderer, &mut scene, &camera, &RenderSettings::ground_truth(), &objects).unwrap();
    s.finish().unwrap();

    let gt = read_json(tmp.path().join("train_pbr/000000/scene_gt.json"));
    let gt = gt["0"].as_array().unwrap();
    assert_eq!(gt.len(), objects.len());
    let world_to_camera = camera.world_to_camera_cv();
    let (mut plain, mut jointed) = (0, 0);
    for (entry, o) in gt.iter().zip(&objects) {
        let written = pose(&entry["cam_R_m2c"], &entry["cam_t_m2c"]);
        if o.obj_id == 1 {
            plain += 1;
            assert_same_pose(written, world_to_camera * scene.instance(o.instances[0]).transform, "the block");
            continue;
        }
        jointed += 1;
        let [lid, body] = o.instances[..] else { panic!("the lid and the body") };
        let hinge = entry["joints"]["hinge"].as_f64().unwrap() as f32;
        assert!((0.39..1.51).contains(&hinge), "the lid is open: {hinge}");
        let opened = links.articulation.link_transforms(&[hinge]);
        assert_same_pose(written, world_to_camera * scene.instance(body).transform, "the box: its body is the root");
        let lid_pose = scene.instance(body).transform * opened[1];
        assert!(lid_pose.abs_diff_eq(scene.instance(lid).transform, 1e-4), "the lid sits where the joint value puts it");
        assert!(!scene.instance(lid).transform.abs_diff_eq(scene.instance(body).transform, 1e-2), "and that is not where the body is");
    }
    assert!(plain > 0 && jointed > 0, "{plain} blocks and {jointed} boxes at rest");
}

#[test]
fn objects_cut_by_the_frame_count_their_whole_silhouette() {
    let Some(ctx) = common::context() else { return };
    let tmp = ScratchDir::new("bop-cut").unwrap();
    let mut scene = Scene::new();
    let gray = scene.add_material(Material::diffuse(Vec3::splat(0.5)));
    let plate = scene.add_mesh(Mesh::cuboid(Vec3::new(0.3, 0.3, 0.002))).unwrap();
    let camera = Camera::look_at(Vec3::new(0.0, 0.0, 1.5), Vec3::ZERO, Vec3::Y, 0.6, 160, 120);
    let edge = 1.5 * (0.5 * 0.6f32).tan() * 160.0 / 120.0;
    let at = |x: f32, y: f32, z: f32| Affine3A::from_translation(Vec3::new(x, y, z));
    let inside = scene.add_instance(plate, gray, at(0.0, 0.0, 0.0));
    let cut = scene.add_instance(plate, gray, at(-edge, 0.25, 0.0));
    let beside = scene.add_instance(plate, gray, at(edge + 0.4, 0.0, 0.0));
    let covered = scene.add_instance(plate, gray, at(0.0, 0.0, -0.2));
    let far = scene.add_instance(plate, gray, at(2.0, -1.5, -6.0));
    scene.set_environment(Environment::Color(Vec3::splat(0.5)));
    let instances = [inside, cut, beside, covered, far];
    let objects: Vec<BopObject> =
        instances.iter().enumerate().map(|(k, &i)| BopObject { obj_id: k as u32 + 1, instances: vec![i], ..Default::default() }).collect();

    let mut renderer = Renderer::new(&ctx);
    let mut s = BopScene::create(tmp.path(), 0).unwrap();
    let scene_dir = tmp.path().join("000000");
    for images in 1..=2 {
        s.add_image(&mut renderer, &mut scene, &camera, &RenderSettings::ground_truth(), &objects).unwrap();
        for name in ["scene_camera", "scene_gt", "scene_gt_info", "scene_mask"] {
            let written = read_json(scene_dir.join(format!("{name}.json")));
            assert_eq!(written.as_object().unwrap().len(), images, "{name}.json holds every image written so far");
            assert!(!scene_dir.join(format!("{name}.partial")).exists());
        }
    }
    drop(s);

    let canvas = Camera { width: 480, height: 360, cx: camera.cx + 160.0, cy: camera.cy + 120.0, ..camera };
    let groups: Vec<Vec<InstanceId>> = instances.iter().map(|&i| vec![i]).collect();
    let silhouettes = renderer.instance_masks(&scene, &canvas, &groups).unwrap();
    let info = &read_json(scene_dir.join("scene_gt_info.json"))["1"];
    let count = |g: usize, name: &str| info[g][name].as_u64().unwrap() as usize;
    let boxed = |g: usize, name: &str| -> Vec<i64> { info[g][name].as_array().unwrap().iter().map(|v| v.as_i64().unwrap()).collect() };
    for (g, silhouette) in silhouettes.iter().enumerate() {
        let set: Vec<(i64, i64)> =
            (0..480 * 360).filter(|&px| silhouette[px]).map(|px| ((px % 480) as i64 - 160, (px / 480) as i64 - 120)).collect();
        assert_eq!(count(g, "px_count_all"), set.len(), "object {g}: the silhouette on a canvas of three frames each way");
        let fract = info[g]["visib_fract"].as_f64().unwrap();
        assert!((fract - count(g, "px_count_visib") as f64 / set.len() as f64).abs() < 1e-6, "object {g}: {fract}");
        if count(g, "px_count_visib") == 0 {
            assert_eq!((boxed(g, "bbox_obj"), boxed(g, "bbox_visib")), (vec![-1; 4], vec![-1; 4]), "object {g} is not seen");
            continue;
        }
        let (x0, x1) = (set.iter().map(|p| p.0).min().unwrap(), set.iter().map(|p| p.0).max().unwrap());
        let (y0, y1) = (set.iter().map(|p| p.1).min().unwrap(), set.iter().map(|p| p.1).max().unwrap());
        assert_eq!(boxed(g, "bbox_obj"), [x0, y0, x1 - x0, y1 - y0], "object {g}");
    }
    let fract = |g: usize| info[g]["visib_fract"].as_f64().unwrap();
    assert_eq!(fract(0), 1.0);
    assert!((0.47..0.53).contains(&fract(1)), "half of the plate on the frame's edge is seen: {}", fract(1));
    assert!(boxed(1, "bbox_obj")[0] < 0 && boxed(1, "bbox_visib")[0] == 0, "{:?}", boxed(1, "bbox_obj"));
    assert!(count(2, "px_count_all") > 500 && count(2, "px_count_visib") == 0, "beside the frame");
    assert!(count(3, "px_count_all") > 500 && count(3, "px_count_visib") == 0, "behind the first plate");

    let depth = image::open(scene_dir.join("depth/000001.png")).unwrap().into_luma16();
    let (far_seen, far_mask) = (visible_mask(&scene_dir, 1, 4), full_mask(&scene_dir, 1, 4));
    assert!(
        count(4, "px_count_visib") > 10 && far_seen.iter().zip(depth.as_raw()).all(|(&seen, &d)| !seen || d == 0),
        "7.5 m does not fit 16 bits"
    );
    assert_eq!(count(4, "px_count_valid"), 0);
    assert_eq!(count(4, "px_count_all"), far_mask.iter().filter(|&&m| m).count());
    assert_eq!(count(0, "px_count_valid"), count(0, "px_count_all"));
    let nearest = depth.as_raw()[60 * 160 + 80];
    assert!((14989..=14991).contains(&nearest), "the first plate's face is 1.499 m away: {nearest}");
}

#[test]
fn a_model_keeps_its_texture_only_when_the_file_can_say_all_of_it() {
    let tmp = ScratchDir::new("bop-textures").unwrap();
    let dir = tmp.path();
    let mut scene = Scene::new();
    let texels: Vec<u8> = (0..4u32).flat_map(|i| if i == 0 { [255, 255, 255, 255] } else { [255, 0, 0, 255] }).collect();
    let spots = scene.add_texture(Texture::from_rgba8(2, 2, texels).unwrap()).unwrap();
    let plane = scene.add_mesh(Mesh::plane(0.1, 1.0)).unwrap();
    let white = Material::diffuse(Vec3::ONE).base_texture(spots);
    let plain = scene.add_material(white.clone());
    let tiled = scene.add_material(white.clone().uv_scale(glam::Vec2::splat(2.0)));
    let tinted = scene.add_material(Material::diffuse(Vec3::new(0.0, 1.0, 1.0)).base_texture(spots));
    let models = [(1, [ModelPart::new(plane, plain)]), (2, [ModelPart::new(plane, tiled)]), (3, [ModelPart::new(plane, tinted)])];
    let models: Vec<(u32, &[ModelPart])> = models.iter().map(|(id, parts)| (*id, &parts[..])).collect();
    bop::write_models(dir, &scene, &models).unwrap();
    let header = |id: u32| {
        let bytes = std::fs::read(dir.join(format!("obj_{id:06}.ply"))).unwrap();
        let end = bytes.windows(11).position(|w| w == b"end_header\n").unwrap();
        String::from_utf8(bytes[..end].to_vec()).unwrap()
    };
    assert!(header(1).contains("comment TextureFile obj_000001.png") && header(1).contains("texture_u"));
    assert_eq!(image::open(dir.join("obj_000001.png")).unwrap().into_rgb8().get_pixel(1, 0).0, [255, 0, 0]);
    assert!(!dir.join("obj_000002.png").exists() && header(2).contains("property uchar red"), "a tiled texture is baked into the vertices");
    let tint = image::open(dir.join("obj_000003.png")).unwrap().into_rgb8();
    assert_eq!((tint.get_pixel(0, 0).0, tint.get_pixel(1, 1).0), ([0, 255, 255], [0, 0, 0]), "the base color is in the texture file");
}

#[test]
fn completing_takes_the_colors_of_textured_members_from_their_textures() {
    let tmp = ScratchDir::new("bop-textured-member").unwrap();
    let dir = tmp.path();
    let mut scene = Scene::new();
    let red = scene.add_texture(Texture::from_rgba8(1, 1, vec![255, 0, 0, 255]).unwrap()).unwrap();
    let plane = scene.add_mesh(Mesh::plane(0.1, 1.0)).unwrap();
    let textured = scene.add_material(Material::diffuse(Vec3::ONE).base_texture(red));
    let blue = scene.add_material(Material::diffuse(Vec3::new(0.0, 0.0, 1.0)));
    let raised = Affine3A::from_translation(Vec3::new(0.0, 0.05, 0.0));
    let (label, base) = (ModelPart::new(plane, textured), ModelPart::new(plane, blue));
    let mut infos = bop::write_models(dir, &scene, &[(1, &[label]), (2, &[base])]).unwrap();
    assert!(dir.join("obj_000001.png").exists());
    infos.extend(bop::measure_models(&scene, &[(3, &[base, ModelPart { local: raised, ..label }])]).unwrap());
    let member = |index: u32, obj_id: u32, at: Affine3A| bop::AssemblyMember {
        index,
        obj_id,
        link: 0,
        at,
        parts: vec![index as usize],
        joints: Vec::new(),
    };
    infos[2].assembly =
        Some(bop::Assembly { kind: "labelled".into(), complete: 3, members: vec![member(0, 2, Affine3A::IDENTITY), member(1, 1, raised)] });
    infos[2].symmetry = rrender_model::Symmetry::revolution_flip(Vec3::Y, Vec3::X);
    bop::write_models_info(dir, &infos).unwrap();

    assert_eq!(bop::complete_models(dir).unwrap(), bop::Completed { models: 1, links: 0 });
    assert_eq!(ply_colors(&dir.join("obj_000003.ply")), [[0, 0, 255]; 4].into_iter().chain([[255, 0, 0]; 4]).collect::<Vec<_>>());
    let (points, _) = read_ply(&dir.join("obj_000003.ply"));
    assert!(points[4..].iter().all(|p| (p.y - 50.0).abs() < 1e-3), "the label lies 50 mm up: {points:?}");

    let info = &read_json(dir.join("models_info.json"))["3"];
    let placed = pose(&info["assembly"]["members"][1]["R_p2m"], &info["assembly"]["members"][1]["t_p2m"]);
    assert_same_pose(placed, raised, "the label in the assembly");
    assert_eq!(numbers(&info["symmetries_continuous"][0]["axis"]), [0.0, 1.0, 0.0]);
    assert_eq!(numbers(&info["symmetries_continuous"][0]["offset"]), [0.0, 0.0, 0.0]);
    let flip = numbers(&info["symmetries_discrete"][0]);
    assert_eq!(flip.len(), 16);
    let expected = [1.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, 1.0];
    assert!(flip.iter().zip(expected).all(|(a, b)| (a - b).abs() < 1e-6), "half a turn about X, row by row: {flip:?}");
}
