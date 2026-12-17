mod common;

use glam::{Affine3A, Vec3};
use rrender::{InstanceId, Outputs, RenderSettings, Renderer};

#[test]
fn subsets_of_outputs_match_full_readback() {
    let Some(ctx) = common::context() else { return };
    let (scene, camera) = rrender::demo::sphere_test(96, 64);
    let mut r = Renderer::new(&ctx);
    let settings = RenderSettings::final_quality().spp(2).bounces(2);
    let full = r.render(&scene, &camera, &settings).unwrap();
    assert_eq!(full.color.len(), 96 * 64);

    let depth_only = r.render(&scene, &camera, &settings.clone().outputs(Outputs::DEPTH)).unwrap();
    assert_eq!(depth_only.depth, full.depth);
    assert!(depth_only.color.is_empty() && depth_only.normal.is_empty() && depth_only.instance_id.is_empty());
    assert!(depth_only.save_png("unused.png").is_err());

    let mixed = r.render(&scene, &camera, &settings.clone().outputs(Outputs::COLOR | Outputs::IDS)).unwrap();
    assert_eq!(mixed.color, full.color, "same seed must give identical color");
    assert_eq!(mixed.instance_id, full.instance_id);
    assert_eq!(mixed.semantic_id, full.semantic_id);
    assert!(mixed.depth.is_empty());

    let gt = r.render(&scene, &camera, &RenderSettings::ground_truth()).unwrap();
    assert!(gt.color.is_empty());
    assert_eq!(gt.depth, full.depth);
    assert_eq!(gt.normal, full.normal);
    assert_eq!(gt.albedo, full.albedo);
    assert_eq!(gt.distance, full.distance);
}

#[test]
fn pipelined_frames_match_sequential_frames_in_order() {
    let Some(ctx) = common::context() else { return };
    let (mut scene, camera) = rrender::demo::sphere_test(64, 48);
    let settings = RenderSettings::ground_truth().outputs(Outputs::DEPTH | Outputs::IDS);
    let place = |scene: &mut rrender::Scene, i: u32| {
        scene.instance_mut(InstanceId(1)).transform = Affine3A::from_translation(Vec3::new(i as f32 * 0.3 - 2.0, 1.0, 0.0));
    };

    let mut seq = Renderer::new(&ctx);
    let expected: Vec<_> = (0..7)
        .map(|i| {
            place(&mut scene, i);
            seq.render(&scene, &camera, &settings).unwrap()
        })
        .collect();

    let mut pipe = Renderer::new(&ctx);
    pipe.set_max_in_flight(3);
    let mut got = Vec::new();
    for i in 0..7 {
        place(&mut scene, i);
        got.extend(pipe.submit(&scene, &camera, &settings).unwrap());
    }
    got.extend(pipe.flush().unwrap());

    assert_eq!(got.len(), 7);
    for (i, (g, e)) in got.iter().zip(&expected).enumerate() {
        assert_eq!(g.index, i as u64);
        assert_eq!(g.depth, e.depth, "frame {i} depth differs");
        assert_eq!(g.instance_id, e.instance_id, "frame {i} ids differ");
    }
    assert_ne!(got[0].depth, got[6].depth);
}

#[test]
fn reading_right_after_a_change_returns_the_new_view_and_any_set_of_outputs() {
    let Some(ctx) = common::context() else { return };
    let (scene, camera) = rrender::demo::sphere_test(64, 48);
    let mut moved = camera;
    moved.set_look_at(Vec3::new(4.0, 3.0, 8.0), Vec3::new(0.0, 0.8, 0.0), Vec3::Y);
    let ground_truth = RenderSettings::ground_truth();
    let expected = Renderer::new(&ctx).render(&scene, &moved, &ground_truth).unwrap();

    let mut r = Renderer::new(&ctx);
    let before = r.render(&scene, &camera, &ground_truth.clone().outputs(Outputs::DEPTH)).unwrap();
    assert_ne!(before.depth, expected.depth);
    r.prepare(&scene, &moved, &ground_truth);
    assert_eq!(r.read_outputs(Outputs::DEPTH).unwrap().depth, expected.depth);
    let all = r.read_frame().unwrap();
    assert_eq!(all.normal, expected.normal);
    assert_eq!(all.instance_id, expected.instance_id);
    assert_eq!(all.color.len(), 64 * 48);
}
