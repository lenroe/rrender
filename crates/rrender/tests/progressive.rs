mod common;

use rrender::{Outputs, RenderSettings, Renderer};

#[test]
fn passes_in_parts_match_whole_passes() {
    let Some(ctx) = common::context() else { return };
    let (scene, camera) = rrender::demo::sphere_test(64, 48);
    let settings = |spp| RenderSettings { samples_per_pass: 1, ..RenderSettings::final_quality().spp(spp) }.outputs(Outputs::COLOR);
    let whole = |spp| Renderer::new(&ctx).render(&scene, &camera, &settings(spp)).unwrap().color;
    let (one, two, three) = (whole(1), whole(2), whole(3));

    let mut r = Renderer::new(&ctx);
    r.prepare(&scene, &camera, &settings(3));
    r.set_rows_per_step(Some(13));
    for _ in 0..2 {
        assert!(r.step());
        assert_eq!(r.samples(), 0);
    }
    assert!(r.step());
    assert_eq!(r.samples(), 1);
    assert_eq!(r.read_frame().unwrap().color, one);

    r.step();
    let mixed = r.read_frame().unwrap().color;
    let split = 16 * 64;
    assert_eq!(mixed[..split], two[..split]);
    assert_eq!(mixed[split..], one[split..]);

    while r.step() {}
    assert_eq!(r.samples(), 3);
    assert_eq!(r.read_frame().unwrap().color, three);
}
