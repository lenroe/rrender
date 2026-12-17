mod common;

use glam::Vec3;
use rrender::Renderer;
use rrender_model::Material;

#[test]
fn energy_is_conserved_with_multiscatter_compensation() {
    let Some(ctx) = common::context() else { return };
    let mut r = Renderer::new(&ctx);
    for roughness in [0.2f32, 0.5, 0.8, 1.0] {
        let metal = common::furnace(&mut r, Material::metal(Vec3::ONE, roughness), true);
        let plastic = common::furnace(&mut r, Material::plastic(Vec3::ONE, roughness), true);
        assert!((0.97..=1.02).contains(&metal), "metal roughness {roughness}: {metal}");
        assert!((0.97..=1.02).contains(&plastic), "plastic roughness {roughness}: {plastic}");
    }
    let single = common::furnace(&mut r, Material::metal(Vec3::ONE, 0.8), false);
    assert!((single - 0.556).abs() < 0.02, "{single}");
}
