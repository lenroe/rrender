mod common;

use rrender::{RenderSettings, Renderer};

#[cfg(feature = "oidn")]
fn rmse(a: &rrender::Frame, b: &rrender::Frame) -> f64 {
    let (a, b) = (a.color_rgba8(1.0), b.color_rgba8(1.0));
    let sum: f64 = a
        .as_chunks::<4>()
        .0
        .iter()
        .zip(b.as_chunks::<4>().0)
        .flat_map(|(x, y)| (0..3).map(move |c| (x[c] as f64 - y[c] as f64).powi(2)))
        .sum();
    (sum / (a.len() / 4 * 3) as f64).sqrt()
}

#[cfg(feature = "oidn")]
#[test]
fn oidn_reduces_error_and_keeps_other_outputs() {
    let Some(ctx) = common::context() else { return };
    let (scene, camera) = rrender::demo::sphere_test(160, 90);
    let mut r = Renderer::new(&ctx);
    let reference = r.render(&scene, &camera, &RenderSettings::final_quality().spp(1024)).unwrap();
    let settings = RenderSettings::final_quality().spp(4);
    let noisy = r.render(&scene, &camera, &settings).unwrap();
    let denoised = r.render(&scene, &camera, &RenderSettings { denoise: true, ..settings }).unwrap();
    let (e_noisy, e_denoised) = (rmse(&noisy, &reference), rmse(&denoised, &reference));
    assert!(e_denoised < 0.6 * e_noisy, "noisy {e_noisy:.4} denoised {e_denoised:.4}");
    assert!(denoised.color.iter().zip(&noisy.color).all(|(a, b)| a[3] == b[3]));
    assert_eq!(denoised.depth, noisy.depth);
}

#[cfg(not(feature = "oidn"))]
#[test]
fn denoise_without_feature_is_a_clear_error() {
    let Some(ctx) = common::context() else { return };
    let (scene, camera) = rrender::demo::sphere_test(32, 32);
    let settings = RenderSettings { denoise: true, ..RenderSettings::preview().spp(1) };
    let mut r = Renderer::new(&ctx);
    let err = r.render(&scene, &camera, &settings).unwrap_err();
    assert!(matches!(err, rrender::Error::Denoise(_)), "{err}");
    assert_eq!(r.samples(), 0, "the error comes before any sample is traced");
    let gt = RenderSettings { denoise: true, ..RenderSettings::ground_truth() }.outputs(rrender::Outputs::DEPTH);
    assert!(Renderer::new(&ctx).render(&scene, &camera, &gt).is_ok());
}

#[cfg(feature = "oidn")]
#[test]
fn denoising_on_another_thread_matches_the_render_setting() {
    let Some(ctx) = common::context() else { return };
    let (scene, camera) = rrender::demo::sphere_test(96, 64);
    let mut r = Renderer::new(&ctx);
    let settings = RenderSettings::final_quality().spp(8).outputs(rrender::Outputs::COLOR);
    let inline = r.render(&scene, &camera, &RenderSettings { denoise: true, ..settings.clone() }).unwrap();

    let noisy = r.render(&scene, &camera, &settings).unwrap();
    let input = r.read_for_denoising().unwrap();
    assert_eq!(input.frame().color, noisy.color);
    let threaded = std::thread::spawn(move || rrender::Denoiser::new()?.denoise(input)).join().unwrap().unwrap();
    assert_eq!(threaded.color, inline.color);
}
