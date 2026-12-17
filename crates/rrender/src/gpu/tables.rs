use glam::Vec3;
use std::f32::consts::TAU;

pub(super) fn fresnel_dielectric(cos_i: f32, eta: f32) -> f32 {
    let sin2_t = (1.0 - cos_i * cos_i) / (eta * eta);
    if sin2_t >= 1.0 {
        return 1.0;
    }
    let cos_t = (1.0 - sin2_t).sqrt();
    let rs = (cos_i - eta * cos_t) / (cos_i + eta * cos_t);
    let rp = (eta * cos_i - cos_t) / (eta * cos_i + cos_t);
    0.5 * (rs * rs + rp * rp)
}

pub(crate) const GGX_TABLE: usize = 32;
pub(crate) const GGX_TABLE_MAX_ALPHA: f32 = 3.2;

fn table_alpha(row: usize) -> f32 {
    let y = row as f32 / (GGX_TABLE - 1) as f32 * (GGX_TABLE_MAX_ALPHA / (1.0 + GGX_TABLE_MAX_ALPHA));
    y / (1.0 - y)
}

pub(super) fn ggx_lambda(w: Vec3, a: f32) -> f32 {
    let z2 = (w.z * w.z).max(1e-12);
    0.5 * ((1.0 + a * a * (w.x * w.x + w.y * w.y) / z2).sqrt() - 1.0)
}

// Dupuy & Benyoub 2023, as in the shader.
pub(super) fn ggx_sample_vndf(wo: Vec3, a: f32, u: (f32, f32)) -> Vec3 {
    let wi = Vec3::new(wo.x * a, wo.y * a, wo.z).normalize();
    let phi = TAU * u.0;
    let z = (1.0 - u.1) * (1.0 + wi.z) - wi.z;
    let st = (1.0 - z * z).clamp(0.0, 1.0).sqrt();
    let h = Vec3::new(st * phi.cos(), st * phi.sin(), z) + wi;
    Vec3::new(h.x * a, h.y * a, h.z.max(1e-6)).normalize()
}

pub(crate) fn ggx_albedo_table() -> Vec<f32> {
    const S: usize = 32;
    let n = GGX_TABLE;
    let mut table = vec![1.0; n * n];
    for ai in 1..n {
        let a = table_alpha(ai).max(1e-3);
        for mi in 0..n {
            let mu = (mi as f32 / (n - 1) as f32).max(1e-3);
            let wo = Vec3::new((1.0 - mu * mu).max(0.0).sqrt(), 0.0, mu);
            let g1 = 1.0 / (1.0 + ggx_lambda(wo, a));
            let mut sum = 0.0;
            for i in 0..S * S {
                let u = (((i % S) as f32 + 0.5) / S as f32, ((i / S) as f32 + 0.5) / S as f32);
                let h = ggx_sample_vndf(wo, a, u);
                let wi = 2.0 * wo.dot(h) * h - wo;
                if wi.z > 0.0 {
                    sum += (1.0 / (1.0 + ggx_lambda(wo, a) + ggx_lambda(wi, a))) / g1;
                }
            }
            table[ai * n + mi] = sum / (S * S) as f32;
        }
    }
    table
}

pub(super) fn diffuse_scale(ior: f32) -> f32 {
    const N: usize = 512;
    let fdr_int: f32 = (0..N)
        .map(|i| {
            let mu = (i as f32 + 0.5) / N as f32;
            2.0 * fresnel_dielectric(mu, 1.0 / ior) * mu / N as f32
        })
        .sum();
    1.0 / (ior * ior * (1.0 - fdr_int))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ggx_albedo_is_one_when_smooth_and_drops_with_roughness() {
        let t = ggx_albedo_table();
        let n = GGX_TABLE;
        let at = |a: usize, m: usize| t[a * n + m];
        assert!((at(0, n - 1) - 1.0).abs() < 1e-6);
        assert!((at(3, n - 1) - 1.0).abs() < 0.01, "nearly smooth reflects everything: {}", at(3, n - 1));
        let lookup = |alpha: f32| {
            let y = alpha / (1.0 + alpha) * ((1.0 + GGX_TABLE_MAX_ALPHA) / GGX_TABLE_MAX_ALPHA) * (n - 1) as f32;
            at(y as usize, n - 1) * (1.0 - y.fract()) + at(y as usize + 1, n - 1) * y.fract()
        };
        assert!((lookup(0.36) - 0.825).abs() < 0.015, "{}", lookup(0.36));
        assert!((lookup(0.64) - 0.555).abs() < 0.015, "{}", lookup(0.64));
        for a in 1..n {
            assert!(at(a, n - 1) <= at(a - 1, n - 1) + 1e-3, "monotonic in roughness");
        }
    }

    #[test]
    fn coated_diffuse_is_lambertian_without_coating_and_conserves_energy() {
        assert!((diffuse_scale(1.0001) - 1.0).abs() < 1e-3);
        let fdr_int = 1.0 - 1.0 / (1.5f32 * 1.5 * diffuse_scale(1.5));
        assert!((fdr_int - 0.60).abs() < 0.01, "{fdr_int}");
        for ior in [1.2f32, 1.5, 2.0, 2.5] {
            let transmitted_out: f32 = (0..512)
                .map(|i| {
                    let mu = (i as f32 + 0.5) / 512.0;
                    (1.0 - fresnel_dielectric(mu, ior)) * 2.0 * mu / 512.0
                })
                .sum();
            for cos_i in [1.0f32, 0.5, 0.1] {
                let f = fresnel_dielectric(cos_i, ior);
                let albedo = f + (1.0 - f) * diffuse_scale(ior) * transmitted_out;
                assert!(albedo <= 1.0 + 1e-3, "ior {ior} cos {cos_i}: {albedo}");
                assert!(albedo > 0.9, "ior {ior} cos {cos_i}: {albedo}");
            }
        }
    }
}
