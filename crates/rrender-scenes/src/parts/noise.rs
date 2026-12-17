use glam::Vec2;

pub fn noise2(p: Vec2, seed: u32) -> f32 {
    let i = p.floor();
    let f = p - i;
    let u = f * f * (Vec2::splat(3.0) - 2.0 * f);
    let h = |x: f32, y: f32| hash(x as i32, y as i32, seed);
    let (a, b, c, d) = (h(i.x, i.y), h(i.x + 1.0, i.y), h(i.x, i.y + 1.0), h(i.x + 1.0, i.y + 1.0));
    let ab = a + (b - a) * u.x;
    let cd = c + (d - c) * u.x;
    ab + (cd - ab) * u.y
}

pub fn fbm2(p: Vec2, octaves: u32, seed: u32) -> f32 {
    let (mut sum, mut amp, mut norm, mut q) = (0.0, 0.5, 0.0, p);
    for o in 0..octaves.max(1) {
        sum += amp * noise2(q, seed.wrapping_add(o * 1013));
        norm += amp;
        amp *= 0.5;
        q = q * 2.03 + Vec2::splat(17.7);
    }
    sum / norm
}

pub fn hash(x: i32, y: i32, seed: u32) -> f32 {
    let mut h = (x as u32).wrapping_mul(0x8da6_b343) ^ (y as u32).wrapping_mul(0xd816_3841) ^ seed.wrapping_mul(0xcb1a_b31f);
    h ^= h >> 15;
    h = h.wrapping_mul(0x2c1b_3c6d);
    h ^= h >> 12;
    h = h.wrapping_mul(0x297a_2d39);
    h ^= h >> 15;
    (h >> 8) as f32 / (1u32 << 24) as f32
}

pub fn pnoise(p: Vec2, period: [i32; 2], seed: u32) -> f32 {
    let i = p.floor();
    let f = p - i;
    let u = f * f * (Vec2::splat(3.0) - 2.0 * f);
    let (ix, iy) = (i.x as i32, i.y as i32);
    let h = |dx: i32, dy: i32| hash((ix + dx).rem_euclid(period[0].max(1)), (iy + dy).rem_euclid(period[1].max(1)), seed);
    let (a, b, c, d) = (h(0, 0), h(1, 0), h(0, 1), h(1, 1));
    let ab = a + (b - a) * u.x;
    let cd = c + (d - c) * u.x;
    ab + (cd - ab) * u.y
}

pub fn pfbm(uv: Vec2, freq: [i32; 2], octaves: u32, seed: u32) -> f32 {
    let (mut sum, mut amp, mut norm) = (0.0, 0.5, 0.0);
    for o in 0..octaves.max(1) {
        let per = [freq[0].max(1) << o, freq[1].max(1) << o];
        sum += amp * pnoise(uv * Vec2::new(per[0] as f32, per[1] as f32), per, seed.wrapping_add(o * 1013));
        norm += amp;
        amp *= 0.5;
    }
    sum / norm
}

pub fn smooth(e0: f32, e1: f32, x: f32) -> f32 {
    let t = ((x - e0) / (e1 - e0)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

pub fn pfbm_cells(p: Vec2, period: [i32; 2], octaves: u32, seed: u32) -> f32 {
    let (mut sum, mut amp, mut norm, mut q) = (0.0, 0.5, 0.0, p);
    for o in 0..octaves.max(1) {
        sum += amp * pnoise(q, [period[0] << o, period[1] << o], seed.wrapping_add(o * 1013));
        norm += amp;
        amp *= 0.5;
        q *= 2.0;
    }
    sum / norm
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fractal_noise_tiles_and_stays_in_range() {
        for k in 0..200 {
            let v = k as f32 / 200.0;
            let (a, b) = (pfbm(Vec2::new(0.0, v), [4, 6], 4, 3), pfbm(Vec2::new(1.0, v), [4, 6], 4, 3));
            assert!((a - b).abs() < 1e-4, "not seamless at v = {v}: {a} {b}");
            assert!((0.0..=1.0).contains(&a));
        }
    }

    #[test]
    fn fractal_noise_in_cells_matches_unit_square_noise() {
        for k in 0..200 {
            let uv = Vec2::new(k as f32 / 200.0, (k * 7 % 200) as f32 / 200.0);
            assert_eq!(pfbm(uv, [4, 6], 4, 3), pfbm_cells(uv * Vec2::new(4.0, 6.0), [4, 6], 4, 3));
        }
    }

    #[test]
    fn noise_stays_in_range() {
        for i in 0..1000 {
            let p = Vec2::new(i as f32 * 0.37, i as f32 * 0.11);
            let v = fbm2(p, 5, 3);
            assert!((0.0..=1.0).contains(&v) && (0.0..=1.0).contains(&noise2(p, 1)));
        }
    }
}
