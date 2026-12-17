use glam::Quat;
use std::f32::consts::TAU;
use std::ops::Range;

#[derive(Clone, Debug)]
pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Self {
        Self(seed)
    }

    pub fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }

    pub fn f32(&mut self) -> f32 {
        (self.next_u64() >> 40) as f32 / (1u64 << 24) as f32
    }

    pub fn range(&mut self, range: &Range<f32>) -> f32 {
        range.start + (range.end - range.start) * self.f32()
    }

    pub fn log_range(&mut self, range: &Range<f32>) -> f32 {
        let (lo, hi) = (range.start.max(1e-12), range.end.max(1e-12));
        (lo.ln() + self.f32() * (hi / lo).ln()).exp()
    }

    pub fn below(&mut self, n: usize) -> usize {
        (((self.next_u64() >> 32) * n as u64) >> 32) as usize
    }

    pub fn count(&mut self, range: &Range<u32>) -> u32 {
        range.start + self.below(range.end.saturating_sub(range.start).max(1) as usize) as u32
    }

    pub fn chance(&mut self, p: f32) -> bool {
        self.f32() < p
    }

    pub fn choose<'a, T>(&mut self, items: &'a [T]) -> &'a T {
        &items[self.below(items.len())]
    }

    pub fn shuffle<T>(&mut self, items: &mut [T]) {
        for i in (1..items.len()).rev() {
            items.swap(i, self.below(i + 1));
        }
    }

    pub fn normal(&mut self) -> f32 {
        let u1 = (self.f32() + 1.0 / (1u64 << 25) as f32).min(1.0);
        (-2.0 * u1.ln()).sqrt() * (TAU * self.f32()).cos()
    }

    pub fn weighted<T: Copy>(&mut self, items: &[(T, f32)]) -> T {
        items[self.pick_weighted(items.iter().map(|i| i.1))].0
    }

    pub fn weighted_index(&mut self, weights: &[f32]) -> usize {
        self.pick_weighted(weights.iter().copied())
    }

    fn pick_weighted(&mut self, weights: impl ExactSizeIterator<Item = f32> + Clone) -> usize {
        let last = weights.len() - 1;
        let total: f32 = weights.clone().sum();
        let mut pick = self.f32() * total;
        for (i, w) in weights.enumerate() {
            pick -= w;
            if pick < 0.0 {
                return i;
            }
        }
        last
    }

    pub fn rotation(&mut self) -> Quat {
        let (u1, u2, u3) = (self.f32(), self.f32() * TAU, self.f32() * TAU);
        let (a, b) = ((1.0 - u1).sqrt(), u1.sqrt());
        Quat::from_xyzw(a * u2.sin(), a * u2.cos(), b * u3.sin(), b * u3.cos())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rng_is_deterministic_and_in_range() {
        let (mut a, mut b) = (Rng::new(5), Rng::new(5));
        for _ in 0..1000 {
            let x = a.f32();
            assert_eq!(x, b.f32());
            assert!((0.0..1.0).contains(&x));
            assert!(a.below(7) < 7 && b.below(7) < 7);
            assert!((3..5).contains(&a.count(&(3..5))) && b.count(&(3..5)) < 5);
        }
        let mean = (0..20000).map(|_| a.normal()).sum::<f32>() / 20000.0;
        assert!(mean.abs() < 0.03);
        let mut v: Vec<u32> = (0..50).collect();
        a.shuffle(&mut v);
        assert_ne!(v, (0..50).collect::<Vec<_>>());
        v.sort_unstable();
        assert_eq!(v, (0..50).collect::<Vec<_>>(), "a permutation");
    }

    #[test]
    fn weighted_draws_follow_the_weights() {
        let mut rng = Rng::new(9);
        let mut counts = [0u32; 3];
        for _ in 0..30_000 {
            counts[rng.weighted_index(&[1.0, 2.0, 0.0])] += 1;
        }
        assert_eq!(counts[2], 0);
        assert!((counts[1] as f32 / counts[0] as f32 - 2.0).abs() < 0.1, "{counts:?}");
        let mut a = Rng::new(4);
        let mut b = Rng::new(4);
        for _ in 0..100 {
            assert_eq!(a.weighted(&[('a', 3.0), ('b', 1.0)]) == 'a', b.weighted_index(&[3.0, 1.0]) == 0, "same draw");
        }
        assert_eq!(Rng::new(1).weighted(&[(7, 0.0)]), 7);
    }
}
