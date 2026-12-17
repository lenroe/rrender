use glam::Vec2;

pub fn segment(p: Vec2, a: Vec2, b: Vec2) -> f32 {
    let ab = b - a;
    let t = if ab.length_squared() > 0.0 { ((p - a).dot(ab) / ab.length_squared()).clamp(0.0, 1.0) } else { 0.0 };
    p.distance(a + ab * t)
}

pub fn capsule(p: Vec2, a: Vec2, b: Vec2, r: f32) -> f32 {
    segment(p, a, b) - r
}

pub fn round_box(p: Vec2, c: Vec2, half: Vec2, r: f32) -> f32 {
    let q = (p - c).abs() - half + Vec2::splat(r);
    q.max(Vec2::ZERO).length() + q.x.max(q.y).min(0.0) - r
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn distances_have_the_right_sign() {
        let (a, b) = (Vec2::ZERO, Vec2::new(1.0, 0.0));
        assert_eq!(segment(Vec2::new(0.5, 2.0), a, b), 2.0);
        assert_eq!(segment(Vec2::new(-3.0, 0.0), a, a), 3.0);
        assert!(capsule(Vec2::new(0.5, 0.1), a, b, 0.2) < 0.0);
        assert!(round_box(Vec2::new(0.9, 0.9), Vec2::ZERO, Vec2::ONE, 0.5) > 0.0);
        assert!(round_box(Vec2::new(0.9, 0.0), Vec2::ZERO, Vec2::ONE, 0.5) < 0.0);
    }
}
