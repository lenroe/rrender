use glam::{Vec2, Vec3};

use crate::mesh::Shape;
use crate::sdf::Sdf2;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RoundRect {
    pub center: Vec2,
    pub half: Vec2,
    pub radii: [f32; 4],
}

impl RoundRect {
    pub fn new(center: Vec2, size: Vec2, radius: f32) -> Self {
        let half = 0.5 * size;
        Self { center, half, radii: [radius.clamp(0.0, half.min_element()); 4] }
    }

    pub fn point(center: Vec2) -> Self {
        Self { center, half: Vec2::ZERO, radii: [0.0; 4] }
    }

    pub fn corner(mut self, i: usize, radius: f32) -> Self {
        self.radii[i] = radius.clamp(0.0, self.half.min_element());
        self
    }

    pub fn inset(self, u: f32) -> Self {
        let half = (self.half - Vec2::splat(u)).max(Vec2::splat(1e-6));
        let radii = self.radii.map(|r| if r > 0.0 { (r - u).clamp(0.0, half.min_element()) } else { 0.0 });
        Self { center: self.center, half, radii }
    }

    pub fn size(&self) -> Vec2 {
        2.0 * self.half
    }

    pub fn min(&self) -> Vec2 {
        self.center - self.half
    }

    pub fn max(&self) -> Vec2 {
        self.center + self.half
    }

    pub fn end_edges(arc: u32) -> [usize; 2] {
        let k = arc as usize + 1;
        [4 * k - 1, 2 * k - 1]
    }

    pub fn points(&self, arc: u32) -> Vec<Vec2> {
        let signs = [Vec2::new(1.0, 1.0), Vec2::new(-1.0, 1.0), Vec2::new(-1.0, -1.0), Vec2::new(1.0, -1.0)];
        let mut out = Vec::with_capacity(4 * (arc as usize + 1));
        for (i, s) in signs.iter().enumerate() {
            let r = self.radii[i];
            let c = self.center + *s * (self.half - Vec2::splat(r));
            for k in 0..=arc {
                let a = std::f32::consts::FRAC_PI_2 * (i as f32 + k as f32 / arc.max(1) as f32);
                out.push(c + Vec2::from_angle(a) * r);
            }
        }
        out
    }
}

pub fn loft(loops: &[(RoundRect, f32)], arc: u32) -> Shape {
    loft_open(loops, arc, |_, _| false)
}

pub fn loft_open(loops: &[(RoundRect, f32)], arc: u32, skip: impl Fn(usize, usize) -> bool) -> Shape {
    let mut s = Shape::new();
    let rows: Vec<Vec<u32>> = loops
        .iter()
        .map(|(r, y)| {
            r.points(arc)
                .into_iter()
                .map(|p| {
                    let v = Vec3::new(p.x, *y, p.y);
                    s.vertex(v, Vec2::new(v.x + v.y, v.z + v.y))
                })
                .collect()
        })
        .collect();
    for (strip, pair) in rows.windows(2).enumerate() {
        let (a, b) = (&pair[0], &pair[1]);
        let n = a.len();
        for i in 0..n {
            if skip(strip, i) {
                continue;
            }
            let j = (i + 1) % n;
            s.quad(a[i], b[i], b[j], a[j]);
        }
    }
    s
}

pub fn offset_profile(profile: &[Vec2], t: f32) -> Vec<Vec2> {
    let n = profile.len();
    let normal = |i: usize| {
        let d = (profile[i + 1] - profile[i]).normalize_or_zero();
        Vec2::new(d.y, -d.x)
    };
    let segments: Vec<Vec2> = (0..n - 1).map(normal).collect();
    (0..n)
        .map(|i| {
            let a = segments[i.saturating_sub(1).min(n - 2)];
            let b = segments[i.min(n - 2)];
            let m = (a + b).normalize_or(a);
            profile[i] + m * (t / m.dot(a).max(0.35))
        })
        .collect()
}

pub fn fillets(points: &[Vec2], radii: &[f32], steps: u32) -> Vec<Vec2> {
    let n = points.len();
    let mut out = Vec::with_capacity(n * (steps as usize + 1));
    for i in 0..n {
        let r = radii.get(i).copied().unwrap_or(0.0);
        if i == 0 || i == n - 1 || r <= 0.0 {
            out.push(points[i]);
            continue;
        }
        let (p, a, b) = (points[i], (points[i - 1] - points[i]).normalize_or_zero(), (points[i + 1] - points[i]).normalize_or_zero());
        let half = 0.5 * a.dot(b).clamp(-1.0, 1.0).acos();
        if half < 1e-3 || half > std::f32::consts::FRAC_PI_2 - 1e-3 {
            out.push(p);
            continue;
        }
        let limit = 0.5 * p.distance(points[i - 1]).min(p.distance(points[i + 1]));
        let along = (r / half.tan()).min(limit);
        let (s, e) = (p + a * along, p + b * along);
        for k in 0..=steps {
            let t = k as f32 / steps as f32;
            out.push(s.lerp(p, t).lerp(p.lerp(e, t), t));
        }
    }
    out
}

pub fn fillets_closed(points: &[Vec2], radii: &[f32], steps: u32) -> Vec<Vec2> {
    let n = points.len();
    let wrapped: Vec<Vec2> = std::iter::once(points[n - 1]).chain(points.iter().copied()).chain(std::iter::once(points[0])).collect();
    let r: Vec<f32> = std::iter::once(0.0).chain(radii.iter().copied()).chain(std::iter::once(0.0)).collect();
    let out = fillets(&wrapped, &r, steps);
    out[1..out.len() - 1].to_vec()
}

type Crossing = (usize, usize, usize);

pub fn contour(shape: &Sdf2, step: f32) -> Vec<Vec2> {
    let (lo, hi) = shape.bounds();
    let lo = lo - Vec2::splat(2.0 * step);
    let (nx, ny) = (((hi.x - lo.x) / step) as usize + 4, ((hi.y - lo.y) / step) as usize + 4);
    let at = |i: usize, j: usize| lo + Vec2::new(i as f32, j as f32) * step;
    let values: Vec<f32> = (0..=ny).flat_map(|j| (0..=nx).map(move |i| (i, j))).map(|(i, j)| shape.eval(at(i, j))).collect();
    let v = |i: usize, j: usize| values[j * (nx + 1) + i];
    let point = |(i, j, d): (usize, usize, usize)| {
        let (a, b) = if d == 0 { ((i, j), (i + 1, j)) } else { ((i, j), (i, j + 1)) };
        let (va, vb) = (v(a.0, a.1), v(b.0, b.1));
        at(a.0, a.1).lerp(at(b.0, b.1), (va / (va - vb)).clamp(0.0, 1.0))
    };
    let mut links: std::collections::BTreeMap<Crossing, Vec<Crossing>> = std::collections::BTreeMap::new();
    for j in 0..ny {
        for i in 0..nx {
            let inside = [v(i, j) < 0.0, v(i + 1, j) < 0.0, v(i + 1, j + 1) < 0.0, v(i, j + 1) < 0.0];
            let edges = [(i, j, 0), (i + 1, j, 1), (i, j + 1, 0), (i, j, 1)];
            let crossed: Vec<usize> = (0..4).filter(|&k| inside[k] != inside[(k + 1) % 4]).collect();
            let mut pairs = Vec::new();
            if crossed.len() == 2 {
                pairs.push((crossed[0], crossed[1]));
            } else if crossed.len() == 4 {
                let middle = 0.25 * (v(i, j) + v(i + 1, j) + v(i + 1, j + 1) + v(i, j + 1)) < 0.0;
                for k in (0..4).filter(|&k| inside[k] != middle) {
                    pairs.push(((k + 3) % 4, k));
                }
            }
            for (a, b) in pairs {
                links.entry(edges[a]).or_default().push(edges[b]);
                links.entry(edges[b]).or_default().push(edges[a]);
            }
        }
    }
    let mut best: Vec<Vec2> = Vec::new();
    let mut seen = std::collections::BTreeSet::new();
    for &start in links.keys() {
        if seen.contains(&start) {
            continue;
        }
        let mut lp = Vec::new();
        let (mut prev, mut e) = (start, start);
        while seen.insert(e) {
            lp.push(point(e));
            let Some(n) = links[&e].iter().copied().find(|&n| n != prev && !seen.contains(&n)) else { break };
            (prev, e) = (e, n);
        }
        if lp.len() > best.len() {
            best = lp;
        }
    }
    let n = best.len();
    if n < 8 {
        return best;
    }
    let far = (0..n).max_by(|&a, &b| best[a].distance_squared(best[0]).total_cmp(&best[b].distance_squared(best[0]))).unwrap_or(n / 2);
    let mut keep = vec![false; n];
    keep[0] = true;
    keep[far] = true;
    let mut spans = vec![(0, far), (far, n)];
    while let Some((a, b)) = spans.pop() {
        let (p, q) = (best[a], best[b % n]);
        let line = (q - p).normalize_or_zero();
        let off = |k: usize| if line == Vec2::ZERO { best[k].distance(p) } else { line.perp_dot(best[k] - p).abs() };
        if let Some(k) = (a + 1..b).max_by(|&i, &j| off(i).total_cmp(&off(j)))
            && off(k) > 0.1 * step
        {
            keep[k] = true;
            spans.extend([(a, k), (k, b)]);
        }
    }
    let mut out: Vec<Vec2> = (0..n).filter(|&k| keep[k]).map(|k| best[k]).collect();
    if crate::mesh::area2(&out) < 0.0 {
        out.reverse();
    }
    out
}

pub fn block(min: Vec2, max: Vec2, y0: f32, y1: f32) -> Shape {
    crate::mesh::cuboid(Vec3::new(min.x, y0, min.y), Vec3::new(max.x, y1, max.y))
}

pub fn shelves(sizes: &[Vec2], width: f32, gap: f32) -> (Vec<Vec2>, Vec2) {
    let mut order: Vec<usize> = (0..sizes.len()).collect();
    order.sort_by(|&a, &b| sizes[b].y.total_cmp(&sizes[a].y).then(sizes[b].x.total_cmp(&sizes[a].x)));
    let mut centers = vec![Vec2::ZERO; sizes.len()];
    let mut rows: Vec<(Vec<usize>, f32, f32)> = Vec::new();
    for i in order {
        let s = sizes[i];
        match rows.last_mut() {
            Some((items, used, _)) if *used + s.x + gap <= width => {
                items.push(i);
                *used += s.x + gap;
            }
            _ => rows.push((vec![i], gap + s.x + gap, s.y)),
        }
    }
    let mut z = gap;
    let mut wide: f32 = 0.0;
    for (items, used, tall) in &rows {
        let mut x = gap + 0.5 * (width - used).max(0.0);
        for &i in items {
            centers[i] = Vec2::new(x + 0.5 * sizes[i].x, z + 0.5 * tall);
            x += sizes[i].x + gap;
        }
        wide = wide.max(*used);
        z += tall + gap;
    }
    (centers, Vec2::new(wide.max(width), z))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_lofted_box_faces_out() {
        let r = RoundRect::new(Vec2::ZERO, Vec2::new(0.02, 0.01), 0.002);
        let s = loft(&[(RoundRect::point(Vec2::ZERO), 0.0), (r, 0.0), (r, 0.005), (RoundRect::point(Vec2::ZERO), 0.005)], 4);
        let volume = s.signed_volume();
        let area = 0.02 * 0.01 - (4.0 - std::f32::consts::PI) * 0.002 * 0.002;
        assert!((volume - area * 0.005).abs() < 0.02 * area * 0.005, "{volume}");
        let slab = crate::mesh::plate_xz(&r.points(4), &[], 0.0, 0.005, 0.0);
        assert!((slab.signed_volume() - area * 0.005).abs() < 0.02 * area * 0.005, "{}", slab.signed_volume());
    }

    #[test]
    fn profiles_offset_to_the_material_side() {
        let p = [Vec2::new(-0.002, 0.0), Vec2::new(0.0, 0.0), Vec2::new(0.0, -0.003), Vec2::new(0.004, -0.003)];
        let o = offset_profile(&p, 0.0005);
        assert!((o[0] - Vec2::new(-0.002, -0.0005)).length() < 1e-6, "{o:?}");
        assert!((o[1] - Vec2::new(-0.0005, -0.0005)).length() < 1e-6, "{o:?}");
        assert!((o[2] - Vec2::new(-0.0005, -0.0035)).length() < 1e-6, "{o:?}");
        assert!((o[3] - Vec2::new(0.004, -0.0035)).length() < 1e-6, "{o:?}");
    }
}
