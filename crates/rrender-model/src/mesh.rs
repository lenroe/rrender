use glam::{Affine3A, Vec2, Vec3, Vec4};
use std::f32::consts::{PI, TAU};

use crate::Aabb;

#[derive(Clone, Debug, Default)]
pub struct Mesh {
    pub positions: Vec<Vec3>,
    pub normals: Vec<Vec3>,
    pub uvs: Vec<Vec2>,
    pub colors: Vec<Vec4>,
    pub indices: Vec<u32>,
}

impl Mesh {
    pub fn new(positions: Vec<Vec3>, indices: Vec<u32>) -> Self {
        let mut m = Self { positions, indices, ..Default::default() };
        m.compute_normals();
        m
    }

    #[must_use]
    pub fn with_normals(mut self, normals: Vec<Vec3>) -> Self {
        self.normals = normals;
        self
    }

    #[must_use]
    pub fn with_uvs(mut self, uvs: Vec<Vec2>) -> Self {
        self.uvs = uvs;
        self
    }

    #[must_use]
    pub fn with_colors(mut self, colors: Vec<Vec4>) -> Self {
        self.colors = colors;
        self
    }

    pub fn triangle_count(&self) -> usize {
        self.indices.len() / 3
    }

    pub fn compute_normals(&mut self) {
        let mut n = vec![Vec3::ZERO; self.positions.len()];
        for t in self.indices.as_chunks::<3>().0 {
            let [a, b, c] = [t[0], t[1], t[2]].map(|i| self.positions[i as usize]);
            let face_n = (b - a).cross(c - a);
            for &i in t {
                n[i as usize] += face_n;
            }
        }
        self.normals = n.into_iter().map(|v| v.normalize_or(Vec3::Y)).collect();
    }

    pub fn append(&mut self, other: &Mesh) {
        self.append_transformed(other, Affine3A::IDENTITY);
    }

    pub fn append_transformed(&mut self, other: &Mesh, t: Affine3A) {
        if self.normals.len() != self.positions.len() {
            self.compute_normals();
        }
        self.uvs.resize(self.positions.len(), Vec2::ZERO);
        let n = other.positions.len();
        let colored = other.colors.len() == n && n > 0;
        if colored || !self.colors.is_empty() {
            self.colors.resize(self.positions.len(), Vec4::ONE);
        }
        let base = self.positions.len() as u32;
        let computed;
        let normals = if other.normals.len() == n {
            &other.normals
        } else {
            computed = Mesh::new(other.positions.clone(), other.indices.clone()).normals;
            &computed
        };
        if t == Affine3A::IDENTITY {
            self.positions.extend_from_slice(&other.positions);
            self.normals.extend_from_slice(normals);
        } else {
            let normal_matrix = t.matrix3.inverse().transpose();
            self.positions.extend(other.positions.iter().map(|&p| t.transform_point3(p)));
            self.normals.extend(normals.iter().map(|&v| (normal_matrix * v).normalize_or(Vec3::Y)));
        }
        if other.uvs.len() == n {
            self.uvs.extend_from_slice(&other.uvs);
        } else {
            self.uvs.extend(std::iter::repeat_n(Vec2::ZERO, n));
        }
        if colored {
            self.colors.extend_from_slice(&other.colors);
        } else if !self.colors.is_empty() {
            self.colors.extend(std::iter::repeat_n(Vec4::ONE, n));
        }
        let flip = t.matrix3.determinant() < 0.0;
        for tri in other.indices.as_chunks::<3>().0 {
            let tri = if flip { [tri[0], tri[2], tri[1]] } else { *tri };
            self.indices.extend(tri.map(|i| base + i));
        }
    }

    #[must_use]
    pub fn transformed(&self, t: Affine3A) -> Mesh {
        let mut m = Mesh::default();
        m.append_transformed(self, t);
        m
    }

    pub fn bounds(&self) -> Aabb {
        Aabb::from_points(&self.positions)
    }

    pub fn placed_bounds(&self, own: Aabb, at: Affine3A) -> Aabb {
        let m = at.matrix3;
        let axis_aligned = [m.x_axis, m.y_axis, m.z_axis].iter().all(|c| c.to_array().iter().filter(|v| **v != 0.0).count() <= 1);
        if axis_aligned { own.transform(&at) } else { self.positions.iter().fold(Aabb::EMPTY, |b, &p| b.grow(at.transform_point3(p))) }
    }

    pub fn validate(&mut self) -> crate::Result<()> {
        let invalid = |msg: String| Err(crate::Error::InvalidInput(msg));
        if !self.indices.len().is_multiple_of(3) {
            return invalid(format!("mesh index count {} is not a multiple of 3", self.indices.len()));
        }
        let n = self.positions.len();
        if let Some(&i) = self.indices.iter().find(|&&i| i as usize >= n) {
            return invalid(format!("mesh index {i} out of range for {n} vertices"));
        }
        if self.positions.iter().any(|p| !p.is_finite()) {
            return invalid("mesh has non-finite vertex positions".into());
        }
        if self.normals.len() != n {
            self.compute_normals();
        }
        if self.uvs.len() != n {
            self.uvs = vec![Vec2::ZERO; n];
        }
        if self.colors.len() != n {
            self.colors.clear();
        }
        Ok(())
    }

    pub fn uv_sphere(radius: f32, segments: u32, rings: u32) -> Self {
        let (segments, rings) = (segments.max(3), rings.max(2));
        let mut m = Self::default();
        for r in 0..=rings {
            let v = r as f32 / rings as f32;
            let theta = v * PI;
            for s in 0..=segments {
                let u = s as f32 / segments as f32;
                let phi = u * TAU;
                let n = Vec3::new(theta.sin() * phi.cos(), theta.cos(), -theta.sin() * phi.sin());
                m.positions.push(n * radius);
                m.normals.push(n);
                m.uvs.push(Vec2::new(u, v));
            }
        }
        let row = segments + 1;
        for r in 0..rings {
            for s in 0..segments {
                let (a, b) = (r * row + s, (r + 1) * row + s);
                if r != 0 {
                    m.indices.extend([a, b, a + 1]);
                }
                if r != rings - 1 {
                    m.indices.extend([a + 1, b, b + 1]);
                }
            }
        }
        m
    }

    pub fn plane(size: f32, uv_scale: f32) -> Self {
        let h = size * 0.5;
        Self {
            positions: vec![Vec3::new(-h, 0.0, -h), Vec3::new(-h, 0.0, h), Vec3::new(h, 0.0, h), Vec3::new(h, 0.0, -h)],
            normals: vec![Vec3::Y; 4],
            uvs: [[0.0, 0.0], [0.0, 1.0], [1.0, 1.0], [1.0, 0.0]].map(|p| Vec2::from(p) * uv_scale).to_vec(),
            colors: Vec::new(),
            indices: vec![0, 1, 2, 0, 2, 3],
        }
    }

    pub fn cylinder(radius: f32, height: f32, segments: u32) -> Self {
        let n = segments.max(3);
        let h = height * 0.5;
        let mut m = Self::default();
        let ring = |i: u32| {
            let a = TAU * i as f32 / n as f32;
            Vec3::new(a.cos(), 0.0, -a.sin())
        };
        for i in 0..=n {
            let d = ring(i);
            for (y, v) in [(-h, 1.0), (h, 0.0)] {
                m.positions.push(d * radius + Vec3::Y * y);
                m.normals.push(d);
                m.uvs.push(Vec2::new(i as f32 / n as f32, v));
            }
        }
        for i in 0..n {
            let (a, b) = (2 * i, 2 * i + 2);
            m.indices.extend([a, b, b + 1, a, b + 1, a + 1]);
        }
        for (y, normal) in [(h, Vec3::Y), (-h, Vec3::NEG_Y)] {
            let center = m.positions.len() as u32;
            m.positions.push(Vec3::Y * y);
            m.normals.push(normal);
            m.uvs.push(Vec2::splat(0.5));
            for i in 0..n {
                let d = ring(i);
                m.positions.push(d * radius + Vec3::Y * y);
                m.normals.push(normal);
                m.uvs.push(Vec2::new(0.5 + 0.5 * d.x, 0.5 + 0.5 * d.z));
            }
            for i in 0..n {
                let (a, b) = (center + 1 + i, center + 1 + (i + 1) % n);
                m.indices.extend(if normal.y > 0.0 { [center, a, b] } else { [center, b, a] });
            }
        }
        m
    }

    pub fn cuboid(size: Vec3) -> Self {
        let h = size * 0.5;
        let mut m = Self::default();
        for (n, u, v) in [
            (Vec3::X, Vec3::NEG_Z, Vec3::Y),
            (Vec3::NEG_X, Vec3::Z, Vec3::Y),
            (Vec3::Y, Vec3::X, Vec3::NEG_Z),
            (Vec3::NEG_Y, Vec3::X, Vec3::Z),
            (Vec3::Z, Vec3::X, Vec3::Y),
            (Vec3::NEG_Z, Vec3::NEG_X, Vec3::Y),
        ] {
            let base = m.positions.len() as u32;
            for (du, dv) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
                m.positions.push((n + u * du + v * dv) * h);
                m.normals.push(n);
                m.uvs.push(Vec2::new(du * 0.5 + 0.5, 0.5 - dv * 0.5));
            }
            m.indices.extend([base, base + 1, base + 2, base, base + 2, base + 3]);
        }
        m
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn primitive_winding_matches_normals() {
        for (name, m) in
            [("cylinder", Mesh::cylinder(0.5, 1.0, 24)), ("cuboid", Mesh::cuboid(Vec3::ONE)), ("sphere", Mesh::uv_sphere(1.0, 16, 8))]
        {
            for t in m.indices.as_chunks::<3>().0 {
                let [a, b, c] = t.map(|i| m.positions[i as usize]);
                let face = (b - a).cross(c - a);
                if face.length() < 1e-9 {
                    continue;
                }
                let n = t.map(|i| m.normals[i as usize]).iter().copied().sum::<Vec3>();
                assert!(face.dot(n) > 0.0, "{name}: triangle {t:?} winds against its normals");
            }
        }
        let c = Mesh::cylinder(0.5, 1.0, 24);
        let b = c.bounds();
        assert!(b.min.abs_diff_eq(Vec3::new(-0.5, -0.5, -0.5), 1e-6) && b.max.abs_diff_eq(Vec3::splat(0.5), 1e-6));
    }

    #[test]
    fn appending_transforms_normals_and_keeps_mirrored_faces_front_facing() {
        let quad = Mesh::plane(1.0, 1.0);
        let mut m = Mesh::default();
        m.append(&quad);
        let mirror = Affine3A::from_scale(Vec3::new(1.0, -1.0, 1.0)) * Affine3A::from_translation(Vec3::Y);
        m.append_transformed(&quad, mirror);
        assert_eq!((m.positions.len(), m.normals.len(), m.uvs.len(), m.indices.len()), (8, 8, 8, 12));
        assert!(m.normals[4..].iter().all(|n| n.abs_diff_eq(Vec3::NEG_Y, 1e-6)));
        assert!(m.positions[4..].iter().all(|p| (p.y + 1.0).abs() < 1e-6));
        for t in m.indices.as_chunks::<3>().0 {
            let [a, b, c] = t.map(|i| m.positions[i as usize]);
            assert!((b - a).cross(c - a).dot(m.normals[t[0] as usize]) > 0.0, "winding follows the normal");
        }
        let bare = Mesh { positions: quad.positions.clone(), indices: quad.indices.clone(), ..Default::default() };
        let moved = bare.transformed(Affine3A::from_rotation_x(std::f32::consts::PI));
        assert!(moved.normals.iter().all(|n| n.abs_diff_eq(Vec3::NEG_Y, 1e-5)) && moved.uvs.len() == 4);
        assert!(moved.colors.is_empty(), "no colors without any");
    }

    #[test]
    fn colors_follow_appends_and_transforms() {
        let red = Vec4::new(1.0, 0.0, 0.0, 1.0);
        let colored = Mesh::plane(1.0, 1.0).with_colors(vec![red; 4]);
        let mut m = Mesh::cuboid(Vec3::ONE);
        m.append_transformed(&colored, Affine3A::from_translation(Vec3::X));
        assert_eq!(m.colors.len(), 28);
        assert!(m.colors[..24].iter().all(|&c| c == Vec4::ONE) && m.colors[24..].iter().all(|&c| c == red));
        let mut m = colored.transformed(Affine3A::from_rotation_y(1.0));
        m.append(&Mesh::plane(1.0, 1.0));
        assert_eq!(m.colors, [[red; 4], [Vec4::ONE; 4]].concat());
        let mut wrong = Mesh::plane(1.0, 1.0).with_colors(vec![red; 3]);
        wrong.validate().unwrap();
        assert!(wrong.colors.is_empty(), "colors of the wrong count are dropped");
    }
}
