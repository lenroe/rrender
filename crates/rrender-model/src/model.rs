use std::collections::HashMap;
use std::sync::Arc;

use glam::{Affine3A, Vec3};

use crate::{Aabb, Articulation, Links, Material, Mesh, Symmetry, Texture};

#[derive(Clone, Debug)]
pub struct Piece {
    pub mesh: Arc<Mesh>,
    pub local: Affine3A,
    pub material: usize,
    pub link: usize,
    pub dressing: bool,
}

impl Piece {
    pub fn new(mesh: Mesh, material: usize) -> Self {
        Self { mesh: Arc::new(mesh), local: Affine3A::IDENTITY, material, link: 0, dressing: false }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Hull {
    pub points: Vec<Vec3>,
    pub link: usize,
}

#[derive(Clone, Debug)]
pub struct Model {
    pub pieces: Vec<Piece>,
    pub materials: Vec<Material>,
    pub textures: Vec<Arc<Texture>>,
    pub articulation: Articulation,
    pub hulls: Vec<Hull>,
    pub symmetry: Symmetry,
}

impl Default for Model {
    fn default() -> Self {
        Self {
            pieces: Vec::new(),
            materials: Vec::new(),
            textures: Vec::new(),
            articulation: Articulation::rigid(),
            hulls: Vec::new(),
            symmetry: Symmetry::none(),
        }
    }
}

impl Model {
    pub fn bounds(&self) -> Aabb {
        let mut own: HashMap<*const Mesh, Aabb> = HashMap::new();
        self.pieces.iter().filter(|p| !p.mesh.positions.is_empty()).fold(Aabb::EMPTY, |b, p| {
            let mesh = *own.entry(Arc::as_ptr(&p.mesh)).or_insert_with(|| p.mesh.bounds());
            b.union(p.mesh.placed_bounds(mesh, p.local))
        })
    }

    pub fn links(&self) -> Option<Links> {
        if self.articulation.is_rigid() {
            return None;
        }
        Some(Links {
            articulation: self.articulation.clone(),
            of_part: self.pieces.iter().map(|p| p.link).collect(),
            of_hull: self.hulls.iter().map(|h| h.link).collect(),
        })
    }
}

#[cfg(test)]
mod tests {
    use std::f32::consts::FRAC_PI_4;

    use super::*;
    use crate::Joint;

    #[test]
    fn bounds_follow_shared_and_turned_pieces() {
        let mut model = Model::default();
        model.materials.push(Material::default());
        let cube = Piece::new(Mesh::cuboid(Vec3::ONE), 0);
        let turned = Piece { local: Affine3A::from_rotation_y(FRAC_PI_4) * Affine3A::from_translation(Vec3::X * 3.0), ..cube.clone() };
        model.pieces.extend([cube, turned]);
        let b = model.bounds();
        let reach = 3.0 * FRAC_PI_4.cos() + 0.5 * 2f32.sqrt();
        assert!((b.max.x - reach).abs() < 1e-5, "{b:?}");
        assert!((b.min.y + 0.5).abs() < 1e-6 && (b.max.y - 0.5).abs() < 1e-6);
        assert!(model.links().is_none());
    }

    #[test]
    fn links_list_each_piece_and_hull() {
        let mut model = Model::default();
        model.articulation.links.push("lid".into());
        model.articulation.joints.push(Joint::revolute("hinge", 0, 1, Vec3::X, Vec3::ZERO, 0.0..1.0));
        model.pieces.push(Piece::new(Mesh::cuboid(Vec3::ONE), 0));
        model.pieces.push(Piece { link: 1, ..Piece::new(Mesh::cuboid(Vec3::ONE), 0) });
        model.hulls.push(Hull { points: vec![Vec3::ZERO], link: 1 });
        let links = model.links().unwrap();
        assert_eq!((links.of_part, links.of_hull), (vec![0, 1], vec![1]));
    }
}
