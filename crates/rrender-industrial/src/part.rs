use std::borrow::Cow;
use std::collections::HashMap;
use std::sync::Arc;

use glam::{Affine3A, Vec3};
use rrender_model::{Aabb, Articulation, Joint, Material, Mesh, Model, Symmetry, Texture, TextureId};

use crate::hull::{self, Hull};
use crate::mesh::{CREASE, Shape, signed_volume};

#[derive(Clone, Debug)]
pub struct Piece {
    pub mesh: Arc<Mesh>,
    pub at: Affine3A,
    pub material: Material,
    pub link: usize,
    pub dressing: bool,
}

impl Piece {
    pub fn new(mesh: Mesh, material: Material, link: usize) -> Self {
        Self { mesh: Arc::new(mesh), at: Affine3A::IDENTITY, material, link, dressing: false }
    }

    pub fn is_empty(&self) -> bool {
        self.mesh.indices.is_empty()
    }

    pub fn triangle_count(&self) -> usize {
        self.mesh.triangle_count()
    }

    pub fn mesh_mut(&mut self) -> &mut Mesh {
        if self.at != Affine3A::IDENTITY {
            self.mesh = Arc::new(self.mesh.transformed(self.at));
            self.at = Affine3A::IDENTITY;
        }
        Arc::make_mut(&mut self.mesh)
    }

    pub fn placed(&self) -> Cow<'_, Mesh> {
        if self.at == Affine3A::IDENTITY { Cow::Borrowed(&*self.mesh) } else { Cow::Owned(self.mesh.transformed(self.at)) }
    }

    pub fn positions(&self) -> impl Iterator<Item = Vec3> + '_ {
        self.mesh.positions.iter().map(|&p| self.at.transform_point3(p))
    }

    pub fn bounds(&self) -> Aabb {
        self.bounds_of(self.mesh.bounds())
    }

    pub fn signed_volume(&self) -> f32 {
        if self.at == Affine3A::IDENTITY {
            signed_volume(&self.mesh.positions, &self.mesh.indices)
        } else {
            signed_volume(&self.positions().collect::<Vec<_>>(), &self.mesh.indices)
        }
    }

    fn bounds_of(&self, own: Aabb) -> Aabb {
        self.mesh.placed_bounds(own, self.at)
    }

    pub fn transform(&mut self, t: Affine3A) {
        let own = self.at == Affine3A::IDENTITY && Arc::get_mut(&mut self.mesh).is_some();
        if own || t.matrix3.determinant() < 0.0 {
            let translation = t.matrix3 == glam::Mat3A::IDENTITY;
            let mesh = self.mesh_mut();
            if translation {
                for v in &mut mesh.positions {
                    *v += Vec3::from(t.translation);
                }
            } else {
                *mesh = mesh.transformed(t);
            }
        } else {
            self.at = t * self.at;
        }
    }
}

#[derive(Clone, Debug)]
pub struct Part {
    pub kind: &'static str,
    pub name: String,
    pub pieces: Vec<Piece>,
    pub hulls: Vec<Hull>,
    pub symmetry: Symmetry,
    pub textures: Vec<Arc<Texture>>,
    pub articulation: Articulation,
    pub hull_links: Vec<usize>,
    pub outlets: Vec<crate::cabling::Outlet>,
}

impl Part {
    pub fn new(kind: &'static str, name: impl Into<String>) -> Self {
        Self {
            kind,
            name: name.into(),
            pieces: Vec::new(),
            hulls: Vec::new(),
            symmetry: Symmetry::none(),
            textures: Vec::new(),
            articulation: Articulation::rigid(),
            hull_links: Vec::new(),
            outlets: Vec::new(),
        }
    }

    pub fn outlet(&mut self, outlet: crate::cabling::Outlet) {
        self.outlets.push(outlet);
    }

    pub fn material(&mut self, material: Material) -> usize {
        self.material_on(0, material)
    }

    pub fn material_on(&mut self, link: usize, material: Material) -> usize {
        self.pieces.push(Piece::new(Mesh::default(), material, link));
        self.pieces.len() - 1
    }

    pub fn joint(&mut self, name: impl Into<String>, joint: Joint) -> usize {
        self.articulation.attach(name, joint)
    }

    pub fn add(&mut self, slot: usize, shape: &Shape) {
        self.add_creased(slot, shape, CREASE);
    }

    pub fn add_creased(&mut self, slot: usize, shape: &Shape, crease_degrees: f32) {
        self.pieces[slot].mesh_mut().append(&shape.mesh(crease_degrees));
    }

    pub fn hull(&mut self, hull: Hull) {
        self.hull_on(0, hull);
    }

    pub fn hulls(&mut self, hulls: impl IntoIterator<Item = Hull>) {
        for h in hulls {
            self.hull_on(0, h);
        }
    }

    pub fn hull_on(&mut self, link: usize, hull: Hull) {
        self.hull_links.resize(self.hulls.len(), 0);
        self.hulls.push(hull);
        self.hull_links.push(link);
    }

    pub fn symmetry(&mut self, symmetry: Symmetry) {
        self.symmetry = symmetry;
    }

    pub fn texture(&mut self, texture: Arc<Texture>) -> TextureId {
        if let Some(i) = self.textures.iter().position(|t| Arc::ptr_eq(t, &texture)) {
            return TextureId(i as u32);
        }
        self.textures.push(texture);
        TextureId(self.textures.len() as u32 - 1)
    }

    pub fn bounds(&self) -> Aabb {
        let mut own: HashMap<*const Mesh, Aabb> = HashMap::new();
        self.pieces.iter().filter(|p| !p.mesh.positions.is_empty()).fold(Aabb::EMPTY, |b, p| {
            let mesh = *own.entry(Arc::as_ptr(&p.mesh)).or_insert_with(|| p.mesh.bounds());
            b.union(p.bounds_of(mesh))
        })
    }

    pub fn triangle_count(&self) -> usize {
        self.pieces.iter().map(Piece::triangle_count).sum()
    }

    pub fn signed_volume(&self) -> f32 {
        self.pieces.iter().map(Piece::signed_volume).sum()
    }

    pub fn distinct_triangle_count(&self) -> usize {
        let mut seen = std::collections::HashSet::new();
        self.pieces.iter().filter(|p| seen.insert(Arc::as_ptr(&p.mesh))).map(Piece::triangle_count).sum()
    }

    pub fn to_model(&self) -> Model {
        let pieces: Vec<&Piece> = self.pieces.iter().filter(|p| !p.is_empty()).collect();
        Model {
            pieces: pieces
                .iter()
                .enumerate()
                .map(|(k, p)| rrender_model::Piece { mesh: p.mesh.clone(), local: p.at, material: k, link: p.link, dressing: p.dressing })
                .collect(),
            materials: pieces.iter().map(|p| p.material.clone()).collect(),
            textures: self.textures.clone(),
            articulation: self.articulation.clone(),
            hulls: (0..self.hulls.len())
                .map(|i| rrender_model::Hull { points: self.hulls[i].clone(), link: self.hull_links.get(i).copied().unwrap_or(0) })
                .collect(),
            symmetry: self.symmetry.clone(),
        }
    }

    pub fn size(&self) -> f32 {
        let b = self.bounds();
        (b.max - b.min).length()
    }

    pub fn center(&self) -> Vec3 {
        self.bounds().center()
    }

    pub fn object_bounds(&self) -> Aabb {
        self.pieces.iter().filter(|p| !p.dressing && !p.mesh.positions.is_empty()).fold(Aabb::EMPTY, |b, p| b.union(p.bounds()))
    }

    pub fn recenter(&mut self) {
        let shift = -self.center();
        if !shift.is_finite() || shift == Vec3::ZERO {
            return;
        }
        self.translate(shift);
    }

    pub fn translate(&mut self, by: Vec3) {
        for p in &mut self.pieces {
            p.transform(Affine3A::from_translation(by));
        }
        for h in &mut self.hulls {
            for v in h.iter_mut() {
                *v += by;
            }
        }
        self.symmetry = self.symmetry.transformed(Affine3A::from_translation(by));
        self.articulation = self.articulation.shifted(by);
        for o in &mut self.outlets {
            o.exit = o.exit.placed(Affine3A::from_translation(by));
        }
    }

    pub fn transform(&mut self, t: Affine3A) {
        for p in &mut self.pieces {
            p.transform(t);
        }
        for h in &mut self.hulls {
            *h = hull::transformed(h, t);
        }
        self.symmetry = self.symmetry.transformed(t);
        self.articulation = self.articulation.transformed(t);
        for o in &mut self.outlets {
            o.exit = o.exit.placed(t);
        }
    }

    pub fn append(&mut self, other: &Part, at: Affine3A, link: usize) {
        let ids: Vec<TextureId> = other.textures.iter().map(|t| self.texture(t.clone())).collect();
        for p in other.pieces.iter().filter(|p| !p.is_empty()) {
            self.pieces.push(Piece::new(p.mesh.transformed(at * p.at), remap(&p.material, &ids), link));
        }
        for h in &other.hulls {
            self.hull_on(link, hull::transformed(h, at));
        }
    }

    pub fn make_rigid(&mut self) {
        for p in &mut self.pieces {
            p.link = 0;
        }
        self.hull_links.clear();
        self.articulation = Articulation::rigid();
        for o in &mut self.outlets {
            o.link = 0;
        }
    }

    pub fn boxed_hulls(&mut self) {
        let mut boxes: Vec<Option<Aabb>> = vec![None; self.articulation.links.len().max(1)];
        for (i, h) in self.hulls.iter().enumerate() {
            let l = self.hull_links.get(i).copied().unwrap_or(0);
            let b = Aabb::from_points(h);
            boxes[l] = Some(boxes[l].map_or(b, |a| a.union(b)));
        }
        self.hulls.clear();
        self.hull_links.clear();
        for (l, b) in boxes.into_iter().enumerate() {
            if let Some(b) = b {
                self.hull_on(l, hull::cuboid(b.min, b.max));
            }
        }
    }

    pub fn relink(&mut self, from: usize, link: usize) {
        for p in &mut self.pieces[from..] {
            p.link = link;
        }
    }
}

pub(crate) fn remap(m: &Material, ids: &[TextureId]) -> Material {
    let mut m = m.clone();
    m.map_textures(|t| ids[t.0 as usize]);
    m
}

#[cfg(test)]
mod tests {
    use std::f32::consts::FRAC_PI_2;

    use glam::{Affine3A, Vec3};
    use rrender_model::Aabb;
    use rrender_model::Material;
    use rrender_model::articulation::Joint;

    use super::Part;
    use crate::{hull, mesh};

    fn hinged() -> Part {
        let mut part = Part::new("test", "hinged");
        let base = part.material(Material::plastic(Vec3::ONE, 0.5));
        part.add(base, &mesh::cuboid(Vec3::ZERO, Vec3::ONE));
        part.hull(hull::cuboid(Vec3::ZERO, Vec3::ONE));
        let link = part.joint("leaf", Joint::revolute("leaf", 0, 0, Vec3::X, Vec3::ZERO, 0.0..1.0));
        let pin = part.material_on(link, Material::plastic(Vec3::ONE, 0.5));
        part.add(pin, &mesh::cylinder(0.1, 1.0, 2.0, 0.0, 12));
        part.hull_on(link, hull::cylinder(0.1, 1.0, 2.0));
        part.hull_on(link, hull::cylinder(0.1, 2.0, 3.0));
        part
    }

    #[test]
    fn moving_a_part_moves_everything_with_it() {
        let mut part = hinged();
        let t = Affine3A::from_rotation_z(FRAC_PI_2) * Affine3A::from_translation(Vec3::X);
        let (bounds, joint) = (part.bounds(), part.articulation.joints[0].clone());
        part.transform(t);
        let moved = bounds.transform(&t);
        assert!(part.bounds().min.abs_diff_eq(moved.min, 1e-5) && part.bounds().max.abs_diff_eq(moved.max, 1e-5));
        assert!(part.articulation.joints[0].axis.abs_diff_eq(Vec3::Y, 1e-5));
        assert!(part.articulation.joints[0].origin.abs_diff_eq(t.transform_point3(joint.origin), 1e-5));
        assert!(part.pieces.iter().all(|p| p.placed().normals.iter().all(|n| n.is_normalized())));
        part.translate(Vec3::Z);
        assert!(part.hulls[0].iter().all(|p| p.z >= 1.0 - 1e-6));
    }

    #[test]
    fn placed_copies_of_a_mesh_count_where_they_stand() {
        let mut part = Part::new("test", "pair");
        let slot = part.material(Material::plastic(Vec3::ONE, 0.5));
        part.add(slot, &mesh::cuboid(Vec3::ZERO, Vec3::ONE));
        let mut copy = part.pieces[0].clone();
        copy.transform(Affine3A::from_translation(Vec3::X * 3.0) * Affine3A::from_scale(Vec3::splat(2.0)));
        assert_ne!(copy.at, Affine3A::IDENTITY, "a shared mesh is placed, not rewritten");
        part.pieces.push(copy);
        assert!((part.signed_volume() - 9.0).abs() < 1e-4, "{}", part.signed_volume());
        assert!(part.bounds().max.abs_diff_eq(Vec3::new(5.0, 2.0, 2.0), 1e-5));
    }

    #[test]
    fn appended_parts_keep_their_materials_and_hulls_on_the_link() {
        let mut part = Part::new("test", "host");
        part.append(&hinged(), Affine3A::from_translation(Vec3::Y), 0);
        assert_eq!((part.pieces.len(), part.hulls.len()), (2, 3));
        assert!(part.pieces.iter().all(|p| p.link == 0) && part.articulation.is_rigid());
        assert!((part.bounds().min.y - 1.0).abs() < 1e-6);
    }

    #[test]
    fn rigid_and_boxed_parts_keep_one_box_per_link() {
        let mut part = hinged();
        part.boxed_hulls();
        assert_eq!(part.hulls.len(), 2);
        assert_eq!(part.hull_links, vec![0, 1]);
        let leaf = Aabb::from_points(&part.hulls[1]);
        assert!((leaf.min.y - 1.0).abs() < 1e-5 && (leaf.max.y - 3.0).abs() < 1e-5);
        part.relink(0, 1);
        assert!(part.pieces.iter().all(|p| p.link == 1));
        part.make_rigid();
        assert!(part.articulation.is_rigid() && part.pieces.iter().all(|p| p.link == 0) && part.to_model().links().is_none());
    }
}
