//! Validity checks for catalog kinds, shared by the test suite and `cargo part-check`.

use std::collections::{HashMap, HashSet};
use std::f32::consts::{PI, TAU};
use std::sync::Mutex;

use glam::{Affine3A, IVec3, Vec3};
use rrender_model::{Aabb, Rng};

use crate::assembly::{Assembly, AssemblyKind};
use crate::{Kind, Part};

pub const VARIANTS: u64 = 12;
pub const ASSEMBLY_VARIANTS: u64 = 6;
const ASSEMBLY_PARTIALS: u64 = 4;
const HULL_LIMITS: &[(&str, usize)] =
    &[("electrical", 16), ("electronics", 16), ("switchgear", 16), ("datacenter", 24), ("networking", 24)];

macro_rules! ensure {
    ($out:ident, $condition:expr, $($message:tt)*) => {
        let passed: bool = $condition;
        if !passed {
            $out.push(format!($($message)*));
        }
    };
}

pub fn part_variant(kind: &Kind, variant: u64) -> Part {
    kind.generate(&mut Rng::new(variant * 7919 + 13))
}

pub fn assembly_variant(kind: &AssemblyKind, variant: u64) -> Assembly {
    kind.generate(&mut Rng::new(variant * 7919 + 17))
}

pub fn kind_problems(kind: &Kind, variants: &[Part]) -> Vec<String> {
    let mut out = Vec::new();
    let name = kind.name;
    ensure!(out, name.chars().all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || c == '_'), "{name}: name is not snake case");
    for (variant, part) in variants.iter().enumerate() {
        out.extend(part_problems(kind, variant as u64, part));
    }
    let names: HashSet<String> = variants.iter().map(|p| format!("{} {:.4}", p.name, p.size())).collect();
    let enough = (variants.len() / 2).min(VARIANTS as usize / 2);
    ensure!(out, names.len() >= enough, "{name}: only {} different variants of {}", names.len(), variants.len());
    let (a, b) = (kind.generate(&mut Rng::new(5)), kind.generate(&mut Rng::new(5)));
    let first = |p: &Part| p.pieces.first().and_then(|piece| piece.mesh.positions.first().copied());
    ensure!(
        out,
        a.name == b.name && a.triangle_count() == b.triangle_count() && first(&a) == first(&b),
        "{name}: the same seed makes a different part"
    );
    out
}

pub fn part_problems(kind: &Kind, variant: u64, part: &Part) -> Vec<String> {
    let at = format!("{} #{variant} ({})", kind.name, part.name);
    let mut out = Vec::new();
    ensure!(out, part.kind == kind.name, "{at}: labelled {}", part.kind);
    ensure!(out, !part.name.is_empty(), "{at}: no name");
    if !part.pieces.iter().any(|p| !p.mesh.indices.is_empty()) {
        out.push(format!("{at}: no triangles"));
        return out;
    }
    meshes(&at, part, &mut out);
    materials(&at, part, &mut out);
    hulls(&at, kind, part, &mut out);
    symmetries(&at, part, &mut out);
    articulation(&at, part, variant, &mut out);
    out
}

fn meshes(at: &str, part: &Part, out: &mut Vec<String>) {
    for p in &part.pieces {
        let m = &p.mesh;
        ensure!(out, m.indices.len() % 3 == 0, "{at}: {} indices", m.indices.len());
        ensure!(out, m.indices.iter().all(|&i| (i as usize) < m.positions.len()), "{at}: index out of range");
        ensure!(out, m.normals.len() == m.positions.len(), "{at}: {} normals of {} vertices", m.normals.len(), m.positions.len());
        ensure!(out, m.uvs.len() == m.positions.len(), "{at}: {} uvs of {} vertices", m.uvs.len(), m.positions.len());
        ensure!(out, m.positions.iter().all(|p| p.is_finite()), "{at}: non-finite position");
        ensure!(out, m.uvs.iter().all(|p| p.is_finite()), "{at}: non-finite uv");
        ensure!(out, m.normals.iter().all(|n| (n.length() - 1.0).abs() < 1e-3), "{at}: normals not unit");
    }
    let volume = part.signed_volume();
    ensure!(out, volume > 0.0, "{at}: encloses {volume} m³ (inside out?)");
    let size = part.bounds().max - part.bounds().min;
    ensure!(out, size.max_element() > 0.002 && size.max_element() < 2.0, "{at}: {size} m");
    ensure!(out, part.center().length() < 1e-4, "{at}: not centered");
    ensure!(out, part.triangle_count() <= 300_000, "{at}: {} triangles", part.triangle_count());
}

fn materials(at: &str, part: &Part, out: &mut Vec<String>) {
    for p in &part.pieces {
        let m = &p.material;
        ensure!(out, m.base_color.min_element() >= 0.0 && m.base_color.max_element() <= 1.0, "{at}: base color {}", m.base_color);
        ensure!(
            out,
            (0.0..=1.0).contains(&m.roughness) && (0.0..=1.0).contains(&m.metallic),
            "{at}: roughness {} metallic {}",
            m.roughness,
            m.metallic
        );
        ensure!(out, m.finish.len() <= rrender_model::MAX_FINISH_LAYERS, "{at}: {} finish layers", m.finish.len());
        for t in [m.base_color_texture, m.normal_texture, m.metallic_roughness_texture].into_iter().flatten() {
            ensure!(out, (t.0 as usize) < part.textures.len(), "{at}: texture {} of {}", t.0, part.textures.len());
        }
    }
}

fn hulls(at: &str, kind: &Kind, part: &Part, out: &mut Vec<String>) {
    if part.hulls.is_empty() {
        out.push(format!("{at}: no collision pieces"));
        return;
    }
    let b = part.bounds();
    let slack = 0.002 + 0.03 * (b.max - b.min).max_element();
    let mut covered = Aabb::EMPTY;
    for h in &part.hulls {
        ensure!(out, h.len() >= 4 && h.iter().all(|p| p.is_finite()), "{at}: degenerate hull");
        if let Some(p) = h.iter().find(|p| !(p.cmpge(b.min - slack).all() && p.cmple(b.max + slack).all())) {
            out.push(format!("{at}: hull point {p} outside {b:?}"));
        }
        for &p in h {
            covered = covered.union(Aabb { min: p, max: p });
        }
    }
    ensure!(
        out,
        covered.min.cmple(b.min + slack).all() && covered.max.cmpge(b.max - slack).all(),
        "{at}: hulls {covered:?} do not cover {b:?}"
    );
    let family = crate::family_of(kind.name);
    if let Some(&(_, most)) = HULL_LIMITS.iter().find(|(f, _)| Some(*f) == family) {
        ensure!(out, part.hulls.len() <= most, "{at}: {} hulls, at most {most}", part.hulls.len());
        ensure!(out, part.hulls.iter().all(|h| h.len() <= 100), "{at}: a hull of over 100 points");
    }
}

struct Surface {
    triangles: Vec<[Vec3; 3]>,
    cells: HashMap<IVec3, Vec<u32>>,
    cell: f32,
}

impl Surface {
    fn of(part: &Part, cell: f32) -> Self {
        let mut surface = Self { triangles: Vec::new(), cells: HashMap::new(), cell };
        for piece in &part.pieces {
            let mesh = piece.placed();
            for t in mesh.indices.as_chunks::<3>().0 {
                let [a, b, c] = t.map(|i| mesh.positions[i as usize]);
                let (lo, hi) = (surface.key(a.min(b).min(c)), surface.key(a.max(b).max(c)));
                let id = surface.triangles.len() as u32;
                for x in lo.x..=hi.x {
                    for y in lo.y..=hi.y {
                        for z in lo.z..=hi.z {
                            surface.cells.entry(IVec3::new(x, y, z)).or_default().push(id);
                        }
                    }
                }
                surface.triangles.push([a, b, c]);
            }
        }
        surface
    }

    fn key(&self, p: Vec3) -> IVec3 {
        (p / self.cell).floor().as_ivec3()
    }

    fn reaches(&self, p: Vec3) -> bool {
        let home = self.key(p);
        let within = |offset: IVec3| {
            let cell = self.cells.get(&(home + offset));
            cell.is_some_and(|triangles| triangles.iter().any(|&t| triangle_distance(p, self.triangles[t as usize]) <= self.cell))
        };
        within(IVec3::ZERO)
            || (0..27).map(|k| IVec3::new(k % 3, k / 3 % 3, k / 9) - 1).any(|offset| offset != IVec3::ZERO && within(offset))
    }

    fn samples(&self) -> Vec<Vec3> {
        let step = (self.triangles.len() / 4000).max(1);
        let mut points: Vec<Vec3> = self.triangles.iter().step_by(step).flatten().copied().collect();
        for &[a, b, c] in &self.triangles {
            let longest = a.distance(b).max(b.distance(c)).max(c.distance(a));
            let n = ((longest / self.cell).ceil() as u32).min(48);
            for i in 0..n.saturating_sub(1) {
                for j in 0..n - 1 - i {
                    points.push(a + ((b - a) * (i as f32 + 0.5) + (c - a) * (j as f32 + 0.5)) / n as f32);
                }
            }
        }
        points
    }
}

fn triangle_distance(p: Vec3, [a, b, c]: [Vec3; 3]) -> f32 {
    let (ab, ac, ap) = (b - a, c - a, p - a);
    let (d1, d2) = (ab.dot(ap), ac.dot(ap));
    if d1 <= 0.0 && d2 <= 0.0 {
        return ap.length();
    }
    let bp = p - b;
    let (d3, d4) = (ab.dot(bp), ac.dot(bp));
    if d3 >= 0.0 && d4 <= d3 {
        return bp.length();
    }
    let cp = p - c;
    let (d5, d6) = (ab.dot(cp), ac.dot(cp));
    if d6 >= 0.0 && d5 <= d6 {
        return cp.length();
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        return (ap - ab * (d1 / (d1 - d3))).length();
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        return (ap - ac * (d2 / (d2 - d6))).length();
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && d4 - d3 >= 0.0 && d5 - d6 >= 0.0 {
        return (bp - (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)))).length();
    }
    let n = ab.cross(ac);
    if n.length_squared() > 0.0 { ap.dot(n).abs() / n.length() } else { ap.length() }
}

const SYMMETRY_TURNS: [f32; 3] = [0.37, 1.9, 4.1];

fn symmetries(at: &str, part: &Part, out: &mut Vec<String>) {
    let points: Vec<Vec3> = part.pieces.iter().flat_map(|p| p.positions()).collect();
    let b = part.bounds();
    let tolerance = 0.02 * (b.max - b.min).length() + 0.0005;
    for &d in &part.symmetry.discrete {
        ensure!(out, d.matrix3.determinant() > 0.0, "{at}: mirror symmetry");
    }
    for &(axis, offset) in &part.symmetry.continuous {
        if (axis.length() - 1.0).abs() >= 1e-4 {
            out.push(format!("{at}: symmetry axis {axis} is not unit"));
            continue;
        }
        let (u, v) = axis.any_orthonormal_pair();
        let mut reach = [0.0f32; 12];
        for &p in &points {
            let q = p - offset;
            let r = q - axis * q.dot(axis);
            let sector = ((r.dot(v).atan2(r.dot(u)) / TAU + 1.0) * 12.0) as usize % 12;
            reach[sector] = reach[sector].max(r.length());
        }
        let (lo, hi) = (reach.iter().copied().fold(f32::MAX, f32::min), reach.iter().copied().fold(0.0, f32::max));
        ensure!(out, hi - lo < 0.03 * hi + 0.0002, "{at}: not round about {axis} at {offset}: {lo} to {hi} m");
    }
    if part.symmetry.is_empty() {
        return;
    }
    let surface = Surface::of(part, tolerance);
    let samples = surface.samples();
    let kept = |by: Affine3A| samples.iter().all(|&p| surface.reaches(by.transform_point3(p)));
    let off = tolerance * 1000.0;
    ensure!(
        out,
        part.symmetry.discrete.iter().all(|&d| kept(d)),
        "{at}: a discrete symmetry moves the surface over {off:.2} mm off itself"
    );
    for &(axis, offset) in &part.symmetry.continuous {
        let about =
            |turn: f32| Affine3A::from_translation(offset) * Affine3A::from_axis_angle(axis, turn) * Affine3A::from_translation(-offset);
        ensure!(
            out,
            SYMMETRY_TURNS.iter().all(|&turn| kept(about(turn))),
            "{at}: a turn about {axis} moves the surface over {off:.2} mm off itself"
        );
    }
}

fn articulation(at: &str, part: &Part, variant: u64, out: &mut Vec<String>) {
    let a = &part.articulation;
    if let Err(e) = a.validate() {
        out.push(format!("{at}: {e}"));
        return;
    }
    let links_valid = part.pieces.iter().all(|p| p.link < a.links.len())
        && part.hull_links.len() <= part.hulls.len()
        && part.hull_links.iter().all(|&l| l < a.links.len());
    if !links_valid {
        out.push(format!("{at}: a piece or hull on a missing link"));
        return;
    }
    let links = part.to_model().links();
    for l in 0..a.links.len() {
        ensure!(out, part.pieces.iter().any(|p| p.link == l && !p.mesh.indices.is_empty()), "{at}: link {} has no mesh", a.links[l]);
        if let Some(links) = &links {
            ensure!(out, links.of_hull.contains(&l), "{at}: link {} has no hull", a.links[l]);
        }
    }
    let b = part.bounds();
    let reach = 0.5 * (b.max - b.min).length() + 0.01;
    for j in &a.joints {
        ensure!(out, j.origin.distance(b.center()) <= reach, "{at}: joint {} at {} far outside the part", j.name, j.origin);
        ensure!(out, j.spread > 0.0 && j.spread <= 1.0, "{at}: joint {} spread {}", j.name, j.spread);
    }
    let Some(links) = &links else { return };
    let mut rng = Rng::new(variant);
    for _ in 0..4 {
        let q = a.sample(&mut rng);
        let t = a.link_transforms(&q);
        ensure!(out, t.iter().all(|t| t.is_finite()), "{at}: non-finite link transform");
        let parts: Vec<Affine3A> = links.of_part.iter().map(|&l| t[l]).collect();
        let back = links.joint_values(&parts);
        for (j, (want, got)) in a.joints.iter().zip(q.iter().zip(&back)) {
            let error = if j.continuous() { ((want - got + PI).rem_euclid(TAU) - PI).abs() } else { (want - got).abs() };
            ensure!(out, error < 1e-3, "{at}: joint {} set to {want}, read back {got}", j.name);
        }
    }
}

pub fn assembly_kind_problems(kind: &AssemblyKind, variants: &[Assembly]) -> Vec<String> {
    let mut out = Vec::new();
    for (variant, a) in variants.iter().enumerate() {
        out.extend(assembly_problems(kind, variant as u64, a));
    }
    let (a, b) = (kind.generate(&mut Rng::new(5)), kind.generate(&mut Rng::new(5)));
    let same = a.name == b.name && a.members.len() == b.members.len() && {
        let (pa, pb) = (a.build(&a.complete()).part, b.build(&b.complete()).part);
        pa.triangle_count() == pb.triangle_count() && pa.bounds() == pb.bounds()
    };
    ensure!(out, same, "{}: the same seed makes a different assembly", kind.name);
    out
}

pub fn assembly_problems(kind: &AssemblyKind, variant: u64, a: &Assembly) -> Vec<String> {
    let at = format!("{} #{variant} ({})", kind.name, a.name);
    let mut out = Vec::new();
    ensure!(out, a.kind == kind.name, "{at}: labelled {}", a.kind);
    if let Err(e) = a.validate() {
        out.push(format!("{at}: {e}"));
        return out;
    }
    let mut rng = Rng::new(variant + 99);
    let mut sets = vec![a.complete()];
    sets.extend((0..ASSEMBLY_PARTIALS).map(|_| a.partial(&mut rng)));
    for present in sets {
        let at = format!("{at}, {} of {} members", present.iter().filter(|&&p| p).count(), present.len());
        build_problems(&at, a, &present, &mut out);
    }
    out
}

fn build_problems(at: &str, a: &Assembly, present: &[bool], out: &mut Vec<String>) {
    for (m, member) in a.members.iter().enumerate().filter(|(m, _)| present[*m]) {
        ensure!(out, member.after.iter().all(|&d| present[d]), "{at}: member {m} without its dependencies");
    }
    let built = a.build(present);
    ensure!(out, built.complete == present.iter().all(|&p| p), "{at}: complete is {}", built.complete);
    let part = &built.part;
    if let Err(e) = part.articulation.validate() {
        out.push(format!("{at}: {e}"));
        return;
    }
    for p in &part.pieces {
        let m = &p.mesh;
        ensure!(out, !m.indices.is_empty() && m.indices.len() % 3 == 0, "{at}: {} indices", m.indices.len());
        ensure!(out, m.indices.iter().all(|&i| (i as usize) < m.positions.len()), "{at}: index out of range");
        ensure!(out, m.positions.iter().all(|p| p.is_finite()), "{at}: non-finite position");
        ensure!(out, m.normals.iter().all(|n| (n.length() - 1.0).abs() < 1e-3), "{at}: normals not unit");
    }
    let own: Vec<usize> = built.members.iter().flat_map(|b| &b.joints).map(|&j| part.articulation.joints[j].child).collect();
    for l in 0..part.articulation.links.len() {
        ensure!(out, part.pieces.iter().any(|p| p.link == l), "{at}: link {l} has no mesh");
        let collides = (0..part.hulls.len()).any(|h| part.hull_links.get(h).copied().unwrap_or(0) == l);
        ensure!(out, collides || own.contains(&l), "{at}: link {l} has no hull");
    }
    let mut owner = vec![None; part.pieces.len()];
    for &p in &built.dressing {
        ensure!(out, part.pieces[p].dressing, "{at}: piece {p} is not dressing");
        owner[p] = Some(usize::MAX);
    }
    ensure!(out, built.dressing.iter().all(|&p| p >= part.pieces.len() - built.dressing.len()), "{at}: dressing not last");
    for b in &built.members {
        ensure!(out, present[b.member], "{at}: member {} is absent", b.member);
        if b.pieces.is_empty() {
            out.push(format!("{at}: member {} has no pieces", b.member));
            continue;
        }
        ensure!(out, part.pieces[b.pieces[0]].link == b.link, "{at}: member {}'s first piece is not on its link", b.member);
        ensure!(
            out,
            b.joints.len() == a.parts[b.part].articulation.joints.len(),
            "{at}: member {} has {} joints",
            b.member,
            b.joints.len()
        );
        for &p in &b.pieces {
            ensure!(out, owner[p].replace(b.member).is_none(), "{at}: piece {p} in two members");
        }
    }
    ensure!(out, owner.iter().all(Option::is_some), "{at}: a piece of no member");
    ensure!(out, built.members.len() == present.iter().filter(|&&p| p).count(), "{at}: {} members built", built.members.len());
    ensure!(out, part.distinct_triangle_count() <= 2_000_000, "{at}: {} distinct triangles", part.distinct_triangle_count());
    ensure!(out, part.triangle_count() <= 50_000_000, "{at}: {} triangles", part.triangle_count());
    if built.complete {
        ensure!(out, part.object_bounds().center().length() < 1e-4, "{at}: not centered");
        let size = part.bounds().max - part.bounds().min;
        ensure!(out, size.max_element() > 0.01 && size.max_element() < 3.0, "{at}: {size} m");
    }
}

pub fn parallel_map<T: Sync, R: Send>(items: &[T], f: impl Fn(&T) -> R + Sync) -> Vec<R> {
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get()).min(items.len().max(1));
    let next = Mutex::new(0);
    let results: Mutex<Vec<(usize, R)>> = Mutex::new(Vec::with_capacity(items.len()));
    std::thread::scope(|scope| {
        for _ in 0..threads {
            scope.spawn(|| {
                loop {
                    let i = {
                        let mut next = next.lock().unwrap();
                        *next += 1;
                        *next - 1
                    };
                    let Some(item) = items.get(i) else { break };
                    let result = f(item);
                    results.lock().unwrap().push((i, result));
                }
            });
        }
    });
    let mut results = results.into_inner().unwrap();
    results.sort_by_key(|(i, _)| *i);
    results.into_iter().map(|(_, r)| r).collect()
}

#[cfg(test)]
mod tests {
    use glam::{Vec2, Vec3};
    use rrender_model::{Material, Rng, Symmetry};

    use super::*;
    use crate::{hull, mesh};

    const KIND: Kind = Kind { name: "test_block", description: "", generate: block };

    fn block(rng: &mut Rng) -> Part {
        let size = Vec3::splat(0.02 + 0.03 * rng.f32());
        let mut part = Part::new("test_block", format!("Block {:.4}", size.x));
        let slot = part.material(Material::plastic(Vec3::ONE, 0.5));
        part.add(slot, &mesh::cuboid(Vec3::ZERO, size));
        part.hull(hull::cuboid(Vec3::ZERO, size));
        part
    }

    fn broken(change: impl FnOnce(&mut Part)) -> Vec<String> {
        let mut part = part_variant(&KIND, 0);
        change(&mut part);
        part_problems(&KIND, 0, &part)
    }

    fn reports(problems: Vec<String>, text: &str) {
        assert!(problems.iter().any(|p| p.contains(text)), "no {text:?} in {problems:?}");
    }

    #[test]
    fn a_good_part_has_no_problems() {
        let variants: Vec<Part> = (0..VARIANTS).map(|v| part_variant(&KIND, v)).collect();
        assert_eq!(kind_problems(&KIND, &variants), Vec::<String>::new());
    }

    #[test]
    fn broken_parts_are_reported() {
        reports(broken(|p| p.pieces.clear()), "no triangles");
        reports(broken(|p| p.pieces[0].mesh_mut().indices.reverse()), "inside out");
        reports(broken(|p| p.pieces[0].mesh_mut().positions[0] = Vec3::NAN), "non-finite position");
        reports(broken(|p| p.pieces[0].mesh_mut().normals[0] = Vec3::ZERO), "normals not unit");
        reports(broken(|p| p.pieces[0].mesh_mut().uvs.clear()), "uvs");
        reports(broken(|p| p.pieces[0].material.roughness = 2.0), "roughness");
        reports(broken(|p| p.hulls.clear()), "no collision pieces");
        reports(broken(|p| p.hulls[0][0] = Vec3::splat(1.0)), "outside");
        reports(broken(|p| p.translate(Vec3::X)), "not centered");
        reports(broken(|p| p.symmetry.continuous.push((Vec3::Y, Vec3::ZERO))), "not round");
        reports(broken(|p| p.symmetry = Symmetry::cyclic(Vec3::Y, 3)), "moves the surface");
        reports(broken(|p| p.kind = "other"), "labelled");
    }

    fn angle(rng: &mut Rng) -> Part {
        let (long, thick) = (0.04 + 0.02 * rng.f32(), 0.01);
        let mut part = Part::new("test_angle", format!("Angle {long:.4}"));
        let slot = part.material(Material::plastic(Vec3::ONE, 0.5));
        for (min, max) in [(Vec3::ZERO, Vec3::new(long, thick, thick)), (Vec3::ZERO, Vec3::new(thick, thick, long))] {
            part.add(slot, &mesh::cuboid(min, max));
            part.hull(hull::cuboid(min, max));
        }
        part
    }

    fn pierced(rng: &mut Rng) -> Part {
        let half = 0.03 + 0.02 * rng.f32();
        let hole = mesh::circle_at(Vec2::new(0.5 * half, 0.0), 0.25 * half, 24);
        let mut part = Part::new("test_plate", format!("Plate {half:.4}"));
        let slot = part.material(Material::plastic(Vec3::ONE, 0.5));
        part.add(slot, &mesh::plate(&mesh::rect(Vec2::splat(-half), Vec2::splat(half)), &[hole], 0.0, 0.002, 0.0));
        part.hull(hull::cuboid(Vec3::new(-half, 0.0, -half), Vec3::new(half, 0.002, half)));
        part
    }

    #[test]
    fn symmetries_that_only_keep_the_bounding_box_are_reported() {
        for (generate, name) in [(angle as fn(&mut Rng) -> Part, "test_angle"), (pierced, "test_plate")] {
            let kind = Kind { name, description: "", generate };
            let mut part = part_variant(&kind, 0);
            assert_eq!(part_problems(&kind, 0, &part), Vec::<String>::new());
            let half_turn = Symmetry::cyclic(Vec3::Y, 2).transformed(Affine3A::from_translation(part.center()));
            let moved =
                Aabb::from_points(&part.pieces[0].positions().map(|p| half_turn.discrete[0].transform_point3(p)).collect::<Vec<_>>());
            assert!(moved.min.abs_diff_eq(part.bounds().min, 1e-6) && moved.max.abs_diff_eq(part.bounds().max, 1e-6));
            part.symmetry = half_turn;
            reports(part_problems(&kind, 0, &part), "moves the surface");
        }
    }

    #[test]
    fn symmetric_parts_built_from_placed_copies_pass() {
        fn pair(rng: &mut Rng) -> Part {
            let size = Vec3::new(0.01, 0.02 + 0.02 * rng.f32(), 0.03);
            let mut part = Part::new("test_pair", format!("Pair {:.4}", size.y));
            let slot = part.material(Material::plastic(Vec3::ONE, 0.5));
            part.add(slot, &mesh::cuboid(Vec3::new(0.02, 0.0, 0.0), Vec3::new(0.02, 0.0, 0.0) + size));
            let mut copy = part.pieces[0].clone();
            copy.transform(Affine3A::from_rotation_y(PI));
            part.pieces.push(copy);
            part.hull(hull::cuboid(Vec3::new(0.02, 0.0, 0.0), Vec3::new(0.02, 0.0, 0.0) + size));
            part.hull(hull::cuboid(Vec3::new(-0.02, 0.0, -0.03) - Vec3::X * size.x, Vec3::new(-0.02, size.y, 0.0)));
            part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
            part
        }
        let kind = Kind { name: "test_pair", description: "", generate: pair };
        let part = part_variant(&kind, 0);
        assert_ne!(part.pieces[1].at, Affine3A::IDENTITY);
        assert_eq!(part_problems(&kind, 0, &part), Vec::<String>::new());
    }

    #[test]
    fn a_kind_without_variety_is_reported() {
        fn fixed(_: &mut Rng) -> Part {
            block(&mut Rng::new(1))
        }
        let kind = Kind { name: "test_block", description: "", generate: fixed };
        let variants: Vec<Part> = (0..VARIANTS).map(|v| part_variant(&kind, v)).collect();
        reports(kind_problems(&kind, &variants), "different variants");
    }

    #[test]
    fn parallel_map_keeps_the_order() {
        let items: Vec<u32> = (0..100).collect();
        assert_eq!(parallel_map(&items, |&i| i * 2), items.iter().map(|&i| i * 2).collect::<Vec<_>>());
    }
}
