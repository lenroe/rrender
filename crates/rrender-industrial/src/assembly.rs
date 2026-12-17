mod explode;

use std::collections::HashMap;
use std::ops::Range;

use glam::{Affine3A, Vec3};
use rrender_model::Rng;
use rrender_model::Symmetry;
use rrender_model::articulation::{Articulation, Joint};

use crate::Part;
use crate::cabling::{Cable, CableExit, Outlet};
use crate::hull::{self, Hull};
use crate::part::{Piece, remap};

pub struct AssemblyKind {
    pub name: &'static str,
    pub description: &'static str,
    pub generate: fn(&mut Rng) -> Assembly,
}

impl AssemblyKind {
    pub fn generate(&self, rng: &mut Rng) -> Assembly {
        let mut a = (self.generate)(rng);
        a.prune();
        a.recenter();
        a
    }
}

#[derive(Clone, Debug)]
pub struct Member {
    pub part: usize,
    pub at: Affine3A,
    pub link: usize,
    pub after: Vec<usize>,
    pub hulls: Option<Vec<Hull>>,
    pub link_hulls: Vec<(usize, Vec<Hull>)>,
    pub on: Option<(usize, usize)>,
    pub rests: Vec<(String, f32)>,
}

#[derive(Clone, Debug)]
pub struct Dressing {
    pub part: Part,
    pub link: usize,
    pub on: Option<(usize, usize)>,
    pub needs: Vec<usize>,
    pub unless: Vec<usize>,
    pub outlet: Option<Outlet>,
}

impl Dressing {
    pub fn new(part: Part, needs: &[usize]) -> Self {
        Self { part, link: 0, on: None, needs: needs.to_vec(), unless: Vec::new(), outlet: None }
    }

    pub fn external(self, exit: CableExit, cable: Cable) -> Self {
        Self { outlet: Some(Outlet::new(exit, cable)), ..self }
    }

    pub fn onward(exit: CableExit, cable: Cable, needs: &[usize]) -> Self {
        Self::new(Part::new("dressing", cable.name.clone()), needs).external(exit, cable)
    }

    pub fn unless(self, members: &[usize]) -> Self {
        Self { unless: members.to_vec(), ..self }
    }

    pub fn on_link(self, link: usize) -> Self {
        Self { link, ..self }
    }

    pub fn shown(&self, present: &[bool]) -> bool {
        self.needs.iter().all(|&m| present[m]) && (self.unless.is_empty() || !self.unless.iter().all(|&m| present[m]))
    }
}

#[derive(Clone, Debug)]
pub struct Assembly {
    pub kind: &'static str,
    pub name: String,
    pub parts: Vec<Part>,
    pub members: Vec<Member>,
    pub dressings: Vec<Dressing>,
    pub articulation: Articulation,
    pub symmetry: Symmetry,
    keyed: HashMap<String, usize>,
    explode_hints: Vec<(usize, ExplodeHint)>,
    groups: Vec<Range<usize>>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ExplodeHint {
    Stay,
    Along(Vec3),
}

#[derive(Clone, Debug)]
pub struct Built {
    pub part: Part,
    pub members: Vec<BuiltMember>,
    pub dressing: Vec<usize>,
    pub complete: bool,
}

#[derive(Clone, Debug)]
pub struct BuiltMember {
    pub member: usize,
    pub part: usize,
    pub at: Affine3A,
    pub link: usize,
    pub pieces: Vec<usize>,
    pub joints: Vec<usize>,
}

impl Assembly {
    pub fn new(kind: &'static str, name: impl Into<String>) -> Self {
        Self {
            kind,
            name: name.into(),
            parts: Vec::new(),
            members: Vec::new(),
            dressings: Vec::new(),
            articulation: Articulation::rigid(),
            symmetry: Symmetry::none(),
            keyed: HashMap::new(),
            explode_hints: Vec::new(),
            groups: Vec::new(),
        }
    }

    pub fn part_keyed(&mut self, key: impl Into<String>, build: impl FnOnce() -> Part) -> usize {
        let key = key.into();
        if let Some(&k) = self.keyed.get(&key) {
            return k;
        }
        let k = self.part(build());
        self.keyed.insert(key, k);
        k
    }

    pub fn set_part(&mut self, k: usize, part: Part) {
        self.parts[k] = part;
    }

    pub fn part(&mut self, part: Part) -> usize {
        if let Some(k) = self.parts.iter().position(|p| same_part(p, &part)) {
            return k;
        }
        self.parts.push(part);
        self.parts.len() - 1
    }

    pub fn insert(&mut self, sub: Assembly, at: Affine3A, link: usize, after: &[usize]) -> Vec<usize> {
        let a = sub.articulation.transformed(at);
        let mut links = vec![link];
        let first_joint = self.articulation.joints.len();
        for name in &a.links[1..] {
            links.push(self.articulation.links.len());
            self.articulation.links.push(format!("{}_{name}", sub.kind));
        }
        for j in &a.joints {
            let mut j = Joint { name: format!("{}_{}", sub.kind, j.name), parent: links[j.parent], child: links[j.child], ..j.clone() };
            if let Some(mimic) = &mut j.mimic {
                mimic.joint += first_joint;
            }
            self.articulation.joints.push(j);
        }
        let parts: Vec<usize> = sub.parts.into_iter().map(|p| self.part(p)).collect();
        let first = self.members.len();
        for m in sub.members {
            let mut deps: Vec<usize> = m.after.iter().map(|&d| first + d).collect();
            if deps.is_empty() {
                deps.extend_from_slice(after);
            }
            self.members.push(Member {
                part: parts[m.part],
                at: at * m.at,
                link: links[m.link],
                after: deps,
                hulls: m.hulls.map(|hulls| hulls.iter().map(|h| hull::transformed(h, at)).collect()),
                link_hulls: m
                    .link_hulls
                    .into_iter()
                    .map(|(l, hulls)| (l, hulls.iter().map(|h| hull::transformed(h, at)).collect()))
                    .collect(),
                on: m.on.map(|(h, k)| (first + h, k)),
                rests: m.rests,
            });
        }
        for (m, hint) in sub.explode_hints {
            let hint = match hint {
                ExplodeHint::Along(d) => ExplodeHint::Along(at.transform_vector3(d)),
                stay => stay,
            };
            self.explode_hints.push((first + m, hint));
        }
        self.groups.extend(sub.groups.iter().map(|g| first + g.start..first + g.end));
        self.groups.push(first..self.members.len());
        for mut d in sub.dressings {
            d.part.transform(at);
            d.outlet = d.outlet.map(|o| o.placed(at));
            self.dressings.push(Dressing {
                link: links[d.link],
                on: d.on.map(|(h, k)| (first + h, k)),
                needs: d.needs.iter().map(|&m| first + m).collect(),
                unless: d.unless.iter().map(|&m| first + m).collect(),
                ..d
            });
        }
        (first..self.members.len()).collect()
    }

    pub fn explode_hint(&mut self, member: usize, hint: ExplodeHint) {
        self.explode_hints.retain(|(m, _)| *m != member);
        self.explode_hints.push((member, hint));
    }

    pub fn dress(&mut self, dressing: Dressing) -> usize {
        self.dressings.push(dressing);
        self.dressings.len() - 1
    }

    pub fn place(&mut self, part: usize, at: Affine3A, after: &[usize]) -> usize {
        self.place_on(0, part, at, after)
    }

    pub fn place_on(&mut self, link: usize, part: usize, at: Affine3A, after: &[usize]) -> usize {
        self.members.push(Member {
            part,
            at,
            link,
            after: after.to_vec(),
            hulls: None,
            link_hulls: Vec::new(),
            on: None,
            rests: Vec::new(),
        });
        self.members.len() - 1
    }

    pub fn place_on_member(&mut self, host: usize, link: usize, part: usize, at: Affine3A, after: &[usize]) -> usize {
        let on_link = self.members[host].link;
        self.members.push(Member {
            part,
            at,
            link: on_link,
            after: after.to_vec(),
            hulls: None,
            link_hulls: Vec::new(),
            on: Some((host, link)),
            rests: Vec::new(),
        });
        self.members.len() - 1
    }

    pub fn place_all(&mut self, part: usize, frames: &[Affine3A], after: &[usize]) -> Vec<usize> {
        frames.iter().map(|&at| self.place(part, at, after)).collect()
    }

    pub fn prune(&mut self) {
        let mut map = vec![usize::MAX; self.parts.len()];
        let mut kept = Vec::new();
        for (p, part) in std::mem::take(&mut self.parts).into_iter().enumerate() {
            if self.members.iter().any(|m| m.part == p) {
                map[p] = kept.len();
                kept.push(part);
            }
        }
        self.parts = kept;
        for m in &mut self.members {
            m.part = map[m.part];
        }
        self.keyed.retain(|_, k| {
            *k = map[*k];
            *k != usize::MAX
        });
    }

    pub fn collide(&mut self, member: usize, hulls: Vec<Hull>) {
        self.members[member].hulls = Some(hulls);
    }

    pub fn uncollided(&mut self, member: usize) {
        self.collide(member, Vec::new());
    }

    pub fn collide_box(&mut self, member: usize) {
        let m = &self.members[member];
        let b = self.parts[m.part]
            .pieces
            .iter()
            .filter(|p| p.link == 0 && !p.mesh.positions.is_empty())
            .fold(rrender_model::Aabb::EMPTY, |b, p| b.union(p.bounds()));
        if !b.is_empty() {
            let at = m.at;
            self.collide(member, vec![hull::transformed(&hull::cuboid(b.min, b.max), at)]);
        }
    }

    pub fn collide_on(&mut self, member: usize, link: usize, hulls: Vec<Hull>) {
        let m = &mut self.members[member];
        m.link_hulls.retain(|(l, _)| *l != link);
        m.link_hulls.push((link, hulls));
    }

    pub fn joint_rest(&mut self, member: usize, joint: &str, rest: f32) {
        let m = &mut self.members[member];
        m.rests.retain(|(name, _)| name != joint);
        m.rests.push((joint.to_string(), rest));
    }

    pub fn joint(&mut self, name: impl Into<String>, joint: Joint) -> usize {
        self.articulation.attach(name, joint)
    }

    pub fn symmetry(&mut self, symmetry: Symmetry) {
        self.symmetry = symmetry;
    }

    pub fn complete(&self) -> Vec<bool> {
        vec![true; self.members.len()]
    }

    pub fn order(&self, rng: &mut Rng) -> Vec<usize> {
        let mut placed = vec![false; self.members.len()];
        let mut order = Vec::with_capacity(self.members.len());
        while order.len() < self.members.len() {
            let ready: Vec<usize> =
                (0..self.members.len()).filter(|&m| !placed[m] && self.members[m].after.iter().all(|&a| placed[a])).collect();
            let &m = rng.choose(&ready);
            placed[m] = true;
            order.push(m);
        }
        order
    }

    pub fn partial(&self, rng: &mut Rng) -> Vec<bool> {
        let n = self.members.len();
        let mut present = vec![false; n];
        if n < 2 {
            present.fill(true);
            return present;
        }
        let k = 1 + rng.below(n - 1);
        for &m in &self.order(rng)[..k] {
            present[m] = true;
        }
        present
    }

    fn root_link(&self, member: usize) -> usize {
        match self.members[member].on {
            Some((host, _)) => self.root_link(host),
            None => self.members[member].link,
        }
    }

    pub fn build(&self, present: &[bool]) -> Built {
        let a = &self.articulation;
        let mut used = vec![false; a.links.len()];
        used[0] = true;
        let parent_of = |l: usize| a.joints.iter().find(|j| j.child == l).map(|j| j.parent);
        for (m, member) in self.members.iter().enumerate() {
            if present[m] {
                let mut l = Some(member.link);
                while let Some(k) = l.filter(|&k| !used[k]) {
                    used[k] = true;
                    l = parent_of(k);
                }
            }
        }
        let mut link_map = vec![usize::MAX; a.links.len()];
        let mut joint_map = vec![usize::MAX; a.joints.len()];
        let mut articulation = Articulation { links: Vec::new(), joints: Vec::new() };
        for (l, name) in a.links.iter().enumerate().filter(|(l, _)| used[*l]) {
            link_map[l] = articulation.links.len();
            articulation.links.push(name.clone());
        }
        for (k, j) in a.joints.iter().enumerate().filter(|(_, j)| used[j.child]) {
            joint_map[k] = articulation.joints.len();
            articulation.joints.push(Joint { parent: link_map[j.parent], child: link_map[j.child], ..j.clone() });
        }
        let undriven = |j: &Joint| j.mimic.filter(|m| joint_map[m.joint] == usize::MAX);
        let seat: Vec<Affine3A> = (0..a.links.len())
            .map(|link| {
                let (mut seat, mut link) = (Affine3A::IDENTITY, link);
                while let Some(j) = a.joints.iter().find(|j| j.child == link) {
                    if let Some(mimic) = undriven(j) {
                        seat = j.motion(mimic.offset) * seat;
                    }
                    link = j.parent;
                }
                seat
            })
            .collect();
        let seated = |link: usize, at: Affine3A| if seat[link] == Affine3A::IDENTITY { at } else { seat[link] * at };
        for (j, built) in a.joints.iter().filter(|j| used[j.child]).zip(&mut articulation.joints) {
            if seat[j.parent] != Affine3A::IDENTITY {
                built.origin = seat[j.parent].transform_point3(j.origin);
                built.axis = seat[j.parent].transform_vector3(j.axis);
            }
            if let Some(mimic) = &mut built.mimic {
                match joint_map[mimic.joint] {
                    usize::MAX => {
                        built.limits = 0.0..0.0;
                        built.mimic = None;
                        built.held = true;
                    }
                    k => mimic.joint = k,
                }
            }
        }

        let complete = present.iter().all(|&p| p);
        let mut part = Part::new(self.kind, if complete { self.name.clone() } else { format!("{}, partly assembled", self.name) });
        part.symmetry = if complete { self.symmetry.clone() } else { Symmetry::none() };
        let mut members = Vec::new();
        let mut member_links: Vec<Vec<usize>> = vec![Vec::new(); self.members.len()];
        for (m, member) in self.members.iter().enumerate().filter(|(m, _)| present[*m]) {
            let source = &self.parts[member.part];
            let host = match member.on {
                Some((h, k)) => member_links[h][k],
                None => link_map[member.link],
            };
            let at = seated(self.root_link(m), member.at);
            let sub = source.articulation.transformed(at);
            let mut links = vec![host];
            for name in &sub.links[1..] {
                links.push(articulation.links.len());
                articulation.links.push(format!("m{m}_{name}"));
            }
            let first_joint = articulation.joints.len();
            for j in &sub.joints {
                let rest = member.rests.iter().find(|(name, _)| *name == j.name).map_or(j.rest, |(_, r)| *r);
                let mut j = Joint { name: format!("m{m}_{}", j.name), parent: links[j.parent], child: links[j.child], rest, ..j.clone() };
                if let Some(mimic) = &mut j.mimic {
                    mimic.joint += first_joint;
                }
                articulation.joints.push(j);
            }
            let ids: Vec<_> = source.textures.iter().map(|t| part.texture(t.clone())).collect();
            let mut pieces = Vec::new();
            let mut order: Vec<&Piece> = source.pieces.iter().filter(|p| !p.is_empty()).collect();
            order.sort_by_key(|p| p.link != 0);
            for p in order {
                pieces.push(part.pieces.len());
                let mut piece = Piece { material: remap(&p.material, &ids), link: links[p.link], ..p.clone() };
                piece.transform(at);
                part.pieces.push(piece);
            }
            let replaced = |l: usize| (l == 0 && member.hulls.is_some()) || member.link_hulls.iter().any(|(k, _)| *k == l);
            for (i, h) in source.hulls.iter().enumerate() {
                let link = source.hull_links.get(i).copied().unwrap_or(0);
                if !replaced(link) {
                    part.hull_on(links[link], hull::transformed(h, at));
                }
            }
            let own = seat[self.root_link(m)];
            let seated_hull = |h: &Hull| if own == Affine3A::IDENTITY { h.clone() } else { hull::transformed(h, own) };
            for h in member.hulls.iter().flatten() {
                part.hull_on(host, seated_hull(h));
            }
            for (l, hulls) in &member.link_hulls {
                for h in hulls {
                    part.hull_on(links[*l], seated_hull(h));
                }
            }
            member_links[m] = links.clone();
            members.push(BuiltMember {
                member: m,
                part: member.part,
                at,
                link: host,
                pieces,
                joints: (first_joint..articulation.joints.len()).collect(),
            });
        }
        let mut dressing = Vec::new();
        for d in self.dressings.iter().filter(|d| d.shown(present)) {
            let host = match d.on {
                Some((h, k)) => member_links[h].get(k).copied().unwrap_or(usize::MAX),
                None => link_map[d.link],
            };
            if host == usize::MAX {
                continue;
            }
            let ids: Vec<_> = d.part.textures.iter().map(|t| part.texture(t.clone())).collect();
            let first = part.pieces.len();
            let own = seat[d.on.map_or(d.link, |(h, _)| self.root_link(h))];
            for p in d.part.pieces.iter().filter(|p| !p.is_empty()) {
                dressing.push(part.pieces.len());
                let mut piece = Piece { material: remap(&p.material, &ids), link: host, dressing: true, ..p.clone() };
                if own != Affine3A::IDENTITY {
                    piece.transform(own);
                }
                part.pieces.push(piece);
            }
            if let Some(o) = &d.outlet {
                let mut outlet = Outlet { link: host, pieces: (first..part.pieces.len()).collect(), ..o.clone() };
                if own != Affine3A::IDENTITY {
                    outlet.exit = outlet.exit.placed(own);
                }
                part.outlets.push(outlet);
            }
        }
        part.articulation = articulation;
        Built { part, members, dressing, complete }
    }

    pub fn validate(&self) -> Result<(), String> {
        self.articulation.validate()?;
        if self.members.is_empty() {
            return Err("no members".into());
        }
        let parent_of = |l: usize| self.articulation.joints.iter().find(|j| j.child == l).map(|j| j.parent);
        let mut needs: Vec<Vec<usize>> = Vec::with_capacity(self.members.len());
        for (m, member) in self.members.iter().enumerate() {
            if member.part >= self.parts.len() || member.link >= self.articulation.links.len() {
                return Err(format!("member {m}: part or link out of range"));
            }
            if let Some(&a) = member.after.iter().find(|&&a| a >= m) {
                return Err(format!("member {m} comes after {a}, which is not earlier"));
            }
            let mut links = vec![member.link];
            for &a in &member.after {
                links.extend_from_slice(&needs[a]);
            }
            if let Some(parent) = parent_of(member.link)
                && !member.after.iter().any(|&a| needs[a].contains(&parent))
            {
                return Err(format!("member {m} on link {} needs a member of its parent link {parent} first", member.link));
            }
            links.sort_unstable();
            links.dedup();
            needs.push(links);
            if let Some((h, k)) = member.on {
                if h >= m || k >= self.parts[self.members[h].part].articulation.links.len() {
                    return Err(format!("member {m} rides on member {h}'s link {k}, which is not an earlier member's"));
                }
                let mut stack = member.after.clone();
                let mut seen = vec![false; m];
                let mut found = false;
                while let Some(d) = stack.pop() {
                    found |= d == h;
                    if !std::mem::replace(&mut seen[d], true) {
                        stack.extend_from_slice(&self.members[d].after);
                    }
                }
                if !found {
                    return Err(format!("member {m} rides on member {h} but does not come after it"));
                }
            }
        }
        if let Some(p) = (0..self.parts.len()).find(|&p| !self.members.iter().any(|m| m.part == p)) {
            return Err(format!("part {p} ({}) is never placed", self.parts[p].kind));
        }
        if (0..self.articulation.links.len()).any(|l| !self.members.iter().any(|m| m.link == l)) {
            return Err("a link holds no member".into());
        }
        for (k, d) in self.dressings.iter().enumerate() {
            let n = self.members.len();
            if d.link >= self.articulation.links.len() || d.needs.iter().chain(&d.unless).any(|&m| m >= n) {
                return Err(format!("dressing {k}: link or member out of range"));
            }
            if let Some((h, l)) = d.on
                && (!d.needs.contains(&h) || l >= self.parts[self.members[h].part].articulation.links.len())
            {
                return Err(format!("dressing {k} rides on member {h}'s link {l}, which it does not need or which is not there"));
            }
        }
        Ok(())
    }

    pub fn recenter(&mut self) {
        for (p, part) in self.parts.iter_mut().enumerate() {
            let c = part.center();
            if !c.is_finite() || c == glam::Vec3::ZERO {
                continue;
            }
            part.recenter();
            for m in self.members.iter_mut().filter(|m| m.part == p) {
                m.at *= Affine3A::from_translation(c);
            }
        }
        let shift = -self.build(&self.complete()).part.object_bounds().center();
        if !shift.is_finite() || shift == glam::Vec3::ZERO {
            return;
        }
        let t = Affine3A::from_translation(shift);
        for d in &mut self.dressings {
            d.part.translate(shift);
            d.outlet = d.outlet.take().map(|o| o.placed(t));
        }
        for m in &mut self.members {
            m.at = t * m.at;
            if let Some(hulls) = &mut m.hulls {
                for h in hulls {
                    *h = hull::transformed(h, t);
                }
            }
            for h in m.link_hulls.iter_mut().flat_map(|(_, hulls)| hulls) {
                *h = hull::transformed(h, t);
            }
        }
        self.articulation = self.articulation.shifted(shift);
        self.symmetry = self.symmetry.transformed(t);
    }
}

fn same_part(a: &Part, b: &Part) -> bool {
    a.kind == b.kind
        && a.name == b.name
        && a.pieces.len() == b.pieces.len()
        && a.hulls == b.hulls
        && a.articulation == b.articulation
        && a.textures.len() == b.textures.len()
        && a.textures
            .iter()
            .zip(&b.textures)
            .all(|(s, t)| std::sync::Arc::ptr_eq(s, t) || (s.width == t.width && s.height == t.height && s.data == t.data))
        && a.pieces.iter().zip(&b.pieces).all(|(p, q)| {
            p.link == q.link
                && p.at == q.at
                && (std::sync::Arc::ptr_eq(&p.mesh, &q.mesh) || (p.mesh.positions == q.mesh.positions && p.mesh.indices == q.mesh.indices))
                && format!("{:?}", p.material) == format!("{:?}", q.material)
        })
}

#[cfg(test)]
mod tests {
    use glam::{Affine3A, Vec3};
    use rrender_model::Material;
    use rrender_model::articulation::Joint;

    use super::Assembly;
    use crate::{Part, hull, mesh};

    fn block(name: &str, size: f32) -> Part {
        let mut p = Part::new("block", name);
        let slot = p.material(Material::plastic(Vec3::ONE, 0.5));
        p.add(slot, &mesh::cuboid(Vec3::ZERO, Vec3::splat(size)));
        p.hull(hull::cuboid(Vec3::ZERO, Vec3::splat(size)));
        p
    }

    #[test]
    fn keyed_parts_are_built_once_and_survive_pruning() {
        let mut a = Assembly::new("test", "keyed");
        let unused = a.part_keyed("unused", || block("unused", 1.0));
        let k = a.part_keyed("used", || block("used", 1.0));
        assert_eq!(a.part_keyed("used", || unreachable!()), k);
        a.place(k, Affine3A::IDENTITY, &[]);
        a.prune();
        assert_eq!(a.parts.len(), 1);
        assert_eq!(a.part_keyed("used", || unreachable!()), 0);
        assert_ne!(a.part_keyed("unused", || block("again", 2.0)), unused, "pruned keys are built again");
        a.set_part(0, block("replaced", 2.0));
        assert_eq!(a.parts[0].name, "replaced");
    }

    #[test]
    fn followers_without_their_driver_stay_where_its_zero_puts_them() {
        let mut a = Assembly::new("test", "geared");
        let base = a.part(block("base", 1.0));
        let wheel = a.part(block("wheel", 0.2));
        let body = a.place(base, Affine3A::IDENTITY, &[]);
        let driver = a.joint("driver", Joint::revolute("driver", 0, 0, Vec3::Y, Vec3::ZERO, -1.0..1.0));
        let follower =
            a.joint("follower", Joint::revolute("follower", 0, 0, Vec3::Y, Vec3::new(2.0, 0.0, 0.0), -3.0..3.0).mimic(0, -2.0, 0.5));
        let far = a.joint("far", Joint::revolute("far", follower, 0, Vec3::Y, Vec3::new(3.0, 0.0, 0.0), -1.0..1.0));
        a.place_on(driver, wheel, Affine3A::from_translation(Vec3::new(0.0, 1.0, 0.0)), &[body]);
        let driven = a.place_on(follower, wheel, Affine3A::from_translation(Vec3::new(3.0, 1.0, 0.0)), &[body]);
        let carried = a.place_on(far, wheel, Affine3A::from_translation(Vec3::new(4.0, 1.0, 0.0)), &[driven]);
        a.validate().unwrap();
        let posed = |present: &[bool], member: usize| {
            let built = a.build(present);
            built.part.articulation.validate().unwrap();
            let links = built.part.articulation.link_transforms(&[]);
            let b = built.members.iter().find(|b| b.member == member).expect("present");
            let piece = &built.part.pieces[b.pieces[0]];
            piece.bounds().transform(&links[piece.link])
        };
        for member in [driven, carried] {
            let (whole, partial) = (posed(&[true; 4], member), posed(&[true, false, true, true], member));
            assert!(whole.min.abs_diff_eq(partial.min, 1e-5) && whole.max.abs_diff_eq(partial.max, 1e-5), "{whole:?} vs {partial:?}");
            assert!(
                !whole.min.abs_diff_eq(a.parts[wheel].bounds().transform(&a.members[member].at).min, 0.1),
                "the offset turns the wheel"
            );
        }
        let built = a.build(&[true, false, true, true]);
        assert!(built.part.articulation.joints[0].held && built.part.articulation.joints[0].mimic.is_none());
    }

    #[test]
    fn parts_that_differ_only_in_their_textures_stay_apart() {
        use std::sync::Arc;

        use rrender_model::Texture;
        let labelled = |shade: u8| {
            let mut p = block("labelled", 1.0);
            p.texture(Arc::new(Texture::from_rgba8(1, 1, vec![shade, shade, shade, 255]).unwrap()));
            p
        };
        let mut a = Assembly::new("test", "labels");
        let (dark, light) = (a.part(labelled(10)), a.part(labelled(240)));
        assert_ne!(dark, light);
        assert_eq!(a.part(labelled(10)), dark);
    }

    #[test]
    fn dressing_shows_with_its_members_and_is_never_a_members() {
        use super::Dressing;
        let mut a = Assembly::new("test", "dressed");
        let base = a.part(block("base", 1.0));
        let plug = a.part(block("plug", 0.1));
        let b = a.place(base, Affine3A::IDENTITY, &[]);
        let p = a.place(plug, Affine3A::from_translation(Vec3::new(0.0, 1.0, 0.0)), &[b]);
        let q = a.place(plug, Affine3A::from_translation(Vec3::new(0.9, 1.0, 0.0)), &[b]);
        let cable = |name: &str, x: f32| {
            let mut c = Part::new("dressing", name);
            let slot = c.material(Material::plastic(Vec3::ONE, 0.5));
            c.add(slot, &mesh::cuboid(Vec3::new(0.0, 1.1, 0.0), Vec3::new(x, 1.2, 0.1)));
            c
        };
        a.dress(Dressing::new(cable("cord", 1.0), &[p, q]));
        a.dress(Dressing::new(cable("hanging", 0.3), &[p]).unless(&[q]));
        a.validate().unwrap();
        let mut sub = Assembly::new("outer", "outer");
        let k = sub.part(block("frame", 2.0));
        let f = sub.place(k, Affine3A::IDENTITY, &[]);
        sub.insert(a, Affine3A::from_translation(Vec3::Y * 2.0), 0, &[f]);
        sub.recenter();
        sub.validate().unwrap();
        assert_eq!(sub.dressings[0].needs, vec![2, 3], "remapped with the members");
        let built = sub.build(&sub.complete());
        assert_eq!(built.dressing.len(), 1, "the cord, not the hanging one");
        let d = built.dressing[0];
        assert!(built.part.pieces[d].dressing && built.members.iter().all(|m| !m.pieces.contains(&d)));
        assert!(built.part.to_model().pieces[d].dressing);
        let cord = built.part.pieces[d].bounds();
        let plug = built.part.pieces[built.members[2].pieces[0]].bounds();
        assert!((cord.min.y - plug.min.y - 0.1).abs() < 1e-5, "{cord:?} {plug:?}");
        let mut one = sub.complete();
        one[3] = false;
        let built = sub.build(&one);
        assert_eq!(built.dressing.len(), 1);
        assert!((built.part.pieces[built.dressing[0]].bounds().max.x - cord.min.x - 0.3).abs() < 1e-5, "the hanging one");
        one[2] = false;
        assert!(sub.build(&one).dressing.is_empty());
    }

    #[test]
    fn members_draw_their_parts_joints_at_rest_as_asked() {
        let mut a = Assembly::new("test", "rests");
        let mut p = block("hinged", 1.0);
        let leaf = p.joint("leaf", Joint::revolute("leaf", 0, 0, Vec3::X, Vec3::ZERO, 0.0..1.0));
        let slot = p.material_on(leaf, Material::plastic(Vec3::ONE, 0.5));
        p.add(slot, &mesh::cuboid(Vec3::new(0.0, 1.0, 0.0), Vec3::new(1.0, 3.0, 1.0)));
        let k = a.part(p);
        let (shut, free) = (a.place(k, Affine3A::IDENTITY, &[]), a.place(k, Affine3A::from_translation(Vec3::X * 3.0), &[]));
        a.joint_rest(shut, "leaf", 0.8);
        let built = a.build(&a.complete());
        let rest = |m: usize| built.part.articulation.joints[built.members.iter().find(|b| b.member == m).unwrap().joints[0]].rest;
        assert_eq!((rest(shut), rest(free)), (0.8, 0.0));
        assert_eq!(a.parts.len(), 1, "one part for both");
    }

    #[test]
    fn boxed_members_collide_as_their_base_link() {
        let mut a = Assembly::new("test", "boxed");
        let mut p = block("hinged", 1.0);
        let leaf = p.joint("leaf", Joint::revolute("leaf", 0, 0, Vec3::X, Vec3::ZERO, 0.0..1.0));
        let slot = p.material_on(leaf, Material::plastic(Vec3::ONE, 0.5));
        p.add(slot, &mesh::cuboid(Vec3::new(0.0, 1.0, 0.0), Vec3::new(1.0, 3.0, 1.0)));
        let k = a.part(p);
        let m = a.place(k, Affine3A::from_translation(Vec3::X), &[]);
        a.collide_box(m);
        let hulls = a.members[m].hulls.clone().unwrap();
        assert_eq!(hulls.len(), 1);
        let b = rrender_model::Aabb::from_points(&hulls[0]);
        assert!(b.min.abs_diff_eq(Vec3::X, 1e-6) && b.max.abs_diff_eq(Vec3::new(2.0, 1.0, 1.0), 1e-6), "base link only");
        a.uncollided(m);
        assert!(a.members[m].hulls.as_ref().is_some_and(Vec::is_empty));
        a.collide_on(m, leaf, vec![hull::cuboid(Vec3::new(1.0, 1.0, 0.0), Vec3::new(2.0, 3.0, 1.0))]);
        a.recenter();
        let built = a.build(&a.complete()).part;
        let (b, h) = (built.bounds(), rrender_model::Aabb::from_points(&a.members[m].link_hulls[0].1[0]));
        assert!(h.min.abs_diff_eq(b.min + Vec3::Y, 1e-5) && h.max.abs_diff_eq(b.max, 1e-5), "{h:?} in {b:?}");
    }

    #[test]
    fn exploded_members_back_out_further_than_what_they_hold() {
        let mut a = Assembly::new("test", "exploded");
        let housing = a.part(block("housing", 1.0));
        let mut cover = Part::new("block", "cover");
        let slot = cover.material(Material::plastic(Vec3::ONE, 0.5));
        cover.add(slot, &mesh::cuboid(Vec3::ZERO, Vec3::new(1.0, 0.1, 1.0)));
        let cover = a.part(cover);
        let mut screw = Part::new("screw", "screw");
        let slot = screw.material(Material::plastic(Vec3::ONE, 0.5));
        screw.add(slot, &mesh::cuboid(Vec3::new(-0.03, 0.0, -0.03), Vec3::new(0.03, 0.4, 0.03)));
        screw.add(slot, &mesh::cuboid(Vec3::new(-0.06, 0.4, -0.06), Vec3::new(0.06, 0.45, 0.06)));
        let screw = a.part(screw);
        let sensor = a.part(block("sensor", 0.2));
        let h = a.place(housing, Affine3A::IDENTITY, &[]);
        let c = a.place(cover, Affine3A::from_translation(Vec3::Y), &[h]);
        let s = a.place(screw, Affine3A::from_translation(Vec3::new(0.5, 0.7, 0.5)), &[c]);
        a.place(sensor, Affine3A::from_translation(Vec3::new(1.0, 0.4, 0.4)), &[h]);
        let built = a.build(&a.complete());
        let offsets = a.explode(&built, &built.part.articulation.link_transforms(&[]));
        assert_eq!(offsets[h], Vec3::ZERO, "the base stays");
        assert!(offsets[c].y > 0.0 && offsets[c].x.abs() < 1e-6 && offsets[c].z.abs() < 1e-6, "the cover lifts off: {}", offsets[c]);
        assert!(offsets[s].x.abs() < 1e-6 && offsets[s].z.abs() < 1e-6, "the screw backs out along its axis: {}", offsets[s]);
        assert!(0.7 + offsets[s].y > 1.1 + offsets[c].y + 0.01, "{} over {}", offsets[s], offsets[c]);
        assert!(offsets[3].x > 0.0 && offsets[3].y.abs() < 1e-6, "the sensor moves off the side: {}", offsets[3]);
        let size = (built.part.bounds().max - built.part.bounds().min).length();
        assert!(offsets.iter().all(|o| o.length() < 2.0 * size), "none flies far away: {offsets:?}");
    }

    fn boxes(name: &str, boxes: &[(Vec3, Vec3)]) -> Part {
        let mut p = Part::new("block", name);
        let slot = p.material(Material::plastic(Vec3::ONE, 0.5));
        for &(lo, hi) in boxes {
            p.add(slot, &mesh::cuboid(lo, hi));
            p.hull(hull::cuboid(lo, hi));
        }
        p
    }

    #[test]
    fn exploded_insides_leave_through_the_open_side_and_the_door_goes_ahead() {
        let mut a = Assembly::new("test", "cabinet");
        let walls = [
            (Vec3::ZERO, Vec3::new(1.0, 1.0, 0.02)),
            (Vec3::ZERO, Vec3::new(0.02, 1.0, 0.5)),
            (Vec3::new(0.98, 0.0, 0.0), Vec3::new(1.0, 1.0, 0.5)),
            (Vec3::ZERO, Vec3::new(1.0, 0.02, 0.5)),
            (Vec3::new(0.0, 0.98, 0.0), Vec3::new(1.0, 1.0, 0.5)),
        ];
        let cabinet = a.part(boxes("cabinet", &walls));
        let plate = a.part(boxes("plate", &[(Vec3::new(0.05, 0.05, 0.02), Vec3::new(0.95, 0.95, 0.04))]));
        let device = a.part(boxes("device", &[(Vec3::new(0.3, 0.3, 0.04), Vec3::new(0.6, 0.6, 0.2))]));
        let door = a.part(boxes("door", &[(Vec3::new(0.0, 0.0, 0.5), Vec3::new(1.0, 1.0, 0.52))]));
        let c = a.place(cabinet, Affine3A::IDENTITY, &[]);
        let p = a.place(plate, Affine3A::IDENTITY, &[c]);
        let d = a.place(device, Affine3A::IDENTITY, &[p]);
        let door = a.place(door, Affine3A::IDENTITY, &[c]);
        let built = a.build(&a.complete());
        let o = a.explode(&built, &built.part.articulation.link_transforms(&[]));
        assert_eq!(o[c], Vec3::ZERO);
        for m in [p, d, door] {
            assert!(o[m].x.abs() < 1e-6 && o[m].y.abs() < 1e-6 && o[m].z > 0.0, "member {m} leaves through the front: {}", o[m]);
        }
        assert!(0.02 + o[p].z > 0.5, "the plate comes out of the cabinet: {}", o[p]);
        assert!(o[d].z > o[p].z, "the device comes off the plate: {} {}", o[d], o[p]);
        assert!(0.5 + o[door].z > 0.2 + o[d].z, "the door is ahead of the device: {} {}", o[door], o[d]);
    }

    #[test]
    fn exploded_slides_leave_their_guides_and_repeated_subassemblies_move_whole() {
        let mut a = Assembly::new("test", "slides");
        let base = a.part(boxes("base", &[(Vec3::new(0.0, -0.02, 0.0), Vec3::new(1.0, 0.0, 1.0))]));
        let rail = a.part(boxes("rail", &[(Vec3::new(-0.05, 0.0, 0.0), Vec3::new(0.05, 0.04, 1.0))]));
        let b = a.place(base, Affine3A::IDENTITY, &[]);
        let mut carriage = Assembly::new("carriage", "carriage");
        let slide = carriage.joint("slide", Joint::prismatic("slide", 0, 0, Vec3::Z, 0.0..0.8));
        let block = carriage.part(boxes("carriage", &[(Vec3::new(-0.1, 0.04, 0.1), Vec3::new(0.1, 0.1, 0.3))]));
        let cap = carriage.part(boxes("cap", &[(Vec3::new(-0.05, 0.1, 0.15), Vec3::new(0.05, 0.12, 0.25))]));
        let k = carriage.place_on(slide, block, Affine3A::IDENTITY, &[]);
        carriage.place_on(slide, cap, Affine3A::IDENTITY, &[k]);
        let mut rails = Vec::new();
        let mut carriages = Vec::new();
        for x in [0.25, 0.75] {
            let at = Affine3A::from_translation(Vec3::X * x);
            let r = a.place(rail, at, &[b]);
            rails.push(r);
            carriages.push(a.insert(carriage.clone(), at, 0, &[r]));
        }
        let built = a.build(&a.complete());
        let o = a.explode(&built, &built.part.articulation.link_transforms(&[0.0, 0.0]));
        for r in rails {
            assert_eq!(o[r], Vec3::ZERO, "the rails stay");
        }
        for m in carriages {
            assert!(o[m[0]].x.abs() < 1e-6 && o[m[0]].y.abs() < 1e-6 && o[m[0]].z > 0.0, "the carriage slides along its rail: {}", o[m[0]]);
            assert_eq!(o[m[1]], o[m[0]], "the cap stays on its carriage");
        }
    }
}
