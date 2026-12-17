use std::collections::HashMap;
use std::path::PathBuf;
use std::sync::Arc;

use glam::{Affine3A, Quat, Vec2, Vec3};
use rapier3d::parry::transformation::vhacd::{VHACD, VHACDParameters};
use rapier3d::prelude::{
    ColliderBuilder, FixedJointBuilder, PhysicsWorld, PrismaticJointBuilder, RevoluteJointBuilder, RigidBodyBuilder, RigidBodyHandle,
    SharedShape,
};

use crate::stage::Support;
use rrender::{InstanceId, MeshId, Result, Scene};
use rrender_model::articulation::{JointKind, Links};
use rrender_model::{Aabb, Rng};

#[derive(Clone, Debug)]
pub struct DropSettings {
    pub friction: f32,
    pub restitution: f32,
    pub density: f32,
    pub angular_damping: f32,
    pub linear_damping: f32,
    pub max_time: f32,
    pub settle_time: f32,
    pub keep_margin: f32,
    pub max_penetration: f32,
    pub cleanup_rounds: u32,
    pub concavity: f32,
    pub dt: f32,
    pub rest_distance: f32,
    pub ccd: bool,
    pub solver_iterations: usize,
    pub contact_frequency: f32,
    pub joint_friction: f32,
}

impl Default for DropSettings {
    fn default() -> Self {
        Self {
            friction: 0.7,
            restitution: 0.1,
            density: 500.0,
            angular_damping: 5.0,
            linear_damping: 0.2,
            max_time: 4.0,
            settle_time: 1.5,
            keep_margin: 1.3,
            max_penetration: 0.003,
            cleanup_rounds: 3,
            concavity: 0.01,
            dt: 1.0 / 120.0,
            rest_distance: 0.001,
            ccd: true,
            solver_iterations: 4,
            contact_frequency: 90.0,
            joint_friction: 0.02,
        }
    }
}

pub struct Physics {
    shapes: HashMap<MeshId, SharedShape>,
    given: HashMap<InstanceId, Option<SharedShape>>,
    cache_dir: Option<PathBuf>,
    pub settings: DropSettings,
}

impl Physics {
    pub fn new(cache_dir: Option<PathBuf>) -> Self {
        Self { shapes: HashMap::new(), given: HashMap::new(), cache_dir, settings: DropSettings::default() }
    }

    pub fn prepare(&mut self, scene: &Scene, meshes: &[MeshId]) -> Result<()> {
        let mut missing: Vec<MeshId> = meshes.iter().copied().filter(|m| !self.shapes.contains_key(m)).collect();
        missing.sort_unstable_by_key(|m| m.0);
        missing.dedup();
        let concavity = self.settings.concavity;
        let cache_dir = self.cache_dir.clone();
        let hulls = rrender_model::par_map(&missing, |&m| decompose(scene, m, concavity, cache_dir.as_deref()));
        for (m, hulls) in missing.into_iter().zip(hulls) {
            let parts: Vec<_> = hulls?
                .iter()
                .filter_map(|points| SharedShape::convex_hull(&points.iter().map(|&p| v(p)).collect::<Vec<_>>()))
                .map(|s| (rapier3d::math::Pose::IDENTITY, s))
                .collect();
            if parts.is_empty() {
                return Err(rrender::Error::InvalidInput(format!("mesh {} has no volume to collide with", m.0)));
            }
            self.shapes.insert(m, SharedShape::compound(parts));
        }
        Ok(())
    }

    pub fn set_hulls(&mut self, copies: &[Vec<InstanceId>], hulls: &[Vec<Vec3>]) -> Result<()> {
        let parts: Vec<_> = hulls
            .iter()
            .filter_map(|points| SharedShape::convex_hull(&simplify_hull(points).iter().map(|&p| v(p)).collect::<Vec<_>>()))
            .map(|s| (rapier3d::math::Pose::IDENTITY, s))
            .collect();
        if parts.is_empty() && !hulls.is_empty() {
            return Err(rrender::Error::InvalidInput("no convex hull has volume".into()));
        }
        let shape = (!parts.is_empty()).then(|| SharedShape::compound(parts));
        for copy in copies {
            for (k, &i) in copy.iter().enumerate() {
                self.given.insert(i, shape.clone().filter(|_| k == 0));
            }
        }
        Ok(())
    }

    fn shape_of(&self, scene: &Scene, i: InstanceId) -> Option<(rapier3d::math::Pose, SharedShape)> {
        match self.given.get(&i) {
            Some(shape) => shape.clone().map(|s| (rapier3d::math::Pose::IDENTITY, s)),
            None => {
                let inst = scene.instance(i);
                Some((pose(inst.local), self.shapes[&inst.mesh].clone()))
            }
        }
    }

    fn decomposed<'a>(&self, scene: &Scene, instances: impl Iterator<Item = &'a InstanceId>) -> Vec<MeshId> {
        instances.filter(|i| !self.given.contains_key(i)).map(|&i| scene.instance(i).mesh).collect()
    }

    pub fn set_linked_hulls(&mut self, copies: &[Vec<InstanceId>], hulls: &[Vec<Vec3>], links: Option<&Links>) -> Result<()> {
        let Some(links) = links else { return self.set_hulls(copies, hulls) };
        for link in 0..links.articulation.links.len() {
            let of_link: Vec<Vec<InstanceId>> = copies
                .iter()
                .map(|parts| parts.iter().zip(&links.of_part).filter(|(_, l)| **l == link).map(|(p, _)| *p).collect())
                .collect();
            let link_hulls: Vec<Vec<Vec3>> =
                hulls.iter().zip(&links.of_hull).filter(|(_, l)| **l == link).map(|(h, _)| h.clone()).collect();
            self.set_hulls(&of_link, &link_hulls)?;
        }
        Ok(())
    }

    pub fn drop_objects(&mut self, scene: &mut Scene, objects: &[Vec<InstanceId>], site: &Support, rng: &mut Rng) -> Result<usize> {
        Ok(self.start_drop(scene, objects, site, rng)?.finish(scene))
    }

    fn start_drop(&mut self, scene: &Scene, objects: &[Vec<InstanceId>], site: &Support, rng: &mut Rng) -> Result<Drop> {
        let objects: Vec<DropObject> = objects.iter().map(|parts| DropObject { parts: parts.clone(), links: None }).collect();
        self.start_drop_linked(scene, &objects, site, rng)
    }

    pub fn start_drop_linked(&mut self, scene: &Scene, objects: &[DropObject], site: &Support, rng: &mut Rng) -> Result<Drop> {
        let meshes = self.decomposed(scene, objects.iter().flat_map(|o| &o.parts));
        rrender::timing::time("scene.physics.decompose", || self.prepare(scene, &meshes))?;
        let s = self.settings.clone();
        let mut world = new_world(&s);
        let frame = site.frame();
        let half = site.half;
        let radius: Vec<f32> = objects.iter().map(|o| crate::stage::parts_radius(scene, &o.parts)).collect();
        let reach = radius.iter().copied().fold(0.02f32, f32::max);
        let wall_height = (2.0 * reach * (objects.len() as f32).cbrt() * 2.0 + 0.5).min(0.5 * site.clearance);
        let walls = add_site(&mut world, site, wall_height, s.friction);

        let poses: Vec<LinkPoses> = objects.iter().map(LinkPoses::of).collect();
        let start = start_poses(scene, objects, &poses, site, rng);
        let mut bodies = Vec::with_capacity(objects.len());
        for (k, o) in objects.iter().enumerate() {
            let Some((local, rotation)) = start[k] else {
                bodies.push(Body {
                    parts: o.parts.clone(),
                    part_link: poses[k].of_part.clone(),
                    links: Vec::new(),
                    shapes: Vec::new(),
                    joints: None,
                });
                continue;
            };
            let position = frame.transform_point3(local);
            let pose = Affine3A::from_rotation_translation(Quat::from_rotation_y(site.yaw) * rotation, position);
            let spin = v(Vec3::new(rng.f32() - 0.5, rng.f32() - 0.5, rng.f32() - 0.5) * 2.0);
            let (handles, shapes) = self.add_links(&mut world, scene, o, &poses[k], pose, spin);
            let joints = o.links.as_ref().map(|(links, q0)| {
                let free = add_joints(&mut world, &links.articulation, &handles, &poses[k].transforms, s.joint_friction);
                (links.clone(), q0.clone(), free)
            });
            bodies.push(Body { parts: o.parts.clone(), part_link: poses[k].of_part.clone(), links: handles, shapes, joints });
        }
        let steps_left = steps(s.max_time, s.dt);
        Ok(Drop {
            world,
            bodies,
            walls,
            phase: Phase::Falling,
            steps_left,
            checkpoint: Vec::new(),
            since_check: 0,
            cleanups: 0,
            keep: half * s.keep_margin,
            to_site: frame.inverse(),
            settings: s,
        })
    }

    fn add_links(
        &self,
        world: &mut PhysicsWorld,
        scene: &Scene,
        o: &DropObject,
        poses: &LinkPoses,
        pose: Affine3A,
        spin: rapier3d::math::Vector,
    ) -> (Vec<RigidBodyHandle>, Vec<(usize, rapier3d::math::Pose, SharedShape)>) {
        let s = &self.settings;
        let mut handles = Vec::with_capacity(poses.transforms.len());
        let mut shapes = Vec::new();
        for (l, t) in poses.transforms.iter().enumerate() {
            let (_, r, p) = (pose * *t).to_scale_rotation_translation();
            let body = RigidBodyBuilder::dynamic()
                .pose(rapier3d::math::Pose::from_parts(v(p), q(r)))
                .angvel(spin)
                .angular_damping(s.angular_damping)
                .linear_damping(s.linear_damping)
                .ccd_enabled(s.ccd);
            let handle = world.insert_body(body);
            let link_shapes: Vec<_> =
                o.parts.iter().zip(&poses.of_part).filter(|&(_, &pl)| pl == l).filter_map(|(&p, _)| self.shape_of(scene, p)).collect();
            if link_shapes.is_empty() {
                world.insert_collider(ColliderBuilder::ball(0.002).density(s.density).build(), Some(handle));
            }
            for (at, shape) in link_shapes {
                let collider =
                    ColliderBuilder::new(shape.clone()).position(at).friction(s.friction).restitution(s.restitution).density(s.density);
                world.insert_collider(collider.build(), Some(handle));
                shapes.push((l, at, shape));
            }
            handles.push(handle);
        }
        (handles, shapes)
    }

    pub fn hulls(&self, scene: &Scene, mesh: MeshId) -> Result<Vec<Vec<Vec3>>> {
        decompose(scene, mesh, self.settings.concavity, self.cache_dir.as_deref())
    }

    #[cfg(test)]
    fn fit_error(&mut self, scene: &Scene, mesh: MeshId) -> Result<[f32; 3]> {
        let pieces: Vec<_> = self.hulls(scene, mesh)?.iter().filter_map(|h| hull_planes(h)).collect();
        let outside = |p: Vec3| {
            pieces.iter().map(|planes| planes.iter().map(|&(n, d)| n.dot(p) - d).fold(f32::MIN, f32::max).max(0.0)).fold(f32::MAX, f32::min)
        };
        let mut d: Vec<f32> = scene.mesh(mesh).positions.iter().map(|&p| outside(p)).collect();
        d.sort_by(f32::total_cmp);
        let at = |q: f32| d[((d.len() - 1) as f32 * q) as usize];
        Ok([at(0.5), at(0.99), at(1.0)])
    }

    #[cfg(test)]
    fn penetrations(&mut self, scene: &Scene, objects: &[Vec<InstanceId>], threshold: f32) -> Result<Vec<(usize, usize, f32)>> {
        let meshes = self.decomposed(scene, objects.iter().flatten());
        self.prepare(scene, &meshes)?;
        let posed: Vec<Option<Posed>> = objects
            .iter()
            .map(|parts| {
                let inst = scene.instance(parts[0]);
                let (_, r, t) = inst.transform.to_scale_rotation_translation();
                let pose = rapier3d::math::Pose::from_parts(v(t), q(r));
                inst.visible.then(|| Posed {
                    shapes: parts.iter().filter_map(|&p| self.shape_of(scene, p)).map(|(at, s)| (pose * at, s)).collect(),
                })
            })
            .collect();
        Ok(penetrating_pairs(&posed, threshold))
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Phase {
    Falling,
    Settling,
    Done,
}

#[derive(Clone, Debug)]
pub struct DropObject {
    pub parts: Vec<InstanceId>,
    pub links: Option<(Arc<Links>, Vec<f32>)>,
}

struct LinkPoses {
    transforms: Vec<Affine3A>,
    of_part: Vec<usize>,
}

impl LinkPoses {
    fn of(o: &DropObject) -> Self {
        match &o.links {
            Some((links, q)) => Self { transforms: links.articulation.link_transforms(q), of_part: links.of_part.clone() },
            None => Self { transforms: vec![Affine3A::IDENTITY], of_part: vec![0; o.parts.len()] },
        }
    }
}

fn new_world(s: &DropSettings) -> PhysicsWorld {
    let mut world = PhysicsWorld::new();
    world.gravity = v(Vec3::new(0.0, -9.81, 0.0));
    let ip = &mut world.integration_parameters;
    ip.length_unit = 0.1;
    ip.dt = s.dt;
    ip.num_solver_iterations = s.solver_iterations.max(1);
    ip.contact_softness.natural_frequency = s.contact_frequency;
    ip.static_contact_softness.natural_frequency = 2.0 * s.contact_frequency;
    world
}

fn add_site(world: &mut PhysicsWorld, site: &Support, wall_height: f32, friction: f32) -> Vec<RigidBodyHandle> {
    let frame = site.frame();
    let half = site.half;
    let fixed = |t: Affine3A| RigidBodyBuilder::fixed().pose(pose(t));
    let surface = site.surface.max(half);
    world.insert(
        fixed(frame * Affine3A::from_translation(Vec3::new(0.0, -0.5, 0.0))),
        ColliderBuilder::cuboid(surface.x, 0.5, surface.y).friction(friction),
    );
    for &(obstacle, size) in &site.obstacles {
        world.insert(fixed(obstacle), ColliderBuilder::cuboid(size.x, size.y, size.z).friction(friction));
    }
    let mut walls = Vec::new();
    for (offset, size) in [
        (Vec3::new(half.x + 0.05, 0.0, 0.0), Vec3::new(0.05, wall_height, half.y + 0.1)),
        (Vec3::new(-half.x - 0.05, 0.0, 0.0), Vec3::new(0.05, wall_height, half.y + 0.1)),
        (Vec3::new(0.0, 0.0, half.y + 0.05), Vec3::new(half.x + 0.1, wall_height, 0.05)),
        (Vec3::new(0.0, 0.0, -half.y - 0.05), Vec3::new(half.x + 0.1, wall_height, 0.05)),
    ] {
        let wall = world.insert_body(fixed(frame * Affine3A::from_translation(Vec3::new(0.0, wall_height, 0.0) + offset)));
        world.insert_collider(ColliderBuilder::cuboid(size.x, size.y, size.z).friction(friction).build(), Some(wall));
        walls.push(wall);
    }
    walls
}

fn start_poses(scene: &Scene, objects: &[DropObject], poses: &[LinkPoses], site: &Support, rng: &mut Rng) -> Vec<Option<(Vec3, Quat)>> {
    const SPOTS: usize = 64;
    const GAP: f32 = 0.005;
    let half = site.half;
    let mut order: Vec<usize> = (0..objects.len()).collect();
    rng.shuffle(&mut order);
    let mut placed: Vec<Aabb> = Vec::new();
    let mut start = vec![None; objects.len()];
    let rotated = |k: usize, rotation: Quat| {
        objects[k]
            .parts
            .iter()
            .zip(&poses[k].of_part)
            .map(|(&p, &l)| {
                scene
                    .mesh_bounds(scene.instance(p).mesh)
                    .transform(&(Affine3A::from_quat(rotation) * poses[k].transforms[l] * scene.instance(p).local))
            })
            .fold(Aabb::EMPTY, Aabb::union)
    };
    for &k in &order {
        let fits = |b: &Aabb| b.max.y - b.min.y + 0.01 <= site.clearance;
        let footprint = |b: &Aabb| (b.max.x - b.min.x) * (b.max.z - b.min.z);
        let candidates = (0..8).map(|_| rng.rotation()).map(|r| (r, rotated(k, r)));
        let chosen = if site.clearance.is_finite() {
            candidates.filter(|(_, b)| fits(b)).min_by(|a, b| footprint(&a.1).total_cmp(&footprint(&b.1)))
        } else {
            candidates.take(1).next()
        };
        let (rotation, bounds) = chosen.unwrap_or_else(|| {
            let r = Quat::from_rotation_y(rng.f32() * std::f32::consts::TAU);
            (r, rotated(k, r))
        });
        let lo = -half - Vec2::new(bounds.min.x, bounds.min.z);
        let hi = half - Vec2::new(bounds.max.x, bounds.max.z);
        let mut lowest = Vec3::INFINITY;
        for _ in 0..SPOTS {
            let mut along = |lo: f32, hi: f32| if lo < hi { rng.range(&(lo..hi)) } else { (lo + hi) * 0.5 };
            let (x, z) = (along(lo.x, hi.x), along(lo.y, hi.y));
            let (min, max) = (bounds.min + Vec3::new(x, 0.0, z), bounds.max + Vec3::new(x, 0.0, z));
            let mut y = 0.01 - bounds.min.y;
            for p in &placed {
                if min.x < p.max.x + GAP && max.x > p.min.x - GAP && min.z < p.max.z + GAP && max.z > p.min.z - GAP {
                    y = y.max(p.max.y + GAP - bounds.min.y);
                }
            }
            if y < lowest.y {
                lowest = Vec3::new(x, y, z);
            }
        }
        if lowest.y + bounds.max.y <= site.clearance {
            placed.push(Aabb { min: bounds.min + lowest, max: bounds.max + lowest });
            start[k] = Some((lowest, rotation));
        }
    }
    start
}

fn add_joints(
    world: &mut PhysicsWorld,
    articulation: &rrender_model::articulation::Articulation,
    handles: &[RigidBodyHandle],
    transforms: &[Affine3A],
    damping: f32,
) -> Vec<bool> {
    let free = articulation.free();
    for (j, joint) in articulation.joints.iter().enumerate() {
        let (parent, child) = (handles[joint.parent], handles[joint.child]);
        let built: rapier3d::prelude::GenericJoint = if free[j] {
            match joint.kind {
                JointKind::Revolute => {
                    let mut b = RevoluteJointBuilder::new(v(joint.axis))
                        .local_anchor1(v(joint.origin))
                        .local_anchor2(v(joint.origin))
                        .contacts_enabled(false)
                        .motor_velocity(0.0, damping);
                    if !joint.continuous() {
                        b = b.limits([joint.limits.start, joint.limits.end]);
                    }
                    b.into()
                }
                _ => PrismaticJointBuilder::new(v(joint.axis))
                    .contacts_enabled(false)
                    .limits([joint.limits.start, joint.limits.end])
                    .motor_velocity(0.0, damping)
                    .into(),
            }
        } else {
            let rel = transforms[joint.parent].inverse() * transforms[joint.child];
            FixedJointBuilder::new().local_frame1(pose(rel)).contacts_enabled(false).into()
        };
        world.insert_impulse_joint(parent, child, built);
    }
    free
}

struct Body {
    parts: Vec<InstanceId>,
    part_link: Vec<usize>,
    links: Vec<RigidBodyHandle>,
    shapes: Vec<(usize, rapier3d::math::Pose, SharedShape)>,
    joints: Option<(Arc<Links>, Vec<f32>, Vec<bool>)>,
}

pub struct Drop {
    world: PhysicsWorld,
    bodies: Vec<Body>,
    walls: Vec<RigidBodyHandle>,
    phase: Phase,
    steps_left: usize,
    checkpoint: Vec<rapier3d::math::Pose>,
    since_check: usize,
    cleanups: u32,
    keep: Vec2,
    to_site: Affine3A,
    settings: DropSettings,
}

#[derive(Clone, Debug)]
pub struct Snapshot {
    pub objects: Vec<(Vec<(InstanceId, Affine3A)>, bool)>,
    pub done: bool,
}

impl Snapshot {
    pub fn apply(&self, scene: &mut Scene) -> usize {
        for (parts, show) in &self.objects {
            for &(id, transform) in parts {
                let inst = scene.instance_mut(id);
                (inst.transform, inst.visible) = (transform, *show);
            }
        }
        self.objects.iter().filter(|o| o.1).count()
    }
}

impl Drop {
    pub fn step(&mut self, n: usize) -> bool {
        for _ in 0..n {
            if self.phase == Phase::Done {
                break;
            }
            self.world.step();
            rrender::timing::count("scene.physics", 1);
            self.steps_left = self.steps_left.saturating_sub(1);
            self.since_check += 1;
            let window = steps(0.25, self.settings.dt);
            let at_rest = self.since_check >= window && {
                self.since_check = 0;
                let poses: Vec<_> = self.bodies.iter().flat_map(|b| &b.links).map(|&h| *self.world.bodies[h].position()).collect();
                let rest = self.settings.rest_distance;
                let still = poses.len() == self.checkpoint.len()
                    && poses.iter().zip(&self.checkpoint).all(|(a, b)| {
                        (a.translation - b.translation).length() < rest && a.rotation.angle_between(b.rotation) < rest * 10.0
                    });
                self.checkpoint = poses;
                still
            };
            if at_rest || self.steps_left == 0 {
                (self.since_check, self.checkpoint) = (0, Vec::new());
                self.next_phase();
            }
        }
        self.phase == Phase::Done
    }

    pub fn finish(mut self, scene: &mut Scene) -> usize {
        let _t = rrender::timing::span("scene.physics");
        while !self.step(256) {}
        drop(_t);
        self.snapshot().apply(scene)
    }

    pub fn snapshot(&self) -> Snapshot {
        let done = self.phase == Phase::Done;
        let pose = |h: RigidBodyHandle| {
            let body = &self.world.bodies[h];
            let (t, r) = (body.translation(), *body.rotation());
            Affine3A::from_rotation_translation(Quat::from_xyzw(r.x, r.y, r.z, r.w).normalize(), Vec3::new(t.x, t.y, t.z))
        };
        let objects =
            self.bodies
                .iter()
                .map(|b| {
                    if b.links.is_empty() {
                        return (b.parts.iter().map(|&p| (p, Affine3A::IDENTITY)).collect(), false);
                    }
                    let links: Vec<Affine3A> = b.links.iter().map(|&h| pose(h)).collect();
                    let base_pose = links[0];
                    let transforms: Vec<Affine3A> =
                        match &b.joints {
                            Some((l, q0, free)) if done => {
                                let a = &l.articulation;
                                let simulated: Vec<f32> =
                                    a.joints
                                        .iter()
                                        .enumerate()
                                        .map(|(j, joint)| {
                                            if free[j] { joint.value_of(links[joint.parent].inverse() * links[joint.child]) } else { q0[j] }
                                        })
                                        .collect();
                                let exact = a.link_transforms(&simulated);
                                b.part_link.iter().map(|&l| base_pose * exact[l]).collect()
                            }
                            _ => b.part_link.iter().map(|&l| links[l]).collect(),
                        };
                    let p: Vec3 = base_pose.translation.into();
                    let local = self.to_site.transform_point3(p);
                    let inside = local.x.abs() <= self.keep.x && local.z.abs() <= self.keep.y;
                    let show = !done || (inside && local.y > -0.05 && p.is_finite());
                    (b.parts.iter().copied().zip(transforms).collect(), show)
                })
                .collect();
        Snapshot { objects, done }
    }

    fn next_phase(&mut self) {
        let settle = steps(self.settings.settle_time, self.settings.dt);
        match self.phase {
            Phase::Falling => {
                for wall in self.walls.drain(..) {
                    self.world.remove_body_with_colliders(wall, true);
                }
                self.world.wake_up_all(true);
                (self.phase, self.steps_left) = (Phase::Settling, settle);
            }
            Phase::Settling => {
                let removed = self.remove_overlapping();
                if removed > 0 && self.cleanups < self.settings.cleanup_rounds {
                    self.cleanups += 1;
                    self.world.wake_up_all(true);
                    self.steps_left = settle;
                } else {
                    self.phase = Phase::Done;
                }
            }
            Phase::Done => {}
        }
    }

    fn remove_overlapping(&mut self) -> usize {
        let posed: Vec<Option<Posed>> = self
            .bodies
            .iter()
            .map(|b| {
                (!b.links.is_empty()).then(|| Posed {
                    shapes: b.shapes.iter().map(|(l, at, s)| (*self.world.bodies[b.links[*l]].position() * *at, s.clone())).collect(),
                })
            })
            .collect();
        let mass = |b: &Body, world: &PhysicsWorld| b.links.iter().map(|&h| world.bodies[h].mass()).sum::<f32>();
        let mut removed = 0;
        for (i, j, _) in penetrating_pairs(&posed, self.settings.max_penetration) {
            if self.bodies[i].links.is_empty() || self.bodies[j].links.is_empty() {
                continue;
            }
            let lighter = if mass(&self.bodies[i], &self.world) <= mass(&self.bodies[j], &self.world) { i } else { j };
            for handle in std::mem::take(&mut self.bodies[lighter].links) {
                self.world.remove_body_with_colliders(handle, true);
            }
            removed += 1;
        }
        removed
    }
}

struct Posed {
    shapes: Vec<(rapier3d::math::Pose, SharedShape)>,
}

fn penetrating_pairs(objects: &[Option<Posed>], threshold: f32) -> Vec<(usize, usize, f32)> {
    let boxes: Vec<Vec<rapier3d::parry::bounding_volume::Aabb>> =
        objects.iter().map(|o| o.as_ref().map_or(Vec::new(), |o| o.shapes.iter().map(|(p, s)| s.compute_aabb(p)).collect())).collect();
    let mut out = Vec::new();
    for (i, a) in objects.iter().enumerate() {
        let Some(a) = a else { continue };
        for (j, b) in objects.iter().enumerate().skip(i + 1) {
            let Some(b) = b else { continue };
            let mut deepest = 0.0f32;
            for ((pa, sa), ba) in a.shapes.iter().zip(&boxes[i]) {
                for ((pb, sb), bb) in b.shapes.iter().zip(&boxes[j]) {
                    if !rapier3d::parry::bounding_volume::BoundingVolume::intersects(ba, bb) {
                        continue;
                    }
                    deepest = deepest.max(overlap(pa, sa, pb, sb));
                }
            }
            if deepest > threshold {
                out.push((i, j, deepest));
            }
        }
    }
    out.sort_by(|x, y| y.2.total_cmp(&x.2));
    out
}

fn one_way(pa: &rapier3d::math::Pose, sa: &SharedShape, pb: &rapier3d::math::Pose, sb: &SharedShape) -> f32 {
    match rapier3d::parry::query::contact(pa, sa.as_ref(), pb, sb.as_ref(), 0.0) {
        Ok(Some(c)) => -c.dist,
        _ => 0.0,
    }
}

fn overlap(pa: &rapier3d::math::Pose, sa: &SharedShape, pb: &rapier3d::math::Pose, sb: &SharedShape) -> f32 {
    one_way(pa, sa, pb, sb).min(one_way(pb, sb, pa, sa))
}

fn steps(seconds: f32, dt: f32) -> usize {
    (seconds / dt).ceil() as usize
}

fn decompose(scene: &Scene, mesh: MeshId, concavity: f32, cache_dir: Option<&std::path::Path>) -> Result<Vec<Vec<Vec3>>> {
    let m = scene.mesh(mesh);
    let key = cache_key(&m.positions, &m.indices, concavity);
    let path = cache_dir.map(|d| d.join(format!("{key:016x}.hulls")));
    if let Some(hulls) = path.as_ref().and_then(|p| std::fs::read(p).ok()).and_then(|b| read_hulls(&b)) {
        return Ok(hulls);
    }
    let points: Vec<_> = m.positions.iter().map(|&p| v(p)).collect();
    let indices: Vec<[u32; 3]> = m.indices.as_chunks::<3>().0.to_vec();
    let params = VHACDParameters { concavity, ..Default::default() };
    let hulls: Vec<Vec<Vec3>> = VHACD::decompose(&params, &points, &indices, true)
        .compute_exact_convex_hulls(&points, &indices)
        .into_iter()
        .map(|(points, _)| simplify_hull(&points.iter().map(|p| Vec3::new(p.x, p.y, p.z)).collect::<Vec<_>>()))
        .collect();
    if let Some(path) = path {
        if let Some(dir) = path.parent() {
            std::fs::create_dir_all(dir)?;
        }
        std::fs::write(path, write_hulls(&hulls))?;
    }
    Ok(hulls)
}

const HULL_TOLERANCE: f32 = 0.001;
const HULL_MAX_VERTICES: usize = 96;

fn simplify_hull(points: &[Vec3]) -> Vec<Vec3> {
    if points.len() <= 8 {
        return points.to_vec();
    }
    let mut keep: Vec<usize> = Vec::new();
    for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
        for sign in [1.0, -1.0] {
            let d = axis * sign;
            let i = (0..points.len()).max_by(|&a, &b| points[a].dot(d).total_cmp(&points[b].dot(d))).expect("non-empty");
            if !keep.contains(&i) {
                keep.push(i);
            }
        }
    }
    while keep.len() < HULL_MAX_VERTICES {
        let selected: Vec<Vec3> = keep.iter().map(|&i| points[i]).collect();
        let candidates = (0..points.len()).filter(|i| !keep.contains(i));
        let farthest = match hull_planes(&selected) {
            Some(planes) => candidates
                .map(|i| (i, planes.iter().map(|&(n, d)| n.dot(points[i]) - d).fold(f32::MIN, f32::max)))
                .max_by(|a, b| a.1.total_cmp(&b.1))
                .filter(|&(_, d)| d > HULL_TOLERANCE),
            None => {
                let c = selected.iter().sum::<Vec3>() / selected.len() as f32;
                candidates.map(|i| (i, points[i].distance(c))).max_by(|a, b| a.1.total_cmp(&b.1))
            }
        };
        match farthest {
            Some((i, _)) => keep.push(i),
            None => break,
        }
    }
    keep.into_iter().map(|i| points[i]).collect()
}

fn hull_planes(points: &[Vec3]) -> Option<Vec<(Vec3, f32)>> {
    let (vertices, triangles) = rapier3d::parry::transformation::try_convex_hull(&points.iter().map(|&p| v(p)).collect::<Vec<_>>()).ok()?;
    let vs: Vec<Vec3> = vertices.iter().map(|p| Vec3::new(p.x, p.y, p.z)).collect();
    let center = vs.iter().sum::<Vec3>() / vs.len().max(1) as f32;
    let planes: Vec<(Vec3, f32)> = triangles
        .iter()
        .filter_map(|t| {
            let [a, b, c] = t.map(|i| vs[i as usize]);
            let n = (b - a).cross(c - a);
            (n.length() > 1e-12).then(|| {
                let n = n.normalize();
                let n = if n.dot(a - center) < 0.0 { -n } else { n };
                (n, n.dot(a))
            })
        })
        .collect();
    (planes.len() >= 4).then_some(planes)
}

const HULL_VERSION: &[u8] = b"vhacd-v6-exact-simplified-planes-1mm-96";

fn cache_key(positions: &[Vec3], indices: &[u32], concavity: f32) -> u64 {
    let (positions, indices): (&[u8], &[u8]) = (bytemuck::cast_slice(positions), bytemuck::cast_slice(indices));
    crate::tools::fnv1a(positions.iter().chain(indices).chain(&concavity.to_le_bytes()).chain(HULL_VERSION).copied())
}

fn write_hulls(hulls: &[Vec<Vec3>]) -> Vec<u8> {
    let mut out = (hulls.len() as u32).to_le_bytes().to_vec();
    for h in hulls {
        out.extend((h.len() as u32).to_le_bytes());
        out.extend(h.iter().flat_map(|p| p.to_array()).flat_map(f32::to_le_bytes));
    }
    out
}

fn read_hulls(bytes: &[u8]) -> Option<Vec<Vec<Vec3>>> {
    let mut words = bytes.as_chunks::<4>().0.iter().copied();
    let mut next = || words.next();
    let n = u32::from_le_bytes(next()?) as usize;
    let mut hulls = Vec::with_capacity(n);
    for _ in 0..n {
        let k = u32::from_le_bytes(next()?) as usize;
        let mut h = Vec::with_capacity(k);
        for _ in 0..k {
            let [x, y, z] = [next()?, next()?, next()?].map(f32::from_le_bytes);
            h.push(Vec3::new(x, y, z));
        }
        hulls.push(h);
    }
    Some(hulls)
}

fn v(p: Vec3) -> rapier3d::math::Vector {
    rapier3d::math::Vector::new(p.x, p.y, p.z)
}

fn q(r: Quat) -> rapier3d::math::Rotation {
    rapier3d::math::Rotation::from_xyzw(r.x, r.y, r.z, r.w)
}

fn pose(t: Affine3A) -> rapier3d::math::Pose {
    let (_, r, p) = t.to_scale_rotation_translation();
    rapier3d::math::Pose::from_parts(v(p), q(r))
}

#[cfg(test)]
mod tests {
    use super::*;
    use rrender_model::{Material, Mesh};

    #[test]
    fn simplified_hulls_stay_within_tolerance() {
        let points: Vec<Vec3> = (0..2000)
            .map(|i| {
                let z = 1.0 - 2.0 * (i as f32 + 0.5) / 2000.0;
                let phi = i as f32 * 2.399_963;
                Vec3::new((1.0 - z * z).sqrt() * phi.cos(), (1.0 - z * z).sqrt() * phi.sin(), z) * 0.05
            })
            .collect();
        let can: Vec<Vec3> = (0..3000)
            .map(|i| {
                let a = i as f32 * 2.399_963;
                let y = (i % 50) as f32 / 49.0 * 0.1 - 0.05;
                Vec3::new(0.034 * a.cos(), y, 0.034 * a.sin())
            })
            .collect();
        let s2 = simplify_hull(&can);
        let simple = simplify_hull(&points);
        let outside =
            |hull: &[Vec3], p: Vec3| hull_planes(hull).unwrap().iter().map(|&(n, d)| n.dot(p) - d).fold(f32::MIN, f32::max).max(0.0);
        let worst = points.iter().map(|&p| outside(&simple, p)).fold(0.0f32, f32::max);
        assert!(simple.len() > 20 && simple.len() <= HULL_MAX_VERTICES, "{} vertices", simple.len());
        assert!(worst < 0.004, "sphere worst {worst}");
        let can_worst = can.iter().map(|&p| outside(&s2, p)).fold(0.0f32, f32::max);
        eprintln!("sphere: {} vertices, {:.2} mm; can: {} vertices, {:.2} mm", simple.len(), worst * 1e3, s2.len(), can_worst * 1e3);
        assert!(can_worst <= HULL_TOLERANCE * 1.01, "can worst {can_worst}");
    }

    #[test]
    fn hull_cache_round_trips() {
        let hulls = vec![vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z], vec![Vec3::splat(2.0); 3]];
        assert_eq!(read_hulls(&write_hulls(&hulls)), Some(hulls));
        assert_eq!(read_hulls(&[1, 0, 0]), None, "truncated");
    }

    #[test]
    fn drops_can_run_on_another_thread() {
        fn send<T: Send>() {}
        send::<Drop>();
    }

    #[test]
    fn chains_drape_and_keep_their_links_together() {
        use rrender_model::articulation::{Articulation, Joint, Links};
        let mut scene = Scene::new();
        let mat = scene.add_material(Material::default());
        let n = 8;
        let (mut parts_of, mut links) = (Vec::new(), Articulation { links: vec!["link_0".into()], joints: Vec::new() });
        let mut meshes = Vec::new();
        for k in 0..n {
            let mut m = Mesh::cuboid(Vec3::new(0.04, 0.01, 0.02));
            for p in &mut m.positions {
                *p += Vec3::new(0.04 * k as f32 + 0.02, 0.0, 0.0);
            }
            meshes.push(scene.add_mesh(m).unwrap());
            if k > 0 {
                links.links.push(format!("link_{k}"));
                links.joints.push(Joint::revolute(format!("pin_{k}"), k - 1, k, Vec3::Y, Vec3::new(0.04 * k as f32, 0.0, 0.0), -1.5..1.5));
            }
            parts_of.push(k);
        }
        links.validate().unwrap();
        let hulls: Vec<Vec<Vec3>> = (0..n)
            .map(|k| {
                let (lo, hi) = (Vec3::new(0.04 * k as f32 + 0.001, -0.005, -0.01), Vec3::new(0.04 * (k + 1) as f32 - 0.001, 0.005, 0.01));
                (0..8).map(|i| Vec3::new([lo.x, hi.x][i & 1], [lo.y, hi.y][i >> 1 & 1], [lo.z, hi.z][i >> 2])).collect()
            })
            .collect();
        let links = Arc::new(Links { articulation: links, of_part: parts_of.clone(), of_hull: (0..n).collect() });
        let objects: Vec<DropObject> = (0..3)
            .map(|_| DropObject {
                parts: meshes.iter().map(|&m| scene.add_instance(m, mat, Affine3A::IDENTITY)).collect(),
                links: Some((links.clone(), vec![0.0; n - 1])),
            })
            .collect();
        let mut physics = Physics::new(None);
        for k in 0..n {
            let copies: Vec<Vec<InstanceId>> = objects.iter().map(|o| vec![o.parts[k]]).collect();
            physics.set_hulls(&copies, &hulls[k..k + 1]).unwrap();
        }
        let site = Support::flat((Vec2::splat(-0.15), Vec2::splat(0.15)), 0.0);
        let drop = physics.start_drop_linked(&scene, &objects, &site, &mut Rng::new(5)).unwrap();
        let kept = drop.finish(&mut scene);
        assert!(kept >= 2, "{kept} chains kept");
        for o in objects.iter().filter(|o| scene.instance(o.parts[0]).visible) {
            let t: Vec<Affine3A> = o.parts.iter().map(|&p| scene.instance(p).transform).collect();
            let q = links.joint_values(&t);
            let posed = links.articulation.link_transforms(&q);
            for k in 1..n {
                let pin = Vec3::new(0.04 * k as f32, 0.0, 0.0);
                let (a, b) = ((t[0] * posed[k - 1]).transform_point3(pin), t[k].transform_point3(pin));
                assert!(a.distance(b) < 1e-4, "link {k} came off its pin by {}", a.distance(b));
                assert!(q[k - 1].abs() <= 1.5 + 1e-4, "joint {k} beyond its limit: {}", q[k - 1]);
            }
            let lowest = o.parts.iter().map(|&p| scene.world_bounds(p).min.y).fold(f32::MAX, f32::min);
            assert!(lowest > -0.004 && lowest < 0.05, "lowest link at {lowest}");
        }
    }

    #[test]
    fn dropped_boxes_come_to_rest_on_the_ground_without_overlapping() {
        let mut scene = Scene::new();
        let cube = scene.add_mesh(Mesh::cuboid(Vec3::splat(0.1))).unwrap();
        let mat = scene.add_material(Material::default());
        let objects: Vec<Vec<InstanceId>> = (0..12).map(|_| vec![scene.add_instance(cube, mat, Affine3A::IDENTITY)]).collect();
        let mut physics = Physics::new(None);
        let site = Support::flat((Vec2::splat(-0.25), Vec2::splat(0.25)), 0.0);
        let kept = physics.drop_objects(&mut scene, &objects, &site, &mut Rng::new(3)).unwrap();
        assert_eq!(kept, 12);
        let boxes: Vec<_> = objects.iter().map(|o| scene.mesh_bounds(cube).transform(&scene.instance(o[0]).transform)).collect();
        for b in &boxes {
            assert!(b.min.y > -0.005, "below ground: {b:?}");
            assert!(b.min.y < 0.25, "still in the air: {b:?}");
        }
        assert!(physics.penetrations(&scene, &objects, 0.003).unwrap().is_empty());
        assert!(boxes.iter().filter(|b| b.min.y < 0.01).count() >= 6, "most lie on the ground");
        let [median, _, max] = physics.fit_error(&scene, cube).unwrap();
        assert!(median < 1e-5 && max < 1e-4, "{median} {max}");
    }

    #[test]
    fn the_last_settle_is_checked_for_overlaps_too() {
        let mut scene = Scene::new();
        let cube = scene.add_mesh(Mesh::cuboid(Vec3::splat(0.1))).unwrap();
        let mat = scene.add_material(Material::default());
        let objects: Vec<Vec<InstanceId>> = (0..4).map(|_| vec![scene.add_instance(cube, mat, Affine3A::IDENTITY)]).collect();
        let site = Support::flat((Vec2::splat(-0.25), Vec2::splat(0.25)), 0.0);
        let kept_after = |cleanup_rounds: u32, scene: &mut Scene| {
            let mut physics = Physics::new(None);
            physics.settings = DropSettings { max_penetration: -1.0, cleanup_rounds, ..DropSettings::default() };
            physics.drop_objects(scene, &objects, &site, &mut Rng::new(3)).unwrap()
        };
        assert_eq!(kept_after(0, &mut scene), 1, "every pair counts as overlapping, so one box is left");
        assert_eq!(kept_after(3, &mut scene), 1);
    }

    #[test]
    fn hull_cache_keys_are_stable() {
        let key = cache_key(&[Vec3::ZERO, Vec3::X, Vec3::Y], &[0, 1, 2], 0.01);
        let mut h: u64 = 0xcbf2_9ce4_8422_2325;
        for b in [Vec3::ZERO, Vec3::X, Vec3::Y]
            .iter()
            .flat_map(|p| p.to_array())
            .flat_map(f32::to_le_bytes)
            .chain([0u32, 1, 2].into_iter().flat_map(u32::to_le_bytes))
            .chain(0.01f32.to_le_bytes())
            .chain(HULL_VERSION.iter().copied())
        {
            h = (h ^ u64::from(b)).wrapping_mul(0x100_0000_01b3);
        }
        assert_eq!(key, h);
        assert_ne!(key, cache_key(&[Vec3::ZERO, Vec3::X, Vec3::Y], &[0, 1, 2], 0.02));
    }

    #[test]
    fn drops_stay_inside_bin_walls_and_under_a_shelf() {
        let mut scene = Scene::new();
        let cube = scene.add_mesh(Mesh::cuboid(Vec3::splat(0.08))).unwrap();
        let mat = scene.add_material(Material::default());
        let objects: Vec<Vec<InstanceId>> = (0..16).map(|_| vec![scene.add_instance(cube, mat, Affine3A::IDENTITY)]).collect();
        let world_box = |scene: &Scene, o: &[InstanceId]| scene.mesh_bounds(cube).transform(&scene.instance(o[0]).transform);
        let mut physics = Physics::new(None);

        let (center, yaw) = (Vec3::new(0.4, 0.9, -0.2), 0.6f32);
        let frame = Affine3A::from_rotation_translation(Quat::from_rotation_y(yaw), center);
        let (half, wall) = (Vec2::new(0.15, 0.1), 0.15);
        let obstacles = [
            (Vec3::new(half.x + 0.01, wall * 0.5, 0.0), Vec3::new(0.01, wall * 0.5, half.y + 0.02)),
            (Vec3::new(-half.x - 0.01, wall * 0.5, 0.0), Vec3::new(0.01, wall * 0.5, half.y + 0.02)),
            (Vec3::new(0.0, wall * 0.5, half.y + 0.01), Vec3::new(half.x + 0.02, wall * 0.5, 0.01)),
            (Vec3::new(0.0, wall * 0.5, -half.y - 0.01), Vec3::new(half.x + 0.02, wall * 0.5, 0.01)),
        ]
        .map(|(p, size)| (frame * Affine3A::from_translation(p), size))
        .to_vec();
        let bin = Support { center, yaw, half, surface: half, obstacles, ..Support::flat((-half, half), 0.0) };
        let kept = physics.drop_objects(&mut scene, &objects[..8], &bin, &mut Rng::new(5)).unwrap();
        assert!(kept >= 6, "{kept} of 8 kept");
        let to_bin = frame.inverse();
        for o in objects[..8].iter().filter(|o| scene.instance(o[0]).visible) {
            let p = to_bin.transform_point3(scene.instance(o[0]).transform.translation.into());
            assert!(p.x.abs() < half.x && p.z.abs() < half.y && p.y > 0.0 && p.y < 0.3, "outside the bin: {p}");
        }

        let shelf = Support {
            surface: Vec2::new(0.4, 0.15),
            clearance: 0.12,
            obstacles: vec![(Affine3A::from_translation(Vec3::new(0.0, 1.33, 0.0)), Vec3::new(0.4, 0.01, 0.15))],
            ..Support::flat((Vec2::new(-0.3, -0.12), Vec2::new(0.3, 0.12)), 1.2)
        };
        let kept = physics.drop_objects(&mut scene, &objects, &shelf, &mut Rng::new(6)).unwrap();
        assert!((3..16).contains(&kept), "{kept} kept: some fit, not all");
        for o in objects.iter().filter(|o| scene.instance(o[0]).visible) {
            let b = world_box(&scene, o);
            assert!(b.min.y > 1.195 && b.max.y < 1.32, "not between the boards: {b:?}");
        }
        assert!(physics.penetrations(&scene, &objects, 0.003).unwrap().is_empty());
    }
}
