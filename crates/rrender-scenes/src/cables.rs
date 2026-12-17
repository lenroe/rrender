use std::sync::Arc;

use glam::{Affine3A, Vec2, Vec3};
use rrender::Result;
use rrender::scene::{InstanceId, MeshId, Scene};
use rrender_industrial::Part;
use rrender_industrial::cabling::bundle::TieAt;
use rrender_industrial::cabling::{Cable, CableExit, End, Lay, Outlet, Via, dress, layout};
use rrender_model::{Aabb, Mesh, Rng, Texture, TextureId};

use crate::stage::{Cabling, Mount, PortKind, Support, segment_hits_box};

#[derive(Clone, Debug)]
pub struct CableSettings {
    pub loose: f32,
    pub most: u32,
    pub mate: f32,
    pub reach: f32,
}

impl Default for CableSettings {
    fn default() -> Self {
        Self { loose: 0.7, most: 40, mate: 0.25, reach: 6.0 }
    }
}

#[derive(Default)]
pub(crate) struct CablePool {
    slots: Vec<(InstanceId, MeshId)>,
    used: usize,
    textures: Vec<(Arc<Texture>, TextureId)>,
    triangles: usize,
}

impl CablePool {
    pub fn clear(&mut self) {
        *self = Self::default();
    }

    pub fn begin(&mut self) {
        self.used = 0;
        self.triangles = 0;
    }

    pub fn triangles(&self) -> usize {
        self.triangles
    }

    pub fn add(&mut self, scene: &mut Scene, part: &Part) -> Result<()> {
        let ids = part.textures.iter().map(|t| self.texture(scene, t)).collect::<Result<Vec<TextureId>>>()?;
        for piece in part.pieces.iter().filter(|p| !p.is_empty()) {
            let mesh = piece.placed().into_owned();
            if mesh.positions.iter().any(|p| !p.is_finite()) {
                continue;
            }
            self.triangles += mesh.triangle_count();
            let mut material = piece.material.clone();
            material.map_textures(|t| ids[t.0 as usize]);
            let instance = match self.slots.get(self.used) {
                Some(&(instance, id)) => {
                    scene.replace_mesh(id, mesh)?;
                    let m = scene.instance(instance).material;
                    *scene.material_mut(m) = material;
                    instance
                }
                None => {
                    let id = scene.add_mesh(mesh)?;
                    let m = scene.add_material(material);
                    let instance = scene.add_instance(id, m, Affine3A::IDENTITY);
                    self.slots.push((instance, id));
                    instance
                }
            };
            let inst = scene.instance_mut(instance);
            (inst.visible, inst.semantic) = (true, 0);
            inst.name = "cable".into();
            self.used += 1;
        }
        Ok(())
    }

    pub fn end(&mut self, scene: &mut Scene) -> Result<()> {
        for &(instance, id) in &self.slots[self.used..] {
            if scene.instance(instance).visible {
                scene.instance_mut(instance).visible = false;
                scene.replace_mesh(id, Mesh::default())?;
            }
        }
        Ok(())
    }

    fn texture(&mut self, scene: &mut Scene, texture: &Arc<Texture>) -> Result<TextureId> {
        if let Some((_, id)) = self.textures.iter().find(|(t, _)| Arc::ptr_eq(t, texture)) {
            return Ok(*id);
        }
        let id = scene.add_texture((**texture).clone())?;
        self.textures.push((texture.clone(), id));
        Ok(id)
    }
}

#[derive(Clone, Copy, Debug)]
enum Goal {
    Reach(Vec3, Vec3),
    Floor(Vec3, Vec3),
    Off,
}

fn goal(cabling: &Cabling, from: Vec3, group: &[(CableExit, Cable)], robot: bool, reach: f32, rng: &mut Rng) -> Goal {
    let fluid = group.iter().any(|(_, c)| c.is_fluid_line());
    let takes = |kind: PortKind| match kind {
        PortKind::Cabinet => !fluid,
        PortKind::Duct | PortKind::Tray => !robot,
    };
    let flat = |v: Vec3| Vec2::new(v.x, v.z);
    let jitter = |p: &crate::stage::CablePort, q: Vec3, rng: &mut Rng| {
        let along = (p.to - p.from).normalize_or_zero();
        p.nearest(q + along * rng.range(&(-0.15..0.15)))
    };
    let near = cabling
        .ports
        .iter()
        .filter(|p| takes(p.kind))
        .filter_map(|p| {
            let q = p.nearest(from);
            let d = match p.kind {
                PortKind::Duct => q.distance(from) * 5.0,
                PortKind::Tray if q.y > from.y && q.y < from.y + 2.0 => flat(q).distance(flat(from)) * 1.33,
                _ => return None,
            };
            (d < 2.0).then_some((d, p, q))
        })
        .min_by(|a, b| a.0.total_cmp(&b.0));
    if let Some((_, p, q)) = near {
        return Goal::Reach(jitter(p, q, rng), p.into);
    }
    let low = Vec3::new(from.x, cabling.floor, from.z);
    let along_floor = cabling
        .ports
        .iter()
        .filter(|p| takes(p.kind) && p.kind != PortKind::Tray)
        .map(|p| (flat(p.nearest(low)).distance(flat(low)), p))
        .filter(|(d, _)| *d < reach)
        .min_by(|a, b| a.0.total_cmp(&b.0));
    match along_floor {
        Some((_, p)) => Goal::Floor(jitter(p, low, rng), p.into),
        None => Goal::Off,
    }
}

fn floor_boxes(cabling: &Cabling) -> Vec<(Vec2, Vec2)> {
    cabling
        .obstacles
        .iter()
        .filter(|b| b.min.y < cabling.floor + 0.1 && b.max.y > cabling.floor + 0.02)
        .map(|b| (Vec2::new(b.min.x, b.min.z), Vec2::new(b.max.x, b.max.z)))
        .collect()
}

fn inside(p: Vec2, lo: Vec2, hi: Vec2) -> bool {
    p.cmpge(lo).all() && p.cmple(hi).all()
}

fn crosses(a: Vec2, b: Vec2, lo: Vec2, hi: Vec2) -> bool {
    let bounds = Aabb { min: lo.extend(-1.0), max: hi.extend(1.0) };
    segment_hits_box(a.extend(0.0), b.extend(0.0), &bounds)
}

fn around(a: Vec2, b: Vec2, boxes: &[(Vec2, Vec2)], margin: f32) -> Vec<Vec2> {
    let mut points = vec![a, b];
    for _ in 0..12 {
        let mut detour = None;
        'segments: for i in 0..points.len() - 1 {
            let (p, q) = (points[i], points[i + 1]);
            for &(lo, hi) in boxes {
                let (lo, hi) = (lo - Vec2::splat(margin), hi + Vec2::splat(margin));
                if inside(a, lo, hi) || inside(b, lo, hi) || !crosses(p, q, lo, hi) {
                    continue;
                }
                let c = [lo, Vec2::new(hi.x, lo.y), hi, Vec2::new(lo.x, hi.y)];
                let (lo_in, hi_in) = (lo + Vec2::splat(0.01), hi - Vec2::splat(0.01));
                let mut best: Option<(f32, Vec<Vec2>)> = None;
                for k in 0..4 {
                    for way in [vec![c[k]], vec![c[k], c[(k + 1) % 4]], vec![c[k], c[(k + 3) % 4]]] {
                        let mut chain = vec![p];
                        chain.extend_from_slice(&way);
                        chain.push(q);
                        if chain.windows(2).any(|w| crosses(w[0], w[1], lo_in, hi_in)) {
                            continue;
                        }
                        let length: f32 = chain.windows(2).map(|w| w[0].distance(w[1])).sum();
                        if best.as_ref().is_none_or(|b| length < b.0) {
                            best = Some((length, way));
                        }
                    }
                }
                if let Some((_, way)) = best {
                    detour = Some((i, way));
                    break 'segments;
                }
            }
        }
        match detour {
            Some((i, way)) => {
                points.splice(i + 1..i + 1, way);
            }
            None => break,
        }
    }
    points[1..points.len() - 1].to_vec()
}

fn stand(cabling: &Cabling, mount: &Mount) -> Option<Aabb> {
    let c: Vec3 = mount.pose.translation.into();
    cabling
        .obstacles
        .iter()
        .filter(|b| {
            let over = c.x > b.min.x - 0.02 && c.x < b.max.x + 0.02 && c.z > b.min.z - 0.02 && c.z < b.max.z + 0.02;
            over && b.max.y > c.y - 0.08 && b.max.y < c.y + 0.03 && b.min.y < cabling.floor + 0.1
        })
        .min_by(|a, b| ((a.max.x - a.min.x) * (a.max.z - a.min.z)).total_cmp(&((b.max.x - b.min.x) * (b.max.z - b.min.z))))
        .copied()
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn lay_mounted(
    part: &mut Part,
    exits: &[(CableExit, Cable)],
    mount: &Mount,
    cabling: &Cabling,
    reach: f32,
    focus: Vec3,
    rng: &mut Rng,
) {
    let n = exits.len();
    if n == 0 {
        return;
    }
    let floor = cabling.floor;
    let lay = Lay::sample(Vec3::NEG_Y, rng).with_floor(floor);
    let center = exits.iter().map(|(e, _)| e.point()).sum::<Vec3>() / n as f32;
    let heading = exits.iter().map(|(e, _)| e.dir()).sum::<Vec3>().normalize_or(Vec3::NEG_Y);
    let widest = exits.iter().map(|(_, c)| c.diameter).fold(0.0, f32::max);
    let r = 0.5 * widest;
    let flat = |v: Vec3| Vec3::new(v.x, 0.0, v.z);
    let base: Vec3 = mount.pose.translation.into();
    let robot = matches!(mount.role, crate::stage::Role::Robot | crate::stage::Role::Cobot);
    let goal = goal(cabling, center, exits, robot, reach, rng);
    let away = flat(center - base) + flat(heading) * 0.3;
    let toward = match goal {
        Goal::Floor(q, _) => flat(q - center),
        _ => away,
    }
    .normalize_or(Vec3::X);
    let mut via: Vec<Via> = Vec::new();
    let mut foot = None;
    let up = mount.pose.transform_vector3(Vec3::Y).normalize_or(Vec3::Y);
    if let Goal::Reach(q, _) = goal {
        if q.y > center.y + 0.3 {
            via.push(Via::at(Vec3::new(center.x, q.y - 0.12, center.z) + flat(q - center) * 0.3).room(Vec3::splat(0.03)));
        }
    } else if up.y.abs() < 0.5 {
        let off = up * (0.025 + widest);
        let on_wall = |y: f32| {
            let p = center - up * (center - base).dot(up) + off;
            Vec3::new(p.x, y, p.z)
        };
        via.push(Via::at(on_wall(center.y - 0.1)).room(Vec3::new(0.01, 0.02, 0.01)));
        via.push(Via::at(on_wall(floor + 0.25)).room(Vec3::new(0.005, 0.03, 0.005)).taut());
        foot = Some(on_wall(floor + r) + toward * rng.range(&(0.04..0.12)));
    } else if base.y > floor + 0.05 {
        match stand(cabling, mount) {
            Some(b) => {
                let (lo, hi) = (Vec2::new(b.min.x, b.min.z), Vec2::new(b.max.x, b.max.z));
                let c = Vec2::new(center.x, center.z);
                let o = Vec2::new(toward.x, toward.z);
                let t = (0..2)
                    .filter(|&k| o[k].abs() > 1e-6)
                    .map(|k| ((if o[k] > 0.0 { hi[k] } else { lo[k] }) - c[k]) / o[k])
                    .fold(f32::INFINITY, f32::min)
                    .max(0.0);
                let edge = c + o * (t + r + 0.012);
                let side = |y: f32| Vec3::new(edge.x, y, edge.y);
                if inside(c, lo, hi) {
                    via.push(Via::at(side(b.max.y + r) - toward * (r + 0.012)).room(Vec3::new(0.01, 0.0, 0.01)));
                }
                let mut y = b.max.y - 0.08;
                while y > floor + 0.2 {
                    via.push(Via::at(side(y)).room(Vec3::new(0.004, 0.02, 0.004)).taut());
                    y -= rng.range(&(0.3..0.45));
                }
                foot = Some(side(floor + r) + toward * rng.range(&(0.05..0.18)));
            }
            None => foot = Some(Vec3::new(center.x, floor + r, center.z) + flat(heading) * 0.1 + toward * rng.range(&(0.1..0.3))),
        }
    } else {
        foot = Some(Vec3::new(center.x, floor + r, center.z) + flat(heading).normalize_or(toward) * rng.range(&(0.08..0.2)));
    }
    let boxes = floor_boxes(cabling);
    let lying = |p: Vec2| Vec3::new(p.x, floor + r, p.y);
    let end = match (goal, foot) {
        (Goal::Floor(q, into), Some(f)) => {
            let raised = q.y > floor + 0.15;
            let back = if raised { 0.1 + widest } else { 0.04 };
            let at = Vec3::new(q.x, floor + r + 0.004, q.z) - flat(into).normalize_or(toward) * back;
            via.push(Via::at(f).room(Vec3::new(0.02, 0.0, 0.02)));
            let (start, stop) = (Vec2::new(f.x, f.z), Vec2::new(at.x, at.z));
            let mut corners = vec![start];
            corners.extend(around(start, stop, &boxes, 0.05 + widest));
            corners.push(stop);
            let wander = 0.03 + 0.12 * (1.0 - lay.tidiness);
            for (k, w) in corners.windows(2).enumerate() {
                let (a, b) = (w[0], w[1]);
                let steps = (a.distance(b) / rng.range(&(0.6..0.9))) as usize;
                let side = (b - a).perp().normalize_or_zero();
                for s in 1..steps {
                    let p = a.lerp(b, s as f32 / steps as f32) + side * rng.normal().clamp(-2.0, 2.0) * wander;
                    via.push(Via::at(lying(p)).room(Vec3::new(0.01, 0.0, 0.01)));
                }
                if k + 2 < corners.len() {
                    via.push(Via::at(lying(b)).room(Vec3::new(0.03, 0.0, 0.03)));
                }
            }
            if raised {
                via.push(Via::at(at).room(Vec3::new(0.02, 0.0, 0.02)));
                Some(End::new(q + into * 0.03, -into))
            } else {
                Some(End::new(at + into * 0.06, -into))
            }
        }
        (Goal::Reach(q, into), _) => Some(End::new(q + into * 0.03, -into)),
        _ => None,
    };
    let across = Vec3::Y.cross(toward).normalize_or(Vec3::X);
    let spacing = 1.4 * widest;
    let mut laid: Vec<(Vec<Vec3>, f32)> = Vec::with_capacity(n);
    for (k, (exit, cable)) in exits.iter().enumerate() {
        let shift = across * (k as f32 - 0.5 * (n - 1) as f32) * spacing;
        let via: Vec<Via> = via.iter().map(|v| Via { at: v.at + shift, ..*v }).collect();
        let from = exit.end(0.4 * exit.diameter);
        let path = match (end, foot) {
            (Some(to), _) => layout::route(from, &via, End { at: to.at + shift, ..to }, cable, &lay, rng),
            (None, Some(f)) => {
                let f = f + shift;
                let mut path = layout::route(from, &via, End::new(f, -toward), cable, &lay, rng);
                let turn = glam::Quat::from_rotation_y(rng.range(&(-0.7..0.7)));
                let tail = layout::hang(End::new(f, turn * toward), rng.range(&(0.8..3.0)), cable, &lay, rng);
                path.extend_from_slice(&tail[1..]);
                layout::settle(&path, cable, &lay, [1.5 * cable.diameter, 0.0])
            }
            (None, None) => continue,
        };
        let step = 0.004 * path[path.len() / 2].distance(focus);
        let path = if step > 0.012 { layout::resample(&path, step.min(0.05)) } else { path };
        cable.add(part, &path, Vec3::Y, rng);
        laid.push((path, 0.5 * cable.diameter));
    }
    if lay.tidiness > 0.3 {
        for v in via.iter().filter(|v| v.taut) {
            if let Some(at) = tie_at(&laid, v.at) {
                dress::tie(part, &at, &[], None, &lay, rng);
            }
        }
    }
}

fn tie_at(laid: &[(Vec<Vec3>, f32)], at: Vec3) -> Option<TieAt> {
    let near: Vec<(Vec3, Vec3, f32)> = laid
        .iter()
        .filter_map(|(path, r)| {
            let i = (1..path.len()).min_by(|&a, &b| path[a].distance_squared(at).total_cmp(&path[b].distance_squared(at)))?;
            (path[i].distance(at) < 0.1).then(|| (path[i], (path[i] - path[i - 1]).normalize_or(Vec3::Y), *r))
        })
        .collect();
    if near.is_empty() {
        return None;
    }
    let center = near.iter().map(|n| n.0).sum::<Vec3>() / near.len() as f32;
    let z = near.iter().map(|n| n.1).sum::<Vec3>().normalize_or(Vec3::Y);
    let x = z.any_orthonormal_vector();
    let frame = Affine3A::from_mat3_translation(glam::Mat3::from_cols(x, z.cross(x), z), center);
    let local = frame.inverse();
    let section = near
        .iter()
        .flat_map(|&(p, _, r)| {
            let c = local.transform_point3(p).truncate();
            (0..12).map(move |j| c + Vec2::from_angle(std::f32::consts::TAU * j as f32 / 12.0) * r)
        })
        .collect();
    Some(TieAt { frame, section })
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn lay_loose(
    part: &mut Part,
    exit: CableExit,
    outlet: &Outlet,
    length: f32,
    support: &Support,
    below: f32,
    lift: f32,
    rng: &mut Rng,
) -> Vec<Vec3> {
    let cable = &outlet.cable;
    let surface = support.center.y;
    let lay = Lay::new(rng.range(&(0.0..0.6)), Vec3::NEG_Y).with_floor(surface + lift);
    let frame = support.frame();
    let to_support = frame.inverse();
    let walled = !support.obstacles.is_empty();
    let lay = if walled {
        let (h, top) = (support.half, support.clearance.min(0.6));
        let local = Aabb { min: Vec3::new(-h.x, 0.0, -h.y), max: Vec3::new(h.x, top, h.y) };
        lay.with_inside(local.transform(&frame))
    } else {
        lay
    };
    let mut path = layout::hang(exit.end(0.4 * exit.diameter), length, cable, &lay, rng);
    if !walled && below < surface - 0.05 {
        let off = |p: &Vec3| {
            let q = to_support.transform_point3(*p);
            q.x.abs() > support.surface.x || q.z.abs() > support.surface.y
        };
        if let Some(i) = path.iter().position(off).filter(|&i| i > 0) {
            let laid = rrender_industrial::cabling::path::length(&path[..=i]);
            let dir = (path[i] - path[i - 1]).normalize_or(Vec3::X);
            let flat = Vec3::new(dir.x, 0.0, dir.z).normalize_or(Vec3::X);
            let fall = layout::hang(
                End::new(path[i], (flat + Vec3::NEG_Y).normalize()),
                (length - laid).max(0.05),
                cable,
                &lay.with_floor(below),
                rng,
            );
            path.truncate(i);
            path.extend(fall);
        }
    }
    let n = path.len();
    if !outlet.cores.is_empty() && lift == 0.0 && n > 1 && rng.chance(0.35) {
        let far = End::new(path[n - 1], path[n - 1] - path[n - 2]);
        dress::stripped_end(part, cable, far, &outlet.cores, &lay, rng);
    }
    cable.add(part, &path, Vec3::Y, rng);
    path
}

pub(crate) fn log_length(range: &std::ops::Range<f32>, u: f32) -> f32 {
    let (lo, hi) = (range.start.max(1e-3), range.end.max(range.start.max(1e-3)));
    (lo.ln() + u.clamp(0.0, 1.0) * (hi.ln() - lo.ln())).exp()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn floor_ways_go_round_boxes_in_between() {
        let boxes = [(Vec2::new(-0.5, -0.5), Vec2::new(0.5, 0.5))];
        let (a, b) = (Vec2::new(-2.0, 0.1), Vec2::new(2.0, -0.1));
        let way = around(a, b, &boxes, 0.05);
        assert!(!way.is_empty());
        let mut chain = vec![a];
        chain.extend_from_slice(&way);
        chain.push(b);
        assert!(chain.windows(2).all(|w| !crosses(w[0], w[1], boxes[0].0, boxes[0].1)), "{chain:?}");
        assert!(around(Vec2::ZERO, b, &boxes, 0.05).is_empty());
        assert!(around(a, Vec2::new(-2.0, 3.0), &boxes, 0.05).is_empty(), "nothing in the way");
    }

    #[test]
    fn lengths_are_drawn_within_their_range() {
        let r = 0.1..2.0;
        assert!((log_length(&r, 0.0) - 0.1).abs() < 1e-5 && (log_length(&r, 1.0) - 2.0).abs() < 1e-4);
        assert!((log_length(&r, 0.5) - (0.2f32).sqrt()).abs() < 1e-4, "the geometric mean halfway");
    }
}
