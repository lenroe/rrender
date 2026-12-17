use std::fmt::Write as _;
use std::ops::Range;

use glam::{Affine3A, Quat, Vec3};

use crate::Rng;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum JointKind {
    Revolute,
    Prismatic,
    Screw { pitch: f32 },
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mimic {
    pub joint: usize,
    pub multiplier: f32,
    pub offset: f32,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Joint {
    pub name: String,
    pub kind: JointKind,
    pub parent: usize,
    pub child: usize,
    pub axis: Vec3,
    pub origin: Vec3,
    pub limits: Range<f32>,
    pub mimic: Option<Mimic>,
    pub spread: f32,
    pub held: bool,
    pub rest: f32,
}

impl Joint {
    fn new(name: impl Into<String>, kind: JointKind, parent: usize, child: usize, axis: Vec3, origin: Vec3, limits: Range<f32>) -> Self {
        Self {
            name: name.into(),
            kind,
            parent,
            child,
            axis: axis.normalize(),
            origin,
            limits,
            mimic: None,
            spread: 1.0,
            held: false,
            rest: 0.0,
        }
    }

    pub fn revolute(name: impl Into<String>, parent: usize, child: usize, axis: Vec3, origin: Vec3, limits: Range<f32>) -> Self {
        Self::new(name, JointKind::Revolute, parent, child, axis, origin, limits)
    }

    pub fn prismatic(name: impl Into<String>, parent: usize, child: usize, axis: Vec3, limits: Range<f32>) -> Self {
        Self::new(name, JointKind::Prismatic, parent, child, axis, Vec3::ZERO, limits)
    }

    pub fn screw(name: impl Into<String>, parent: usize, child: usize, axis: Vec3, origin: Vec3, pitch: f32, limits: Range<f32>) -> Self {
        Self::new(name, JointKind::Screw { pitch }, parent, child, axis, origin, limits)
    }

    #[must_use]
    pub fn mimic(mut self, joint: usize, multiplier: f32, offset: f32) -> Self {
        self.mimic = Some(Mimic { joint, multiplier, offset });
        self
    }

    #[must_use]
    pub fn spread(mut self, spread: f32) -> Self {
        self.spread = spread;
        self
    }

    #[must_use]
    pub fn held(mut self) -> Self {
        self.held = true;
        self
    }

    #[must_use]
    pub fn at_rest(mut self, rest: f32) -> Self {
        self.rest = rest;
        self
    }

    pub fn motion(&self, q: f32) -> Affine3A {
        match self.kind {
            JointKind::Revolute => {
                Affine3A::from_translation(self.origin)
                    * Affine3A::from_quat(Quat::from_axis_angle(self.axis, q))
                    * Affine3A::from_translation(-self.origin)
            }
            JointKind::Prismatic => Affine3A::from_translation(self.axis * q),
            JointKind::Screw { pitch } => {
                Affine3A::from_translation(self.origin + self.axis * (pitch * q / std::f32::consts::TAU))
                    * Affine3A::from_quat(Quat::from_axis_angle(self.axis, q))
                    * Affine3A::from_translation(-self.origin)
            }
        }
    }

    pub fn value_of(&self, relative: Affine3A) -> f32 {
        let turned = || {
            let r = Quat::from_mat3a(&relative.matrix3).normalize();
            wrap(2.0 * Vec3::new(r.x, r.y, r.z).dot(self.axis).atan2(r.w))
        };
        let q = match self.kind {
            JointKind::Prismatic => Vec3::from(relative.translation).dot(self.axis),
            JointKind::Revolute => turned(),
            JointKind::Screw { pitch } => {
                let advanced = std::f32::consts::TAU * Vec3::from(relative.translation).dot(self.axis) / pitch;
                let angle = turned();
                angle + ((advanced - angle) / std::f32::consts::TAU).round() * std::f32::consts::TAU
            }
        };
        q.clamp(self.limits.start, self.limits.end)
    }

    pub fn continuous(&self) -> bool {
        self.kind == JointKind::Revolute && self.limits.end - self.limits.start >= std::f32::consts::TAU - 1e-3
    }
}

fn wrap(a: f32) -> f32 {
    use std::f32::consts::{PI, TAU};
    (a + PI).rem_euclid(TAU) - PI
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Articulation {
    pub links: Vec<String>,
    pub joints: Vec<Joint>,
}

impl Articulation {
    pub fn rigid() -> Self {
        Self { links: vec!["base".into()], joints: Vec::new() }
    }

    pub fn is_rigid(&self) -> bool {
        self.joints.is_empty()
    }

    pub fn attach(&mut self, name: impl Into<String>, mut joint: Joint) -> usize {
        let link = self.links.len();
        self.links.push(name.into());
        joint.child = link;
        self.joints.push(joint);
        link
    }

    pub fn resolve(&self, values: &[f32]) -> Vec<f32> {
        let mut q = values.to_vec();
        q.resize(self.joints.len(), 0.0);
        for (k, j) in self.joints.iter().enumerate() {
            if let Some(m) = j.mimic {
                q[k] = m.multiplier * q[m.joint] + m.offset;
            }
        }
        q
    }

    pub fn link_transforms(&self, values: &[f32]) -> Vec<Affine3A> {
        let q = self.resolve(values);
        let mut t = vec![Affine3A::IDENTITY; self.links.len()];
        for (k, j) in self.joints.iter().enumerate() {
            t[j.child] = t[j.parent] * j.motion(q[k]);
        }
        t
    }

    pub fn sample(&self, rng: &mut Rng) -> Vec<f32> {
        let q: Vec<f32> = self
            .joints
            .iter()
            .map(|j| {
                if j.rest > 0.0 && rng.chance(j.rest) {
                    return 0.0;
                }
                let (lo, hi) = (j.limits.start * j.spread, j.limits.end * j.spread);
                if hi > lo { rng.range(&(lo..hi)) } else { 0.0 }
            })
            .collect();
        self.resolve(&q)
    }

    pub fn free(&self) -> Vec<bool> {
        let driven: Vec<usize> = self.joints.iter().filter_map(|j| j.mimic.map(|m| m.joint)).collect();
        self.joints
            .iter()
            .enumerate()
            .map(|(k, j)| {
                !j.held && j.mimic.is_none() && !driven.contains(&k) && matches!(j.kind, JointKind::Revolute | JointKind::Prismatic)
            })
            .collect()
    }

    pub fn validate(&self) -> Result<(), String> {
        if self.links.is_empty() {
            return Err("no links".into());
        }
        let mut has_parent = vec![false; self.links.len()];
        has_parent[0] = true;
        for (k, j) in self.joints.iter().enumerate() {
            if j.child == 0 || j.child >= self.links.len() || j.parent >= self.links.len() {
                return Err(format!("joint {}: links {} -> {} out of range", j.name, j.parent, j.child));
            }
            if !has_parent[j.parent] {
                return Err(format!("joint {}: parent {} not yet attached", j.name, j.parent));
            }
            if std::mem::replace(&mut has_parent[j.child], true) {
                return Err(format!("joint {}: link {} has two parents", j.name, j.child));
            }
            if (j.axis.length() - 1.0).abs() > 1e-3 || !j.origin.is_finite() {
                return Err(format!("joint {}: axis {} origin {}", j.name, j.axis, j.origin));
            }
            if !(j.limits.start <= 0.0 && j.limits.end >= 0.0) {
                return Err(format!("joint {}: limits {:?} exclude 0", j.name, j.limits));
            }
            if j.mimic.is_some_and(|m| m.joint >= k || self.joints[m.joint].mimic.is_some()) {
                return Err(format!("joint {}: mimics a later or mimicking joint", j.name));
            }
        }
        match has_parent.iter().position(|&p| !p) {
            Some(l) => Err(format!("link {} has no joint", self.links[l])),
            None => Ok(()),
        }
    }

    pub fn urdf(&self, name: &str, mesh: impl Fn(usize) -> String) -> String {
        let frames = self.link_frames();
        let mm = |v: Vec3| format!("{} {} {}", v.x * 1000.0, v.y * 1000.0, v.z * 1000.0);
        let mut s = format!("<?xml version=\"1.0\"?>\n<robot name=\"{name}\">\n");
        for (l, link) in self.links.iter().enumerate() {
            let _ = writeln!(
                s,
                "  <link name=\"{link}\">\n    <visual><geometry><mesh filename=\"{}\"/></geometry></visual>\n    <collision><geometry><mesh filename=\"{}\"/></geometry></collision>\n  </link>",
                mesh(l),
                mesh(l)
            );
        }
        for j in &self.joints {
            let kind = match j.kind {
                _ if j.continuous() => "continuous",
                JointKind::Revolute | JointKind::Screw { .. } => "revolute",
                JointKind::Prismatic => "prismatic",
            };
            let scale = urdf_units(j);
            let _ = write!(
                s,
                "  <joint name=\"{}\" type=\"{kind}\">\n    <parent link=\"{}\"/>\n    <child link=\"{}\"/>\n    <origin xyz=\"{}\" rpy=\"0 0 0\"/>\n    <axis xyz=\"{} {} {}\"/>\n",
                j.name,
                self.links[j.parent],
                self.links[j.child],
                mm(frames[j.child] - frames[j.parent]),
                j.axis.x,
                j.axis.y,
                j.axis.z
            );
            if kind != "continuous" {
                let _ = writeln!(
                    s,
                    "    <limit lower=\"{}\" upper=\"{}\" effort=\"0\" velocity=\"0\"/>",
                    j.limits.start * scale,
                    j.limits.end * scale
                );
            }
            if let Some(m) = j.mimic {
                let _ = writeln!(
                    s,
                    "    <mimic joint=\"{}\" multiplier=\"{}\" offset=\"{}\"/>",
                    self.joints[m.joint].name,
                    m.multiplier * scale / urdf_units(&self.joints[m.joint]),
                    m.offset * scale
                );
            }
            if let JointKind::Screw { pitch } = j.kind {
                let _ = writeln!(s, "    <!-- screw: advances {} mm per turn along the axis -->", pitch * 1000.0);
            }
            s.push_str("  </joint>\n");
        }
        s.push_str("</robot>\n");
        s
    }

    pub fn link_frames(&self) -> Vec<Vec3> {
        let mut f = vec![Vec3::ZERO; self.links.len()];
        for j in &self.joints {
            f[j.child] = if j.kind == JointKind::Prismatic { f[j.parent] } else { j.origin };
        }
        f
    }

    pub fn shifted(&self, shift: Vec3) -> Self {
        let mut a = self.clone();
        for j in &mut a.joints {
            j.origin += shift;
        }
        a
    }

    pub fn transformed(&self, t: Affine3A) -> Self {
        let mut a = self.clone();
        for j in &mut a.joints {
            j.origin = t.transform_point3(j.origin);
            j.axis = t.transform_vector3(j.axis).normalize();
        }
        a
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Links {
    pub articulation: Articulation,
    pub of_part: Vec<usize>,
    pub of_hull: Vec<usize>,
}

impl Links {
    pub fn joint_values(&self, part_transforms: &[Affine3A]) -> Vec<f32> {
        let a = &self.articulation;
        let mut link = vec![None; a.links.len()];
        for (&l, &t) in self.of_part.iter().zip(part_transforms) {
            link[l].get_or_insert(t);
        }
        let q: Vec<f32> = a
            .joints
            .iter()
            .map(|j| match (link[j.parent], link[j.child]) {
                (Some(p), Some(c)) => j.value_of(p.inverse() * c),
                _ => 0.0,
            })
            .collect();
        a.resolve(&q)
    }
}

fn urdf_units(joint: &Joint) -> f32 {
    if joint.kind == JointKind::Prismatic { 1000.0 } else { 1.0 }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f32::consts::FRAC_PI_2;

    #[test]
    fn joints_rest_as_often_as_drawn() {
        let mut a = lid();
        a.joints[0].rest = 0.75;
        let mut rng = Rng::new(9);
        let draws: Vec<f32> = (0..2000).map(|_| a.sample(&mut rng)[0]).collect();
        let shut = draws.iter().filter(|&&q| q == 0.0).count() as f32 / draws.len() as f32;
        assert!((shut - 0.75).abs() < 0.04, "{shut}");
        assert!(draws.iter().any(|&q| q > 1.0));
        assert_eq!(Joint::revolute("j", 0, 1, Vec3::X, Vec3::ZERO, 0.0..1.0).at_rest(0.5).rest, 0.5);
    }

    fn lid() -> Articulation {
        Articulation {
            links: vec!["base".into(), "lid".into(), "knob".into()],
            joints: vec![
                Joint::revolute("hinge", 0, 1, Vec3::NEG_X, Vec3::new(0.0, 1.0, 0.0), 0.0..FRAC_PI_2),
                Joint::prismatic("push", 1, 2, Vec3::Y, -0.01..0.0),
            ],
        }
    }

    #[test]
    fn links_follow_their_joints() {
        let a = lid();
        a.validate().unwrap();
        let t = a.link_transforms(&[FRAC_PI_2, -0.01]);
        let p = t[1].transform_point3(Vec3::new(0.0, 1.0, 0.5));
        assert!(p.distance(Vec3::new(0.0, 1.5, 0.0)) < 1e-5, "{p}");
        let k = t[2].transform_point3(Vec3::new(0.0, 1.1, 0.5));
        assert!(k.distance(Vec3::new(0.0, 1.5, -0.1 + 0.01)) < 1e-4, "{k}");
    }

    #[test]
    fn values_are_recovered_from_relative_poses() {
        let a = lid();
        for q in [0.0, 0.3, 1.2] {
            assert!((a.joints[0].value_of(a.joints[0].motion(q)) - q).abs() < 1e-5);
        }
        let screw = Joint::screw("nut", 0, 1, Vec3::Y, Vec3::new(0.01, 0.0, 0.02), 0.004, -40.0..40.0);
        let m = screw.motion(1.0);
        assert!((Vec3::from(m.translation).y - 0.004 / std::f32::consts::TAU).abs() < 1e-7);
        for q in [-37.0, -3.5, 0.2, 12.9] {
            assert!((screw.value_of(screw.motion(q)) - q).abs() < 1e-3, "{q}");
        }
        assert!((a.joints[1].value_of(a.joints[1].motion(-0.004)) + 0.004).abs() < 1e-6);
    }

    #[test]
    fn mimics_follow_and_bad_trees_are_caught() {
        let mut a = lid();
        a.links.push("arm".into());
        a.joints.push(Joint::revolute("arm", 0, 3, Vec3::Z, Vec3::ZERO, -1.0..1.0).mimic(0, -0.5, 0.0));
        a.validate().unwrap();
        assert_eq!(a.resolve(&[1.0, 0.0, 0.7])[2], -0.5);
        assert_eq!(a.free(), vec![false, true, false]);
        let mut bad = lid();
        bad.joints[1].parent = 2;
        assert!(bad.validate().is_err());
    }

    #[test]
    fn urdf_names_every_link_and_joint() {
        let u = lid().urdf("obj_000001", |l| format!("obj_000001/link_{l}.ply"));
        assert_eq!(u.matches("<link ").count(), 3);
        assert!(u.contains("type=\"revolute\"") && u.contains("type=\"prismatic\""));
        assert!(u.contains("<origin xyz=\"0 1000 0\""));
    }

    #[test]
    fn urdf_mimics_are_in_millimetres_and_radians() {
        let a = Articulation {
            links: ["base", "turn", "slide", "follow_turn", "follow_slide", "slide_after_turn", "turn_after_slide"]
                .map(String::from)
                .to_vec(),
            joints: vec![
                Joint::revolute("turn", 0, 1, Vec3::Y, Vec3::ZERO, 0.0..1.0),
                Joint::prismatic("slide", 0, 2, Vec3::Y, 0.0..0.1),
                Joint::revolute("follow_turn", 0, 3, Vec3::Y, Vec3::ZERO, 0.0..1.0).mimic(0, 2.0, 0.25),
                Joint::prismatic("follow_slide", 0, 4, Vec3::Y, 0.0..0.1).mimic(1, 2.0, 0.25),
                Joint::prismatic("slide_after_turn", 0, 5, Vec3::Y, 0.0..0.1).mimic(0, 2.0, 0.25),
                Joint::revolute("turn_after_slide", 0, 6, Vec3::Y, Vec3::ZERO, 0.0..1.0).mimic(1, 2.0, 0.25),
            ],
        };
        a.validate().unwrap();
        let urdf = a.urdf("mimics", |l| format!("link_{l}.ply"));
        for mimic in [
            "<mimic joint=\"turn\" multiplier=\"2\" offset=\"0.25\"/>",
            "<mimic joint=\"slide\" multiplier=\"2\" offset=\"250\"/>",
            "<mimic joint=\"turn\" multiplier=\"2000\" offset=\"250\"/>",
            "<mimic joint=\"slide\" multiplier=\"0.002\" offset=\"0.25\"/>",
        ] {
            assert!(urdf.contains(mimic), "{mimic} in {urdf}");
        }
    }
}
