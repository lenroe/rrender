use std::f32::consts::{FRAC_PI_2, PI, TAU};

use glam::{Affine3A, Vec3};
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::{MM, SpringFinish, WIRES, coil, coil_hulls, flat_wire, hermite, on_coil, wire};
use crate::Part;
use crate::cabling::path as route;
use crate::finish::{self, Grain};
use crate::mesh::{smoothstep, sweep};
use crate::metric;

fn closed_heights(turns: f32, per_turn: u32, y0: f32, end: f32, active: f32) -> Vec<f32> {
    let n = (turns * per_turn as f32).ceil() as usize;
    let dt = turns / n as f32;
    let pitch = |t: f32| {
        let from_end = t.min(turns - t);
        end + (active - end) * smoothstep(0.7, 1.2, from_end)
    };
    let mut y = vec![y0];
    for k in 0..n {
        let t = k as f32 * dt;
        let last = y[k];
        y.push(last + 0.5 * (pitch(t) + pitch(t + dt)) * dt);
    }
    y
}

fn end_over_end(theta: f32, y: f32) -> Affine3A {
    let c = Vec3::new(0.0, y, 0.0);
    Affine3A::from_translation(c)
        * Affine3A::from_axis_angle(Vec3::new(theta.cos(), 0.0, -theta.sin()), PI)
        * Affine3A::from_translation(-c)
}

fn active_weight(turns: f32, per_turn: u32) -> f32 {
    *closed_heights(turns, per_turn, 0.0, 0.0, 1.0).last().unwrap_or(&1.0)
}

#[derive(Clone, Debug)]
pub struct CompressionSpring {
    pub wire: f32,
    pub mean: f32,
    pub cone: Option<f32>,
    pub pitch: f32,
    pub active: f32,
    pub ground: bool,
    pub finish: SpringFinish,
}

impl CompressionSpring {
    const PER_TURN: u32 = 36;

    pub fn sample(rng: &mut Rng) -> Self {
        let d = *rng.choose(WIRES);
        let index = if rng.chance(0.85) { rng.range(&(5.0..12.0)) } else { rng.range(&(4.0..16.0)) };
        let dm = d * index;
        let conical = rng.chance(0.12);
        let ground = d >= 0.8 && !conical && rng.chance(0.75);
        let pitch = (dm * rng.range(&(0.25..0.48))).max(1.3 * d);
        let slender = rng.range(&(0.7..3.5));
        let active = (((slender * (dm + d) - 3.0 * d) / pitch).round() as i32).max(2) as f32 + 0.5;
        let finish = SpringFinish::sample(rng);
        let cone = conical.then(|| dm * rng.range(&(1.4..2.0)));
        Self { wire: d, mean: dm, cone, pitch, active, ground, finish }
    }

    pub fn new(wire: f32, outer: f32, length: f32, finish: SpringFinish) -> Option<Self> {
        let mean = outer - wire;
        if !WIRES.contains(&wire) || !(4.0..=16.0).contains(&(mean / wire)) {
            return None;
        }
        let mut s = Self { wire, mean, cone: None, pitch: 0.0, active: 0.0, ground: wire >= 0.8, finish };
        let ends = if s.ground { -0.5 * wire } else { wire };
        let pitch_for = |active: f32| {
            let turns = active + 2.0;
            let w = active_weight(turns, Self::PER_TURN);
            (length - ends - wire * (turns - w)) / w
        };
        let mut active = ((length - 3.0 * wire) / (0.35 * mean).max(1.3 * wire)).round().max(2.0) + 0.5;
        while active > 2.5 && pitch_for(active) < 1.3 * wire {
            active -= 1.0;
        }
        s.active = active;
        s.pitch = pitch_for(active);
        (s.pitch >= 1.3 * wire).then_some(s)
    }

    fn heights(&self) -> (Vec<f32>, f32) {
        let d = self.wire * MM;
        let y0 = if self.ground { -0.25 * d } else { 0.5 * d };
        (closed_heights(self.active + 2.0, Self::PER_TURN, y0, d, self.pitch * MM), y0)
    }

    pub fn free_length(&self) -> f32 {
        let (heights, y0) = self.heights();
        heights[heights.len() - 1] + y0
    }

    pub fn outer_diameter(&self) -> f32 {
        (self.cone.unwrap_or(self.mean).max(self.mean) + self.wire) * MM
    }

    pub fn inner_diameter(&self) -> f32 {
        (self.mean - self.wire) * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let s = self;
        let d = s.wire * MM;
        let conical = s.cone.is_some();
        let ground = s.ground;
        let (active, turns) = (s.active, s.active + 2.0);
        let (finish_name, material) = (s.finish.name(), s.finish.material(rng, Grain::U));
        let r1 = 0.5 * s.mean * MM;
        let r0 = s.cone.map_or(r1, |c| 0.5 * c * MM);

        let (heights, y0) = s.heights();
        let n = heights.len() - 1;
        let length = heights[n] + y0;
        let path: Vec<Vec3> = (0..=n)
            .map(|k| {
                let t = turns * k as f32 / n as f32;
                on_coil(TAU * t, r0 + (r1 - r0) * t / turns, heights[k])
            })
            .collect();
        let mut shape = sweep(&path, &wire(0.5 * d), false, true, Vec3::Y);
        if ground {
            for p in &mut shape.positions {
                p.y = p.y.clamp(0.0, length);
            }
        }
        let ends = if ground { "closed and ground" } else { "closed" };
        let shape_name = if conical { "Conical compression spring" } else { "Compression spring" };
        let mut part = Part::new(
            "compression_spring",
            format!(
                "{shape_name} d {} × De {} × L0 {}, {} active coils, {ends}, {finish_name}",
                metric::mm(d, 1),
                metric::mm(2.0 * r0 + d, 1),
                metric::mm(length, 1),
                active
            ),
        );
        let slot = part.material(material);
        part.add(slot, &shape);
        part.hulls(coil_hulls((r0 - 0.5 * d, r0 + 0.5 * d), 0.0, (r1 - 0.5 * d, r1 + 0.5 * d), length, 8));
        if !conical {
            part.symmetry(Symmetry { continuous: Vec::new(), discrete: vec![end_over_end(PI * turns, 0.5 * length)] });
        }
        part
    }
}

pub(super) fn compression_spring(rng: &mut Rng) -> Part {
    CompressionSpring::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Hook {
    Center,
    Side,
    Extended,
}

impl Hook {
    fn name(self) -> &'static str {
        match self {
            Hook::Center => "loops over center",
            Hook::Side => "side loops",
            Hook::Extended => "extended hooks",
        }
    }
}

fn hook_path(hook: Hook, p0: Vec3, t0: Vec3, r: f32, d: f32, rl: f32, shank: f32) -> Vec<Vec3> {
    let along = Vec3::new(t0.x, 0.0, t0.z).normalize();
    let radial = Vec3::new(p0.x, 0.0, p0.z).normalize();
    let top = p0.y;
    let mut path = Vec::new();
    let around = |center: Vec3, u: Vec3, to: f32| -> Vec<Vec3> {
        (1..=40)
            .map(|k| {
                let a = to * k as f32 / 40.0;
                center + (u * a.sin() - Vec3::Y * a.cos()) * rl
            })
            .collect()
    };
    match hook {
        Hook::Center => {
            let b = Vec3::new(0.0, top + 1.1 * d, 0.0);
            let u = -radial;
            path.extend(hermite(p0, t0 * 1.3 * r, b, u * 1.3 * r, 14));
            let center = b + Vec3::Y * rl;
            let end = TAU - (1.0 - 1.2 * d / rl).clamp(-1.0, 1.0).acos();
            path.extend(around(center, u, end.max(1.3 * PI)));
        }
        Hook::Side => {
            let center = p0 + Vec3::Y * rl;
            let end = TAU - (1.0 - 1.1 * d / rl).clamp(-1.0, 1.0).acos();
            path.extend(around(center, along, end));
        }
        Hook::Extended => {
            let s0 = Vec3::new(0.0, top + 1.1 * d + 0.6 * r, 0.0);
            path.extend(hermite(p0, t0 * 1.5 * r, s0, Vec3::Y * 1.5 * r, 14));
            let s1 = s0 + Vec3::Y * shank;
            path.extend((1..=4).map(|k| s0.lerp(s1, k as f32 / 4.0)));
            let center = s1 + radial * rl;
            path.extend((1..=30).map(|k| {
                let a = 1.2 * PI * k as f32 / 30.0;
                center + (-radial * a.cos() + Vec3::Y * a.sin()) * rl
            }));
        }
    }
    path
}

fn hook_point(hook: Hook, p0: Vec3, r: f32, d: f32, rl: f32, shank: f32) -> Vec3 {
    let radial = Vec3::new(p0.x, 0.0, p0.z).normalize();
    let top = p0.y;
    match hook {
        Hook::Center => Vec3::new(0.0, top + 1.1 * d + 2.0 * rl - 0.5 * d, 0.0),
        Hook::Side => p0 + Vec3::Y * (2.0 * rl - 0.5 * d),
        Hook::Extended => Vec3::new(0.0, top + 1.1 * d + 0.6 * r + shank + rl - 0.5 * d, 0.0) + radial * rl,
    }
}

#[derive(Clone, Debug)]
pub struct ExtensionSpring {
    pub wire: f32,
    pub mean: f32,
    pub coils: f32,
    pub hooks: (Hook, Hook),
    pub loop_diameter: f32,
    pub shank: f32,
    pub finish: SpringFinish,
}

impl ExtensionSpring {
    pub fn sample(rng: &mut Rng) -> Self {
        let d = *rng.choose(&WIRES[..19]);
        let mean = d * rng.range(&(5.0..11.0));
        let coils = rng.count(&(5..28)) as f32 + 0.25 * rng.below(4) as f32;
        let hooks = [Hook::Center, Hook::Center, Hook::Side, Hook::Extended];
        let top = *rng.choose(&hooks);
        let bottom = if rng.chance(0.85) { top } else { *rng.choose(&hooks) };
        let loop_diameter = mean * rng.range(&(0.8..1.0));
        let shank = 0.5 * mean * rng.range(&(0.5..1.8));
        Self { wire: d, mean, coils, hooks: (bottom, top), loop_diameter, shank, finish: SpringFinish::sample(rng) }
    }

    pub fn body_length(&self) -> f32 {
        (self.coils + 1.0) * self.wire * MM
    }

    pub fn outer_diameter(&self) -> f32 {
        (self.mean + self.wire) * MM
    }

    pub fn hook_points(&self) -> (Vec3, Vec3) {
        let (d, r, body) = (self.wire * MM, 0.5 * self.mean * MM, self.coils);
        let (rl, shank) = (0.5 * self.loop_diameter * MM, self.shank * MM);
        let p0 = on_coil(TAU * body, r, d * body);
        let flip = end_over_end(PI * body, 0.5 * d * body);
        let top = hook_point(self.hooks.1, p0, r, d, rl, shank);
        let bottom = flip.transform_point3(hook_point(self.hooks.0, p0, r, d, rl, shank));
        (bottom, top)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let d = self.wire * MM;
        let r = 0.5 * self.mean * MM;
        let body = self.coils;
        let (bottom_hook, top_hook) = self.hooks;
        let (rl, shank) = (0.5 * self.loop_diameter * MM, self.shank * MM);
        let (finish_name, material) = (self.finish.name(), self.finish.material(rng, Grain::U));

        let pitch = d;
        let per_turn = 32;
        let n = (body * per_turn as f32).ceil() as usize;
        let mut path: Vec<Vec3> =
            (0..=n).map(|k| on_coil(TAU * body * k as f32 / n as f32, r, pitch * body * k as f32 / n as f32)).collect();
        let tangent = |a: Vec3, b: Vec3| (b - a).normalize();
        let top = hook_path(top_hook, path[n], tangent(path[n - 1], path[n]), r, d, rl, shank);
        let flip = end_over_end(PI * body, 0.5 * pitch * body);
        let bottom: Vec<Vec3> = hook_path(bottom_hook, path[n], tangent(path[n - 1], path[n]), r, d, rl, shank)
            .into_iter()
            .map(|p| flip.transform_point3(p))
            .collect();
        let mut wire_path: Vec<Vec3> = bottom.iter().rev().copied().collect();
        wire_path.append(&mut path);
        wire_path.extend(top.iter().copied());

        let ends =
            if top_hook == bottom_hook { top_hook.name().to_string() } else { format!("{} / {}", bottom_hook.name(), top_hook.name()) };
        let mut part = Part::new(
            "extension_spring",
            format!("Extension spring d {} × De {} × {} coils, {ends}, {finish_name}", metric::mm(d, 1), metric::mm(2.0 * r + d, 1), body),
        );
        let slot = part.material(material);
        part.add(slot, &sweep(&wire_path, &wire(0.5 * d), false, true, Vec3::Y));
        part.hulls(coil_hulls((r - 0.5 * d, r + 0.5 * d), -0.5 * d, (r - 0.5 * d, r + 0.5 * d), pitch * body + 0.5 * d, 6));
        part.hulls(route::hulls(&top, 0.5 * d, 4));
        part.hulls(route::hulls(&bottom, 0.5 * d, 4));
        if top_hook == bottom_hook {
            part.symmetry(Symmetry { continuous: Vec::new(), discrete: vec![flip] });
        }
        part
    }
}

pub(super) fn extension_spring(rng: &mut Rng) -> Part {
    ExtensionSpring::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LegEnd {
    Straight,
    Bent,
    Hook,
}

fn leg(p0: Vec3, dir: Vec3, length: f32, end: LegEnd, up: Vec3, d: f32) -> Vec<Vec3> {
    let mut path: Vec<Vec3> = (1..=6).map(|k| p0 + dir * length * k as f32 / 6.0).collect();
    let tip = p0 + dir * length;
    let bend = 1.5 * d;
    match end {
        LegEnd::Straight => {}
        LegEnd::Bent => {
            let center = tip + up * bend;
            path.extend((1..=8).map(|k| {
                let a = FRAC_PI_2 * k as f32 / 8.0;
                center + (dir * a.sin() - up * a.cos()) * bend
            }));
            let corner = center + dir * bend;
            path.extend((1..=3).map(|k| corner + up * 3.0 * d * k as f32 / 3.0));
        }
        LegEnd::Hook => {
            let radius = 2.0 * d;
            let center = tip + up * radius;
            path.extend((1..=14).map(|k| {
                let a = PI * k as f32 / 14.0;
                center + (dir * a.sin() - up * a.cos()) * radius
            }));
            let back = center + up * radius;
            path.extend((1..=2).map(|k| back - dir * 1.5 * d * k as f32 / 2.0));
        }
    }
    path
}

pub(super) fn torsion_spring(rng: &mut Rng) -> Part {
    TorsionSpring::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TorsionLeg {
    pub length: f32,
    pub end: LegEnd,
}

#[derive(Clone, Debug)]
pub struct TorsionSpring {
    pub wire: f32,
    pub mean: f32,
    pub coils: u32,
    pub angle: f32,
    pub pitch: f32,
    pub legs: (TorsionLeg, TorsionLeg),
    pub double: Option<f32>,
    pub finish: SpringFinish,
}

impl TorsionSpring {
    pub fn sample(rng: &mut Rng) -> Self {
        let d = *rng.choose(&WIRES[..19]);
        let mean = d * rng.range(&(5.0..12.0));
        let double = rng.chance(0.2);
        let angle = *rng.choose(&[0.0, 90.0, 135.0, 180.0, 180.0, 270.0]);
        let coils = rng.count(&(if double { 2..7 } else { 2..12 }));
        let pitch = d * if rng.chance(0.6) { 1.0 } else { rng.range(&(1.05..1.3)) };
        let ends = [LegEnd::Straight, LegEnd::Straight, LegEnd::Bent, LegEnd::Hook];
        let end0 = *rng.choose(&ends);
        let same = rng.chance(0.7);
        let end1 = if same { end0 } else { *rng.choose(&ends) };
        let l0 = mean * rng.range(&(1.0..3.5));
        let l1 = if same && rng.chance(0.8) { l0 } else { mean * rng.range(&(1.0..3.5)) };
        let finish = SpringFinish::sample(rng);
        let double = double.then(|| 2.0 * d * rng.range(&(1.2..2.0)));
        let legs = (TorsionLeg { length: l0, end: end0 }, TorsionLeg { length: l1, end: end1 });
        Self { wire: d, mean, coils, angle, pitch, legs, double, finish }
    }

    pub fn inner_diameter(&self) -> f32 {
        (self.mean - self.wire) * MM
    }

    pub fn outer_diameter(&self) -> f32 {
        (self.mean + self.wire) * MM
    }

    pub fn body_length(&self) -> f32 {
        let top = self.pitch * (self.coils as f32 + self.angle / 360.0);
        (match self.double {
            Some(gap) => 2.0 * top + gap,
            None => top,
        } + self.wire)
            * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let d = self.wire * MM;
        let r = 0.5 * self.mean * MM;
        let double = self.double.is_some();
        let angle = self.angle;
        let body = self.coils as f32 + angle / 360.0;
        let pitch = self.pitch * MM;
        let (end0, end1) = (self.legs.0.end, self.legs.1.end);
        let (l0, l1) = (self.legs.0.length * MM, self.legs.1.length * MM);
        let (finish_name, material) = (self.finish.name(), self.finish.material(rng, Grain::U));

        let per_turn = 32;
        let n = (body * per_turn as f32).ceil() as usize;
        let coil_a: Vec<Vec3> = (0..=n).map(|k| on_coil(TAU * body * k as f32 / n as f32, r, pitch * body * k as f32 / n as f32)).collect();
        let horizontal = |v: Vec3| Vec3::new(v.x, 0.0, v.z).normalize();
        let first_dir = horizontal(coil_a[0] - coil_a[1]);
        let last_dir = horizontal(coil_a[n] - coil_a[n - 1]);
        let leg0 = leg(coil_a[0], first_dir, l0, end0, -Vec3::Y, d);
        let mut path: Vec<Vec3> = leg0.iter().rev().copied().collect();
        path.extend(coil_a.iter().copied());
        let mut hulls = Vec::new();
        let top = coil_a[n].y;
        let height;
        if let Some(gap) = self.double {
            let gap = gap * MM;
            let mirror = |p: Vec3| Vec3::new(p.x, 2.0 * top + gap - p.y, p.z);
            let reach = 2.0 * r * rng.range(&(1.0..2.0));
            let p = coil_a[n];
            let out: Vec<Vec3> = (1..=5).map(|k| p + last_dir * reach * k as f32 / 5.0).collect();
            let center = p + last_dir * reach + Vec3::Y * 0.5 * gap;
            let around: Vec<Vec3> = (1..=16)
                .map(|k| {
                    let a = PI * k as f32 / 16.0;
                    center + (last_dir * a.sin() - Vec3::Y * a.cos()) * 0.5 * gap
                })
                .collect();
            let back: Vec<Vec3> = (1..5).map(|k| mirror(p) + last_dir * reach * (1.0 - k as f32 / 5.0)).collect();
            let u: Vec<Vec3> = out.iter().chain(&around).chain(&back).copied().collect();
            hulls.extend(route::hulls(&u, 0.5 * d, 2));
            path.extend(u);
            path.extend(coil_a.iter().rev().map(|&p| mirror(p)));
            let leg1: Vec<Vec3> = leg0.iter().map(|&p| mirror(p)).collect();
            hulls.extend(route::hulls(&leg1, 0.5 * d, 2));
            path.extend(leg1);
            height = 2.0 * top + gap;
            hulls.extend(coil_hulls((r - 0.5 * d, r + 0.5 * d), top + gap - 0.5 * d, (r - 0.5 * d, r + 0.5 * d), height + 0.5 * d, 5));
        } else {
            let leg1 = leg(coil_a[n], last_dir, l1, end1, Vec3::Y, d);
            hulls.extend(route::hulls(&leg1, 0.5 * d, 2));
            path.extend(leg1);
            height = top;
        }
        hulls.extend(route::hulls(&leg0, 0.5 * d, 2));
        hulls.extend(coil_hulls(
            (r - 0.5 * d, r + 0.5 * d),
            -0.5 * d,
            (r - 0.5 * d, r + 0.5 * d),
            top + 0.5 * d,
            if double { 5 } else { 6 },
        ));

        let what = if double { "Double torsion spring" } else { "Torsion spring" };
        let mut part = Part::new(
            "torsion_spring",
            format!(
                "{what} d {} × De {} × {} coils, legs {}/{} at {}°, {finish_name}",
                metric::mm(d, 1),
                metric::mm(2.0 * r + d, 1),
                body,
                metric::mm(l0, 1),
                metric::mm(l1, 1),
                angle
            ),
        );
        let slot = part.material(material);
        part.add(slot, &sweep(&path, &wire(0.5 * d), false, true, Vec3::Y));
        part.hulls(hulls);
        if !double && end0 == end1 && l0 == l1 {
            part.symmetry(Symmetry { continuous: Vec::new(), discrete: vec![end_over_end(PI * body, 0.5 * height)] });
        }
        part
    }
}

const DIE_SIZES: &[(f32, f32)] =
    &[(10.0, 5.0), (12.5, 6.3), (16.0, 8.0), (20.0, 10.0), (25.0, 12.5), (32.0, 16.0), (40.0, 20.0), (50.0, 25.0), (63.0, 32.0)];

const DIE_LENGTHS: &[f32] = &[25.0, 32.0, 38.0, 44.0, 51.0, 64.0, 76.0, 89.0, 102.0, 115.0, 127.0, 152.0, 178.0, 203.0, 254.0, 305.0];

pub(super) fn die_spring(rng: &mut Rng) -> Part {
    DieSpring::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DieLoad {
    Light,
    Medium,
    Heavy,
    ExtraHeavy,
}

#[derive(Clone, Debug)]
pub struct DieSpring {
    pub hole: f32,
    pub rod: f32,
    pub length: f32,
    pub load: DieLoad,
}

impl DieSpring {
    pub fn sample(rng: &mut Rng) -> Self {
        let &(hole, rod) = rng.choose(DIE_SIZES);
        let lengths: Vec<f32> = DIE_LENGTHS.iter().copied().filter(|&l| l >= hole.max(25.0) && l <= (6.0 * hole).min(254.0)).collect();
        let length = *rng.choose(&lengths);
        let load = [DieLoad::Light, DieLoad::Medium, DieLoad::Heavy, DieLoad::ExtraHeavy][rng.below(4)];
        Self { hole, rod, length, load }
    }

    pub fn new(hole: f32, length: f32, load: DieLoad) -> Option<Self> {
        let &(hole, rod) = DIE_SIZES.iter().find(|s| s.0 == hole)?;
        DIE_LENGTHS.contains(&length).then_some(Self { hole, rod, length, load })
    }

    pub fn hole_diameter(&self) -> f32 {
        self.hole * MM
    }

    pub fn rod_diameter(&self) -> f32 {
        self.rod * MM
    }

    pub fn free_length(&self) -> f32 {
        self.length * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (hole, rod, length) = (self.hole, self.rod, self.length);
        let (class_name, color, thickness, solid) = [
            ("green, light load", Vec3::new(0.04, 0.32, 0.1), 0.48, 0.4),
            ("blue, medium load", Vec3::new(0.02, 0.1, 0.45), 0.6, 0.5),
            ("red, heavy load", Vec3::new(0.5, 0.025, 0.02), 0.74, 0.58),
            ("yellow, extra heavy load", Vec3::new(0.72, 0.5, 0.02), 0.9, 0.66),
        ][self.load as usize];
        let mut part = Part::new(
            "die_spring",
            format!("ISO 10243 die spring {}×{}×{}, {class_name}", metric::decimal(hole, 1), metric::decimal(rod, 1), length as u32),
        );
        let shade = color * rng.range(&(0.9..1.1));
        let slot = part.material(finish::paint(rng, shade));

        let (ro, ri) = (0.5 * hole * MM * 0.97, 0.5 * rod * MM * 1.06);
        let w = ro - ri;
        let h = w * thickness * rng.range(&(0.95..1.05));
        let l0 = length * MM;
        let turns = (solid * l0 / h).round().max(4.0) + 0.5;
        let per_turn = 40;
        let y0 = 0.2 * h;
        let weight = active_weight(turns, per_turn);
        let active = (l0 - 2.0 * y0 - h * (turns - weight)) / weight.max(1e-3);
        let heights = closed_heights(turns, per_turn, y0, h, active.max(1.1 * h));
        let n = heights.len() - 1;
        let total = heights[n] + y0;
        let rm = 0.5 * (ro + ri);
        let path: Vec<(f32, f32, f32)> = (0..=n).map(|k| (TAU * turns * k as f32 / n as f32, rm, heights[k])).collect();
        let section = flat_wire(w, h, 0.18 * h);
        let mut shape = coil(&section, &path);
        for p in &mut shape.positions {
            p.y = p.y.clamp(0.0, total);
        }
        part.add(slot, &shape);
        part.hulls(coil_hulls((ri, ro), 0.0, (ri, ro), total, 8));
        part.symmetry(Symmetry { continuous: Vec::new(), discrete: vec![end_over_end(PI * turns, 0.5 * total)] });
        part
    }
}
