use std::f32::consts::{PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::{Material, Rng, Symmetry};

use super::metal::{self, Plating};
use crate::Part;
use crate::finish::{self, Grain};
use crate::mesh;
use crate::metric::MM;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WhiskStyle {
    Balloon,
    French,
    Flat,
    Ball,
    Coil,
    Twisted,
}

impl WhiskStyle {
    fn name(self) -> &'static str {
        match self {
            Self::Balloon => "balloon whisk",
            Self::French => "French whisk",
            Self::Flat => "flat roux whisk",
            Self::Ball => "ball-tip whisk",
            Self::Coil => "coil whisk",
            Self::Twisted => "twisted-wire whisk",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WhiskHandle {
    Steel,
    Wood,
    Plastic,
    Wire,
}

#[derive(Clone, Debug)]
pub struct Whisk {
    pub style: WhiskStyle,
    pub grip: WhiskHandle,
    pub loops: u32,
    pub length: f32,
    pub radius: f32,
    pub wire: f32,
    pub handle: f32,
    pub handle_radius: f32,
    pub ferrule: f32,
    pub belly: f32,
    pub hanging_ring: bool,
}

impl Whisk {
    pub fn sample(rng: &mut Rng) -> Self {
        let style = rng.weighted(&[
            (WhiskStyle::Balloon, 5.0),
            (WhiskStyle::French, 3.0),
            (WhiskStyle::Flat, 1.5),
            (WhiskStyle::Ball, 1.0),
            (WhiskStyle::Coil, 1.0),
            (WhiskStyle::Twisted, 1.2),
        ]);
        let length = match style {
            WhiskStyle::Balloon => rng.range(&(120.0..220.0)),
            WhiskStyle::French => rng.range(&(130.0..230.0)),
            WhiskStyle::Flat => rng.range(&(90.0..150.0)),
            WhiskStyle::Ball => rng.range(&(100.0..150.0)),
            WhiskStyle::Coil => rng.range(&(90.0..130.0)),
            WhiskStyle::Twisted => rng.range(&(100.0..150.0)),
        };
        let radius_share = match style {
            WhiskStyle::Balloon => rng.range(&(0.2..0.27)),
            WhiskStyle::French => rng.range(&(0.1..0.15)),
            WhiskStyle::Flat => rng.range(&(0.2..0.34)),
            WhiskStyle::Ball => rng.range(&(0.13..0.2)),
            WhiskStyle::Coil => rng.range(&(0.24..0.3)),
            WhiskStyle::Twisted => rng.range(&(0.2..0.27)),
        };
        let grip = match style {
            WhiskStyle::Twisted | WhiskStyle::Coil => WhiskHandle::Wire,
            _ => rng.weighted(&[(WhiskHandle::Steel, 4.0), (WhiskHandle::Wood, 2.0), (WhiskHandle::Plastic, 2.0)]),
        };
        let loops = match style {
            WhiskStyle::Balloon => *rng.choose(&[4, 5, 6, 7, 8]),
            WhiskStyle::French => *rng.choose(&[4, 5, 6]),
            WhiskStyle::Flat => *rng.choose(&[3, 4, 5]),
            WhiskStyle::Ball => *rng.choose(&[7, 9, 11]),
            WhiskStyle::Coil => 1,
            WhiskStyle::Twisted => *rng.choose(&[3, 4, 5]),
        };
        let length = length * MM;
        Self {
            style,
            grip,
            loops,
            length,
            radius: length * radius_share,
            wire: rng.range(&(0.9..1.6)) * MM,
            handle: rng.range(&(105.0..175.0)) * MM,
            handle_radius: rng.range(&(8.0..13.0)) * MM,
            ferrule: rng.range(&(18.0..32.0)) * MM,
            belly: match style {
                WhiskStyle::Balloon => rng.range(&(0.48..0.72)),
                WhiskStyle::French => rng.range(&(0.82..1.08)),
                _ => rng.range(&(0.6..0.9)),
            },
            hanging_ring: grip == WhiskHandle::Steel && rng.chance(0.55),
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (steel_name, steel) = self.steel(rng);
        let mut part = Part::new("whisk", self.title(steel_name));
        let m = part.material(steel.clone());
        let handle_material = self.grip_material(rng, &steel);
        let h = part.material(handle_material);
        self.add_handle(&mut part, m, h);
        match self.style {
            WhiskStyle::Balloon | WhiskStyle::French => self.add_loops(&mut part, m),
            WhiskStyle::Flat => self.add_flat(&mut part, m),
            WhiskStyle::Ball => self.add_ball(&mut part, m),
            WhiskStyle::Coil => self.add_coil(&mut part, m),
            WhiskStyle::Twisted => self.add_twisted(&mut part, m),
        }
        part.symmetry(match self.style {
            WhiskStyle::Balloon | WhiskStyle::French if !self.hanging_ring => Symmetry::cyclic(Vec3::X, 2 * self.loops),
            WhiskStyle::Ball if !self.hanging_ring => Symmetry::cyclic(Vec3::X, self.loops),
            _ => Symmetry::none(),
        });
        part
    }

    fn title(&self, material: &str) -> String {
        format!("{} {:.0} mm, {} wires, {material}", self.style.name(), (self.length + self.handle) / MM, 2 * self.loops)
    }

    fn steel(&self, rng: &mut Rng) -> (&'static str, Material) {
        let plating = if rng.chance(0.75) { Plating::MirrorStainless } else { Plating::SatinStainless };
        (plating.name(), metal::plating(rng, plating, Grain::V))
    }

    fn grip_material(&self, rng: &mut Rng, steel: &Material) -> Material {
        match self.grip {
            WhiskHandle::Steel | WhiskHandle::Wire => steel.clone(),
            WhiskHandle::Wood => finish::wood(rng, Grain::V).1,
            WhiskHandle::Plastic => {
                let c = *rng.choose(&[
                    Vec3::splat(0.02),
                    Vec3::splat(0.03),
                    Vec3::new(0.5, 0.06, 0.04),
                    Vec3::new(0.12, 0.34, 0.2),
                    Vec3::new(0.86, 0.84, 0.8),
                ]);
                finish::molded(rng, c)
            }
        }
    }

    fn add_handle(&self, part: &mut Part, m: usize, h: usize) {
        let along_x = Affine3A::from_rotation_z(-0.5 * PI);
        let (lh, r) = (self.handle, self.handle_radius);
        let profile = match self.grip {
            WhiskHandle::Steel => {
                let mut pts = vec![Vec2::new(0.0, lh * 0.012), Vec2::new(0.7 * r, 0.0), Vec2::new(0.92 * r, 0.04 * lh)];
                pts.extend([Vec2::new(0.8 * r, 0.3 * lh), Vec2::new(0.66 * r, 0.9 * lh), Vec2::new(0.62 * r, lh), Vec2::new(0.0, lh)]);
                pts
            }
            WhiskHandle::Wood => vec![
                Vec2::new(0.0, -2.0 * MM),
                Vec2::new(0.55 * r, -1.8 * MM),
                Vec2::new(0.92 * r, 0.05 * lh),
                Vec2::new(1.02 * r, 0.25 * lh),
                Vec2::new(0.82 * r, 0.82 * lh),
                Vec2::new(0.72 * r, lh),
                Vec2::new(0.0, lh),
            ],
            WhiskHandle::Plastic => vec![
                Vec2::new(0.0, -MM),
                Vec2::new(0.8 * r, -0.5 * MM),
                Vec2::new(0.95 * r, 0.05 * lh),
                Vec2::new(0.9 * r, 0.6 * lh),
                Vec2::new(1.15 * r, 0.82 * lh),
                Vec2::new(0.9 * r, lh),
                Vec2::new(0.0, lh),
            ],
            WhiskHandle::Wire => vec![Vec2::new(0.0, 0.0), Vec2::new(0.42 * r, 0.0), Vec2::new(0.42 * r, lh), Vec2::new(0.0, lh)],
        };
        let corners = vec![mesh::Corner::Fillet(0.2 * r); profile.len()];
        let smooth = mesh::rounded(&profile, &corners, false);
        part.add(h, &mesh::revolve(&smooth, 56).transformed(along_x));
        part.hull(crate::hull::transformed(&crate::hull::frustum(0.9 * r, 0.0, 0.8 * r, lh), along_x));
        if self.grip != WhiskHandle::Wire {
            self.add_ferrule(part, m, along_x);
        }
        if self.hanging_ring {
            let ring = mesh::torus(0.9 * r, 0.11 * r, 32, 8);
            let at = Affine3A::from_translation(Vec3::new(-0.85 * r, 0.0, 0.0)) * Affine3A::from_rotation_x(0.5 * PI);
            let ring = ring.transformed(at);
            part.hull(ring.positions.iter().step_by(13).copied().collect());
            part.add(m, &ring);
        }
    }

    fn add_ferrule(&self, part: &mut Part, m: usize, along_x: Affine3A) {
        let (lh, r, l) = (self.handle, self.handle_radius, self.ferrule);
        let ro = 0.72 * r;
        let profile = [
            Vec2::new(0.0, 0.0),
            Vec2::new(ro, 0.0),
            Vec2::new(1.06 * ro, 0.03 * l),
            Vec2::new(ro, 0.06 * l),
            Vec2::new(ro, 0.82 * l),
            Vec2::new(0.95 * ro, 0.9 * l),
            Vec2::new(1.04 * ro, 0.95 * l),
            Vec2::new(0.55 * ro, l),
            Vec2::new(0.0, l),
        ];
        let corners = vec![mesh::Corner::Fillet(0.08 * ro); profile.len()];
        let at = Affine3A::from_translation(Vec3::new(lh - 0.5 * l, 0.0, 0.0)) * along_x;
        part.add(m, &mesh::revolve(&mesh::rounded(&profile, &corners, false), 40).transformed(at));
    }

    fn wire_section(&self) -> Vec<Vec2> {
        mesh::circle(0.5 * self.wire, 8)
    }

    fn add_loops(&self, part: &mut Part, m: usize) {
        let (lh, l, rb) = (self.handle, self.length, self.radius);
        let start_r = 0.45 * self.handle_radius;
        let section = self.wire_section();
        let base = lh + 4.0 * MM;
        let belly = self.belly;
        let shape = |x: f32| 1.35 * x.powf(belly) * (1.0 - x.powf(2.4)).max(0.0).sqrt();
        let x0 = (start_r / (1.35 * rb)).powf(1.0 / belly).min(0.25);
        let mut cage = Vec::new();
        for k in 0..self.loops {
            let turn = Affine3A::from_rotation_x(PI * k as f32 / self.loops as f32);
            let mut path = vec![Vec3::new(lh - 18.0 * MM, 0.55 * start_r, 0.0), Vec3::new(lh - 2.0 * MM, 0.8 * start_r, 0.0)];
            let steps = 64;
            path.extend((0..=steps).map(|i| {
                let phi = PI * i as f32 / steps as f32;
                let x = x0 + (1.0 - x0) * 0.5 * (1.0 - phi.cos());
                Vec3::new(base + l * x, rb * shape(x), 0.0)
            }));
            path.extend((1..=steps).rev().map(|i| {
                let phi = PI * i as f32 / steps as f32;
                let x = x0 + (1.0 - x0) * 0.5 * (1.0 - phi.cos());
                Vec3::new(base + l * x, -rb * shape(x), 0.0)
            }));
            path.push(Vec3::new(lh - 2.0 * MM, -0.8 * start_r, 0.0));
            path.push(Vec3::new(lh - 18.0 * MM, -0.55 * start_r, 0.0));
            let path: Vec<Vec3> = path.into_iter().map(|p| turn.transform_point3(p)).collect();
            part.add(m, &mesh::sweep(&path, &section, false, true, turn.transform_vector3(Vec3::Z)));
            cage.extend(path.iter().copied());
        }
        part.hull(cage);
    }

    fn add_flat(&self, part: &mut Part, m: usize) {
        let (lh, l, rb) = (self.handle, self.length, self.radius);
        let section = self.wire_section();
        let mut cage = Vec::new();
        for k in 0..self.loops {
            let f = 1.0 - 0.8 * k as f32 / self.loops as f32;
            let (width, reach) = (rb * f, l * (0.55 + 0.45 * f));
            let n = 48;
            let path: Vec<Vec3> = (0..=n)
                .map(|i| {
                    let t = -PI + TAU * i as f32 / n as f32;
                    Vec3::new(lh + 0.5 * reach * (1.0 + t.cos()) * 1.0 - 0.0, 0.02 * width * (t * 2.0).sin(), width * t.sin())
                })
                .collect();
            part.add(m, &mesh::sweep(&path, &section, false, true, Vec3::Y));
            cage.extend(path.iter().copied());
        }
        part.hull(cage);
    }

    fn add_ball(&self, part: &mut Part, m: usize) {
        let (lh, l, rb) = (self.handle, self.length, self.radius);
        let section = self.wire_section();
        let bead = mesh::sphere(1.0, 12);
        let mut cage = Vec::new();
        for k in 0..self.loops {
            let angle = TAU * k as f32 / self.loops as f32;
            let tilt = Affine3A::from_rotation_x(angle);
            let n = 18;
            let path: Vec<Vec3> = (0..=n)
                .map(|i| {
                    let t = i as f32 / n as f32;
                    Vec3::new(lh - 15.0 * MM + (l + 15.0 * MM) * t, rb * t.powf(1.6), 0.0)
                })
                .map(|p| tilt.transform_point3(p))
                .collect();
            part.add(m, &mesh::sweep(&path, &section, false, true, tilt.transform_vector3(Vec3::Z)));
            let last = *path.last().expect("path");
            let r = 2.4 * self.wire;
            part.add(m, &bead.clone().transformed(Affine3A::from_translation(last) * Affine3A::from_scale(Vec3::splat(r))));
            cage.extend(path.iter().copied());
        }
        part.hull(cage);
    }

    fn add_coil(&self, part: &mut Part, m: usize) {
        let (lh, l, rb) = (self.handle, self.length, self.radius);
        let section = self.wire_section();
        let center = lh + 0.5 * l + 0.25 * l;
        let (a, b) = (0.5 * l, rb);
        let ring_point = |t: f32| Vec3::new(center - a * t.cos(), 0.0, b * t.sin());
        let n = 96;
        let frame: Vec<Vec3> = (0..n).map(|i| ring_point(TAU * i as f32 / n as f32)).collect();
        part.add(m, &mesh::sweep(&frame, &section, true, false, Vec3::Y));
        let coil_radius = 0.26 * rb.min(a);
        let turns = 2.0 * PI * rb.max(0.6 * a) / (coil_radius * 0.9);
        let coil_n = (turns * 14.0) as usize;
        let coil: Vec<Vec3> = (0..=coil_n)
            .map(|i| {
                let t = TAU * i as f32 / coil_n as f32;
                let phi = turns * t;
                let radial = (Vec3::new(-t.cos() / a, 0.0, t.sin() / b)).normalize();
                ring_point(t) + coil_radius * (radial * phi.cos() + Vec3::Y * phi.sin())
            })
            .collect();
        part.add(m, &mesh::sweep(&coil, &mesh::circle(0.42 * self.wire, 6), false, true, Vec3::Y));
        let stem = [Vec3::new(lh - 15.0 * MM, 0.0, 0.0), Vec3::new(center - a, 0.0, 0.0)];
        part.add(m, &mesh::sweep(&stem, &section, false, true, Vec3::Y));
        let mut cage = frame;
        cage.extend(coil.iter().step_by(4).copied());
        part.hull(cage);
    }

    fn add_twisted(&self, part: &mut Part, m: usize) {
        self.add_loops_short(part, m);
        let (lh, r) = (self.handle, self.handle_radius);
        let section = self.wire_section();
        for k in 0..2 {
            let phase = PI * k as f32;
            let turns = lh / (5.0 * MM);
            let n = 240;
            let helix: Vec<Vec3> = (0..=n)
                .map(|i| {
                    let t = i as f32 / n as f32;
                    let a = phase + turns * TAU * t;
                    Vec3::new(lh * t, 0.3 * r * a.sin(), 0.3 * r * a.cos())
                })
                .collect();
            part.add(m, &mesh::sweep(&helix, &section, false, true, Vec3::Y));
        }
        let eye = mesh::torus(0.9 * r, 0.5 * self.wire, 28, 8);
        let eye = eye.transformed(Affine3A::from_translation(Vec3::new(-0.8 * r, 0.0, 0.0)) * Affine3A::from_rotation_x(0.5 * PI));
        part.hull(eye.positions.iter().step_by(11).copied().collect());
        part.add(m, &eye);
    }

    fn add_loops_short(&self, part: &mut Part, m: usize) {
        self.add_loops(part, m);
    }
}

pub fn whisk(rng: &mut Rng) -> Part {
    Whisk::sample(rng).build(rng)
}
