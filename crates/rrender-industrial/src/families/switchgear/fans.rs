use std::f32::consts::TAU;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;

use crate::families::electrical::ral;
use crate::mesh::{cuboid, cylinder, loft, plate_xz, rounded_rect, segments_for, tube};
use crate::metric::MM;
use crate::{Part, finish, hull};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FanFrame {
    pub cutout: f32,
    pub outer: f32,
    pub fan: f32,
    pub depth: f32,
    pub outlet_depth: f32,
}

pub const FAN_FRAMES: [FanFrame; 5] = [
    FanFrame { cutout: 92.0, outer: 116.5, fan: 80.0, depth: 55.0, outlet_depth: 18.0 },
    FanFrame { cutout: 124.0, outer: 148.5, fan: 115.0, depth: 68.0, outlet_depth: 22.0 },
    FanFrame { cutout: 177.0, outer: 204.0, fan: 150.0, depth: 90.0, outlet_depth: 25.0 },
    FanFrame { cutout: 224.0, outer: 255.0, fan: 200.0, depth: 105.0, outlet_depth: 28.0 },
    FanFrame { cutout: 292.0, outer: 323.0, fan: 250.0, depth: 130.0, outlet_depth: 30.0 },
];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Grille {
    Louvers,
    Grid,
}

#[derive(Clone, Copy, Debug)]
pub struct FilterFan {
    pub size: usize,
    pub fan: bool,
    pub grille: Grille,
    pub front_depth: f32,
    pub color: Vec3,
    pub blades: u32,
}

impl FilterFan {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = [0, 0, 1, 1, 2, 2, 3, 4][rng.below(8)];
        Self::with_size(size, rng.chance(0.65), rng)
    }

    pub fn with_size(size: usize, fan: bool, rng: &mut Rng) -> Self {
        let grille = if rng.chance(0.6) { Grille::Louvers } else { Grille::Grid };
        let color = if rng.chance(0.7) { ral::LIGHT_GRAY } else { ral::BLACK };
        Self { size, fan, grille, front_depth: rng.range(&(16.0..24.0)) * MM, color, blades: 5 + rng.below(3) as u32 }
    }

    fn frame(&self) -> &'static FanFrame {
        &FAN_FRAMES[self.size]
    }

    pub fn cutout(&self) -> f32 {
        self.frame().cutout * MM
    }

    pub fn outer(&self) -> f32 {
        self.frame().outer * MM
    }

    pub fn depth(&self) -> f32 {
        if self.fan { self.frame().depth * MM } else { self.frame().outlet_depth * MM }
    }

    pub fn panel(&self) -> std::ops::Range<f32> {
        1.0 * MM..3.0 * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        filter_fan_part(self, rng)
    }
}

pub fn filter_fan(rng: &mut Rng) -> Part {
    FilterFan::sample(rng).build(rng)
}

fn filter_fan_part(s: &FilterFan, rng: &mut Rng) -> Part {
    let frame = s.frame();
    let mut part = Part::new(
        "filter_fan",
        format!(
            "{} {}×{} mm, cut-out {}×{} mm, {}",
            if s.fan { "Filter fan" } else { "Outlet filter" },
            frame.outer,
            frame.outer,
            frame.cutout,
            frame.cutout,
            if s.grille == Grille::Louvers { "louvered" } else { "grid" }
        ),
    );
    let hood = part.material(finish::molded_batch(rng, s.color));
    let mat = part.material(Material::plastic(Vec3::new(0.82, 0.82, 0.76) * rng.range(&(0.85..1.0)), 0.95).sheen(Vec3::splat(0.4), 0.6));
    let o = 0.5 * s.outer();
    let fd = s.front_depth;
    let border = (0.07 * s.outer()).clamp(8.0 * MM, 16.0 * MM);
    let inner = o - border;
    let outline = rounded_rect(Vec2::splat(2.0 * o), 3.0 * MM);
    let opening = rounded_rect(Vec2::splat(2.0 * inner), 1.5 * MM);
    part.add(hood, &plate_xz(&outline, &[opening], 0.0, fd, 1.5 * MM));
    let grille_t = 1.6 * MM;
    match s.grille {
        Grille::Louvers => {
            let pitch = (0.06 * s.outer()).clamp(7.0 * MM, 14.0 * MM);
            let n = (2.0 * inner / pitch).floor() as u32;
            let depth = 0.9 * pitch;
            for k in 0..n {
                let z = -inner + (k as f32 + 0.5) * (2.0 * inner / n as f32);
                let section = [Vec2::new(-inner, 0.0), Vec2::new(inner, 0.0), Vec2::new(inner, grille_t), Vec2::new(-inner, grille_t)];
                let slat = plate_xz(&section, &[], 0.0, depth, 0.0);
                let at = Affine3A::from_translation(Vec3::new(0.0, fd - 0.5 * MM, z - 0.3 * pitch))
                    * Affine3A::from_rotation_x(-0.75 + std::f32::consts::PI);
                part.add(hood, &slat.transformed(at));
            }
        }
        Grille::Grid => {
            let pitch = (0.05 * s.outer()).clamp(7.0 * MM, 12.0 * MM);
            let n = (2.0 * inner / pitch).floor() as u32;
            for k in 1..n {
                let c = -inner + k as f32 * (2.0 * inner / n as f32);
                part.add(
                    hood,
                    &cuboid(Vec3::new(c - 0.5 * grille_t, fd - 4.0 * MM, -inner), Vec3::new(c + 0.5 * grille_t, fd - 0.5 * MM, inner)),
                );
                part.add(
                    hood,
                    &cuboid(Vec3::new(-inner, fd - 4.0 * MM, c - 0.5 * grille_t), Vec3::new(inner, fd - 0.8 * MM, c + 0.5 * grille_t)),
                );
            }
        }
    }
    part.add(
        mat,
        &cuboid(
            Vec3::new(-inner - 0.5 * MM, 0.5 * MM, -inner - 0.5 * MM),
            Vec3::new(inner + 0.5 * MM, fd - 0.6 * s.front_depth, inner + 0.5 * MM),
        ),
    );

    let body = part.material(finish::molded_batch(rng, s.color));
    let c = 0.5 * s.cutout() - 0.5 * MM;
    let depth = s.depth();
    let wall = 2.2 * MM;
    let walls = rounded_rect(Vec2::splat(2.0 * c), 2.0 * MM);
    let inside = rounded_rect(Vec2::splat(2.0 * (c - wall)), 1.0 * MM);
    part.add(body, &plate_xz(&walls, std::slice::from_ref(&inside), -depth, 0.5 * MM, 0.4 * MM));
    for k in 0..4 {
        let turn = Affine3A::from_rotation_y(TAU * k as f32 / 4.0);
        let clip = cuboid(Vec3::new(-0.15 * c, -6.0 * MM, c - 0.2 * MM), Vec3::new(0.15 * c, -3.2 * MM, c + 1.6 * MM));
        part.add(body, &clip.transformed(turn));
    }
    let back_t = 2.5 * MM;
    if s.fan {
        let rf = 0.5 * frame.fan * MM;
        let ring = rf + 2.0 * MM;
        let seg = segments_for(ring).max(64);
        let hole = crate::mesh::circle(ring, seg);
        part.add(body, &plate_xz(&inside, &[hole], -depth, -depth + back_t, 0.0));
        part.add(body, &tube(ring, ring + 2.0 * MM, -depth, -depth + 0.5 * depth, 0.3 * MM, seg));
        let hub_r = 0.3 * rf;
        let motor = part.material(finish::molded_batch(rng, ral::BLACK));
        part.add(motor, &cylinder(hub_r, -depth + 0.5 * MM, -depth + 0.45 * depth, 1.5 * MM, 48));
        for k in 0..4 {
            let a = TAU * (k as f32 + 0.5) / 4.0;
            let strut = cuboid(Vec3::new(hub_r - 1.0 * MM, -depth, -2.0 * MM), Vec3::new(ring + 1.0 * MM, -depth + back_t, 2.0 * MM));
            part.add(body, &strut.transformed(Affine3A::from_rotation_y(a)));
        }
        let blades = part.material(finish::molded_batch(rng, ral::BLACK));
        let y = -depth + 0.25 * depth;
        let span = 0.35 * depth;
        for k in 0..s.blades {
            let phi = TAU * k as f32 / s.blades as f32;
            let rows: Vec<Vec<Vec3>> = (0..4)
                .map(|i| {
                    let rho = hub_r - 0.5 * MM + (rf - 1.5 * MM - hub_r) * i as f32 / 3.0;
                    let beta = 0.75 - 0.35 * i as f32 / 3.0;
                    let chord = 0.9 * TAU * rho / s.blades as f32 * 0.55;
                    let p = Vec3::new(rho * phi.cos(), y, -rho * phi.sin());
                    let t = Vec3::new(-phi.sin(), 0.0, -phi.cos());
                    let d = (t * beta.cos() + Vec3::Y * beta.sin()) * (0.5 * chord.min(span / beta.sin().max(0.3)));
                    let n = (-t * beta.sin() + Vec3::Y * beta.cos()) * 0.8 * MM;
                    vec![p - d - n, p + d - n, p + d + n, p - d + n]
                })
                .collect();
            part.add(blades, &loft(&rows));
        }
    } else {
        let pitch = 15.0 * MM;
        let n = (2.0 * (c - wall) / pitch).floor().max(2.0) as u32;
        for k in 1..n {
            let x = -(c - wall) + k as f32 * 2.0 * (c - wall) / n as f32;
            part.add(body, &cuboid(Vec3::new(x - 1.5 * MM, -depth, -(c - wall)), Vec3::new(x + 1.5 * MM, -depth + back_t, c - wall)));
        }
        part.add(
            mat,
            &cuboid(Vec3::new(-(c - wall), -depth + back_t, -(c - wall)), Vec3::new(c - wall, -depth + back_t + 6.0 * MM, c - wall)),
        );
    }
    part.hull(hull::cuboid(Vec3::new(-o, 0.0, -o), Vec3::new(o, fd, o)));
    part.hull(hull::cuboid(Vec3::new(-c, -depth, -c), Vec3::new(c, 0.0, c)));
    part
}
