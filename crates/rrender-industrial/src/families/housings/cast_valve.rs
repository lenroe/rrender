use std::f32::consts::TAU;

use glam::{Vec2, Vec3};
use rrender_model::Rng;
use rrender_model::Symmetry;

use crate::families::molded::{cell_for, split};
use crate::finish::{self, Grain};
use crate::metric::{MM, thread_insert};
use crate::sdf::{Axis, Mesher, Sdf, Sdf2};
use crate::{Part, hull};

pub const BSP: &[(&str, f32, f32)] = &[
    ("G 3/8", 16.662e-3, 1.337e-3),
    ("G 1/2", 20.955e-3, 1.814e-3),
    ("G 3/4", 26.441e-3, 1.814e-3),
    ("G 1", 33.249e-3, 2.309e-3),
    ("G 1 1/4", 41.910e-3, 2.309e-3),
    ("G 1 1/2", 47.803e-3, 2.309e-3),
    ("G 2", 59.614e-3, 2.309e-3),
];

fn pn16(dn: u32) -> (f32, f32, u32, f32) {
    match dn {
        15 => (95.0, 65.0, 4, 14.0),
        20 => (105.0, 75.0, 4, 14.0),
        25 => (115.0, 85.0, 4, 14.0),
        32 => (140.0, 100.0, 4, 18.0),
        40 => (150.0, 110.0, 4, 18.0),
        _ => (165.0, 125.0, 4, 18.0),
    }
}

#[derive(Clone, Copy, Debug)]
pub struct CastValveBody {
    pub flanged: bool,
    pub dn: u32,
    pub thread: usize,
    pub chamber: f32,
    pub face_to_face: f32,
    pub neck: f32,
    pub bonnet: f32,
    pub bronze: bool,
}

impl CastValveBody {
    pub fn sample(rng: &mut Rng) -> Self {
        if rng.chance(0.55) {
            Self::flanged(*rng.choose(&[15u32, 20, 25, 32, 40, 50]), rng)
        } else {
            Self::threaded(rng.below(BSP.len() - 1), rng)
        }
    }

    pub fn flanged(dn: u32, rng: &mut Rng) -> Self {
        Self::drawn(true, dn, 0, rng)
    }

    pub fn threaded(thread: usize, rng: &mut Rng) -> Self {
        Self::drawn(false, (BSP[thread].1 / MM * 0.75) as u32, thread, rng)
    }

    fn drawn(flanged: bool, dn: u32, thread: usize, rng: &mut Rng) -> Self {
        let bore = 0.5 * dn as f32 * MM;
        let wall = (0.12 * dn as f32 + 3.5).clamp(4.0, 9.0) * MM;
        let chamber = bore * rng.range(&(1.5..1.9)) + wall;
        let face_to_face = if flanged { (2.4 * dn as f32 + 70.0) * MM * rng.range(&(0.95..1.05)) } else { (2.0 * dn as f32 + 45.0) * MM };
        let neck = chamber + rng.range(&(0.2..0.5)) * chamber;
        let bonnet = 0.8 * chamber * (1.0 + rng.range(&(0.25..0.4)));
        let bronze = !flanged && rng.chance(0.6);
        Self { flanged, dn, thread, chamber, face_to_face, neck, bonnet, bronze }
    }

    pub fn bore(&self) -> f32 {
        0.5 * self.dn as f32 * MM
    }

    pub fn flange(&self) -> Option<(f32, f32, u32, f32)> {
        self.flanged.then(|| {
            let (d, k, n, hole) = pn16(self.dn);
            (d * MM, k * MM, n, hole * MM)
        })
    }

    pub fn port(&self) -> Option<(&'static str, f32, f32)> {
        (!self.flanged).then(|| BSP[self.thread])
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let CastValveBody { flanged, dn, chamber, face_to_face, neck: neck_top, bonnet: bonnet_r, bronze, .. } = *self;
        let port = self.port();
        let bore = self.bore();
        let wall = (0.12 * dn as f32 + 3.5).clamp(4.0, 9.0) * MM;
        let half = 0.5 * face_to_face;
        let fillet = (0.35 * wall).max(2.0 * MM);
        let pipe_r = bore + wall;
        let mut body = Sdf::sphere(Vec3::ZERO, chamber)
            .smooth_union(Sdf::cylinder(Vec3::new(-half, 0.0, 0.0), Vec3::new(half, 0.0, 0.0), pipe_r), 2.0 * fillet);
        let neck_r = 0.8 * chamber;
        body = body.smooth_union(Sdf::cylinder(Vec3::ZERO, Vec3::Y * neck_top, neck_r), 1.5 * fillet);
        let bonnet_t = (0.18 * neck_r).max(5.0 * MM);
        body = body.smooth_union(Sdf::cylinder(Vec3::Y * (neck_top - bonnet_t), Vec3::Y * neck_top, bonnet_r), fillet);
        let (end_r, end_len, holes) = if flanged {
            let (d_flange, k, n_bolts, d_hole) = pn16(dn);
            let t = (14.0 + 0.1 * dn as f32) * MM;
            let flange = Sdf::cylinder(Vec3::new(half - t, 0.0, 0.0), Vec3::new(half, 0.0, 0.0), 0.5 * d_flange * MM).mirror(Vec3::X);
            body = body.smooth_union(flange, fillet);
            let hole =
                Sdf::cylinder(Vec3::new(half - t - MM, 0.0, 0.5 * k * MM), Vec3::new(half + MM, 0.0, 0.5 * k * MM), 0.5 * d_hole * MM);
            let ring = hole.rotate(glam::Quat::from_rotation_x(TAU / (2.0 * n_bolts as f32)));
            let pattern =
                Sdf::union_all((0..n_bolts).map(|k| ring.clone().rotate(glam::Quat::from_rotation_x(TAU * k as f32 / n_bolts as f32))));
            (0.5 * d_flange * MM, t, Some(pattern.mirror(Vec3::X)))
        } else {
            let (_, major, _) = port.expect("a thread");
            let s = major + 2.0 * wall;
            let len = (0.6 * major).max(14.0 * MM);
            let hex: Vec<Vec2> = (0..6).map(|k| Vec2::from_angle(TAU * (k as f32 + 0.5) / 6.0) * (0.5 * s / (TAU / 12.0).cos())).collect();
            let nut = Sdf::extrude(Sdf2::polygon(&hex), Axis::X, half - len, half)
                & Sdf::cone(Vec3::new(half - len - 0.6 * s, 0.0, 0.0), Vec3::new(half + 0.05 * s, 0.0, 0.0), 1.15 * s, 0.53 * s);
            body = body.smooth_union(nut.mirror(Vec3::X), fillet);
            (0.5 * s / (TAU / 12.0).cos(), len, None)
        };
        let seat = 0.9 * bore;
        let mut passages =
            Sdf::cylinder(Vec3::new(-half - MM, 0.0, 0.0), Vec3::new(half + MM, 0.0, 0.0), bore) | Sdf::sphere(Vec3::ZERO, chamber - wall);
        passages = passages | Sdf::cylinder(Vec3::Y * -0.2 * chamber, Vec3::Y * (neck_top + MM), seat.max(0.65 * neck_r - wall));
        let port_depth = 0.75 * end_len;
        if let Some((_, major, _)) = port {
            passages = passages
                | Sdf::cylinder(Vec3::new(half - port_depth, 0.0, 0.0), Vec3::new(half + MM, 0.0, 0.0), 0.5 * major).mirror(Vec3::X);
        }
        let mut sdf = body.smooth_subtract(passages, 0.3 * fillet);
        if let Some(h) = holes {
            sdf = sdf - h;
        }
        let stud = Sdf::cylinder(
            Vec3::new(0.5 * (neck_r + bonnet_r), neck_top - 0.8 * bonnet_t, 0.0),
            Vec3::new(0.5 * (neck_r + bonnet_r), neck_top + MM, 0.0),
            (0.12 * (bonnet_r - neck_r) + 3.0 * MM).min(0.3 * (bonnet_r - neck_r)),
        )
        .rotate(glam::Quat::from_rotation_y(TAU / 8.0));
        sdf = sdf - stud.polar(4);
        let skim = Sdf::half_space(Vec3::NEG_Y, -(neck_top - 0.4 * MM))
            & Sdf::cylinder(Vec3::Y * (neck_top - MM), Vec3::Y * (neck_top + MM), bonnet_r + MM);
        sdf = sdf - Sdf::half_space(Vec3::X, half - 0.3 * MM).complement().mirror(Vec3::X) - skim;
        let (material, paint) = if bronze { ("CC491K bronze", None) } else { ("EN-GJS-400", Some(finish::machine_color(rng))) };
        let name = match port {
            Some((g, _, _)) => format!("cast valve body {g}, threaded, {material}{}", if paint.is_some() { ", painted" } else { "" }),
            None => format!("cast valve body DN {dn}, flanged PN 16, {material}, epoxy coated"),
        };
        let mut part = Part::new("valve_body", name);
        let cast = part.material(match paint {
            Some(c) => finish::paint(rng, c),
            None => finish::bronze(rng, false),
        });
        let machined = part.material(if bronze { finish::bronze(rng, false) } else { finish::machined_cast_iron(rng, Grain::U) });
        let shape = Mesher { cell: cell_for(face_to_face, wall).max(0.7 * MM), tolerance: 0.15 }.mesh(&sdf);
        let face = half - 0.3 * MM;
        let (skin, faces) = split(&shape, |c| {
            c.x.abs() > face - 0.05 * MM || (c.y > neck_top - 0.45 * MM && Vec2::new(c.x, c.z).length() < bonnet_r + 0.5 * MM)
        });
        part.add(cast, &skin);
        part.add(machined, &faces);
        if let Some((_, major, pitch)) = port {
            for s in [-1.0f32, 1.0] {
                let (y0, y1) = (half - port_depth + 0.2 * MM, face - 0.5 * MM);
                let thread = thread_insert(major, pitch, y0, y1, 0.3 * MM);
                let turn = glam::Affine3A::from_rotation_z(-s * std::f32::consts::FRAC_PI_2);
                part.add(machined, &thread.transformed(turn));
            }
        }
        part.hull(hull::transformed(&hull::cylinder(end_r, -half, half), glam::Affine3A::from_rotation_z(std::f32::consts::FRAC_PI_2)));
        part.hull(hull::cylinder(chamber, -chamber, neck_top - bonnet_t));
        part.hull(hull::cylinder(bonnet_r, neck_top - bonnet_t, neck_top - 0.4 * MM));
        part.symmetry(if flanged { Symmetry::cyclic(Vec3::Y, 2) } else { Symmetry::none() });
        part
    }
}
