use std::f32::consts::{FRAC_PI_2, PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use crate::families::fluid::lathe::{Lathe, segments};
use crate::finish;
use crate::mesh::{LAY_FLAT, circle, circle_at, convex_hull, plate, segments_for, tube};
use crate::metric::{self, Fit, MM, Metric};
use crate::{Part, hull};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ArmStyle {
    Plate,
    Turnbuckle,
}

#[derive(Clone, Debug)]
pub struct TorqueArm {
    pub style: ArmStyle,
    pub length: f32,
    pub holes: u32,
    pub screw: f32,
    pub pcd: f32,
    pub hub: f32,
    pub thickness: f32,
    pub pin: f32,
    pub bush: f32,
    pub bush_length: f32,
    pub rod: f32,
    pub finish: (&'static str, Material),
}

impl TorqueArm {
    pub fn sample(rng: &mut Rng) -> Self {
        let style = rng.weighted(&[(ArmStyle::Plate, 3.0), (ArmStyle::Turnbuckle, 2.0)]);
        let hub = *rng.choose(&[30.0f32, 40.0, 50.0, 60.0, 70.0, 90.0]);
        Self::new(style, hub, rng)
    }

    pub fn new(style: ArmStyle, hub: f32, rng: &mut Rng) -> Self {
        let screw = if hub < 45.0 {
            8.0
        } else if hub < 65.0 {
            10.0
        } else {
            12.0
        };
        let holes = *rng.choose(&[3u32, 4, 4, 6]);
        let pcd = (hub + 2.0 * screw + rng.range(&(12.0..30.0))).round();
        let thickness = if hub < 45.0 {
            8.0
        } else if hub < 65.0 {
            10.0
        } else {
            15.0
        };
        let pin = screw + 4.0;
        let bush = (2.0 * pin + 14.0).round();
        let bush_length = (bush * rng.range(&(0.7..1.1))).round();
        let rod = if hub < 45.0 {
            12.0
        } else if hub < 65.0 {
            16.0
        } else {
            20.0
        };
        let length = (rng.range(&(2.5..4.5)) * pcd).round().min(480.0);
        let finish = match rng.below(10) {
            0..=5 => {
                let color = finish::machine_color(rng);
                ("steel, painted", finish::paint(rng, color))
            }
            6 | 7 => ("steel, galvanized", finish::galvanized(rng)),
            _ => ("steel, zinc plated", finish::zinc_plated(rng)),
        };
        Self { style, length, holes, screw, pcd, hub, thickness, pin, bush, bush_length, rod, finish }
    }

    pub fn eye(&self) -> Vec3 {
        Vec3::new(self.length * MM, self.eye_y(), 0.0)
    }

    fn eye_y(&self) -> f32 {
        match self.style {
            ArmStyle::Plate => 0.5 * self.thickness * MM,
            ArmStyle::Turnbuckle => 0.0,
        }
    }

    pub fn holes(&self) -> Vec<Vec3> {
        match self.style {
            ArmStyle::Plate => (0..self.holes)
                .map(|k| {
                    let a = PI / self.holes as f32 + TAU * k as f32 / self.holes as f32;
                    Vec3::new(a.cos(), 0.0, -a.sin()) * (0.5 * self.pcd * MM)
                })
                .collect(),
            ArmStyle::Turnbuckle => vec![Vec3::ZERO],
        }
    }

    pub fn metric(&self) -> &'static Metric {
        Metric::of(self.screw)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let shade = rng.range(&(0.02..0.035));
        let rubber = finish::rubber(rng, Vec3::splat(shade));
        let sleeve = finish::zinc_plated(rng);
        match self.style {
            ArmStyle::Plate => self.plate(rubber, sleeve),
            ArmStyle::Turnbuckle => self.turnbuckle(rubber, sleeve, rng),
        }
    }

    fn bush(&self, part: &mut Part, rubber: usize, sleeve: usize, at: Vec3, y0: f32, y1: f32) {
        let r_pin = 0.5 * (self.pin + 0.5) * MM;
        let r_sleeve = r_pin + (0.15 * self.pin).max(2.0) * MM;
        let r_out = 0.5 * self.bush * MM;
        let segs = segments_for(r_out).max(48);
        let place = Affine3A::from_translation(at);
        part.add(rubber, &tube(r_sleeve - 0.1 * MM, r_out + 0.1 * MM, y0 + 1.2 * MM, y1 - 1.2 * MM, 1.0 * MM, segs).transformed(place));
        part.add(sleeve, &tube(r_pin, r_sleeve, y0 - 1.0 * MM, y1 + 1.0 * MM, 0.4 * MM, segs).transformed(place));
    }

    fn plate(&self, rubber_m: Material, sleeve_m: Material) -> Part {
        let mut part = Part::new(
            "torque_arm",
            format!(
                "torque arm {:.0} mm, plate {:.0} mm, {} × M{:.0} on Ø{:.0}, rubber bush Ø{:.0}, {}",
                self.length, self.thickness, self.holes, self.screw, self.pcd, self.pin, self.finish.0
            ),
        );
        let steel = part.material(self.finish.1.clone());
        let rubber = part.material(rubber_m);
        let sleeve = part.material(sleeve_m);
        let t = self.thickness * MM;
        let l = self.length * MM;
        let r_head = 0.5 * self.pcd * MM + 1.6 * self.screw * MM;
        let r_bush = 0.5 * self.bush * MM;
        let wall = (0.18 * self.bush).max(6.0) * MM;
        let r_eye = r_bush + wall;
        let mut points = circle(r_head, 96);
        points.extend(circle_at(Vec2::new(l, 0.0), r_eye, 64));
        let outline = convex_hull(&points);
        let hole_r = 0.5 * self.metric().clearance_hole(Fit::Medium);
        let mut holes: Vec<Vec<Vec2>> = self.holes().iter().map(|h| circle_at(Vec2::new(h.x, -h.z), hole_r, 24)).collect();
        holes.push(circle(0.5 * (self.hub + 2.0) * MM, 96));
        holes.push(circle_at(Vec2::new(l, 0.0), r_bush, 64));
        part.add(steel, &plate(&outline, &holes, 0.0, t, 0.8 * MM));
        let (y0, y1) = (0.5 * t - 0.5 * self.bush_length * MM, 0.5 * t + 0.5 * self.bush_length * MM);
        let at = Vec3::new(l, 0.0, 0.0);
        let segs = segments_for(r_eye).max(64);
        part.add(steel, &tube(r_bush, r_eye, y0, y1, 1.0 * MM, segs).transformed(Affine3A::from_translation(at)));
        let weld = (0.4 * t).min(5.0 * MM);
        for (y, up) in [(t, true), (0.0, false)] {
            let ring = crate::mesh::torus(r_eye, weld, segs, 8);
            let squash =
                Affine3A::from_translation(at + Vec3::Y * y) * Affine3A::from_scale(Vec3::new(1.0, if up { 0.6 } else { -0.6 }, 1.0));
            let s = ring.transformed(squash);
            part.add(steel, &if up { s } else { s.flipped() });
        }
        self.bush(&mut part, rubber, sleeve, at, y0, y1);
        part.hull(hull::transformed(&hull::prism(&outline[..], 0.0, t), LAY_FLAT));
        part.hulls(hull::ring(r_bush, r_eye, y0, y1, 6).iter().map(|h| hull::transformed(h, Affine3A::from_translation(at))));
        part.symmetry(Symmetry::cyclic(Vec3::X, 2).transformed(Affine3A::from_translation(Vec3::Y * 0.5 * t)));
        part
    }

    fn turnbuckle(&self, rubber_m: Material, sleeve_m: Material, rng: &mut Rng) -> Part {
        let size = Metric::of(self.rod);
        let mut part = Part::new(
            "torque_arm",
            format!(
                "torque arm link {:.0} mm centers, M{:.0} rod with left and right hand ends, rubber bushes Ø{:.0}, {}",
                self.length, self.rod, self.pin, self.finish.0
            ),
        );
        let steel = part.material(self.finish.1.clone());
        let rubber = part.material(rubber_m);
        let sleeve = part.material(sleeve_m);
        let rod_slot = part.material(finish::fastener(rng, finish::Grain::U).1);
        let l = self.length * MM;
        let d = size.d * MM;
        let r_bush = 0.5 * self.bush * MM;
        let r_eye = r_bush + (0.16 * self.bush).max(5.0) * MM;
        let h = self.bush_length * MM;
        let shank_r = 0.85 * d;
        let shank_l = 1.6 * d;
        let to_x = Affine3A::from_rotation_z(-FRAC_PI_2);
        let segs = segments_for(r_eye).max(64);
        let mut nut_ends = Vec::new();
        for (x, dir) in [(0.0f32, 1.0f32), (l, -1.0)] {
            let at = Vec3::new(x, 0.0, 0.0);
            part.add(steel, &tube(r_bush, r_eye, -0.5 * h, 0.5 * h, 1.2 * MM, segs).transformed(Affine3A::from_translation(at)));
            let x0 = 0.75 * r_eye;
            let x1 = r_eye + shank_l;
            let mut sh = Lathe::at(0.0, x0);
            sh.to(shank_r, x0).bevel(shank_r, x1, 0.15 * shank_r).to(0.0, x1);
            let shank = sh.shape(segments(shank_r));
            let turn = if dir > 0.0 { Affine3A::IDENTITY } else { Affine3A::from_rotation_y(PI) };
            let place = Affine3A::from_translation(at) * turn * to_x;
            part.add(steel, &shank.transformed(place));
            part.hull(hull::transformed(&hull::cylinder(shank_r, x0, x1), place));
            part.hulls(
                hull::ring(r_bush, r_eye, -0.5 * h, 0.5 * h, 6).iter().map(|q| hull::transformed(q, Affine3A::from_translation(at))),
            );
            self.bush(&mut part, rubber, sleeve, at, -0.5 * h, 0.5 * h);
            nut_ends.push(x + dir * x1);
        }
        let (a, b) = (nut_ends[0] - 0.8 * shank_l, nut_ends[1] + 0.8 * shank_l);
        let run = 0.8 * shank_l + size.thin_nut * MM + 1.5 * d;
        let pitch = size.pitch * MM;
        let rod_place = to_x;
        let minor = metric::external_minor(d, pitch);
        let mut rod = metric::external_thread(d, -pitch, a, a + run, |r, y| r.min(minor + (a + run - y)));
        rod.append(&metric::external_thread(d, pitch, b - run, b, |r, y| r.min(minor + (y - b + run))));
        rod.append(&crate::mesh::revolve(
            &[
                Vec2::new(minor, a + run),
                Vec2::new(0.48 * d, a + run + 0.5 * pitch),
                Vec2::new(0.48 * d, b - run - 0.5 * pitch),
                Vec2::new(minor, b - run),
            ],
            segments(0.5 * d),
        ));
        rod.append(&metric::annulus(0.0, minor, a, false, segments(0.5 * d)));
        rod.append(&metric::annulus(0.0, minor, b, true, segments(0.5 * d)));
        part.add(rod_slot, &rod.transformed(rod_place));
        let nut_m = size.thin_nut * MM;
        let s = size.hex * MM;
        let r_in = metric::internal_minor(d, size.pitch * MM);
        for (k, &x) in nut_ends.iter().enumerate() {
            let (y0, y1) = if k == 0 { (x, x + nut_m) } else { (x - nut_m, x) };
            let mut n = Lathe::at(r_in, y0);
            n.hex(s, y0, y1).to(r_in, y1).to(r_in, y0);
            part.add(steel, &n.shape(segments(0.6 * s)).transformed(rod_place));
            part.hull(hull::transformed(&hull::hex_prism(s, y0, y1, 0.0), rod_place));
        }
        part.hull(hull::transformed(&hull::cylinder(0.5 * d, a, b), rod_place));
        part.symmetry(Symmetry::dihedral(Vec3::X, 2, Vec3::Y).transformed(Affine3A::from_translation(Vec3::new(0.5 * l, 0.0, 0.0))));
        part
    }
}

pub fn torque_arm(rng: &mut Rng) -> Part {
    TorqueArm::sample(rng).build(rng)
}
