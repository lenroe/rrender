use std::f32::consts::{FRAC_PI_2, PI, TAU};

use glam::{Affine3A, Quat, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;

use super::{meshed, print_color, printed};
use crate::cabling::{Cable, CableExit, Outlet};
use crate::mesh::{arc, convex_hull, plate_xz, strip};
use crate::metric::MM;
use crate::sdf::{Axis, Sdf, Sdf2};
use crate::{Joint, Part, finish, hull};

pub const BLOWER_SIZES: [(f32, f32, f32, f32, f32); 3] =
    [(50.0, 15.0, 15.0, 12.0, 4.3), (40.0, 10.0, 12.0, 7.5, 3.4), (40.0, 20.0, 12.0, 17.0, 3.4)];

#[derive(Clone, Copy, Debug)]
pub struct BlowerFan {
    pub size: usize,
    pub blades: u32,
    pub color: Vec3,
}

impl BlowerFan {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::with_size(*rng.choose(&[0, 0, 0, 1, 1, 2]), rng)
    }

    pub fn with_size(size: usize, rng: &mut Rng) -> Self {
        let color = if rng.chance(0.85) { Vec3::splat(0.025) } else { Vec3::new(0.6, 0.6, 0.58) };
        Self { size, blades: rng.count(&(25..41)), color }
    }

    pub fn name(&self) -> String {
        let (s, h, ..) = BLOWER_SIZES[self.size];
        format!("{}{:02}", s as u32, h as u32)
    }

    fn volute(&self) -> (f32, f32, f32, f32) {
        let (s, _, w, ..) = BLOWER_SIZES[self.size];
        let width = (w + 2.4) * MM;
        let tongue = 0.5 * (s * MM - 1.5 * width);
        (tongue, tongue + width, tongue + 0.85 * width, tongue - 1.6 * MM)
    }

    pub fn height(&self) -> f32 {
        BLOWER_SIZES[self.size].1 * MM
    }

    pub fn outlet(&self) -> (Vec3, Vec2) {
        let (tongue, end, length, _) = self.volute();
        let (_, h, w, oh, _) = BLOWER_SIZES[self.size];
        (Vec3::new(length, 0.5 * h * MM, 0.5 * (tongue + end) + 1.2 * MM), Vec2::new(w, oh) * MM)
    }

    pub fn outlet_outside(&self) -> Vec2 {
        let (_, h, w, ..) = BLOWER_SIZES[self.size];
        Vec2::new(w + 2.4, h) * MM
    }

    pub fn holes(&self) -> [Vec3; 2] {
        let (tongue, end, length, _) = self.volute();
        let a = 0.75 * PI;
        let r = tongue + 0.625 * (end - tongue) + 0.5 * self.hole_diameter() + 0.6 * MM;
        [Vec3::new(length - 3.5 * MM, 0.0, end + 3.5 * MM), Vec3::new(r * a.cos(), 0.0, -r * a.sin())]
    }

    pub fn hole_diameter(&self) -> f32 {
        BLOWER_SIZES[self.size].4 * MM
    }

    fn outline(&self) -> Vec<Vec2> {
        let (tongue, end, length, _) = self.volute();
        let at = |r: f32, theta: f32| Vec2::new(r * theta.cos(), -r * theta.sin());
        let gap = 2.4 * MM;
        let mut points = vec![Vec2::new(length, tongue + gap), Vec2::new(0.0, tongue + gap)];
        let n = 72;
        for k in 0..=n {
            let f = k as f32 / n as f32;
            let theta = -FRAC_PI_2 + TAU * f;
            points.push(at(tongue + (end - tongue) * f, theta));
        }
        points.push(Vec2::new(length, end));
        points
    }

    fn leads_at(&self) -> Vec3 {
        let (tongue, end, ..) = self.volute();
        Vec3::new(-(tongue + 0.75 * (end - tongue)) - 0.5 * MM, 0.5 * self.height(), 0.0)
    }

    pub fn cable_exits(&self) -> [CableExit; 2] {
        let at = self.leads_at() - Vec3::X * 1.5 * MM;
        [-1.0f32, 1.0].map(|k| CableExit::new(at + Vec3::Z * k * 0.8 * MM, Vec3::NEG_X, 1.3 * MM))
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let mut part = Part::new("blower_fan", format!("Radial blower fan {}, 24 V, {} blades", self.name(), self.blades));
        let pbt = super::super::molded::Resin {
            name: "PBT",
            color: super::super::molded::Color { name: "black", rgb: self.color, translucent: false },
            filled: false,
        };
        let shell_m = part.material(pbt.textured(rng));
        let h = self.height();
        let wall = 1.2 * MM;
        let (_, _, _, imp_r) = self.volute();
        let outline = self.outline();
        let body = Sdf::extrude(Sdf2::polygon(&outline), Axis::Y, 0.0, h).shell(wall);
        let intake = Sdf::cylinder(Vec3::new(0.0, h - 2.0 * wall, 0.0), Vec3::new(0.0, h + MM, 0.0), 0.78 * imp_r);
        let (mouth, _) = self.outlet();
        let open = Sdf::cuboid(Vec3::new(mouth.x - wall - 0.1 * MM, wall, -1.0), Vec3::new(mouth.x + MM, h - wall, 1.0))
            & Sdf::extrude(Sdf2::polygon(&crate::mesh::offset(&outline, -wall)), Axis::Y, -MM, h + MM);
        let ear_r = 0.5 * self.hole_diameter() + 1.8 * MM;
        let ears = Sdf::union_all(self.holes().iter().map(|c| Sdf::cylinder(*c, *c + Vec3::Y * h, ear_r)));
        let ear_holes = Sdf::union_all(
            self.holes().iter().map(|c| Sdf::cylinder(*c - Vec3::Y * MM, *c + Vec3::Y * (h + MM), 0.5 * self.hole_diameter())),
        );
        let housing = ((body - intake - open) | ears) - ear_holes;
        part.add(shell_m, &meshed(&housing, 0.55 * MM));
        part.hull(crate::hull::prism(&convex_hull(&outline), 0.0, h).into_iter().map(|p| Vec3::new(p.x, p.z, p.y)).collect());
        for c in self.holes() {
            part.hull(hull::cylinder(ear_r, 0.0, h).into_iter().map(|p| p + c).collect());
        }
        let impeller = part.joint("impeller", Joint::revolute("impeller", 0, 0, Vec3::Y, Vec3::ZERO, -PI..PI).held());
        let rotor = part.material_on(impeller, finish::molded(rng, self.color * 1.2));
        let y0 = wall + 0.4 * MM;
        let y1 = h - wall - 0.5 * MM;
        part.add(rotor, &crate::mesh::cylinder(imp_r, y0, y0 + 0.8 * MM, 0.0, 96));
        let hub_r = 0.45 * imp_r;
        part.add(rotor, &crate::mesh::cylinder(hub_r, y0, y1, 0.6 * MM, 64));
        let label = part.material_on(
            impeller,
            Material::plastic(*rng.choose(&[Vec3::splat(0.6), Vec3::new(0.7, 0.6, 0.1), Vec3::new(0.05, 0.1, 0.4)]), 0.4),
        );
        part.add(label, &crate::mesh::cylinder(0.8 * hub_r, y1 - 0.05 * MM, y1 + 0.05 * MM, 0.0, 48));
        let r_in = hub_r + 1.0 * MM;
        for k in 0..self.blades {
            let a = TAU * k as f32 / self.blades as f32;
            let mid = Vec2::from_angle(a + 0.25) * (0.5 * (r_in + imp_r));
            let path = arc(mid, 0.45 * (imp_r - r_in) + 0.5 * MM, a + PI, a + PI + 1.6, 6)
                .into_iter()
                .map(|p| {
                    let r = p.length().clamp(r_in, imp_r);
                    p.normalize() * r
                })
                .collect::<Vec<_>>();
            let blade = strip(&path, 0.5 * MM);
            part.add(rotor, &plate_xz(&blade, &[], y0 + 0.5 * MM, y1, 0.0));
        }
        part.hull_on(impeller, hull::cylinder(0.8 * imp_r, y0, y1));
        let grommet = part.material(Material::plastic(Vec3::splat(0.02), 0.4));
        let at = self.leads_at();
        part.add(
            grommet,
            &crate::mesh::rounded_box(at - Vec3::new(1.5 * MM, 1.2 * MM, 2.2 * MM), at + Vec3::new(0.8 * MM, 1.2 * MM, 2.2 * MM), 0.5 * MM),
        );
        part
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DuctStyle {
    Blower,
    FanShroud,
}

#[derive(Clone, Copy, Debug)]
pub struct CoolingDuct {
    pub style: DuctStyle,
    pub blower: usize,
    pub drop: f32,
    pub reach: f32,
    pub fan: f32,
    pub fins: f32,
    pub color: (&'static str, Vec3),
}

impl CoolingDuct {
    pub fn sample(rng: &mut Rng) -> Self {
        if rng.chance(0.6) {
            Self::for_blower(*rng.choose(&[0, 0, 1, 2]), rng)
        } else {
            Self::fan_shroud(*rng.choose(&[30.0, 30.0, 40.0]) * MM, rng)
        }
    }

    pub fn for_blower(size: usize, rng: &mut Rng) -> Self {
        Self {
            style: DuctStyle::Blower,
            blower: size,
            drop: rng.range(&(18.0..40.0)) * MM,
            reach: rng.range(&(12.0..30.0)) * MM,
            fan: 30.0 * MM,
            fins: 22.3 * MM,
            color: print_color(rng),
        }
    }

    pub fn fan_shroud(side: f32, rng: &mut Rng) -> Self {
        Self { style: DuctStyle::FanShroud, blower: 0, drop: 0.0, reach: 0.0, fan: side, fins: 22.3 * MM, color: print_color(rng) }
    }

    pub fn slot(&self) -> Vec3 {
        Vec3::new(self.reach, -self.drop, 0.0)
    }

    pub fn slot_direction(&self) -> Vec3 {
        Vec3::new(1.0, -self.drop.signum(), 0.0).normalize()
    }

    pub fn fan_holes(&self) -> [Vec3; 4] {
        let c = 0.5 * if self.fan < 35.0 * MM { 24.0 * MM } else { 32.0 * MM };
        let z = self.shroud_depth();
        [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)].map(|(x, y)| Vec3::new(x * c, y * c, z))
    }

    pub fn shroud_depth(&self) -> f32 {
        0.5 * self.fins + 9.0 * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let wall = 1.2 * MM;
        match self.style {
            DuctStyle::Blower => {
                let (_, _, w, oh, _) = BLOWER_SIZES[self.blower];
                let (s, h, ..) = BLOWER_SIZES[self.blower];
                let mut part = Part::new(
                    "cooling_duct",
                    format!("Part-cooling duct for a {}{:02} blower, printed {}", s as u32, h as u32, self.color.0),
                );
                let m = part.material(printed(rng, self.color.1));
                let outside = Vec2::new(w + 2.4, oh + 2.4) * MM;
                let (iw, ih) = (outside.x + 2.0 * wall + 0.4 * MM, outside.y + 2.0 * wall + 0.4 * MM);
                let sleeve = Sdf::rounded_box(Vec3::new(-5.0 * MM, 0.0, 0.0), Vec3::new(10.0 * MM + 2.0 * wall, ih, iw), 1.0 * MM);
                let tip = self.slot();
                let slot_w = (w * MM).max(10.0 * MM);
                let corner = Vec3::new(0.3 * self.reach, -0.25 * self.drop, 0.0);
                let seg = |a: Vec3, b: Vec3, size: Vec2| -> Sdf {
                    let d = b - a;
                    let len = d.length();
                    let rot = Quat::from_rotation_arc(Vec3::X, d / len);
                    Sdf::rounded_box(Vec3::ZERO, Vec3::new(len + size.y, size.y, size.x), 0.4 * size.y.min(size.x))
                        .transform(Affine3A::from_rotation_translation(rot, 0.5 * (a + b)))
                };
                let body = sleeve
                    .smooth_union(seg(Vec3::new(2.0 * MM, 0.0, 0.0), corner, Vec2::new(iw, ih)), 3.0 * MM)
                    .smooth_union(seg(corner, tip, Vec2::new(slot_w + 2.0 * wall, 3.0 * MM + 2.0 * wall)), 3.0 * MM);
                let hollow = body.shell(wall);
                let socket = Sdf::cuboid(
                    Vec3::new(-11.0 * MM, -0.5 * outside.y - 0.2 * MM, -0.5 * outside.x - 0.2 * MM),
                    Vec3::new(0.0, 0.5 * outside.y + 0.2 * MM, 0.5 * outside.x + 0.2 * MM),
                );
                let slot_cut = Sdf::rounded_box(Vec3::ZERO, Vec3::new(4.0 * MM, 2.0 * MM, slot_w), 0.5 * MM).transform(
                    Affine3A::from_rotation_translation(
                        Quat::from_rotation_arc(Vec3::X, (tip - corner).normalize()),
                        tip + (tip - corner).normalize() * 0.5 * MM,
                    ),
                );
                let tab_hole =
                    Sdf::cylinder(Vec3::new(-5.0 * MM, 0.0, 0.5 * iw - 0.5 * MM), Vec3::new(-5.0 * MM, 0.0, 0.5 * iw + 6.0 * MM), 1.0 * MM);
                let duct = hollow - socket - slot_cut - tab_hole;
                part.add(m, &meshed(&duct, 0.5 * MM));
                part.hulls(duct.hulls(6));
                part
            }
            DuctStyle::FanShroud => {
                let mut part = Part::new(
                    "cooling_duct",
                    format!("Heat sink fan shroud for {} mm fan on a round heat sink, printed {}", (self.fan / MM).round(), self.color.0),
                );
                let m = part.material(printed(rng, self.color.1));
                let s = self.fan;
                let depth = self.shroud_depth();
                let r = 0.5 * self.fins + 0.3 * MM;
                let height = s.max(30.0 * MM);
                let outer = Sdf::rounded_box(
                    Vec3::new(0.0, 0.0, 0.5 * (depth - r - 2.0 * wall)),
                    Vec3::new(s, height, depth + r + 2.0 * wall),
                    2.0 * MM,
                );
                let cavity = Sdf::rounded_box(
                    Vec3::new(0.0, 0.0, 0.5 * (depth - 2.0 * wall - MM)),
                    Vec3::new(s - 2.0 * wall, height - 2.0 * wall, depth - 2.0 * wall + MM),
                    1.5 * MM,
                );
                let fan_hole = Sdf::cylinder(Vec3::new(0.0, 0.0, depth - 2.0 * wall), Vec3::new(0.0, 0.0, depth + MM), 0.47 * s);
                let fins = Sdf::cylinder(Vec3::new(0.0, -height, 0.0), Vec3::new(0.0, height, 0.0), r);
                let behind = Sdf::cuboid(Vec3::new(-0.6 * r, -height, -r - 3.0 * wall), Vec3::new(0.6 * r, height, -0.3 * r));
                let screw_holes =
                    Sdf::union_all(self.fan_holes().iter().map(|&c| Sdf::cylinder(c - Vec3::Z * 8.0 * MM, c + Vec3::Z * MM, 1.25 * MM)));
                let bosses = Sdf::union_all(self.fan_holes().iter().map(|&c| Sdf::cylinder(c - Vec3::Z * 6.0 * MM, c, 2.6 * MM)));
                let shroud = ((outer - cavity).smooth_union(bosses, 0.8 * MM) - fan_hole - fins - behind) - screw_holes;
                part.add(m, &meshed(&shroud, 0.55 * MM));
                part.hulls(shroud.hulls(6));
                part
            }
        }
    }
}

pub fn blower_fan(rng: &mut Rng) -> Part {
    let s = BlowerFan::sample(rng);
    let mut part = s.build(rng);
    for (exit, color) in s.cable_exits().into_iter().zip([Vec3::new(0.6, 0.02, 0.02), Vec3::splat(0.02)]) {
        part.outlet(Outlet::new(exit, Cable::lead(exit.diameter, color)).length(0.1..0.4).carried(0.85));
    }
    part
}

pub fn cooling_duct(rng: &mut Rng) -> Part {
    CoolingDuct::sample(rng).build(rng)
}
