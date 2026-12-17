use std::f32::consts::PI;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;

use super::ConduitSize;
use super::bolt_circle;
use crate::detail::Detail;
use crate::families::screws::CapScrew;
use crate::finish;
use crate::hole::{Block, Bore, Feature, bores, exits};
use crate::mesh::{cap, circle, cylinder, prism, segments_for};
use crate::metric::MM;
use crate::{Joint, Part, hull, metric};

#[derive(Clone, Copy, Debug)]
pub struct ConduitClamp {
    pub size: ConduitSize,
    pub swivel: bool,
    pub metal: bool,
}

impl ConduitClamp {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::for_size(*rng.choose(&super::CONDUIT_SIZES), rng)
    }

    pub fn for_size(size: ConduitSize, rng: &mut Rng) -> Self {
        Self { size, swivel: rng.chance(0.4), metal: rng.chance(0.3) }
    }

    fn ring(&self) -> (f32, f32, f32) {
        let ri = 0.5 * self.size.outer * MM + 0.2 * MM;
        let t = (0.18 * ri).max(2.5 * MM);
        (ri, ri + t, (0.9 * self.size.outer * MM).max(12.0 * MM))
    }

    pub fn axis_height(&self) -> f32 {
        let (_, ro, _) = self.ring();
        self.base_height() + ro
    }

    fn base_height(&self) -> f32 {
        let (_, ro, _) = self.ring();
        (0.3 * ro).max(5.0 * MM)
    }

    pub fn holes(&self) -> (Vec<Vec2>, f32) {
        let (_, ro, w) = self.ring();
        let d = if ro > 0.02 {
            6.0
        } else if ro > 0.013 {
            5.0
        } else {
            4.0
        };
        if self.swivel {
            (bolt_circle(4, 0.8 * ro, PI / 4.0).into_iter().map(|p| Vec2::new(p.x, -p.y)).collect(), d)
        } else {
            let z = 0.5 * w + 1.4 * d * MM;
            (vec![Vec2::new(0.0, -z), Vec2::new(0.0, z)], d)
        }
    }

    pub fn screw_seats(&self) -> (Vec<Vec3>, f32) {
        let (holes, d) = self.holes();
        let base = self.base_height();
        let y = base - Bore::counterbore_depth(metric::Metric::of(d), base);
        (holes.iter().map(|p| Vec3::new(p.x, y, p.y)).collect(), d)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (ri, ro, w) = self.ring();
        let base = self.base_height();
        let axis = self.axis_height();
        let (holes, d) = self.holes();
        let m = metric::Metric::of(d);
        let (name, material) = if self.metal {
            {
                let color = finish::anodize_color(rng);
                ("aluminium", finish::anodized(rng, color))
            }
        } else {
            {
                let shade = rng.range(&(0.02..0.05));
                ("PA6", finish::molded(rng, Vec3::splat(shade)))
            }
        };
        let mut part = Part::new(
            "dress_pack_clamp",
            format!("Conduit clamp NW {}, {}, {name}", self.size.nominal, if self.swivel { "swivel" } else { "fixed" }),
        );
        let body = part.material(material);
        let (link, holder) = if self.swivel {
            let r = 1.15 * ro;
            let screw = Bore::counterbored(metric::Metric::of(d), base);
            let hb: Vec<(Vec2, &Bore)> = holes.iter().map(|p| (Vec2::new(p.x, -p.y), &screw)).collect();
            let (rims, s) = bores(base, true, &hb, 20);
            let mut top = rims;
            top.push(circle(0.55 * ro, 48));
            part.add(body, &cap(&circle(r, segments_for(r)), 0.0, base, true, &top));
            part.add(body, &cap(&circle(r, segments_for(r)), 0.0, 0.0, false, &exits(&hb, 20)));
            part.add(body, &crate::mesh::revolve(&[Vec2::new(r, 0.0), Vec2::new(r, base)], segments_for(r)));
            part.add(body, &s);
            part.hull(hull::cylinder(r, 0.0, base));
            let link = part.joint("swivel", Joint::revolute("swivel", 0, 0, Vec3::Y, Vec3::ZERO, -0.5 * PI..0.5 * PI).held());
            let holder = part.material_on(link, finish::molded(rng, Vec3::splat(0.04)));
            part.add(holder, &cylinder(0.55 * ro - 0.1 * MM, base - 0.5 * MM, base + 0.5 * MM + 0.2 * ro, 0.3 * MM, 48));
            (link, holder)
        } else {
            let mut foot = Block::new(Vec3::new(2.0 * ro, base, w + 2.0 * 2.8 * d * MM), 0.6 * MM);
            for p in &holes {
                foot.add(2, Feature::bore(&Bore::counterbored(m, base), Vec2::new(p.x, -p.y), 20));
            }
            part.add(body, &foot.shape().transformed(Affine3A::from_translation(Vec3::new(0.0, 0.5 * base, 0.0))));
            part.hull(hull::cuboid(Vec3::new(-ro, 0.0, -0.5 * w - 2.8 * d * MM), Vec3::new(ro, base, 0.5 * w + 2.8 * d * MM)));
            (0, body)
        };
        let ear = (0.35 * ro).max(4.0 * MM);
        let gap = 0.3 * MM;
        let half = |up: bool| -> Vec<Vec2> {
            let s = if up { 1.0 } else { -1.0 };
            let g = s * gap;
            let mut outline = vec![Vec2::new(ri, g), Vec2::new(ro + ear, g), Vec2::new(ro + ear, g + s * 0.3 * ro)];
            let steps = 20;
            let a0 = (0.3 * ro / ro).asin();
            for k in 0..=steps {
                let a = a0 + (PI - 2.0 * a0) * k as f32 / steps as f32;
                outline.push(Vec2::new(ro * a.cos(), s * ro * a.sin()));
            }
            outline.extend([Vec2::new(-ro - ear, g + s * 0.3 * ro), Vec2::new(-ro - ear, g), Vec2::new(-ri, g)]);
            for k in 1..steps {
                let a = PI - PI * k as f32 / steps as f32;
                outline.push(Vec2::new(ri * a.cos(), s * ri * a.sin()));
            }
            if !up {
                outline.reverse();
            }
            outline
        };
        let lift = Affine3A::from_translation(Vec3::new(0.0, axis, 0.0));
        for up in [true, false] {
            part.add(holder, &prism(&half(up), &[], -0.5 * w, 0.5 * w, 0.5 * MM).transformed(lift));
        }
        let neck_top = axis - ri - 0.3 * (ro - ri);
        let neck = [
            Vec2::new(-0.4 * ro, base - 0.5 * MM),
            Vec2::new(0.4 * ro, base - 0.5 * MM),
            Vec2::new(0.4 * ro, neck_top),
            Vec2::new(-0.4 * ro, neck_top),
        ];
        part.add(holder, &prism(&neck, &[], -0.4 * w, 0.4 * w, 0.4 * MM));
        let screw = metric::Metric::of(if ear > 6.0 * MM { 5.0 } else { 4.0 });
        let head = CapScrew::black(screw, 1.0).shape(Detail::Plain, rng);
        let steel = part.material_on(link, finish::zinc_plated(rng));
        for sx in [-1.0f32, 1.0] {
            part.add(
                steel,
                &head.clone().transformed(Affine3A::from_translation(Vec3::new(
                    sx * (ro + 0.5 * ear),
                    axis + gap + 0.3 * ro - 0.05 * MM,
                    0.0,
                ))),
            );
        }
        part.hull_on(link, hull::cuboid(Vec3::new(-ro - ear, axis - ro, -0.5 * w), Vec3::new(ro + ear, axis + ro, 0.5 * w)));
        part.hull_on(link, hull::cuboid(Vec3::new(-0.4 * ro, base, -0.4 * w), Vec3::new(0.4 * ro, neck_top, 0.4 * w)));
        part
    }
}

pub fn dress_pack_clamp(rng: &mut Rng) -> Part {
    ConduitClamp::sample(rng).build(rng)
}
