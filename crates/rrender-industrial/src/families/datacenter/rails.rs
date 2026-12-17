use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;

use super::{SheetFinish, Touch, U, U_HOLES};
use crate::finish;
use crate::mesh::{Shape, bent, cuboid, prism, rect, rounded_box, slot, sphere, strip};
use crate::metric::MM;
use crate::{Joint, Part, hull};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RailMember {
    Outer,
    Intermediate,
    Inner,
}

#[derive(Clone, Debug)]
pub struct SlideRail {
    pub left: bool,
    pub span: f32,
    pub length: f32,
    pub height: f32,
    pub travel: f32,
    pub hole_offset: f32,
    pub studs: Vec<f32>,
    pub finish: SheetFinish,
    pub touch: Touch,
}

impl SlideRail {
    pub fn sample(rng: &mut Rng) -> Self {
        let length = rng.range(&(560.0..720.0)) * MM;
        Self::new(length, 434.0 * MM, rng)
    }

    pub fn new(length: f32, chassis_width: f32, rng: &mut Rng) -> Self {
        let span = (length + rng.range(&(30.0..160.0)) * MM).clamp(600.0 * MM, 900.0 * MM);
        let studs = vec![-50.0 * MM, -0.5 * length, -length + 60.0 * MM];
        Self {
            left: rng.chance(0.5),
            span,
            length,
            height: 38.0 * MM,
            travel: length - 40.0 * MM,
            hole_offset: 0.5 * super::HOLE_SPACING - 0.5 * chassis_width,
            studs,
            finish: if rng.chance(0.7) { SheetFinish::Zinc } else { SheetFinish::Black },
            touch: if rng.chance(0.6) { Touch::HotSwap } else { Touch::Release },
        }
    }

    pub fn thickness(&self) -> f32 {
        7.6 * MM
    }

    fn sections(&self) -> [(f32, f32, f32); 3] {
        let h = self.height;
        [(0.0, 1.4 * MM, h - 12.0 * MM), (1.7 * MM, 4.2 * MM, h - 6.0 * MM), (4.4 * MM, 7.6 * MM, h)]
    }

    pub fn member(&self, member: RailMember, rng: &mut Rng) -> Part {
        let name = match member {
            RailMember::Outer => "outer member with brackets",
            RailMember::Intermediate => "intermediate member",
            RailMember::Inner => "inner member",
        };
        let mut part = Part::new(
            "slide_rail",
            format!("{} slide rail {}, {:.0} mm, {}", if self.left { "Left" } else { "Right" }, name, self.length / MM, self.finish.name()),
        );
        let m = part.material(self.finish.material(rng));
        let steel = part.material(finish::zinc_plated(rng));
        let (shape, hulls) = self.member_shape(member, &mut part, steel, rng);
        part.add(m, &shape);
        part.hulls(hulls);
        if self.left {
            part.transform(Affine3A::from_scale(Vec3::new(-1.0, 1.0, 1.0)));
        }
        part
    }

    fn member_shape(&self, member: RailMember, part: &mut Part, steel: usize, rng: &mut Rng) -> (Shape, Vec<Vec<Vec3>>) {
        let [inner, mid, outer] = self.sections();
        let t = 1.0 * MM;
        let channel = |x0: f32, x1: f32, h: f32, open_in: bool| -> Vec<Vec2> {
            let (web, lip) = if open_in { (x1, x0) } else { (x0, x1) };
            let path = bent(
                &[
                    Vec2::new(lip, 0.5 * h - 0.5 * t),
                    Vec2::new(web, 0.5 * h - 0.5 * t),
                    Vec2::new(web, -0.5 * h + 0.5 * t),
                    Vec2::new(lip, -0.5 * h + 0.5 * t),
                ],
                0.8 * MM,
            );
            strip(&path, t)
        };
        let mut s = Shape::new();
        let mut hulls = Vec::new();
        match member {
            RailMember::Outer => {
                let (x0, x1, h) = outer;
                let (z0, z1) = (-self.length - 10.0 * MM, -8.0 * MM);
                s.append(&prism(&channel(x0, x1, h, true), &[], z0, z1, 0.0));
                hulls.push(hull::cuboid(Vec3::new(x0, -0.5 * h, z0), Vec3::new(x1, 0.5 * h, z1)));
                let reach = self.hole_offset + 8.0 * MM;
                let bh = U - 2.0 * MM;
                for (front, z) in [(true, 0.0), (false, -self.span)] {
                    let dir = if front { -1.0 } else { 1.0 };
                    let face = cuboid(Vec3::new(x0, -0.5 * bh, z + dir * 2.0 * MM), Vec3::new(reach, 0.5 * bh, z));
                    s.append(&face);
                    let side_l = if front { 60.0 * MM } else { (self.span - self.length).max(0.0) + 80.0 * MM };
                    let side =
                        cuboid(Vec3::new(x1, -0.5 * bh + 2.0 * MM, z + dir * side_l), Vec3::new(x1 + 1.5 * MM, 0.5 * bh - 2.0 * MM, z));
                    s.append(&side);
                    let (za, zb) = (z, z + dir * side_l);
                    hulls.push(hull::cuboid(Vec3::new(x0, -0.5 * bh, za.min(zb)), Vec3::new(reach, 0.5 * bh, za.max(zb))));
                    let mut pegs = Shape::new();
                    for y in [U_HOLES[0], U_HOLES[2]] {
                        let y = y - 0.5 * U;
                        let c = Vec3::new(self.hole_offset, y, z);
                        let (p0, p1) = (z, z - dir * 4.0 * MM);
                        pegs.append(&rounded_box(
                            Vec3::new(c.x - 4.4 * MM, c.y - 4.4 * MM, p0.min(p1)),
                            Vec3::new(c.x + 4.4 * MM, c.y + 4.4 * MM, p0.max(p1)),
                            0.6 * MM,
                        ));
                    }
                    part.add(steel, &pegs);
                }
                let latch = part.material(self.touch.material(rng));
                part.add(
                    latch,
                    &rounded_box(Vec3::new(x1 + 1.5 * MM, -6.0 * MM, -40.0 * MM), Vec3::new(x1 + 4.5 * MM, 6.0 * MM, -12.0 * MM), 1.0 * MM),
                );
            }
            RailMember::Intermediate => {
                let (x0, x1, h) = mid;
                let (z0, z1) = (-self.length + 10.0 * MM, -14.0 * MM);
                s.append(&prism(&channel(x0, x1, h, false), &[], z0, z1, 0.0));
                hulls.push(hull::cuboid(Vec3::new(x0, -0.5 * h, z0), Vec3::new(x1, 0.5 * h, z1)));
                let retainer = part.material(Material::plastic(Vec3::splat(0.03), 0.5));
                let balls = part.material(finish::ground_steel(rng, crate::finish::Grain::None));
                let mut ball = Shape::new();
                let mut cage = Shape::new();
                let n = 14;
                for y in [0.5 * h + 1.2 * MM, -0.5 * h - 1.2 * MM] {
                    let (r0, r1) = (-0.45 * self.length, -0.45 * self.length + 120.0 * MM);
                    cage.append(&cuboid(Vec3::new(x1 - 0.2 * MM, y - 1.0 * MM, r0), Vec3::new(x1 + 0.4 * MM, y + 1.0 * MM, r1)));
                    for k in 0..n {
                        let z = r0 + (k as f32 + 0.5) * (r1 - r0) / n as f32;
                        ball.append_at(&sphere(1.0 * MM, 8), Affine3A::from_translation(Vec3::new(x1 + 0.6 * MM, y, z)));
                    }
                }
                part.add(retainer, &cage);
                part.add(balls, &ball);
            }
            RailMember::Inner => {
                let (x0, x1, h) = inner;
                let (z0, z1) = (-self.length, -30.0 * MM);
                let holes: Vec<Vec<Vec2>> = self
                    .studs
                    .iter()
                    .filter(|&&z| z < z1 - 8.0 * MM && z > z0 + 8.0 * MM)
                    .map(|&z| slot(Vec2::new(0.0, z), Vec2::new(0.0, z + 8.0 * MM), 3.2 * MM, 6))
                    .collect();
                let web = prism(&rect(Vec2::new(-0.5 * h + 1.0 * MM, z0), Vec2::new(0.5 * h - 1.0 * MM, z1)), &holes, x0, x0 + t, 0.0);
                s.append(&web.transformed(Affine3A::from_cols(Vec3::Y.into(), Vec3::Z.into(), Vec3::X.into(), Vec3::ZERO.into())));
                for y in [0.5 * h - 1.0 * MM, -0.5 * h + 1.0 * MM] {
                    s.append(&cuboid(Vec3::new(x0, y - 0.5 * t, z0), Vec3::new(x1, y + 0.5 * t, z1)));
                }
                hulls.push(hull::cuboid(Vec3::new(x0, -0.5 * h, z0), Vec3::new(x1, 0.5 * h, z1)));
                let tab = part.material(self.touch.material(rng));
                part.add(
                    tab,
                    &rounded_box(Vec3::new(x0 + t, -4.0 * MM, -60.0 * MM), Vec3::new(x1 + 0.2 * MM, 4.0 * MM, -40.0 * MM), 0.8 * MM),
                );
            }
        }
        (s, hulls)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let mut part = Part::new(
            "slide_rail",
            format!(
                "{} ball-bearing slide rail, {:.0} mm, {:.0} mm travel, {}",
                if self.left { "Left" } else { "Right" },
                self.length / MM,
                self.travel / MM,
                self.finish.name()
            ),
        );
        let steel = part.material(finish::zinc_plated(rng));
        let mid = part.joint("intermediate", Joint::prismatic("intermediate", 0, 0, Vec3::Z, 0.0..0.5 * self.travel).spread(0.6));
        let inner = part.joint("inner", Joint::prismatic("inner", mid, 0, Vec3::Z, 0.0..0.5 * self.travel).spread(0.6));
        for (link, member) in [(0, RailMember::Outer), (mid, RailMember::Intermediate), (inner, RailMember::Inner)] {
            let from = part.pieces.len();
            let slot = part.material_on(link, self.finish.material(rng));
            let (shape, hulls) = self.member_shape(member, &mut part, steel, rng);
            part.add(slot, &shape);
            part.relink(from, link);
            for h in hulls {
                part.hull_on(link, h);
            }
        }
        if self.left {
            part.transform(Affine3A::from_scale(Vec3::new(-1.0, 1.0, 1.0)));
        }
        part
    }
}

pub fn slide_rail(rng: &mut Rng) -> Part {
    SlideRail::sample(rng).build(rng)
}
