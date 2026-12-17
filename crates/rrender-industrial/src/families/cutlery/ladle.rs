use std::f32::consts::{PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::{Mask, Material, Rng, Symmetry};

use super::metal::{self, Plating};
use super::shape::{Curve, SMOOTH_CREASE, hulls_of, path_rows, pillow, skin};
use crate::Part;
use crate::finish::{self, Grain};
use crate::mesh::smoothstep;
use crate::metric::MM;
use crate::vessel::Vessel;
use crate::{hull, mesh};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LadleStyle {
    OnePiece,
    TwoPiece,
    Tube,
    Silver,
    Wood,
    Nylon,
    Enamel,
}

impl LadleStyle {
    fn name(self) -> &'static str {
        match self {
            Self::OnePiece => "one-piece stamped",
            Self::TwoPiece => "riveted two-piece",
            Self::Tube => "tube-handled",
            Self::Silver => "silver serving",
            Self::Wood => "carved wood",
            Self::Nylon => "moulded nylon",
            Self::Enamel => "enamelled",
        }
    }
}

#[derive(Clone, Debug)]
pub struct Ladle {
    pub style: LadleStyle,
    pub radius: f32,
    pub depth: f32,
    pub wall: f32,
    pub oval: f32,
    pub lips: u32,
    pub handle: f32,
    pub width: f32,
    pub end_width: f32,
    pub thick: f32,
    pub rise: f32,
    pub hook: f32,
}

impl Ladle {
    pub fn sample(rng: &mut Rng) -> Self {
        let style = rng.weighted(&[
            (LadleStyle::OnePiece, 3.0),
            (LadleStyle::TwoPiece, 2.5),
            (LadleStyle::Tube, 1.5),
            (LadleStyle::Silver, 2.0),
            (LadleStyle::Wood, 1.2),
            (LadleStyle::Nylon, 1.2),
            (LadleStyle::Enamel, 0.8),
        ]);
        let (radius, wall, handle, width, thick) = match style {
            LadleStyle::Silver => (
                rng.range(&(28.0..48.0)),
                rng.range(&(0.7..1.1)),
                rng.range(&(180.0..260.0)),
                rng.range(&(7.0..11.0)),
                rng.range(&(2.2..3.2)),
            ),
            LadleStyle::Wood => (
                rng.range(&(30.0..48.0)),
                rng.range(&(3.5..6.0)),
                rng.range(&(200.0..300.0)),
                rng.range(&(12.0..18.0)),
                rng.range(&(7.0..11.0)),
            ),
            LadleStyle::Nylon => (
                rng.range(&(34.0..50.0)),
                rng.range(&(2.2..3.2)),
                rng.range(&(210.0..290.0)),
                rng.range(&(14.0..20.0)),
                rng.range(&(5.0..8.0)),
            ),
            LadleStyle::Enamel => (
                rng.range(&(40.0..56.0)),
                rng.range(&(0.8..1.2)),
                rng.range(&(220.0..290.0)),
                rng.range(&(12.0..18.0)),
                rng.range(&(1.5..2.5)),
            ),
            _ => (
                rng.range(&(32.0..58.0)),
                rng.range(&(0.6..1.1)),
                rng.range(&(230.0..330.0)),
                rng.range(&(12.0..19.0)),
                rng.range(&(1.8..3.0)),
            ),
        };
        let depth = radius * rng.range(&(0.6..0.98));
        let lips = match style {
            LadleStyle::Silver => *rng.choose(&[0, 1, 2]),
            LadleStyle::Enamel | LadleStyle::OnePiece => *rng.choose(&[0, 0, 1]),
            _ => 0,
        };
        Self {
            style,
            radius: radius * MM,
            depth: depth * MM,
            wall: wall * MM,
            oval: if style == LadleStyle::Silver { rng.range(&(0.76..0.95)) } else { rng.range(&(0.92..1.0)) },
            lips,
            handle: handle * MM,
            width: width * MM,
            end_width: width * MM * if style == LadleStyle::Silver { rng.range(&(1.4..2.2)) } else { rng.range(&(0.9..1.3)) },
            thick: thick * MM,
            rise: rng.range(&(0.42..0.62)),
            hook: match style {
                LadleStyle::Silver | LadleStyle::Wood => 0.0,
                _ => rng.range(&(14.0..24.0)) * MM,
            },
        }
    }

    fn vessel(&self) -> Vessel {
        let (r, d) = (self.radius, self.depth);
        let power = 1.9 + 0.2 * r / (40.0 * MM);
        let outside = (0..=32)
            .map(|k| {
                let a = 0.5 * PI * k as f32 / 32.0;
                Vec2::new(r * a.sin().max(0.0).powf(2.0 / power), d * (1.0 - a.cos().max(0.0).powf(2.0 / power)))
            })
            .collect();
        Vessel { outside, wall: self.wall, floor: self.wall, fillet: 0.4 * r, bore: None }
    }

    pub fn capacity(&self) -> f32 {
        self.oval * crate::families::glassware::capacity(&self.vessel().inside())
    }

    fn bowl_shape(&self) -> mesh::Shape {
        let deform = self.bowl_deform();
        let mut bowl = mesh::revolve(&self.vessel().section(), 96);
        if matches!(self.style, LadleStyle::OnePiece | LadleStyle::TwoPiece | LadleStyle::Enamel | LadleStyle::Silver) {
            let bead = 0.7 * self.wall.max(0.6 * MM);
            let ring = mesh::torus(self.radius, bead, 96, 8).transformed(Affine3A::from_translation(Vec3::new(0.0, self.depth, 0.0)));
            bowl.append(&ring);
        }
        bowl.deform(deform)
    }

    fn bowl_deform(&self) -> impl Fn(Vec3) -> Vec3 + use<> {
        let (r, d, oval, lips) = (self.radius, self.depth, self.oval, self.lips);
        let lip_height = 0.14 * r;
        move |p| {
            let mut q = Vec3::new(p.x, p.y, p.z * oval);
            if lips > 0 {
                let angle = q.z.atan2(-q.x);
                let near = |c: f32| (-((((angle - c + PI).rem_euclid(TAU)) - PI) / 0.5).powi(2)).exp();
                let g = if lips == 1 { near(0.0) } else { near(0.5 * PI).max(near(-0.5 * PI)) };
                let rim = smoothstep(0.45 * d, d, q.y);
                q += Vec3::new(g * rim * lip_height * (-q.x).signum() * (-q.x.abs() / r).exp().max(0.2), g * rim * 0.5 * lip_height, 0.0);
            }
            q
        }
    }

    fn handle_path(&self) -> Vec<Vec3> {
        let (r, d, l) = (self.radius, self.depth, self.handle);
        let start = Vec2::new(r - 1.5 * MM, d - 0.5 * self.width.max(10.0 * MM));
        let rise = self.rise * l;
        let run = (l * l - rise * rise).max(1e-4).sqrt();
        let mut pts = vec![start, Vec2::new(r + 0.12 * run, start.y + 0.06 * l), Vec2::new(r + run, start.y + rise)];
        let mut corners = vec![mesh::Corner::Sharp, mesh::Corner::Fillet(0.35 * rise.min(run)), mesh::Corner::Sharp];
        if self.hook > 0.0 {
            corners[2] = mesh::Corner::Fillet(0.5 * self.hook);
            pts.push(Vec2::new(r + run + 0.65 * self.hook, start.y + rise + 0.25 * self.hook));
            corners.push(mesh::Corner::Fillet(0.45 * self.hook));
            pts.push(Vec2::new(r + run + 0.75 * self.hook, start.y + rise - 0.95 * self.hook));
            corners.push(mesh::Corner::Sharp);
        }
        mesh::densify(&mesh::rounded(&pts, &corners, false), 3.5 * MM, false).into_iter().map(|p| p.extend(0.0)).collect()
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (mat, name) = self.material(rng);
        let mut part = Part::new("ladle", format!("Ladle {:.0} ml, {}, {name}", self.capacity() * 1e6, self.style.name()));
        let m = part.material(mat.clone());
        let bowl = if self.style == LadleStyle::Wood { part.material(without_grain(mat)) } else { m };
        part.add_creased(bowl, &self.bowl_shape(), SMOOTH_CREASE);
        let deform = self.bowl_deform();
        part.hulls(self.vessel().hulls(2, 8).into_iter().map(|h| h.into_iter().map(&deform).collect::<Vec<_>>()));
        self.add_handle(&mut part, m);
        if self.style == LadleStyle::TwoPiece {
            self.add_rivets(&mut part, m);
        }
        part.symmetry(Symmetry::none());
        part
    }

    fn add_handle(&self, part: &mut Part, m: usize) {
        let path = self.handle_path();
        let n = path.len();
        let t = self.thick;
        let w0 = self.width;
        let w1 = self.end_width;
        let width = Curve::new(&[(0.0, 1.2 * w0), (0.12, 0.75 * w0), (0.72, w0), (1.0, w1)]);
        let tube = self.style == LadleStyle::Tube;
        let channel = matches!(self.style, LadleStyle::OnePiece | LadleStyle::TwoPiece);
        let wood = self.style == LadleStyle::Wood;
        let rows = path_rows(&path, Vec3::Z, |i| {
            let s = i as f32 / (n - 1) as f32;
            let tip = (1.0 - ((s - 0.975) / 0.025).max(0.0).powi(2)).max(0.1).sqrt();
            let mut half = 0.5 * width.at(s) * tip;
            let mut thick = 0.5 * t * tip;
            if tube {
                half = half.min(0.5 * 11.0 * MM);
                thick = half;
            }
            if wood {
                let swell = 1.0 + 0.9 * (1.0 - s / 0.14).max(0.0).powi(2);
                half *= swell;
                thick = 0.46 * half.max(5.0 * MM);
            }
            let mut ring = pillow(half, thick, if tube || wood { 2.0 } else { 2.8 }, 24);
            if channel {
                ring = channelled(&ring, half, thick);
            }
            ring
        });
        part.add_creased(m, &skin(&rows, true, true).outward(), SMOOTH_CREASE);
        part.hulls(hulls_of(&rows, 14));
        if tube {
            let last = path[n - 1];
            let r = 0.5 * self.width.min(12.0 * MM);
            let ring = mesh::torus(r * 1.5, 0.28 * r, 28, 10);
            let t = Affine3A::from_translation(last + Vec3::new(1.2 * r, -0.2 * r, 0.0)) * Affine3A::from_rotation_x(0.5 * PI);
            part.add(m, &ring.transformed(t));
            part.hull(hull::cuboid(last + Vec3::new(0.0, -2.0 * r, -2.5 * r), last + Vec3::new(3.0 * r, 2.0 * r, 2.5 * r)));
        }
    }

    fn add_rivets(&self, part: &mut Part, m: usize) {
        let path = self.handle_path();
        for (k, offset) in [(4, 0.0), (9, 0.0)] {
            let p = path[k.min(path.len() - 1)];
            let dome = mesh::sphere(0.0022, 14);
            let at =
                Affine3A::from_translation(p + Vec3::new(0.0, 0.5 * self.thick, offset)) * Affine3A::from_scale(Vec3::new(1.0, 0.45, 1.0));
            part.add(m, &dome.transformed(at));
        }
    }

    fn material(&self, rng: &mut Rng) -> (Material, String) {
        match self.style {
            LadleStyle::Wood => {
                let (name, m) = finish::wood(rng, Grain::U);
                (m, name.to_string())
            }
            LadleStyle::Nylon => {
                let c = *rng.choose(&[
                    Vec3::splat(0.02),
                    Vec3::splat(0.03),
                    Vec3::new(0.25, 0.26, 0.28),
                    Vec3::new(0.45, 0.06, 0.05),
                    Vec3::new(0.82, 0.8, 0.74),
                ]);
                (finish::molded(rng, c), "nylon".to_string())
            }
            LadleStyle::Enamel => {
                let c = *rng.choose(&[
                    Vec3::new(0.82, 0.8, 0.74),
                    Vec3::new(0.1, 0.13, 0.3),
                    Vec3::new(0.05, 0.07, 0.04),
                    Vec3::new(0.55, 0.08, 0.06),
                ]);
                {
                    let wear = rng.range(&(0.0..0.8));
                    (finish::glaze(rng, c, wear), "enamel".to_string())
                }
            }
            LadleStyle::Silver => {
                let p = if rng.chance(0.55) { Plating::SilverPlate } else { Plating::AgedSilver };
                (metal::plating(rng, p, Grain::V), p.name().to_string())
            }
            _ => {
                let p = if rng.chance(0.65) { Plating::MirrorStainless } else { Plating::SatinStainless };
                (metal::plating(rng, p, Grain::U), p.name().to_string())
            }
        }
    }
}

fn without_grain(mut material: Material) -> Material {
    material.finish.retain(|layer| layer.mask != Mask::Grooves);
    material
}

fn channelled(ring: &[Vec2], half: f32, thick: f32) -> Vec<Vec2> {
    ring.iter()
        .map(|p| {
            let s = (p.x / half).abs().min(1.0);
            let bend = 0.55 * thick * (1.0 - s.powi(2)) * (1.0 + 0.6 * s);
            Vec2::new(p.x, p.y - bend)
        })
        .collect()
}

pub fn ladle(rng: &mut Rng) -> Part {
    Ladle::sample(rng).build(rng)
}
