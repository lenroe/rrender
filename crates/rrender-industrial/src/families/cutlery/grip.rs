use std::f32::consts::PI;

use glam::{Affine3A, Vec3};
use rrender_model::{Material, Rng};

use super::metal;
use super::shape::{Curve, Ease, Layout, SMOOTH_CREASE, Surface, body_rows, extend_span, hulls_of, rounded_end, skin};
use crate::Part;
use crate::finish::{self, Grain};
use crate::mesh;
use crate::mesh::smoothstep;
use crate::metric::MM;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GripStock {
    Bone,
    Horn,
    Pearl,
    Ebony,
    Wood,
    Resin,
    Pakka,
}

impl GripStock {
    pub fn name(self) -> &'static str {
        match self {
            Self::Bone => "bone",
            Self::Horn => "horn",
            Self::Pearl => "mother-of-pearl",
            Self::Ebony => "ebony",
            Self::Wood => "wood",
            Self::Resin => "resin",
            Self::Pakka => "pakka wood",
        }
    }

    pub fn material(self, rng: &mut Rng) -> Material {
        match self {
            Self::Bone => metal::bone(rng),
            Self::Horn => metal::horn(rng),
            Self::Pearl => metal::pearl(rng),
            Self::Ebony => {
                let shade = rng.range(&(0.018..0.04));
                Material::plastic(Vec3::new(shade, 0.85 * shade, 0.75 * shade), rng.range(&(0.15..0.3)))
                    .clearcoat(rng.range(&(0.3..0.8)), 0.1)
            }
            Self::Wood => finish::wood(rng, Grain::V).1,
            Self::Resin => {
                let (_, c) = metal::acrylic_color(rng);
                metal::resin(rng, c)
            }
            Self::Pakka => pakka(rng),
        }
    }
}

fn pakka(rng: &mut Rng) -> Material {
    use rrender_model::{FinishLayer, Mask};
    let base = Vec3::new(0.09, 0.05, 0.035) * rng.range(&(0.7..1.3));
    let streak = Vec3::new(0.26, 0.14, 0.07) * rng.range(&(0.8..1.2));
    let lines = FinishLayer {
        color: Some(streak),
        threshold: 0.45,
        softness: 0.3,
        ..FinishLayer::new(Mask::Grooves, rng.log_range(&(0.0015..0.004)))
    };
    Material::plastic(base, rng.range(&(0.2..0.4))).clearcoat(0.6, rng.range(&(0.1..0.2))).with_finish(lines)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mount {
    Collar,
    Rivets(u32),
    Socket,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Grip {
    pub stock: GripStock,
    pub mount: Mount,
    pub length: f32,
    pub width: f32,
    pub thick: f32,
    pub neck: f32,
    pub belly_at: f32,
    pub bow: f32,
    pub collar: f32,
}

impl Grip {
    pub fn sample(rng: &mut Rng, stock: GripStock, mount: Mount, length: f32, width: f32, thick: f32) -> Self {
        let bow = if rng.chance(0.3) && mount == Mount::Collar {
            rng.range(&(0.5..3.0)) * MM * if rng.chance(0.5) { 1.0 } else { -1.0 }
        } else {
            0.0
        };
        Self {
            stock,
            mount,
            length,
            width,
            thick,
            neck: width * rng.range(&(0.6..0.8)),
            belly_at: rng.range(&(0.25..0.45)),
            bow,
            collar: rng.range(&(5.0..11.0)) * MM,
        }
    }

    fn surface(&self) -> GripSurface {
        let l = self.length;
        GripSurface {
            grip: *self,
            plan: Curve::new(&[(0.0, self.width * 0.9), (self.belly_at * l, self.width), (0.82 * l, 0.84 * self.width), (l, self.neck)]),
            depth: Curve::new(&[(0.0, 0.85 * self.thick), (self.belly_at * l, self.thick), (l, 0.7 * self.thick)]),
        }
    }

    pub fn build(&self, part: &mut Part, handle_material: Material, metal: usize) {
        let slot = part.material(handle_material);
        let surface = self.surface();
        let (l, layout) = (self.length, Layout::new(12, 10, 0.45));
        let mut xs = Vec::new();
        extend_span(&mut xs, 0.0, 0.08 * l, 10, Ease::Start);
        extend_span(&mut xs, 0.08 * l, 0.9 * l, 30, Ease::Even);
        extend_span(&mut xs, 0.9 * l, l, 8, Ease::End);
        let rows = body_rows(&surface, &xs, &layout);
        part.add_creased(slot, &skin(&rows, true, true).outward(), SMOOTH_CREASE);
        part.hulls(hulls_of(&rows, 8));
        match self.mount {
            Mount::Rivets(count) => self.rivets(part, metal, count, &surface),
            Mount::Collar | Mount::Socket => self.collar(part, metal, &surface),
        }
    }

    fn rivets(&self, part: &mut Part, metal: usize, count: u32, surface: &GripSurface) {
        let l = self.length;
        let tang = Tang { grip: surface };
        let tang_layout = Layout::new(6, 4, 0.5);
        let mut xs = Vec::new();
        extend_span(&mut xs, 0.0, 0.08 * l, 6, Ease::Start);
        extend_span(&mut xs, 0.08 * l, l, 14, Ease::Even);
        let rows = body_rows(&tang, &xs, &tang_layout);
        part.add_creased(metal, &skin(&rows, true, true).outward(), SMOOTH_CREASE);
        for k in 0..count {
            let x = l * (0.2 + 0.62 * k as f32 / (count.max(2) - 1) as f32);
            let at = Affine3A::from_translation(Vec3::new(x, 0.0, surface.center(x)));
            let t = 0.5 * surface.depth.at(x);
            part.add(metal, &mesh::cylinder(0.002, -t - 0.00012, t + 0.00012, 0.0005, 18).transformed(at));
        }
    }

    fn collar(&self, part: &mut Part, metal: usize, surface: &GripSurface) {
        let l = self.length;
        let c = self.collar.min(0.3 * l);
        let (hw, ht) = (0.5 * surface.plan.at(l) + 0.4 * MM, 0.5 * surface.depth.at(l) + 0.4 * MM);
        let section = |x: f32, flare: f32| {
            let (w, t) = (hw * flare, ht * flare);
            (0..24)
                .map(|k| {
                    let a = 2.0 * PI * k as f32 / 24.0;
                    Vec3::new(x, t * a.sin(), w * a.cos())
                })
                .collect::<Vec<_>>()
        };
        let rows: Vec<Vec<Vec3>> = [
            section(l - c, 0.97),
            section(l - c + 0.5 * MM, 1.04),
            section(l - c + 1.0 * MM, 1.04),
            section(l - c + 1.4 * MM, 1.0),
            section(l - 1.2 * MM, 1.0),
            section(l - 0.6 * MM, 1.06),
            section(l, 1.0),
            section(l + 1.2 * MM, 0.6),
        ]
        .into();
        part.add(metal, &mesh::loft(&rows).outward());
        part.hull(rows.iter().flatten().copied().step_by(3).collect());
    }
}

struct GripSurface {
    grip: Grip,
    plan: Curve,
    depth: Curve,
}

impl Surface for GripSurface {
    fn half_width(&self, x: f32) -> f32 {
        0.5 * self.plan.at(x) * rounded_end(x, 0.09 * self.grip.length, 2.3).max(0.02)
    }

    fn center(&self, x: f32) -> f32 {
        let u = x / self.grip.length;
        self.grip.bow * (u * PI).sin() * smoothstep(0.0, 0.25, u)
    }

    fn mid(&self, _x: f32, _z: f32) -> f32 {
        0.0
    }

    fn thick(&self, x: f32, z: f32) -> f32 {
        let half = self.half_width(x).max(1e-5);
        let s = (z - self.center(x)) / half;
        let t = self.depth.at(x) * rounded_end(x, 0.06 * self.grip.length, 2.0).max(0.1);
        t * (1.0 - 0.18 * s * s)
    }

    fn edge(&self, x: f32) -> f32 {
        let half = self.half_width(x);
        match self.grip.mount {
            Mount::Rivets(_) => (0.32 * self.grip.thick).min(half),
            _ => half,
        }
    }
}

struct Tang<'a> {
    grip: &'a GripSurface,
}

impl Surface for Tang<'_> {
    fn half_width(&self, x: f32) -> f32 {
        self.grip.half_width(x) + 0.3 * MM
    }

    fn center(&self, x: f32) -> f32 {
        self.grip.center(x)
    }

    fn mid(&self, _x: f32, _z: f32) -> f32 {
        0.0
    }

    fn thick(&self, _x: f32, _z: f32) -> f32 {
        (0.3 * self.grip.grip.thick).clamp(1.8 * MM, 2.8 * MM)
    }

    fn edge(&self, x: f32) -> f32 {
        (0.5 * MM).min(self.half_width(x))
    }
}
