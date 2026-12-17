use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use crate::families::housings::{RoundSpacer, V_HALF_OPENING};
use crate::finish::{self, Grain};
use crate::mesh::{revolve_closed, tube};
use crate::metric::{self, MM};
use crate::{Part, hull};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WheelStyle {
    Solid,
    Mini,
    Xtreme,
}

#[derive(Clone, Copy, Debug)]
pub struct VWheel {
    pub style: WheelStyle,
    pub with_bearings: bool,
    pub color: Vec3,
    pub shielded: bool,
}

impl VWheel {
    pub fn sample(rng: &mut Rng) -> Self {
        let style = *rng.choose(&[WheelStyle::Solid, WheelStyle::Solid, WheelStyle::Solid, WheelStyle::Mini, WheelStyle::Xtreme]);
        let mut wheel = Self::new(style, rng);
        wheel.with_bearings = rng.chance(0.8);
        wheel
    }

    pub fn new(style: WheelStyle, rng: &mut Rng) -> Self {
        let color =
            if rng.chance(0.85) { Vec3::splat(0.025) } else { *rng.choose(&[Vec3::new(0.6, 0.6, 0.58), Vec3::new(0.03, 0.08, 0.3)]) };
        Self { style, with_bearings: true, color, shielded: rng.chance(0.4) }
    }

    fn dims(&self) -> (f32, f32, f32) {
        let (r, t, w) = match self.style {
            WheelStyle::Solid => (11.95, 2.0, 10.23),
            WheelStyle::Mini => (7.6, 3.2, 8.8),
            WheelStyle::Xtreme => (12.2, 2.0, 11.0),
        };
        (r * MM, t * MM, w * MM)
    }

    pub fn width(&self) -> f32 {
        self.dims().2
    }

    pub fn radius(&self) -> f32 {
        self.dims().0
    }

    pub fn seat_distance(&self) -> f32 {
        let (r, t, _) = self.dims();
        r + t - V_HALF_OPENING
    }

    pub fn bearing(&self) -> (&'static str, f32, f32) {
        match (self.style == WheelStyle::Mini, self.shielded) {
            (true, false) => ("MR105-2RS", 10.0 * MM, 4.0 * MM),
            (true, true) => ("MR105ZZ", 10.0 * MM, 4.0 * MM),
            (false, false) => ("625-2RS", 16.0 * MM, 5.0 * MM),
            (false, true) => ("625ZZ", 16.0 * MM, 5.0 * MM),
        }
    }

    pub fn face_radius(&self) -> f32 {
        let (r, t, w) = self.dims();
        (r - (0.5 * w - t)).max(self.seat_distance() - 0.4 * MM)
    }

    pub fn bearing_seats(&self) -> [f32; 2] {
        let (_, _, w) = self.bearing();
        let c = 0.5 * w + 0.5 * self.shim();
        [-c, c]
    }

    fn shim(&self) -> f32 {
        let (_, _, w) = self.bearing();
        (self.width() - 2.0 * w).max(0.2 * MM)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (r, t, w) = self.dims();
        let (bearing, bearing_d, bearing_w) = self.bearing();
        let what = match self.style {
            WheelStyle::Solid => "Solid V-wheel POM",
            WheelStyle::Mini => "Mini V-wheel POM",
            WheelStyle::Xtreme => "Heavy-duty V-wheel polycarbonate",
        };
        let mut part = Part::new(
            "vslot_wheel",
            format!(
                "{what} Ø{}×{} mm, {}{}",
                metric::mm(2.0 * r, 2),
                metric::mm(w, 2),
                if self.color.x > 0.3 {
                    "natural"
                } else if self.color.z > 0.2 {
                    "blue"
                } else {
                    "black"
                },
                if self.with_bearings { format!(", 2× {bearing}") } else { String::new() }
            ),
        );
        let pom = part.material(Material::plastic(self.color, rng.range(&(0.25..0.4))).clearcoat(0.3, 0.2));
        let hw = 0.5 * w;
        let seat = 0.5 * bearing_d;
        let shoulder = self.seat_distance() - 0.4 * MM;
        let flank_end = t + (r - shoulder);
        let mut side = vec![Vec2::new(r, t)];
        if flank_end < hw - 0.5 * MM {
            side.extend([Vec2::new(shoulder, flank_end), Vec2::new(shoulder, hw - 0.4 * MM), Vec2::new(shoulder - 0.4 * MM, hw)]);
        } else {
            side.push(Vec2::new(self.face_radius(), hw));
        }
        let lip = seat - 0.8 * MM;
        let inner = 0.5 * self.shim();
        let mut section: Vec<Vec2> = side.iter().rev().map(|p| Vec2::new(p.x, -p.y)).collect();
        section.insert(0, Vec2::new(seat, -hw));
        section.extend(side);
        section.extend([
            Vec2::new(seat, hw),
            Vec2::new(seat, inner),
            Vec2::new(lip, inner),
            Vec2::new(lip, -inner),
            Vec2::new(seat, -inner),
        ]);
        part.add(pom, &revolve_closed(&section, 64));
        if self.with_bearings {
            let steel = part.material(finish::ground_steel(rng, Grain::U));
            let seal = part.material(if self.shielded { finish::zinc_plated(rng) } else { finish::rubber(rng, Vec3::splat(0.02)) });
            let bore = 2.5 * MM;
            for c in self.bearing_seats() {
                let (y0, y1) = (c - 0.5 * bearing_w, c + 0.5 * bearing_w);
                part.add(steel, &tube(seat - 0.9 * MM, seat, y0, y1, 0.2 * MM, 48));
                part.add(steel, &tube(bore, bore + 1.2 * MM, y0, y1, 0.2 * MM, 32));
                part.add(seal, &tube(bore + 1.1 * MM, seat - 0.8 * MM, y0 + 0.3 * MM, y1 - 0.3 * MM, 0.0, 36));
            }
            if self.shim() > 0.25 * MM {
                part.add(steel, &tube(bore, bore + 1.8 * MM, -inner, inner, 0.0, 32));
            }
        }
        part.hulls(hull::ring(2.5 * MM, self.face_radius(), -hw, hw, 8));
        part.hull(hull::cylinder(r, -t - 0.3 * (r - shoulder), t + 0.3 * (r - shoulder)));
        part.symmetry(Symmetry::revolution_flip(Vec3::Y, Vec3::X));
        part
    }
}

#[derive(Clone, Copy, Debug)]
pub struct EccentricSpacer {
    pub length: f32,
    pub stainless: bool,
}

impl EccentricSpacer {
    pub const OFFSET: f32 = 0.79 * MM;
    pub const BOSS: (f32, f32) = (7.12 * MM, 2.5 * MM);

    pub fn sample(rng: &mut Rng) -> Self {
        let length = *rng.choose(&[6.0, 6.0, 6.35, 6.35, 8.9, 10.0]) * MM;
        Self { length, stainless: rng.chance(0.6) }
    }

    pub fn across(&self) -> f32 {
        10.0 * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let bore = 2.6 * MM;
        let mut part = Part::new(
            "eccentric_spacer",
            format!(
                "Eccentric spacer {} mm, hex 10 mm, M5 bore, {}",
                metric::mm(self.length, 2),
                if self.stainless { "stainless" } else { "zinc plated" }
            ),
        );
        let m = part.material(if self.stainless { finish::stainless(rng, Grain::U) } else { finish::zinc_plated(rng) });
        let at = Affine3A::from_translation(Vec3::new(-Self::OFFSET, 0.0, 0.0));
        let (bd, bh) = Self::BOSS;
        part.add(m, &crate::mesh::cylinder(0.5 * bd, -bh, 0.1 * MM, 0.2 * MM, 48).transformed(at));
        let corner = self.across() / 3f32.sqrt();
        let hexagon: Vec<Vec2> = (0..6).map(|k| Vec2::from_angle(std::f32::consts::TAU * k as f32 / 6.0) * corner).collect();
        let hex = crate::mesh::plate_xz(&hexagon, &[], 0.0, self.length, 0.4 * MM);
        part.add(m, &hex.transformed(at));
        let dark = part.material(Material::plastic(Vec3::splat(0.01), 0.6));
        for y in [self.length, -bh] {
            part.add(dark, &crate::mesh::cylinder(bore, y - 0.05 * MM, y + 0.05 * MM, 0.0, 24));
        }
        part.hull(hull::transformed(&hull::cylinder(0.5 * bd, -bh, 0.0), at));
        part.hull(hull::transformed(&hull::cylinder(0.5 * self.across() / (std::f32::consts::PI / 6.0).cos(), 0.0, self.length), at));
        part
    }
}

pub fn plain_wheel_spacer(length: f32, rng: &mut Rng) -> RoundSpacer {
    RoundSpacer { bore: 5.2 * MM, od: 10.0 * MM, length, finish: ("aluminium, clear anodized", finish::anodized(rng, None)).into() }
}

pub fn vslot_wheel(rng: &mut Rng) -> Part {
    VWheel::sample(rng).build(rng)
}

pub fn eccentric_spacer(rng: &mut Rng) -> Part {
    EccentricSpacer::sample(rng).build(rng)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wheels_seat_in_the_v() {
        for style in [WheelStyle::Solid, WheelStyle::Mini, WheelStyle::Xtreme] {
            let w = VWheel::new(style, &mut Rng::new(1));
            let (r, t, _) = w.dims();
            let d = w.seat_distance();
            assert!(r - d > 0.5 * MM && r - d < 6.0 * MM, "{style:?}");
            assert!(t < V_HALF_OPENING, "{style:?}");
            assert!(w.face_radius() - 0.5 * w.bearing().1 > 0.5 * MM, "{style:?}: wall {}", w.face_radius() - 0.5 * w.bearing().1);
            assert!(w.face_radius() - d <= (V_HALF_OPENING - 0.5 * w.width()).max(0.0) + 1e-5, "{style:?}");
        }
    }
}
