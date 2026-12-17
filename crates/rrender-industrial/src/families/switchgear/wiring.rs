use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;

use crate::families::electrical::ral;
use crate::mesh::{Corner, extrude_x, rounded, rounded_box};
use crate::metric::{self, MM};
use crate::{Part, finish, hull};

#[derive(Clone, Copy, Debug)]
pub struct CombBusbar {
    pub phases: u32,
    pub pins: u32,
    pub pitch: f32,
    pub fork: bool,
    pub section: f32,
    pub color: Vec3,
}

impl CombBusbar {
    pub fn sample(rng: &mut Rng) -> Self {
        let phases = [1, 1, 2, 3, 3, 3, 4][rng.below(7)];
        let pins = phases * rng.count(&(1..5));
        Self::new(phases, pins.max(2), rng)
    }

    pub fn new(phases: u32, pins: u32, rng: &mut Rng) -> Self {
        Self {
            phases,
            pins,
            pitch: *rng.choose(&[17.6, 18.0]) * MM,
            fork: rng.chance(0.25),
            section: *rng.choose(&[10.0, 16.0]),
            color: *rng.choose(&[ral::LIGHT_GRAY, ral::GRAY, Vec3::new(0.62, 0.6, 0.55), ral::BLACK]),
        }
    }

    pub fn width(&self) -> f32 {
        self.pitch * self.pins as f32
    }

    pub fn pins(&self) -> Vec<Vec3> {
        (0..self.pins).map(|k| Vec3::new(-0.5 * self.width() + (k as f32 + 0.5) * self.pitch, 0.0, 0.0)).collect()
    }

    pub fn pin_length(&self) -> f32 {
        if self.fork { 11.0 * MM } else { 8.5 * MM }
    }

    pub fn body(&self) -> Vec2 {
        Vec2::new((5.0 + 3.2 * self.phases as f32) * MM, if self.section > 10.0 { 10.0 * MM } else { 8.5 * MM })
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        comb_part(self, rng)
    }
}

pub fn comb_busbar(rng: &mut Rng) -> Part {
    CombBusbar::sample(rng).build(rng)
}

fn comb_part(s: &CombBusbar, rng: &mut Rng) -> Part {
    let mut part = Part::new(
        "comb_busbar",
        format!(
            "Comb busbar {}-phase {} mm², {} {}, pitch {} mm",
            s.phases,
            s.section,
            s.pins,
            if s.fork { "forks" } else { "pins" },
            metric::mm(s.pitch, 1)
        ),
    );
    let insulation = part.material(finish::molded_batch(rng, s.color));
    let copper = part.material(if rng.chance(0.5) { finish::tin(rng) } else { finish::copper(rng) });
    let caps = part.material(finish::molded_batch(rng, s.color * 0.8));
    let (w, size, pin) = (0.5 * s.width(), s.body(), s.pin_length());
    let (h, d) = (size.x, 0.5 * size.y);
    let section = rounded(
        &[Vec2::new(-d, pin), Vec2::new(d, pin), Vec2::new(d, pin + h), Vec2::new(-d, pin + h)],
        &[Corner::Fillet(0.6 * MM), Corner::Fillet(0.6 * MM), Corner::Fillet(2.0 * MM), Corner::Fillet(2.0 * MM)],
        true,
    );
    let cap = 2.0 * MM;
    part.add(insulation, &extrude_x(&section, &[], -w + cap, w - cap, 0.0));
    for x in [-w, w - cap] {
        part.add(caps, &extrude_x(&crate::mesh::offset(&section, 0.4 * MM), &[], x, x + cap, 0.5 * MM));
    }
    for k in 0..s.phases {
        let y = pin + 3.0 * MM + (k as f32 + 0.5) * 3.2 * MM;
        part.add(
            insulation,
            &rounded_box(Vec3::new(-w + cap, y - 0.4 * MM, d - 0.2 * MM), Vec3::new(w - cap, y + 0.4 * MM, d + 0.5 * MM), 0.3 * MM),
        );
    }
    let (tw, tt) = (if s.section > 10.0 { 5.5 * MM } else { 4.8 * MM }, if s.section > 10.0 { 1.8 * MM } else { 1.4 * MM });
    for (k, tip) in s.pins().iter().enumerate() {
        let bar_y = pin + 3.0 * MM + ((k as u32 % s.phases) as f32 + 0.5) * 3.2 * MM;
        if s.fork {
            let slot = 0.5 * tw - 1.2 * MM;
            let outline = [
                Vec2::new(-0.5 * tw - 0.8 * MM, 0.0),
                Vec2::new(-slot, 0.0),
                Vec2::new(-slot, 0.55 * pin),
                Vec2::new(slot, 0.55 * pin),
                Vec2::new(slot, 0.0),
                Vec2::new(0.5 * tw + 0.8 * MM, 0.0),
                Vec2::new(0.5 * tw + 0.8 * MM, bar_y),
                Vec2::new(-0.5 * tw - 0.8 * MM, bar_y),
            ];
            let tab = crate::mesh::prism(&outline, &[], -0.5 * tt, 0.5 * tt, 0.15 * MM);
            part.add(copper, &tab.transformed(Affine3A::from_translation(*tip)));
        } else {
            let pin_shape = rounded_box(Vec3::new(-0.5 * tw, 0.0, -0.5 * tt), Vec3::new(0.5 * tw, bar_y, 0.5 * tt), 0.4 * MM);
            part.add(copper, &pin_shape.transformed(Affine3A::from_translation(*tip)));
        }
    }
    part.hull(hull::cuboid(Vec3::new(-w, pin, -d - 0.5 * MM), Vec3::new(w, pin + h, d + 0.5 * MM)));
    part.hull(hull::cuboid(
        Vec3::new(-w + 0.5 * s.pitch - 0.5 * tw, 0.0, -0.5 * tt),
        Vec3::new(w - 0.5 * s.pitch + 0.5 * tw, pin, 0.5 * tt),
    ));
    part
}
