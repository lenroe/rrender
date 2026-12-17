use std::f32::consts::TAU;

use glam::{Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::gears::sample_module;
use super::involute::Involute;
use super::tools::TurnSamples;
use super::wheel::{HubBore, corners_to_profile_closed, dedup};
use super::{MM, gear_plastic, gear_steel, sintered_steel};
use crate::mesh::{Corner, Shape};
use crate::{Part, hull};

#[allow(clippy::too_many_arguments)]
pub fn bevel_band(teeth: u32, tooth: &[Vec2], delta: f32, re: f32, b: f32, apex: f32, deep: f32, high: f32) -> Shape {
    let mut samples: Vec<(f32, f32)> = Vec::new();
    for k in 0..teeth {
        let base = TAU * k as f32 / teeth as f32;
        samples.extend(tooth[..tooth.len() - 1].iter().map(|p| (base + p.x, p.y)));
    }
    let first = samples[0];
    samples.push((first.0 + TAU, first.1));
    let (sin, cos) = delta.sin_cos();
    let section = [Vec2::new(re - b, -deep), Vec2::new(re, -deep), Vec2::new(re, high), Vec2::new(re - b, high)];
    let mut s = Shape::new();
    let cols = samples.len() as u32;
    let mut v = 0.0;
    for i in 0..=section.len() {
        let q = section[i % section.len()];
        if i > 0 {
            v += q.distance(section[i - 1]);
        }
        let scale = q.x / re;
        for &(theta, h_out) in &samples {
            let h = scale * q.y.min(h_out);
            let (r, y) = (q.x * sin + h * cos, apex - q.x * cos + h * sin);
            s.vertex(Vec3::new(r * theta.cos(), y, -r * theta.sin()), Vec2::new(re * sin * theta, v + h));
        }
    }
    for i in 0..section.len() as u32 {
        for j in 0..cols - 1 {
            let (a, c) = (i * cols + j, i * cols + j + 1);
            s.quad(a, c, c + cols, a + cols);
        }
    }
    s
}

#[derive(Clone, Debug)]
pub struct BevelGear {
    pub module: f32,
    pub teeth: u32,
    pub mate_teeth: u32,
    pub face_width: f32,
    pub crown: f32,
    pub hub_diameter: f32,
    pub hub_length: f32,
    pub bore: HubBore,
    pub finish: (&'static str, Material),
}

struct Cone {
    delta: f32,
    re: f32,
    apex: f32,
    deep: f32,
    heel_low: Vec2,
    toe_low: Vec2,
    back_r: f32,
    front_r: f32,
    front_y: f32,
}

impl Cone {
    fn of(module: f32, teeth: u32, mate: u32, b: f32, crown: f32) -> Self {
        let m = module * MM;
        let delta = (teeth as f32).atan2(mate as f32);
        let re = 0.5 * teeth as f32 * m / delta.sin();
        let b = b * MM;
        let (sin, cos) = delta.sin_cos();
        let deep = 1.25 * m + 0.15 * m;
        let apex = re * cos + deep * sin + crown * MM;
        let at = |cone: f32, h: f32| Vec2::new(cone * sin + h * cos, apex - cone * cos + h * sin);
        let heel_low = at(re, -deep);
        let toe_low = at(re - b, -deep * (re - b) / re);
        let back_r = heel_low.x - heel_low.y * cos / sin.max(0.2);
        let back_r = back_r.min(heel_low.x).max(0.5 * heel_low.x);
        let toe_dir = Vec2::new(-cos, -sin);
        let front_y = (toe_low.y - 0.3 * b * sin).max(heel_low.y + 0.3 * m);
        let front_r = (toe_low.x + toe_dir.x * (toe_low.y - front_y) / sin.max(0.1)).max(0.35 * toe_low.x);
        Self { delta, re, apex, deep, heel_low, toe_low, back_r, front_r, front_y }
    }
}

impl BevelGear {
    pub fn sample(rng: &mut Rng) -> Self {
        let module = sample_module(rng, 1.0, 5.0);
        let miter = rng.chance(0.4);
        let teeth = (rng.log_range(&(14.0..45.0)) as u32).min((110.0 / module) as u32).max(12);
        let ratio = if miter { 1.0 } else { *rng.choose(&[1.5f32, 2.0, 2.0, 2.5, 3.0, 0.5, 0.4]) };
        let mate = ((teeth as f32 * ratio).round() as u32).max(10);
        Self::new(module, teeth, mate, rng)
    }

    pub fn new(module: f32, teeth: u32, mate_teeth: u32, rng: &mut Rng) -> Self {
        let m = module * MM;
        let delta = (teeth as f32).atan2(mate_teeth as f32);
        let re = 0.5 * teeth as f32 * m / delta.sin();
        let face_width = (re / 3.3).min(10.0 * m) * rng.range(&(0.8..1.0)) / MM;
        let crown = rng.range(&(0.6..1.5)) * module;
        let cone = Cone::of(module, teeth, mate_teeth, face_width, crown);
        let hub_r = (cone.back_r * rng.range(&(0.5..0.75))).max(6.0 * MM).min(cone.back_r - 2.0 * MM);
        let hub_len = if rng.chance(0.75) { rng.range(&(0.4..1.0)) * hub_r } else { 0.0 };
        let bore = HubBore::sample(rng, hub_r.min(cone.front_r), 0.7);
        let finish = match rng.below(10) {
            0..=5 => gear_steel(rng),
            6 | 7 => gear_plastic(rng),
            _ => ("sintered steel", sintered_steel(rng)),
        };
        Self { module, teeth, mate_teeth, face_width, crown, hub_diameter: 2.0 * hub_r / MM, hub_length: hub_len / MM, bore, finish }
    }

    pub fn mate(&self, rng: &mut Rng) -> Self {
        let mut g = Self::new(self.module, self.mate_teeth, self.teeth, rng);
        g.face_width = self.face_width;
        g
    }

    fn cone(&self) -> Cone {
        Cone::of(self.module, self.teeth, self.mate_teeth, self.face_width, self.crown)
    }
    pub fn pitch_angle(&self) -> f32 {
        (self.teeth as f32).atan2(self.mate_teeth as f32)
    }

    pub fn pitch_diameter(&self) -> f32 {
        self.teeth as f32 * self.module * MM
    }

    pub fn apex(&self) -> f32 {
        self.cone().apex
    }

    pub fn front(&self) -> f32 {
        self.cone().front_y
    }

    pub fn build(&self, _rng: &mut Rng) -> Part {
        let (module, teeth, mate) = (self.module, self.teeth, self.mate_teeth);
        let m = module * MM;
        let Cone { delta, re, apex, deep, heel_low, toe_low, back_r, front_r, front_y } = self.cone();
        let b = self.face_width * MM;
        let ha = m;
        let zv = teeth as f32 / delta.cos();
        let virtual_gear = Involute { teeth: zv, ..Involute::spur(teeth, m) };
        let rv = virtual_gear.pitch_radius();
        let tooth: Vec<Vec2> =
            virtual_gear.tooth(if teeth < 20 { 8 } else { 6 }).iter().map(|p| Vec2::new(p.x * zv / teeth as f32, p.y - rv)).collect();
        let (sin, cos) = delta.sin_cos();
        let at = |cone: f32, h: f32| Vec2::new(cone * sin + h * cos, apex - cone * cos + h * sin);
        let band = bevel_band(teeth, &tooth, delta, re, b, apex, deep, ha * 1.6);

        let back_y = 0.0;
        let (hub_r, hub_len) = (0.5 * self.hub_diameter * MM, self.hub_length * MM);
        let bore = self.bore;
        let e = (0.04 * b).clamp(0.3 * MM, 1.0 * MM);
        let mut pts = vec![(Vec2::new(bore.radius, -hub_len), Corner::Chamfer(e))];
        if hub_len > 0.0 {
            pts.push((Vec2::new(hub_r, -hub_len), Corner::Chamfer(e)));
            pts.push((Vec2::new(hub_r, back_y), Corner::Fillet(0.8 * MM)));
        }
        pts.extend([
            (Vec2::new(back_r, back_y), Corner::Chamfer(0.5 * e)),
            (heel_low, Corner::Sharp),
            (toe_low, Corner::Sharp),
            (Vec2::new(front_r, front_y), Corner::Chamfer(0.5 * e)),
            (Vec2::new(bore.radius, front_y), Corner::Chamfer(e)),
        ]);
        let profile = dedup(corners_to_profile_closed(&pts));
        let body = TurnSamples::new(Some(&bore.polar()), None, back_r).turn(&profile, true, |_| 0.0);

        let (material, finish) = self.finish.clone();
        let name = if teeth == mate { format!("Miter gear m{module} z{teeth}") } else { format!("Bevel gear m{module} z{teeth}/{mate}") };
        let mut part = Part::new("bevel_gear", format!("{name}, {}, {material}", bore.name()));
        let slot = part.material(finish);
        part.add(slot, &band);
        part.add(slot, &body);
        let tip_heel = at(re, ha);
        let tip_toe = at(re - b, ha * (re - b) / re);
        part.hulls(hull::ring(bore.radius, tip_heel.x, back_y, heel_low.y.max(back_y + 0.1 * MM), 8));
        for k in 0..8 {
            let (a0, a1) = (TAU * k as f32 / 8.0, TAU * (k + 1) as f32 / 8.0);
            let mut h = Vec::new();
            for a in [a0, 0.5 * (a0 + a1), a1] {
                let dir = Vec3::new(a.cos(), 0.0, -a.sin()) / (TAU / 32.0).cos();
                for p in [tip_heel, tip_toe, Vec2::new(bore.radius, heel_low.y), Vec2::new(bore.radius, front_y.max(tip_toe.y))] {
                    h.push(dir * p.x + Vec3::Y * p.y);
                }
            }
            part.hull(h);
        }
        if hub_len > 0.0 {
            part.hulls(hull::ring(bore.radius, hub_r, -hub_len, back_y, 8));
        }
        part.symmetry(if bore.key.is_some() { Symmetry::none() } else { Symmetry::cyclic(Vec3::Y, teeth) });
        part
    }
}

pub fn bevel_gear(rng: &mut Rng) -> Part {
    BevelGear::sample(rng).build(rng)
}
