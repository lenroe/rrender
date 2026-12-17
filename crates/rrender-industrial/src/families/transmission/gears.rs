use std::f32::consts::PI;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::involute::{Involute, rack_outline};
use super::wheel::{HubBore, Wheel, line, sample_set_screws, set_screw_for};
use super::{MM, gear_plastic, gear_steel, sintered_steel};
use crate::finish::{self, Grain};
use crate::mesh::{Corner, circle_at, prism, revolve_closed, rounded, segments_for};
use crate::{Part, hull};

const RACKS: [(f32, f32, f32); 7] =
    [(1.0, 15.0, 15.0), (1.5, 17.0, 17.0), (2.0, 20.0, 20.0), (2.5, 25.0, 25.0), (3.0, 30.0, 30.0), (4.0, 40.0, 40.0), (5.0, 50.0, 50.0)];

#[derive(Clone, Debug)]
pub struct Rack {
    pub module: f32,
    pub width: f32,
    pub height: f32,
    pub teeth: u32,
    pub margin: f32,
    pub plastic: bool,
    pub counterbored: bool,
    pub finish: (&'static str, Material),
}

impl Rack {
    pub fn sample(rng: &mut Rng) -> Self {
        let (module, width, height) = RACKS[rng.below(RACKS.len())];
        let plastic = module <= 2.0 && rng.chance(0.25);
        let length = rng.range(&(70.0..250.0));
        let m = module * MM;
        let teeth = ((length * MM - 2.0 * m) / (PI * m)).floor().max(4.0) as u32;
        let margin = (rng.range(&(0.3..0.6)) * m + 0.5 * MM) / MM;
        let counterbored = !plastic && rng.chance(0.7);
        Self { module, width, height, teeth, margin, plastic, counterbored, finish: Self::sample_finish(plastic, rng) }
    }

    pub fn new(module: f32, length: f32, rng: &mut Rng) -> Self {
        let &(_, width, height) = RACKS.iter().find(|r| r.0 >= module).unwrap_or(&RACKS[RACKS.len() - 1]);
        let m = module * MM;
        let teeth = ((length * MM - 2.0 * m) / (PI * m)).ceil().max(4.0) as u32;
        let margin = (0.45 * m + 0.5 * MM) / MM;
        Self { module, width, height, teeth, margin, plastic: false, counterbored: true, finish: Self::sample_finish(false, rng) }
    }

    pub fn sample_finish(plastic: bool, rng: &mut Rng) -> (&'static str, Material) {
        if plastic {
            gear_plastic(rng)
        } else {
            match rng.below(10) {
                0..=4 => ("C45", finish::machined_steel(rng, Grain::U)),
                5 | 6 => ("C45, black oxide", finish::black_oxide(rng)),
                7 => ("C45, induction hardened", finish::phosphated(rng)),
                _ => ("1.4305 stainless", finish::stainless(rng, Grain::U)),
            }
        }
    }

    pub fn pitch(&self) -> f32 {
        PI * self.module * MM
    }

    pub fn length(&self) -> f32 {
        self.teeth as f32 * self.pitch() + 2.0 * self.margin * MM
    }

    pub fn tooth_x(&self, k: u32) -> f32 {
        (k as f32 + 0.5 - 0.5 * self.teeth as f32) * self.pitch()
    }

    pub fn bottom(&self) -> f32 {
        -(self.height - self.module) * MM
    }

    pub fn center_distance(&self, gear: &Gear) -> f32 {
        0.5 * gear.pitch_diameter() + gear.shift * gear.module * MM
    }

    pub fn build(&self, _rng: &mut Rng) -> Part {
        let (module, width, height, teeth) = (self.module, self.width, self.height, self.teeth);
        let (m, b, h) = (module * MM, width * MM, height * MM);
        let margin = self.margin * MM;
        let bottom = -(h - m);
        let outline = rack_outline(teeth, m, 20f32.to_radians(), bottom, margin);
        let half = 0.5 * teeth as f32 * PI * m + margin;
        let (thru, cb, cb_depth) = if module <= 1.5 {
            (4.5, 8.0, 4.4)
        } else if module <= 2.5 {
            (5.5, 10.0, 5.4)
        } else if module <= 3.0 {
            (6.6, 11.0, 6.4)
        } else {
            (9.0, 15.0, 8.6)
        };
        let (thru, cb, cb_depth) = (0.5 * thru * MM, 0.5 * cb * MM, cb_depth * MM);
        let holes = !self.plastic && self.counterbored && cb_depth < b - 3.0 * MM;
        let count = ((2.0 * half / (80.0 * MM)).round() as u32).max(1);
        let hole_y = 0.5 * (bottom - 1.25 * m);
        let centers: Vec<Vec2> = if holes {
            (0..count).map(|k| Vec2::new(-half + 2.0 * half * (k as f32 + 0.5) / count as f32, hole_y)).collect()
        } else {
            Vec::new()
        };
        let c = (0.04 * h).clamp(0.3 * MM, 1.0 * MM);
        let n = segments_for(cb).max(32);
        let hole_outlines: Vec<Vec<Vec2>> = centers.iter().map(|&p| circle_at(p, cb, n)).collect();
        let (material, finish) = self.finish.clone();
        let mut part = Part::new(
            "gear_rack",
            format!(
                "Gear rack m{module} {width:.0}×{height:.0}×{:.0}{}, {material}",
                2.0 * half / MM,
                if holes { ", counterbored" } else { "" }
            ),
        );
        let slot = part.material(finish);
        part.add(slot, &prism(&outline, &hole_outlines, 0.0, b, c));
        for &p in &centers {
            let floor = b - cb_depth;
            let sleeve = rounded(
                &[Vec2::new(thru, 0.0), Vec2::new(cb + c, 0.0), Vec2::new(cb, c), Vec2::new(cb, floor), Vec2::new(thru, floor)],
                &[Corner::Chamfer(0.3 * MM), Corner::Sharp, Corner::Sharp, Corner::Sharp, Corner::Chamfer(0.3 * MM)],
                true,
            );
            let along_z = Affine3A::from_translation(Vec3::new(p.x, p.y, 0.0)) * Affine3A::from_rotation_x(std::f32::consts::FRAC_PI_2);
            part.add(slot, &revolve_closed(&sleeve, n).transformed(along_z));
        }
        part.hull(hull::prism(&[Vec2::new(-half, bottom), Vec2::new(half, bottom), Vec2::new(half, m), Vec2::new(-half, m)], 0.0, b));
        part.symmetry(if holes {
            Symmetry::none()
        } else {
            Symmetry::cyclic(Vec3::Y, 2).transformed(Affine3A::from_translation(Vec3::new(0.0, 0.0, 0.5 * b)))
        });
        part
    }
}

pub fn gear_rack(rng: &mut Rng) -> Part {
    Rack::sample(rng).build(rng)
}

const MODULES: [(f32, f32); 15] = [
    (0.5, 2.0),
    (0.7, 1.0),
    (0.8, 2.0),
    (1.0, 5.0),
    (1.25, 3.0),
    (1.5, 4.0),
    (1.75, 1.0),
    (2.0, 5.0),
    (2.5, 3.0),
    (3.0, 4.0),
    (3.5, 1.0),
    (4.0, 3.0),
    (5.0, 2.0),
    (6.0, 1.0),
    (8.0, 0.5),
];

pub fn sample_module(rng: &mut Rng, min: f32, max: f32) -> f32 {
    let fits: Vec<(f32, f32)> = MODULES.iter().copied().filter(|m| m.0 >= min && m.0 <= max).collect();
    if fits.is_empty() { min } else { rng.weighted(&fits) }
}

pub fn sample_teeth(rng: &mut Rng, module: f32, min: f32, max: f32) -> u32 {
    let lo = (min / module - 2.0).max(12.0);
    let hi = (max / module - 2.0).min(150.0).max(lo + 1.0);
    rng.log_range(&(lo..hi)).round() as u32
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum GearMaterial {
    Steel,
    Plastic,
    Sintered,
    CastIron,
}

impl GearMaterial {
    pub fn sample_finish(self, rng: &mut Rng) -> (&'static str, Material) {
        match self {
            GearMaterial::Steel => gear_steel(rng),
            GearMaterial::Plastic => gear_plastic(rng),
            GearMaterial::Sintered => ("sintered steel", sintered_steel(rng)),
            GearMaterial::CastIron => super::cast_body(rng),
        }
    }
}

fn flank_points(teeth: u32) -> usize {
    ((2400 / teeth.max(1)).saturating_sub(12) as usize / 2).clamp(3, 10)
}

pub fn tooth_rim(tip: f32, b: f32, c: f32) -> Vec<Vec2> {
    let mut rim = line(Vec2::new(tip - c, 0.0), Vec2::new(tip + 0.001 * c, c), 3);
    rim.extend(line(Vec2::new(tip + 0.001 * c, b - c), Vec2::new(tip - c, b), 3));
    rim
}

#[derive(Clone, Debug)]
pub struct Gear {
    pub material: GearMaterial,
    pub module: f32,
    pub teeth: u32,
    pub helix: f32,
    pub right_hand: bool,
    pub shift: f32,
    pub face_width: f32,
    pub hub_diameter: f32,
    pub hub_below: f32,
    pub hub_above: f32,
    pub web: (f32, f32),
    pub bore: HubBore,
    pub set_screws: Vec<f32>,
    pub finish: (&'static str, Material),
}

impl Gear {
    pub fn sample_spur(rng: &mut Rng) -> Self {
        Self::sample_with(rng, false)
    }

    pub fn sample_helical(rng: &mut Rng) -> Self {
        Self::sample_with(rng, true)
    }

    fn sample_with(rng: &mut Rng, helical: bool) -> Self {
        let material = match rng.below(20) {
            0..=11 => GearMaterial::Steel,
            12..=15 => GearMaterial::Plastic,
            16 | 17 => GearMaterial::Sintered,
            _ => GearMaterial::CastIron,
        };
        let (module, teeth) = match material {
            GearMaterial::Steel => {
                let m = sample_module(rng, 0.5, 6.0);
                (m, sample_teeth(rng, m, 15.0, 260.0))
            }
            GearMaterial::Plastic => {
                let m = sample_module(rng, 0.5, 3.0);
                (m, sample_teeth(rng, m, 12.0, 150.0))
            }
            GearMaterial::Sintered => {
                let m = sample_module(rng, 0.5, 2.0);
                (m, sample_teeth(rng, m, 12.0, 70.0))
            }
            GearMaterial::CastIron => {
                let m = sample_module(rng, 2.5, 8.0);
                (m, sample_teeth(rng, m, 150.0, 400.0))
            }
        };
        let helix = if helical { rng.range(&(8.0f32..30.0)) } else { 0.0 };
        let right_hand = rng.chance(0.5);
        Self::new(material, module, teeth, helix, right_hand, rng)
    }

    pub fn new(material: GearMaterial, module: f32, teeth: u32, helix: f32, right_hand: bool, rng: &mut Rng) -> Self {
        let m = module * MM;
        let shift = if teeth < 17 && rng.chance(0.6) { rng.range(&(0.1..0.35)) } else { 0.0 };
        let tooth = involute(module, teeth, helix, shift);
        let (ra, rf) = (tooth.outer_radius(), tooth.inner_radius());
        let b = (m * rng.range(&(6.0..12.0))).max(3.0 * MM).min(0.8 * ra);
        let large = is_large(&tooth);
        let plain = !large && (2.0 * ra / MM < 22.0 || rng.chance(if material == GearMaterial::Plastic { 0.5 } else { 0.3 }));
        let hub_r = (rf - 2.2 * m - rng.range(&(0.0..0.25)) * rf).min(rng.range(&(0.5..0.75)) * rf).max(0.25 * rf).min(rf - 2.0 * m);
        let hub_r = if large { hub_r.min(rng.range(&(0.25..0.4)) * ra).max(12.0 * MM) } else { hub_r };
        let (hub_lo, hub_hi) = if plain {
            (0.0, b)
        } else {
            let len = b * rng.range(&(0.5..1.1)).max(6.0 * MM / b);
            match rng.below(if large { 3 } else { 5 }) {
                0 => (-len, b + len),
                1 if large => (0.0, b),
                _ => (0.0, b + len),
            }
        };
        let keyed = match material {
            GearMaterial::Steel | GearMaterial::CastIron => 0.75,
            GearMaterial::Sintered => 0.2,
            GearMaterial::Plastic => 0.3,
        };
        let web = if large {
            let t = b * rng.range(&(0.3..0.5));
            let off = if rng.chance(0.7) { 0.5 * (b - t) } else { 0.0 };
            (off, off + t)
        } else {
            (0.0, b)
        };
        let mut g = Self {
            material,
            module,
            teeth,
            helix,
            right_hand,
            shift,
            face_width: b / MM,
            hub_diameter: 2.0 * hub_r / MM,
            hub_below: -hub_lo / MM,
            hub_above: (hub_hi - b) / MM,
            web: (web.0 / MM, web.1 / MM),
            bore: HubBore::sample(rng, if plain { 0.7 * rf } else { hub_r }, keyed),
            set_screws: Vec::new(),
            finish: material.sample_finish(rng),
        };
        if g.set_screws_fit() {
            g.set_screws = sample_set_screws(rng);
        }
        g
    }

    pub fn meshing(&self, teeth: u32, rng: &mut Rng) -> Self {
        Self::new(self.material, self.module, teeth, self.helix, !self.right_hand, rng)
    }

    pub fn involute(&self) -> Involute {
        involute(self.module, self.teeth, self.helix, self.shift)
    }

    fn large(&self) -> bool {
        is_large(&self.involute())
    }

    fn plain(&self) -> bool {
        !self.large() && self.hub_below <= 0.0 && self.hub_above <= 0.0
    }

    fn web_span(&self) -> (f32, f32) {
        if self.large() { (self.web.0 * MM, self.web.1 * MM) } else { (0.0, self.width()) }
    }

    fn set_screws_fit(&self) -> bool {
        let set_screw = set_screw_for(self.bore.radius);
        let ((h0, h1), (w0, w1)) = (self.hub_span(), self.web_span());
        let protrusion = (h1 - w1).max(w0 - h0);
        !self.plain()
            && self.material != GearMaterial::Plastic
            && protrusion > 1.8 * set_screw.0
            && 0.5 * self.hub_diameter * MM - self.bore.radius > set_screw.0
    }

    pub fn pitch_diameter(&self) -> f32 {
        self.teeth as f32 * self.module * MM / self.helix.to_radians().cos()
    }

    pub fn tip_diameter(&self) -> f32 {
        2.0 * self.involute().outer_radius()
    }

    pub fn root_diameter(&self) -> f32 {
        2.0 * self.involute().inner_radius()
    }

    pub fn width(&self) -> f32 {
        self.face_width * MM
    }

    pub fn hub_span(&self) -> (f32, f32) {
        if self.plain() { (0.0, self.width()) } else { (-self.hub_below * MM, self.width() + self.hub_above * MM) }
    }

    pub fn center_distance(a: &Gear, b: &Gear) -> f32 {
        0.5 * (a.pitch_diameter() + b.pitch_diameter()) + (a.shift + b.shift) * a.module * MM
    }

    pub fn mesh_turn(&self, mate: &Gear, direction: f32, turn: f32) -> f32 {
        let (za, zb) = (self.teeth as f32, mate.teeth as f32);
        direction + PI - PI / zb - (turn - direction) * za / zb
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let helical = self.helix != 0.0;
        let kind = if helical { "helical_gear" } else { "spur_gear" };
        let (module, teeth) = (self.module, self.teeth);
        let m = module * MM;
        let helix = self.helix.to_radians();
        let tooth = self.involute();
        let ra = tooth.outer_radius();
        let rf = tooth.inner_radius();
        let b = self.width();
        let c = m * rng.range(&(0.1..0.25));
        let large = self.large();
        let plain = self.plain();
        let hub_r = 0.5 * self.hub_diameter * MM;
        let (hub_lo, hub_hi) = self.hub_span();
        let rim_inner = if large {
            rf - rng.range(&(1.8..3.0)) * m - 0.04 * rf
        } else if plain {
            hub_r
        } else {
            rf
        };
        let web = self.web_span();
        let holes = (large && rng.chance(0.75)).then(|| {
            let span = rim_inner - hub_r;
            let count = rng.count(&(4..9));
            let at = hub_r + 0.5 * span;
            let dia = (0.55 * span).min(0.8 * std::f32::consts::TAU * at / count as f32 - 4.0 * MM);
            (count, dia, at)
        });
        let bore = self.bore;
        let edge = (0.04 * b).clamp(0.3 * MM, 1.5 * MM);
        let set_screw = set_screw_for(bore.radius);
        let set_screws = if self.set_screws_fit() { self.set_screws.clone() } else { Vec::new() };
        let wheel = Wheel {
            rim: tooth_rim(ra, b, c),
            teeth: Some(tooth.polar(flank_points(teeth))),
            rim_inner,
            web,
            hub: (if plain { rim_inner } else { hub_r }, hub_lo, hub_hi),
            bore,
            holes,
            twist: helical.then(|| (if self.right_hand { -1.0 } else { 1.0 } * helix.tan() / tooth.pitch_radius(), 0.5 * b)),
            throat: None,
            edge,
            fillet: if large { rng.range(&(1.0..4.0)) * MM } else { 0.4 * MM },
            set_screws,
            set_screw: Some(set_screw),
        };

        let (material_name, finish) = self.finish.clone();
        let hand = if !helical { String::new() } else { format!(" β={:.0}° {}", self.helix, if self.right_hand { "RH" } else { "LH" }) };
        let mut part = Part::new(kind, format!("Gear m{module} z{teeth}{hand}, b={:.0}, {}, {material_name}", b / MM, bore.name()));
        let slot = part.material(finish);
        wheel.add_to(&mut part, slot);
        part.symmetry(wheel.symmetry(teeth));
        part
    }
}

fn involute(module: f32, teeth: u32, helix: f32, shift: f32) -> Involute {
    let m = module * MM;
    let mut tooth = if helix != 0.0 { Involute::helical(teeth, m, helix.to_radians()) } else { Involute::spur(teeth, m) };
    tooth.shift = shift;
    tooth.addendum -= 0.3 * shift;
    tooth
}

fn is_large(tooth: &Involute) -> bool {
    2.0 * tooth.outer_radius() / MM > 90.0 && tooth.inner_radius() > 30.0 * MM
}

pub fn spur_gear(rng: &mut Rng) -> Part {
    Gear::sample_spur(rng).build(rng)
}

pub fn helical_gear(rng: &mut Rng) -> Part {
    Gear::sample_helical(rng).build(rng)
}
