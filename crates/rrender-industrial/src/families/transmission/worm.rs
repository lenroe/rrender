use std::f32::consts::PI;

use glam::Vec2;
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::involute::Involute;
use super::shafts::{Keyway, centre_hole, keyed_shaft};
use super::tools::din6885;
use super::wheel::{HubBore, Wheel, dedup, line, sample_set_screws, set_screw_for};
use super::{MM, cast_body, cast_bronze, gear_plastic};
use crate::finish::{self, Grain};
use crate::mesh::{Corner, helical, rounded};
use crate::{Part, hull};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WormSet {
    pub module: f32,
    pub starts: u32,
    pub q: f32,
    pub left_hand: bool,
}

impl WormSet {
    pub fn sample(rng: &mut Rng) -> Self {
        let module = *rng.choose(&[1.0f32, 1.25, 1.5, 2.0, 2.0, 2.5, 3.0, 4.0]);
        let starts = *rng.choose(&[1u32, 1, 1, 2, 2, 3, 4]);
        let q = *rng.choose(&[8.0f32, 10.0, 10.0, 12.0, 14.0, 16.0]);
        Self { module, starts, q, left_hand: rng.chance(0.1) }
    }

    pub fn worm_pitch_diameter(&self) -> f32 {
        self.q * self.module * MM
    }

    pub fn lead(&self) -> f32 {
        self.starts as f32 * PI * self.module * MM
    }

    pub fn lead_angle(&self) -> f32 {
        (self.starts as f32 / self.q).atan()
    }

    pub fn center_distance(&self, teeth: u32) -> f32 {
        0.5 * (self.q + teeth as f32) * self.module * MM
    }
}

fn worm_thread(u: f32, axial_pitch: f32, rp: f32, rf: f32, ra: f32, k: f32) -> f32 {
    let x = (u - 0.5).abs() * axial_pitch;
    let r = rp + (0.25 * axial_pitch - x) / 20f32.to_radians().tan();
    let smooth_max = |a: f32, b: f32| {
        let h = (0.5 + 0.5 * (a - b) / k).clamp(0.0, 1.0);
        b + (a - b) * h + k * h * (1.0 - h)
    };
    let smooth_min = |a: f32, b: f32| -smooth_max(-a, -b);
    smooth_min(smooth_max(r, rf), ra)
}

#[derive(Clone, Debug)]
pub struct Worm {
    pub set: WormSet,
    pub thread_length: f32,
    pub bottom_length: f32,
    pub top_length: f32,
    pub centre_holes: bool,
    pub key_length: f32,
    pub key_inset: f32,
    pub finish: (&'static str, Material),
}

impl Worm {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::new(WormSet::sample(rng), rng)
    }

    pub fn new(set: WormSet, rng: &mut Rng) -> Self {
        let m = set.module * MM;
        let axial = PI * m;
        let rj = Self::journal_radius(set);
        let thread_length = (rng.range(&(10.0..15.0)) * m + 2.0 * axial).max(4.0 * axial) / MM;
        let bottom_length = rj * rng.range(&(1.5..3.0)) / MM;
        let top_length = rj * rng.range(&(3.0..7.0)) / MM;
        let e = (0.08 * rj).clamp(0.4 * MM, 1.2 * MM);
        let centre_holes = rng.chance(0.5);
        let key_length = top_length * rng.range(&(0.4..0.7));
        let key_inset = (e + rng.range(&(1.0..4.0)) * MM) / MM;
        let finish = match rng.below(3) {
            0 => ("16MnCr5, case hardened and ground", finish::ground_steel(rng, Grain::U)),
            _ => ("C45", finish::machined_steel(rng, Grain::U)),
        };
        Self { set, thread_length, bottom_length, top_length, centre_holes, key_length, key_inset, finish }
    }

    fn journal_radius(set: WormSet) -> f32 {
        let m = set.module * MM;
        let rf = 0.5 * set.q * m - 1.2 * m;
        (rf - (0.5 * MM).max(0.1 * rf)).max(3.0 * MM).min(rf - 0.3 * MM)
    }

    pub fn journal_diameter(&self) -> f32 {
        2.0 * Self::journal_radius(self.set)
    }

    pub fn tip_diameter(&self) -> f32 {
        (self.set.q + 2.0) * self.set.module * MM
    }

    pub fn thread_span(&self) -> (f32, f32) {
        let y0 = self.bottom_length * MM;
        (y0, y0 + self.thread_length * MM)
    }

    pub fn length(&self) -> f32 {
        (self.bottom_length + self.thread_length + self.top_length) * MM
    }

    pub fn keyway(&self) -> (f32, f32, f32, f32) {
        let (b, _, t1, _) = din6885(self.journal_diameter() / MM);
        let end = self.length() - self.key_inset * MM;
        (end - self.key_length * MM, end, b * MM, t1 * MM)
    }

    pub fn build(&self, _rng: &mut Rng) -> Part {
        let WormSet { module, starts, q, left_hand: left } = self.set;
        let m = module * MM;
        let rp = 0.5 * q * m;
        let (ra, rf) = (rp + m, rp - 1.2 * m);
        let axial = PI * m;
        let lead = starts as f32 * axial;
        let rj = Self::journal_radius(self.set);
        let (y0, y1) = self.thread_span();
        let top = self.length();
        let e = (0.08 * rj).clamp(0.4 * MM, 1.2 * MM);
        let k = 0.15 * m;
        let flank = 1.7;
        let pitch = if left { -lead } else { lead };
        let mut shape = helical(pitch, y0, y1, 16 * starts, 128, false, |phase, y| {
            let u = (phase * starts as f32).fract();
            worm_thread(u, axial, rp, rf, ra, k).min(rf + (y - y0) * flank).min(rf + (y1 - y) * flank)
        });
        let skin = 0.01 * MM;
        let centre = self.centre_holes;
        let mut bottom = if centre { centre_hole(rj, 0.0, -1.0).into_iter().rev().collect() } else { vec![Vec2::new(0.0, 0.0)] };
        bottom.extend(rounded(
            &[Vec2::new(rj, 0.0), Vec2::new(rj, y0), Vec2::new(rf, y0), Vec2::new(rf, y0 + skin), Vec2::new(0.0, y0 + skin)],
            &[Corner::Chamfer(e), Corner::Fillet(0.5 * MM), Corner::Sharp, Corner::Sharp, Corner::Sharp],
            false,
        ));
        shape.append(&keyed_shaft(&dedup(bottom), false, &[]));
        let mut upper = rounded(
            &[Vec2::new(0.0, y1 - skin), Vec2::new(rf, y1 - skin), Vec2::new(rf, y1), Vec2::new(rj, y1), Vec2::new(rj, top)],
            &[Corner::Sharp, Corner::Sharp, Corner::Sharp, Corner::Fillet(0.5 * MM), Corner::Chamfer(e)],
            false,
        );
        if centre {
            upper.extend(centre_hole(rj, top, 1.0));
        } else {
            upper.push(Vec2::new(0.0, top));
        }
        let (k0, k1, width, depth) = self.keyway();
        let keyway = Keyway { radius: rj, y0: k0, y1: k1, width, depth };
        shape.append(&keyed_shaft(&dedup(upper), false, &[keyway]));

        let (material, finish) = self.finish.clone();
        let mut part = Part::new("worm", format!("Worm m{module} z1={starts} q={q:.0} {}, {material}", if left { "LH" } else { "RH" }));
        let slot = part.material(finish);
        part.add(slot, &shape);
        part.hull(hull::cylinder(rj, 0.0, y0));
        part.hull(hull::cylinder(ra, y0, y1));
        part.hull(hull::cylinder(rj, y1, top));
        part.symmetry(Symmetry::none());
        part
    }
}

pub fn worm(rng: &mut Rng) -> Part {
    Worm::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum WormWheelMaterial {
    Bronze,
    BronzeOnCastIron,
    Plastic,
}

#[derive(Clone, Debug)]
pub struct WormWheel {
    pub set: WormSet,
    pub teeth: u32,
    pub material: WormWheelMaterial,
    pub outside_diameter: f32,
    pub face_width: f32,
    pub hub_length: f32,
    pub hub_both_sides: bool,
    pub bore: HubBore,
    pub set_screws: Vec<f32>,
    pub finish: (&'static str, Material),
}

impl WormWheel {
    pub fn sample(rng: &mut Rng) -> Self {
        let set = WormSet::sample(rng);
        let teeth = rng.count(&(20..62)).min((200.0 / set.module) as u32).max(20);
        Self::new(set, teeth, rng)
    }

    pub fn new(set: WormSet, teeth: u32, rng: &mut Rng) -> Self {
        let m = set.module * MM;
        let rp1 = 0.5 * set.q * m;
        let rp2 = 0.5 * teeth as f32 * m;
        let r_e = rp2 + m + rng.range(&(0.4..0.9)) * m;
        let b = 1.4 * (rp1 + m) * rng.range(&(0.85..1.0));
        let large = rp2 > 45.0 * MM;
        let style = rng.below(10);
        let material = if large && style < 6 {
            WormWheelMaterial::BronzeOnCastIron
        } else if !large && style >= 7 {
            WormWheelMaterial::Plastic
        } else {
            WormWheelMaterial::Bronze
        };
        let plastic = material == WormWheelMaterial::Plastic;
        let hub_length = (rng.range(&(0.3..0.8)) * b + 3.0 * MM) / MM;
        let hub_both_sides = rng.chance(0.3);
        let bore = HubBore::sample(rng, hub_radius(set, teeth), if plastic { 0.3 } else { 0.85 });
        let set_screws =
            if set_screws_fit(plastic, hub_length * MM, hub_radius(set, teeth), bore) { sample_set_screws(rng) } else { Vec::new() };
        let finish = if plastic { gear_plastic(rng) } else { ("CuSn12", cast_bronze(rng)) };
        Self {
            set,
            teeth,
            material,
            outside_diameter: 2.0 * r_e / MM,
            face_width: b / MM,
            hub_length,
            hub_both_sides,
            bore,
            set_screws,
            finish,
        }
    }

    fn involute(&self) -> Involute {
        tooth_form(self.set, self.teeth)
    }

    pub fn pitch_diameter(&self) -> f32 {
        self.teeth as f32 * self.set.module * MM
    }

    pub fn outer_diameter(&self) -> f32 {
        self.outside_diameter * MM
    }

    pub fn width(&self) -> f32 {
        self.face_width * MM
    }

    pub fn hub_span(&self) -> (f32, f32) {
        let l = self.hub_length * MM;
        (if self.hub_both_sides { -l } else { 0.0 }, self.width() + l)
    }

    pub fn center_distance(&self) -> f32 {
        self.set.center_distance(self.teeth)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let WormSet { module, starts, q, left_hand: left } = self.set;
        let m = module * MM;
        let teeth = self.teeth;
        let gamma = self.set.lead_angle();
        let rp1 = 0.5 * q * m;
        let tooth = self.involute();
        let rp2 = tooth.pitch_radius();
        let rt = rp1 - m;
        let r_e = 0.5 * self.outside_diameter * MM;
        let b = self.width();
        let c = 0.4 * m;
        let mut rim = line(Vec2::new(r_e - c, 0.0), Vec2::new(r_e + 0.001 * MM, c), 2);
        rim.extend(line(Vec2::new(r_e + 0.001 * MM, c), Vec2::new(r_e + 0.001 * MM, b - c), 9).into_iter().skip(1));
        rim.extend(line(Vec2::new(r_e + 0.001 * MM, b - c), Vec2::new(r_e - c, b), 2).into_iter().skip(1));
        let rf = tooth.inner_radius();
        let large = rp2 > 45.0 * MM;
        let bimetal = large && self.material == WormWheelMaterial::BronzeOnCastIron;
        let plastic = self.material == WormWheelMaterial::Plastic;
        let hub_r = hub_radius(self.set, teeth);
        let rim_inner = if bimetal || large { rf - 2.5 * m - 2.0 * MM } else { rf };
        let web = if large {
            let t = (0.4 * b).max(5.0 * MM);
            (0.5 * (b - t), 0.5 * (b + t))
        } else {
            (0.0, b)
        };
        let bore = self.bore;
        let set_screw = set_screw_for(bore.radius);
        let fits = set_screws_fit(plastic, self.hub_length * MM, hub_r, bore);
        let (h0, h1) = self.hub_span();
        let wheel = Wheel {
            rim,
            teeth: Some(tooth.polar(5)),
            rim_inner,
            web,
            hub: (hub_r, h0, h1),
            bore,
            holes: (bimetal || large)
                .then(|| (if rng.chance(0.5) { rng.count(&(4..7)) } else { 0 }, 0.3 * (rim_inner - hub_r), 0.5 * (rim_inner + hub_r))),
            twist: Some((if left { 1.0 } else { -1.0 } * gamma.tan() / rp2, 0.5 * b)),
            throat: Some((rt, 0.5 * b)),
            edge: 0.6 * MM,
            fillet: if large { 2.0 * MM } else { 0.5 * MM },
            set_screws: if fits { self.set_screws.clone() } else { Vec::new() },
            set_screw: Some(set_screw),
        };
        let (shapes, hulls) = wheel.build();
        let rim_material = self.finish.clone();
        let centre = if bimetal { Some(cast_body(rng)) } else { None };
        let name = match &centre {
            Some((iron, _)) => format!("{} rim on {iron} centre", rim_material.0),
            None => rim_material.0.to_string(),
        };
        let mut part = Part::new(
            "worm_wheel",
            format!("Worm wheel m{module} z2={teeth} for z1={starts} q={q:.0} {}, {}, {name}", if left { "LH" } else { "RH" }, bore.name()),
        );
        let rim_slot = part.material(rim_material.1);
        let centre_slot = centre.map(|(_, material)| part.material(material));
        for (i, s) in shapes.iter().enumerate() {
            part.add(if i > 0 { centre_slot.unwrap_or(rim_slot) } else { rim_slot }, s);
        }
        part.hulls(hulls);
        part.symmetry(wheel.symmetry(teeth));
        part
    }
}

fn tooth_form(set: WormSet, teeth: u32) -> Involute {
    let gamma = set.lead_angle();
    Involute::helical(teeth, set.module * MM * gamma.cos(), gamma)
}

fn hub_radius(set: WormSet, teeth: u32) -> f32 {
    let tooth = tooth_form(set, teeth);
    (0.35 * tooth.pitch_radius()).max(10.0 * MM).min(tooth.inner_radius() - 4.0 * MM)
}

fn set_screws_fit(plastic: bool, hub_len: f32, hub_r: f32, bore: HubBore) -> bool {
    let set_screw = set_screw_for(bore.radius);
    !plastic && hub_len > 1.8 * set_screw.0 && hub_r - bore.radius > set_screw.0
}

pub fn worm_wheel(rng: &mut Rng) -> Part {
    WormWheel::sample(rng).build(rng)
}
