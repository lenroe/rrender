use std::f32::consts::{PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::shafts::{ClampRing, CollarFinish, clamp_screw, clamp_screw_within};
use super::tools::{BandHole, TurnSamples, din6885, keyed_bore, pierced_band};
use super::wheel::{HubBore, SetScrewSeat, corners_to_profile_closed, dedup, set_screw_for, set_screw_seats};
use super::{MM, sintered_steel};
use crate::detail::Detail;
use crate::families::nuts::{CHAMFER_CREASE, HexNut};
use crate::families::screws::{CapScrew, Coating};
use crate::finish::{self, Grain};
use crate::mesh::{Corner, Shape, circle, circle_at, plate, rounded, segments_for};
use crate::{Joint, Part, hull};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Grip {
    SetScrew,
    Clamp,
}

pub fn coupling_bore(d: f32, keyed: bool) -> HubBore {
    let key = (keyed && d >= 6.0).then(|| {
        let (b, _, _, t2) = din6885(d);
        (b * MM, t2 * MM)
    });
    HubBore { radius: 0.5 * d * MM, key }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HubFinish {
    Aluminium,
    Anodized,
    BlackAnodized,
    SinteredSteel,
    CastIron,
    BlackOxide,
}

impl HubFinish {
    pub fn sample_aluminium(rng: &mut Rng) -> Self {
        match rng.below(4) {
            0 | 1 => Self::Aluminium,
            2 => Self::Anodized,
            _ => Self::BlackAnodized,
        }
    }

    pub fn sample_jaw(rng: &mut Rng) -> Self {
        match rng.below(4) {
            0 | 1 => Self::sample_aluminium(rng),
            2 => Self::SinteredSteel,
            _ => Self::CastIron,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Aluminium => "aluminium",
            Self::Anodized => "aluminium, anodized",
            Self::BlackAnodized => "aluminium, black anodized",
            Self::SinteredSteel => "sintered steel",
            Self::CastIron => "EN-GJL-250",
            Self::BlackOxide => "steel, black oxide",
        }
    }

    pub fn material(self, rng: &mut Rng) -> Material {
        match self {
            Self::Aluminium => finish::aluminium(rng, Grain::U),
            Self::Anodized => finish::anodized(rng, None),
            Self::BlackAnodized => {
                let black = Vec3::splat(rng.range(&(0.025..0.05)));
                finish::anodized(rng, Some(black))
            }
            Self::SinteredSteel => sintered_steel(rng),
            Self::CastIron => finish::machined_cast_iron(rng, Grain::U),
            Self::BlackOxide => finish::black_oxide(rng),
        }
    }
}

fn smallest(sizes: &[f32], fits: impl Fn(f32) -> bool) -> Option<f32> {
    sizes.iter().copied().find(|&s| fits(s))
}

#[allow(clippy::too_many_arguments)]
fn hub(
    part: &mut Part,
    slot: usize,
    screw_slot: usize,
    bore: HubBore,
    r: f32,
    len: f32,
    grip: Grip,
    place: Affine3A,
    rng: &mut Rng,
) -> Vec<hull::Hull> {
    let e = (0.04 * r).clamp(0.3 * MM, 1.0 * MM);
    let mut local = Part::new("hub", "");
    let (s, sc) = (local.material(Material::default()), local.material(Material::default()));
    match grip {
        Grip::SetScrew => {
            let profile = dedup(corners_to_profile_closed(&[
                (Vec2::new(bore.radius, 0.0), Corner::Chamfer(e)),
                (Vec2::new(r, 0.0), Corner::Chamfer(e)),
                (Vec2::new(r, len), Corner::Chamfer(e)),
                (Vec2::new(bore.radius, len), Corner::Chamfer(e)),
            ]));
            let samples = TurnSamples::new(Some(&bore.polar()), None, r);
            let (d, p) = set_screw_for(bore.radius);
            let depth = r - bore.radius - 0.3 * d - 0.4 * MM;
            let start = profile.iter().position(|q| (q.x - r).abs() < 1e-7 && q.y > 0.5 * len).unwrap_or(0);
            let open: Vec<Vec2> = (0..profile.len()).map(|k| profile[(start + k) % profile.len()]).collect();
            local.add(s, &samples.turn(&open, false, |_| 0.0));
            let holes: Vec<BandHole> = if depth > 0.6 * d && len > 2.5 * d {
                vec![BandHole::set_screw(0.0, (0.35 * len).max(0.9 * d + e), d, p, depth)]
            } else {
                Vec::new()
            };
            local.add(s, &pierced_band(r, e, len - e, &samples.angles(), &holes));
        }
        Grip::Clamp => {
            let size = clamp_screw_within(2.0 * bore.radius / MM, r - bore.radius);
            let width = (size.socket_head * MM + 3.0 * MM).min(0.6 * len);
            let ring = ClampRing { inner: bore.radius, outer: r, y0: 0.0, width, slits: vec![0.0], screws: vec![0.5 * width], size };
            ring.add_to(&mut local, s, sc, rng);
            let profile = dedup(corners_to_profile_closed(&[
                (Vec2::new(bore.radius, width), Corner::Sharp),
                (Vec2::new(r, width), Corner::Sharp),
                (Vec2::new(r, len), Corner::Chamfer(e)),
                (Vec2::new(bore.radius, len), Corner::Chamfer(e)),
            ]));
            local.add(s, &TurnSamples::new(Some(&keyed_bore(bore.radius, None)), None, r).turn(&profile, true, |_| 0.0));
        }
    }
    for (from, to) in [(s, slot), (sc, screw_slot)] {
        part.pieces[to].mesh_mut().append_transformed(&local.pieces[from].placed(), place);
    }
    hull::ring(bore.radius, r, 0.0, len, 8).into_iter().map(|h| hull::transformed(&h, place)).collect()
}

const JAWS: [(f32, f32, f32, u32); 6] = [
    (30.0, 11.0, 10.0, 3),
    (40.0, 16.0, 12.0, 3),
    (55.0, 25.0, 14.0, 4),
    (65.0, 30.0, 15.0, 4),
    (80.0, 35.0, 18.0, 4),
    (95.0, 40.0, 20.0, 4),
];

fn jaw_outline(at: f32, half: f32, r0: f32, r1: f32) -> Vec<Vec2> {
    let mut pts = Vec::new();
    let mut corners = Vec::new();
    let steps = 6;
    for k in 0..=steps {
        pts.push(Vec2::from_angle(at - half + 2.0 * half * k as f32 / steps as f32) * r1);
        corners.push(if k == 0 || k == steps { Corner::Fillet(0.18 * (r1 - r0)) } else { Corner::Sharp });
    }
    let inner_half = half * 1.15;
    for k in (0..=steps).rev() {
        pts.push(Vec2::from_angle(at - inner_half + 2.0 * inner_half * k as f32 / steps as f32) * r0);
        corners.push(if k == 0 || k == steps { Corner::Fillet(0.12 * (r1 - r0)) } else { Corner::Sharp });
    }
    rounded(&pts, &corners, true)
}

#[allow(clippy::too_many_arguments)]
fn jaw_hub(
    part: &mut Part,
    slot: usize,
    screw_slot: usize,
    size: (f32, f32, f32, u32),
    bore: HubBore,
    grip: Grip,
    phase: f32,
    place: Affine3A,
    rng: &mut Rng,
) -> (f32, Vec<hull::Hull>) {
    let (d, l1, h, n) = size;
    let (r, len, jh) = (0.5 * d * MM, l1 * MM, h * MM);
    let mut hulls = hub(part, slot, screw_slot, bore, r, len, grip, place, rng);
    let r0 = (0.5 * r).max(bore.radius + 1.5 * MM);
    let half = 0.29 * PI / n as f32;
    for k in 0..n {
        let at = phase + TAU * k as f32 / n as f32;
        let jaw = plate(&jaw_outline(at, half, r0, r - 0.2 * MM), &[], len - 0.02 * MM, len + jh, 0.18 * jh);
        part.add(slot, &jaw.transformed(place));
        let pts: Vec<Vec3> =
            jaw_outline(at, half, r0, r).iter().flat_map(|p| [Vec3::new(p.x, len, -p.y), Vec3::new(p.x, len + jh, -p.y)]).collect();
        hulls.push(hull::transformed(&pts, place));
    }
    (len + jh, hulls)
}

pub const JAW_SIZES: [f32; 6] = [30.0, 40.0, 55.0, 65.0, 80.0, 95.0];

fn jaw_row(size: f32) -> (f32, f32, f32, u32) {
    JAWS.iter().copied().find(|r| r.0 >= size - 1e-3).unwrap_or(JAWS[JAWS.len() - 1])
}

fn jaw_max_bore(size: f32) -> f32 {
    0.45 * size
}

#[derive(Clone, Copy, Debug)]
pub struct JawHub {
    pub size: f32,
    pub grip: Grip,
    pub bore: HubBore,
    pub finish: HubFinish,
}

impl JawHub {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = JAWS[rng.below(JAWS.len())].0;
        let r = 0.5 * size * MM;
        let grip = if rng.chance(0.35) { Grip::Clamp } else { Grip::SetScrew };
        let bore = HubBore::sample(rng, 0.75 * r, if grip == Grip::Clamp { 0.0 } else { 0.7 });
        Self { size, grip, bore, finish: HubFinish::sample_jaw(rng) }
    }

    pub fn lengths(&self) -> (f32, f32) {
        let (_, l1, h, _) = jaw_row(self.size);
        (l1 * MM, h * MM)
    }

    pub fn length(&self) -> f32 {
        let (l, h) = self.lengths();
        l + h
    }

    pub fn set_screw_seat(&self) -> Option<SetScrewSeat> {
        let (r, len) = (0.5 * jaw_row(self.size).0 * MM, self.lengths().0);
        let (d, _) = set_screw_for(self.bore.radius);
        let e = (0.04 * r).clamp(0.3 * MM, 1.0 * MM);
        if self.grip != Grip::SetScrew || len <= 2.5 * d || r - self.bore.radius - 0.3 * d - 0.4 * MM <= 0.6 * d {
            return None;
        }
        set_screw_seats(&[0.0], r, self.bore.radius, (0.35 * len).max(0.9 * d + e)).first().copied()
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let row = jaw_row(self.size);
        let clamp = if self.grip == Grip::Clamp { ", clamp" } else { "" };
        let mut part =
            Part::new("jaw_coupling_hub", format!("Jaw coupling hub Ø{:.0}, {}{clamp}, {}", row.0, self.bore.name(), self.finish.name()));
        let slot = part.material(self.finish.material(rng));
        let screw_slot = part.material(finish::black_oxide(rng));
        let (_, hulls) = jaw_hub(&mut part, slot, screw_slot, row, self.bore, self.grip, 0.0, Affine3A::IDENTITY, rng);
        part.hulls(hulls);
        part.symmetry(Symmetry::none());
        part
    }
}

pub fn jaw_coupling_hub(rng: &mut Rng) -> Part {
    JawHub::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SpiderGrade {
    Pu92A,
    Pu98A,
    Pu64D,
    Pu80A,
    Nbr,
    Hytrel,
}

impl SpiderGrade {
    pub fn sample(rng: &mut Rng) -> Self {
        match rng.below(9) {
            0..=2 => Self::Pu92A,
            3 | 4 => Self::Pu98A,
            5 => Self::Pu64D,
            6 => Self::Pu80A,
            7 => Self::Nbr,
            _ => Self::Hytrel,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Pu92A => "PU 92 Sh A",
            Self::Pu98A => "PU 98 Sh A",
            Self::Pu64D => "PU 64 Sh D",
            Self::Pu80A => "PU 80 Sh A",
            Self::Nbr => "NBR",
            Self::Hytrel => "TPC",
        }
    }

    pub fn material(self, rng: &mut Rng) -> Material {
        let (color, roughness) = match self {
            Self::Pu92A => (Vec3::new(0.75, 0.55, 0.05), 0.4),
            Self::Pu98A => (Vec3::new(0.5, 0.05, 0.04), 0.4),
            Self::Pu64D => (Vec3::new(0.08, 0.3, 0.1), 0.35),
            Self::Pu80A => (Vec3::new(0.05, 0.15, 0.45), 0.45),
            Self::Nbr => (Vec3::splat(0.025), 0.7),
            Self::Hytrel => (Vec3::new(0.7, 0.3, 0.06), 0.35),
        };
        Material::plastic(color, rng.range(&(roughness - 0.05..roughness + 0.1))).sheen(Vec3::splat(0.04), 0.5)
    }
}

fn spider_outline(legs: u32, r1: f32, core: f32) -> Vec<Vec2> {
    let mut pts = Vec::new();
    let mut corners = Vec::new();
    let pitch = TAU / legs as f32;
    let leg_half = 0.5 * 0.42 * pitch;
    for k in 0..legs {
        let a = pitch * k as f32;
        for (angle, r, corner) in [
            (a - leg_half * 1.1, core, Corner::Fillet(0.25 * (r1 - core))),
            (a - leg_half, r1, Corner::Fillet(0.35 * leg_half * r1)),
            (a + leg_half, r1, Corner::Fillet(0.35 * leg_half * r1)),
            (a + leg_half * 1.1, core, Corner::Fillet(0.25 * (r1 - core))),
        ] {
            pts.push(Vec2::from_angle(angle) * r);
            corners.push(corner);
        }
    }
    rounded(&pts, &corners, true)
}

const SPIDER_CORE: f32 = 0.48;
const SPIDER_BORE: f32 = 0.36;

fn spider_thickness(size: (f32, f32, f32, u32)) -> f32 {
    size.2 * MM * 0.92
}

fn spider(size: (f32, f32, f32, u32), y0: f32, t: f32) -> Shape {
    let (d, _, _, n) = size;
    let r = 0.5 * d * MM;
    let (core, bore) = (SPIDER_CORE * r, SPIDER_BORE * r);
    let outline = spider_outline(2 * n, r - 0.6 * MM, core);
    let chamfer = (0.12 * t).min(0.4 * (core - bore));
    plate(&outline, &[circle(bore, segments_for(bore))], y0, y0 + t, chamfer)
}

#[derive(Clone, Copy, Debug)]
pub struct JawSpider {
    pub size: f32,
    pub grade: SpiderGrade,
}

impl JawSpider {
    pub fn sample(rng: &mut Rng) -> Self {
        Self { size: JAWS[rng.below(JAWS.len())].0, grade: SpiderGrade::sample(rng) }
    }

    pub fn thickness(&self) -> f32 {
        spider_thickness(jaw_row(self.size))
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let size = jaw_row(self.size);
        let t = spider_thickness(size);
        let mut part =
            Part::new("jaw_coupling_spider", format!("Jaw coupling spider Ø{:.0}, {} legs, {}", size.0, 2 * size.3, self.grade.name()));
        let slot = part.material(self.grade.material(rng));
        part.add(slot, &spider(size, 0.0, t));
        let r = 0.5 * size.0 * MM;
        part.hulls(hull::ring(SPIDER_BORE * r, r, 0.0, t, 2 * size.3));
        part.symmetry(Symmetry::dihedral(Vec3::Y, 2 * size.3, Vec3::X).transformed(Affine3A::from_translation(Vec3::new(
            0.0,
            0.5 * t,
            0.0,
        ))));
        part
    }
}

pub fn jaw_coupling_spider(rng: &mut Rng) -> Part {
    JawSpider::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug)]
pub struct JawCoupling {
    pub size: f32,
    pub grip: Grip,
    pub bores: [HubBore; 2],
    pub finish: HubFinish,
    pub spider: SpiderGrade,
}

impl JawCoupling {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = JAWS[rng.below(JAWS.len())].0;
        let r = 0.5 * size * MM;
        let grip = if rng.chance(0.35) { Grip::Clamp } else { Grip::SetScrew };
        let keyed = if grip == Grip::Clamp { 0.0 } else { 0.7 };
        let bores = [HubBore::sample(rng, 0.75 * r, keyed), HubBore::sample(rng, 0.75 * r, keyed)];
        Self { size, grip, bores, finish: HubFinish::sample_jaw(rng), spider: SpiderGrade::sample(rng) }
    }

    pub fn size_for(d1: f32, d2: f32) -> Option<f32> {
        smallest(&JAW_SIZES, |s| d1.max(d2) <= jaw_max_bore(s))
    }

    pub fn with_bores(d1: f32, d2: f32, rng: &mut Rng) -> Option<Self> {
        let size = Self::size_for(d1, d2)?;
        let grip = if rng.chance(0.35) { Grip::Clamp } else { Grip::SetScrew };
        let keyed = grip == Grip::SetScrew;
        let bores = [coupling_bore(d1, keyed && rng.chance(0.7)), coupling_bore(d2, keyed && rng.chance(0.7))];
        Some(Self { size, grip, bores, finish: HubFinish::sample_jaw(rng), spider: SpiderGrade::sample(rng) })
    }

    pub fn hub(&self, i: usize) -> JawHub {
        JawHub { size: self.size, grip: self.grip, bore: self.bores[i.min(1)], finish: self.finish }
    }

    pub fn spider_spec(&self) -> JawSpider {
        JawSpider { size: self.size, grade: self.spider }
    }

    pub fn length(&self) -> f32 {
        let (l, h) = self.hub(0).lengths();
        2.0 * l + 1.25 * h
    }

    pub fn insertion(&self) -> f32 {
        self.hub(0).lengths().0
    }

    pub fn set_screw_seats(&self) -> [Option<SetScrewSeat>; 2] {
        let (l, h) = self.hub(0).lengths();
        let other = Affine3A::from_translation(Vec3::new(0.0, 2.0 * l + 1.25 * h, 0.0)) * Affine3A::from_rotation_x(PI);
        let top = self.hub(1).set_screw_seat().map(|s| SetScrewSeat { frame: other * s.frame, ..s });
        [self.hub(0).set_screw_seat(), top]
    }

    pub fn outer_diameter(&self) -> f32 {
        jaw_row(self.size).0 * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let size = jaw_row(self.size);
        let grip = self.grip;
        let [a, b] = self.bores;
        let mut part = Part::new(
            "jaw_coupling",
            format!("Jaw coupling Ø{:.0}, {} / {}, {}, spider {}", size.0, a.name(), b.name(), self.finish.name(), self.spider.name()),
        );
        let slot = part.material(self.finish.material(rng));
        let screw_slot = part.material(finish::black_oxide(rng));
        let elastomer = part.material(self.spider.material(rng));
        let n = size.3;
        let (len, hulls) = jaw_hub(&mut part, slot, screw_slot, size, a, grip, 0.0, Affine3A::IDENTITY, rng);
        let jh = size.2 * MM;
        let gap = 0.25 * jh;
        let room = jh + gap;
        let t = spider_thickness(size).min(room - 0.6 * MM);
        let spider_y = len - jh + 0.5 * (room - t);
        let leg_phase = Affine3A::from_rotation_y(0.5 * PI / n as f32);
        part.add(elastomer, &spider(size, spider_y, t).transformed(leg_phase));
        let total = 2.0 * len + gap - jh;
        let other = Affine3A::from_translation(Vec3::new(0.0, total, 0.0)) * Affine3A::from_rotation_x(PI);
        part.hulls(hulls);
        let slide = Joint::prismatic("slide", 0, 0, Vec3::Y, 0.0..0.8 * jh).spread(0.5).held();
        let hub_b = part.joint("hub_b", slide);
        let (slot_b, screw_b) = (
            part.material_on(hub_b, part.pieces[slot].material.clone()),
            part.material_on(hub_b, part.pieces[screw_slot].material.clone()),
        );
        let (_, more) = jaw_hub(&mut part, slot_b, screw_b, size, b, grip, PI / n as f32, other, rng);
        for h in more {
            part.hull_on(hub_b, h);
        }
        part.symmetry(Symmetry::none());
        part
    }
}

pub fn jaw_coupling(rng: &mut Rng) -> Part {
    JawCoupling::sample(rng).build(rng)
}

pub const BELLOWS_SIZES: [f32; 9] = [15.0, 20.0, 25.0, 32.0, 40.0, 49.0, 56.0, 66.0, 82.0];

#[derive(Clone, Copy, Debug)]
pub struct BellowsCoupling {
    pub size: f32,
    pub bores: [f32; 2],
    pub convolutions: u32,
    pub finish: HubFinish,
}

impl BellowsCoupling {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = *rng.choose(&BELLOWS_SIZES);
        let convolutions = rng.count(&(4..9));
        let bore = |rng: &mut Rng| (size * rng.range(&(0.35..0.6))).round();
        let bores = [bore(rng), bore(rng)];
        Self { size, bores, convolutions, finish: HubFinish::sample_aluminium(rng) }
    }

    pub fn with_bores(d1: f32, d2: f32, rng: &mut Rng) -> Option<Self> {
        let size = smallest(&BELLOWS_SIZES, |s| d1.max(d2) <= 0.55 * s)?;
        Some(Self { size, bores: [d1, d2], convolutions: rng.count(&(4..9)), finish: HubFinish::sample_aluminium(rng) })
    }

    pub fn insertion(&self) -> f32 {
        (0.42 * self.size * MM).max(9.0 * MM)
    }

    fn pitch(&self) -> f32 {
        (0.075 * self.size * MM).max(1.8 * MM)
    }

    pub fn length(&self) -> f32 {
        2.0 * self.insertion() + self.convolutions as f32 * self.pitch() + 0.4 * self.pitch()
    }

    pub fn outer_diameter(&self) -> f32 {
        self.size * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let d = self.size * MM;
        let r = 0.5 * d;
        let hub_len = self.insertion();
        let conv = self.convolutions;
        let pitch = self.pitch();
        let (peak, valley) = (0.98 * r, 0.76 * r);
        let total = self.length();
        let [a, b] = self.bores.map(|d| coupling_bore(d, false));
        let mut part = Part::new(
            "bellows_coupling",
            format!("Bellows coupling Ø{:.0}, {} / {}, {} hubs, stainless bellows", d / MM, a.name(), b.name(), self.finish.name()),
        );
        let slot = part.material(self.finish.material(rng));
        let screw_slot = part.material(finish::black_oxide(rng));
        let steel = part.material(finish::stainless(rng, Grain::U));
        let mut hulls = hub(&mut part, slot, screw_slot, a, r, hub_len, Grip::Clamp, Affine3A::IDENTITY, rng);
        hulls.extend(hub(
            &mut part,
            slot,
            screw_slot,
            b,
            r,
            hub_len,
            Grip::Clamp,
            Affine3A::from_translation(Vec3::new(0.0, total, 0.0)) * Affine3A::from_rotation_x(PI),
            rng,
        ));
        let wall = (0.012 * d).max(0.15 * MM);
        let y0 = hub_len - 0.3 * pitch;
        let mut outside = vec![Vec2::new(valley, y0)];
        let steps = 10 * conv;
        for k in 0..=steps {
            let t = k as f32 / steps as f32;
            let y = hub_len + 0.2 * pitch + t * conv as f32 * pitch;
            let s = (TAU * t * conv as f32).cos();
            outside.push(Vec2::new(valley + (peak - valley) * (0.5 - 0.5 * s), y));
        }
        outside.push(Vec2::new(valley, total - y0));
        let mut section = outside.clone();
        section.extend(outside.iter().rev().map(|p| Vec2::new(p.x - wall - 0.6 * (p.x - valley), p.y)));
        let section = dedup(section);
        part.add(steel, &crate::mesh::revolve_closed(&section, segments_for(r)));
        part.hulls(hulls);
        part.hulls(hull::ring(valley - wall, peak, hub_len, total - hub_len, 8));
        part.symmetry(Symmetry::none());
        part
    }
}

pub fn bellows_coupling(rng: &mut Rng) -> Part {
    BellowsCoupling::sample(rng).build(rng)
}

fn lobed(core: f32, at: f32, lobe: f32, angles: &[f32]) -> Vec<Vec2> {
    let n = 240;
    (0..n)
        .map(|k| {
            let theta = TAU * k as f32 / n as f32;
            let mut r = core;
            for &phi in angles {
                let d = (theta - phi + PI).rem_euclid(TAU) - PI;
                let side = at * d.sin();
                if side.abs() < lobe && d.abs() < 0.5 * PI {
                    r = r.max(at * d.cos() + (lobe * lobe - side * side).sqrt());
                }
            }
            Vec2::from_angle(theta) * r
        })
        .collect()
}

pub const DISC_SIZES: [f32; 7] = [25.0, 34.0, 39.0, 44.0, 56.0, 68.0, 82.0];

#[derive(Clone, Copy, Debug)]
pub struct DiscCoupling {
    pub size: f32,
    pub bolts: u32,
    pub grip: Grip,
    pub bores: [HubBore; 2],
    pub finish: HubFinish,
}

impl DiscCoupling {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = *rng.choose(&DISC_SIZES);
        let bolts = if rng.chance(0.6) { 4u32 } else { 6 };
        let grip = if rng.chance(0.6) { Grip::Clamp } else { Grip::SetScrew };
        let keyed = if grip == Grip::Clamp { 0.0 } else { 0.6 };
        let hub_r = Self::hub_radius_of(size);
        let bores = [HubBore::sample(rng, 0.75 * hub_r, keyed), HubBore::sample(rng, 0.75 * hub_r, keyed)];
        Self { size, bolts, grip, bores, finish: Self::sample_finish(rng) }
    }

    fn sample_finish(rng: &mut Rng) -> HubFinish {
        if rng.chance(0.6) { HubFinish::sample_aluminium(rng) } else { HubFinish::BlackOxide }
    }

    pub fn with_bores(d1: f32, d2: f32, rng: &mut Rng) -> Option<Self> {
        let size = smallest(&DISC_SIZES, |s| d1.max(d2) <= Self::max_bore(s))?;
        let bolts = if rng.chance(0.6) { 4u32 } else { 6 };
        let grip = if rng.chance(0.6) { Grip::Clamp } else { Grip::SetScrew };
        let keyed = grip == Grip::SetScrew;
        let bores = [coupling_bore(d1, keyed && rng.chance(0.6)), coupling_bore(d2, keyed && rng.chance(0.6))];
        Some(Self { size, bolts, grip, bores, finish: Self::sample_finish(rng) })
    }

    pub fn max_bore(size: f32) -> f32 {
        0.9 * Self::hub_radius_of(size) / MM
    }

    fn screw(size: f32) -> &'static crate::metric::Metric {
        crate::metric::size(if size < 40.0 {
            3.0
        } else if size < 60.0 {
            4.0
        } else {
            5.0
        })
        .unwrap_or(&crate::metric::SIZES[2])
    }

    fn hub_radius_of(size: f32) -> f32 {
        let r = 0.5 * size * MM;
        let screw = Self::screw(size);
        let at = r - 0.5 * screw.socket_head * MM - 1.0 * MM;
        (0.62 * r).min(at - 0.5 * screw.socket_head * MM - 0.5 * MM).max(0.4 * r)
    }

    pub fn insertion(&self) -> f32 {
        (0.45 * self.size * MM).max(10.0 * MM)
    }

    fn stack(&self) -> (f32, f32, f32) {
        let d = self.size * MM;
        ((0.12 * d).max(4.0 * MM), (0.03 * d).max(1.5 * MM), (0.025 * d).max(1.0 * MM))
    }

    pub fn length(&self) -> f32 {
        let (flange_t, gap, pack) = self.stack();
        2.0 * (self.insertion() + flange_t + gap) + pack
    }

    pub fn outer_diameter(&self) -> f32 {
        self.size * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let d = self.size * MM;
        let r = 0.5 * d;
        let bolts = self.bolts;
        let screw = Self::screw(self.size);
        let at = r - 0.5 * screw.socket_head * MM - 1.0 * MM;
        let hub_r = Self::hub_radius_of(self.size);
        let hub_len = self.insertion();
        let grip = self.grip;
        let [a, b] = self.bores;
        let (flange_t, gap, pack) = self.stack();
        let lobe = 0.5 * screw.socket_head * MM + 1.2 * MM;
        let mut part = Part::new(
            "disc_coupling",
            format!("Disc coupling Ø{:.0}, {bolts} bolts, {} / {}, {}", d / MM, a.name(), b.name(), self.finish.name()),
        );
        let slot = part.material(self.finish.material(rng));
        let screw_slot = part.material(finish::black_oxide(rng));
        let discs = part.material(finish::stainless(rng, Grain::None));
        let nut_slot = part.material(finish::zinc_plated(rng));
        let angle = |k: u32| TAU * k as f32 / bolts as f32;
        let y_a = hub_len;
        let y_pack = y_a + flange_t + gap;
        let y_b = y_pack + pack + gap;
        let total = y_b + flange_t + hub_len;
        let mut hulls = hub(&mut part, slot, screw_slot, a, hub_r, hub_len + 0.02 * MM, grip, Affine3A::IDENTITY, rng);
        hulls.extend(hub(
            &mut part,
            slot,
            screw_slot,
            b,
            hub_r,
            hub_len + 0.02 * MM,
            grip,
            Affine3A::from_translation(Vec3::new(0.0, total, 0.0)) * Affine3A::from_rotation_x(PI),
            rng,
        ));
        for (y0, own) in [(y_a, 0u32), (y_b, 1)] {
            let mine: Vec<f32> = (0..bolts).filter(|k| k % 2 == own).map(angle).collect();
            let outline = lobed(hub_r + 1.0 * MM, at, lobe, &mine);
            let holes: Vec<Vec<Vec2>> = mine.iter().map(|&phi| circle_at(Vec2::from_angle(phi) * at, 0.55 * screw.d * MM, 20)).collect();
            part.add(slot, &plate(&outline, &holes, y0, y0 + flange_t, 0.5 * MM));
            hulls.extend(super::tools::plate_hulls(&outline, y0, y0 + flange_t));
        }
        let all: Vec<f32> = (0..bolts).map(angle).collect();
        let pack_outline = lobed(at * (PI / bolts as f32).cos() * 0.92, at, lobe, &all);
        let pack_holes: Vec<Vec<Vec2>> = all.iter().map(|&phi| circle_at(Vec2::from_angle(phi) * at, 0.55 * screw.d * MM, 20)).collect();
        part.add(
            discs,
            &plate(
                &pack_outline,
                &[circle(0.55 * hub_r, 48)].into_iter().chain(pack_holes).collect::<Vec<_>>(),
                y_pack,
                y_pack + pack,
                0.1 * MM,
            ),
        );
        let nut_h = screw.nut * MM;
        let len = flange_t + gap + pack + nut_h + 1.0 * MM;
        let bolt = CapScrew::black(screw, len / MM).shape(Detail::Hidden, rng);
        let nut =
            HexNut { size: screw, pitch: screw.pitch, din: false, washer_face: false, coating: Coating::Zinc }.shape(Detail::Hidden, rng);
        for k in 0..bolts {
            let phi = angle(k);
            let p = Vec3::new(at * phi.cos(), 0.0, -at * phi.sin());
            let (head_y, turn) = if k % 2 == 0 { (y_a, Affine3A::from_rotation_x(PI)) } else { (y_b + flange_t, Affine3A::IDENTITY) };
            part.add(screw_slot, &bolt.clone().transformed(Affine3A::from_translation(p + Vec3::Y * head_y) * turn));
            let nut_y = if k % 2 == 0 { y_pack + pack } else { y_pack - nut_h };
            part.add_creased(nut_slot, &nut.clone().transformed(Affine3A::from_translation(p + Vec3::Y * nut_y)), CHAMFER_CREASE);
        }
        let head = screw.socket_height * MM;
        hulls.extend(super::tools::plate_hulls(&pack_outline, y_a - head, y_b + flange_t + head));
        part.hulls(hulls);
        part.symmetry(Symmetry::none());
        part
    }
}

pub fn disc_coupling(rng: &mut Rng) -> Part {
    DiscCoupling::sample(rng).build(rng)
}

pub const OLDHAM_SIZES: [f32; 7] = [16.0, 20.0, 25.0, 32.0, 40.0, 50.0, 63.0];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OldhamDisc {
    PomBlack,
    PomNatural,
    Pa,
    Peek,
}

impl OldhamDisc {
    pub fn sample(rng: &mut Rng) -> Self {
        *rng.choose(&[Self::PomBlack, Self::PomNatural, Self::Pa, Self::Peek])
    }

    fn name_color(self) -> (&'static str, Vec3) {
        match self {
            Self::PomBlack => ("POM", Vec3::splat(0.025)),
            Self::PomNatural => ("POM", Vec3::new(0.82, 0.82, 0.78)),
            Self::Pa => ("PA", Vec3::new(0.76, 0.72, 0.6)),
            Self::Peek => ("PEEK", Vec3::new(0.55, 0.45, 0.3)),
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct OldhamCoupling {
    pub size: f32,
    pub grip: Grip,
    pub bores: [HubBore; 2],
    pub finish: HubFinish,
    pub disc: OldhamDisc,
}

impl OldhamCoupling {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = *rng.choose(&OLDHAM_SIZES);
        let r = 0.5 * size * MM;
        let grip = if rng.chance(0.5) { Grip::Clamp } else { Grip::SetScrew };
        let keyed = if grip == Grip::Clamp { 0.0 } else { 0.4 };
        let bores = [HubBore::sample(rng, 0.7 * r, keyed), HubBore::sample(rng, 0.7 * r, keyed)];
        Self { size, grip, bores, finish: HubFinish::sample_aluminium(rng), disc: OldhamDisc::sample(rng) }
    }

    pub fn with_bores(d1: f32, d2: f32, rng: &mut Rng) -> Option<Self> {
        let size = smallest(&OLDHAM_SIZES, |s| d1.max(d2) <= 0.43 * s)?;
        let grip = if rng.chance(0.5) { Grip::Clamp } else { Grip::SetScrew };
        let keyed = grip == Grip::SetScrew;
        let bores = [coupling_bore(d1, keyed && rng.chance(0.4)), coupling_bore(d2, keyed && rng.chance(0.4))];
        Some(Self { size, grip, bores, finish: HubFinish::sample_aluminium(rng), disc: OldhamDisc::sample(rng) })
    }

    pub fn insertion(&self) -> f32 {
        (0.5 * self.size * MM).max(10.0 * MM)
    }

    fn disc_thickness(&self) -> f32 {
        (0.32 * self.size * MM).max(6.0 * MM)
    }

    pub fn length(&self) -> f32 {
        2.0 * self.insertion() + self.disc_thickness() + 2.0 * 0.3 * MM
    }

    pub fn outer_diameter(&self) -> f32 {
        self.size * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let d = self.size * MM;
        let r = 0.5 * d;
        let hub_len = self.insertion();
        let grip = self.grip;
        let [a, b] = self.bores;
        let disc_t = self.disc_thickness();
        let tongue = (0.28 * d, 0.3 * disc_t);
        let (disc_name, disc_color) = self.disc.name_color();
        let mut part = Part::new(
            "oldham_coupling",
            format!("Oldham coupling Ø{:.0}, {} / {}, {}, {disc_name} disc", d / MM, a.name(), b.name(), self.finish.name()),
        );
        let slot = part.material(self.finish.material(rng));
        let screw_slot = part.material(finish::black_oxide(rng));
        let disc_material = finish::molded(rng, disc_color);
        let hulls = hub(&mut part, slot, screw_slot, a, r, hub_len, grip, Affine3A::IDENTITY, rng);
        part.hulls(hulls);
        let total = self.length();
        let shift = 0.08 * d;
        let disc_link = part.joint("disc", Joint::prismatic("disc_slide", 0, 0, Vec3::X, -shift..shift));
        let disc = part.material_on(disc_link, disc_material);
        let hub_b = part.joint("hub_b", Joint::prismatic("hub_slide", disc_link, 0, Vec3::Z, -shift..shift));
        let (slot_b, screw_b) = (
            part.material_on(hub_b, part.pieces[slot].material.clone()),
            part.material_on(hub_b, part.pieces[screw_slot].material.clone()),
        );
        let hulls_b = hub(
            &mut part,
            slot_b,
            screw_b,
            b,
            r,
            hub_len,
            grip,
            Affine3A::from_translation(Vec3::new(0.0, total, 0.0)) * Affine3A::from_rotation_x(PI),
            rng,
        );
        for h in hulls_b {
            part.hull_on(hub_b, h);
        }
        let (tw, th) = tongue;
        let half_chord = (r * r - 0.25 * tw * tw).sqrt() - 0.3 * MM;
        let bar = |turn: f32, y0: f32, y1: f32| {
            let outline = [
                Vec2::new(-half_chord, -0.5 * tw),
                Vec2::new(half_chord, -0.5 * tw),
                Vec2::new(half_chord, 0.5 * tw),
                Vec2::new(-half_chord, 0.5 * tw),
            ];
            plate(&outline, &[], y0, y1, 0.3 * MM).transformed(Affine3A::from_rotation_y(turn))
        };
        part.add(slot, &bar(0.0, hub_len - 0.02 * MM, hub_len + 0.3 * MM + th));
        part.add(slot_b, &bar(0.5 * PI, total - hub_len - 0.3 * MM - th, total - hub_len + 0.02 * MM));
        let (d0, d1) = (hub_len + 0.3 * MM, hub_len + 0.3 * MM + disc_t);
        let n = segments_for(r);
        let rd = r - 0.2 * MM;
        part.add(disc, &plate(&circle(rd, n), &[], d0 + th + 0.1 * MM, d1 - th - 0.1 * MM, 0.0));
        let slot_half = 0.5 * tw + 0.1 * MM;
        for (turn, y0, y1) in [(0.0, d0, d0 + th + 0.12 * MM), (0.5 * PI, d1 - th - 0.12 * MM, d1)] {
            for side in [1.0f32, -1.0] {
                let a = (slot_half / rd).asin();
                let mut seg = Vec::new();
                let steps = 24;
                for k in 0..=steps {
                    let t = a + (PI - 2.0 * a) * k as f32 / steps as f32;
                    seg.push(Vec2::new(rd * t.cos(), side * rd * t.sin()));
                }
                let land = plate(&seg, &[], y0, y1, 0.0).transformed(Affine3A::from_rotation_y(turn));
                part.add(disc, &land);
            }
        }
        for h in hull::ring(0.3 * r, r, d0, d1, 8) {
            part.hull_on(disc_link, h);
        }
        part.symmetry(Symmetry::none());
        part
    }
}

pub fn oldham_coupling(rng: &mut Rng) -> Part {
    OldhamCoupling::sample(rng).build(rng)
}

pub const RIGID_BORES: [f32; 11] = [6.0, 8.0, 10.0, 12.0, 14.0, 16.0, 20.0, 25.0, 30.0, 35.0, 40.0];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RigidStyle {
    Sleeve { keyed: bool },
    OnePiece,
    TwoPiece,
}

#[derive(Clone, Copy, Debug)]
pub struct RigidCoupling {
    pub bores: [f32; 2],
    pub style: RigidStyle,
    pub length: f32,
    pub finish: CollarFinish,
}

impl RigidCoupling {
    pub fn sample(rng: &mut Rng) -> Self {
        let bore = *rng.choose(&RIGID_BORES);
        let style = match rng.below(3) {
            0 => RigidStyle::Sleeve { keyed: bore >= 8.0 && rng.chance(0.5) },
            1 => RigidStyle::OnePiece,
            _ => RigidStyle::TwoPiece,
        };
        Self::with_style([bore, bore], style, rng)
    }

    pub fn with_bores(d1: f32, d2: f32, rng: &mut Rng) -> Option<Self> {
        if !(3.0..=50.0).contains(&d1) || !(3.0..=50.0).contains(&d2) {
            return None;
        }
        let style = match rng.below(3) {
            0 => RigidStyle::Sleeve { keyed: d1 == d2 && d1 >= 8.0 && rng.chance(0.5) },
            1 => RigidStyle::OnePiece,
            _ => RigidStyle::TwoPiece,
        };
        Some(Self::with_style([d1, d2], style, rng))
    }

    fn with_style(bores: [f32; 2], style: RigidStyle, rng: &mut Rng) -> Self {
        let finish = match rng.below(4) {
            0 => CollarFinish::Aluminium,
            1 => CollarFinish::BlackOxide,
            2 => CollarFinish::Stainless,
            _ => CollarFinish::ZincPlated,
        };
        let mut c = Self { bores, style, length: 0.0, finish };
        let (r1, w) = (c.outer_radius(), c.clamp_width());
        c.length = match style {
            RigidStyle::OnePiece => (2.0 * w + rng.range(&(0.3..1.0)) * r1) / MM,
            _ => c.min_length(),
        };
        c
    }

    fn bore_max(&self) -> f32 {
        self.bores[0].max(self.bores[1])
    }

    fn outer_radius(&self) -> f32 {
        let r0 = 0.5 * self.bore_max() * MM;
        let cb_r = 0.5 * clamp_screw(self.bore_max()).socket_head * MM + 0.4 * MM;
        (r0 * 1.8 + 3.0 * MM).max(r0 + 2.0 * cb_r + 2.5 * MM)
    }

    fn clamp_width(&self) -> f32 {
        clamp_screw(self.bore_max()).socket_head * MM + 3.8 * MM
    }

    pub fn min_length(&self) -> f32 {
        match self.style {
            RigidStyle::Sleeve { .. } => (2.0 * self.bore_max()).max(20.0) + 2.0 * self.outer_radius() / MM,
            RigidStyle::OnePiece => 2.0 * self.clamp_width() / MM,
            RigidStyle::TwoPiece => 4.0 * self.clamp_width() / MM,
        }
    }

    pub fn insertion(&self) -> f32 {
        0.5 * self.length * MM
    }

    pub fn outer_diameter(&self) -> f32 {
        2.0 * self.outer_radius()
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let [da, db] = self.bores;
        let (r0a, r0b) = (0.5 * da * MM, 0.5 * db * MM);
        let r_small = r0a.min(r0b);
        let size = clamp_screw(self.bore_max());
        let r1 = self.outer_radius();
        let length = self.length.max(self.min_length()) * MM;
        let mid = 0.5 * length;
        let kind = match self.style {
            RigidStyle::Sleeve { .. } => "sleeve coupling with set screws",
            RigidStyle::OnePiece => "one-piece clamp coupling",
            RigidStyle::TwoPiece => "two-piece clamp coupling",
        };
        let bores = if da == db { format!("Ø{da:.0}") } else { format!("Ø{da:.0}/{db:.0}") };
        let mut part = Part::new("rigid_coupling", format!("Rigid {kind} {bores}, {}", self.finish.name()));
        let slot = part.material(self.finish.material(rng));
        let screw_slot = part.material(finish::black_oxide(rng));
        let bore_wall = |y1: f32, corner: Corner| -> Vec<(Vec2, Corner)> {
            let mut wall = vec![(Vec2::new(r1, y1), corner), (Vec2::new(r0b, y1), corner)];
            if da != db {
                wall.extend([(Vec2::new(r0b, mid), Corner::Sharp), (Vec2::new(r0a, mid), Corner::Sharp)]);
            }
            wall
        };
        match self.style {
            RigidStyle::Sleeve { keyed } => {
                let bore = HubBore {
                    radius: r_small,
                    key: (keyed && da == db && da >= 8.0).then(|| {
                        let (b, _, _, t2) = din6885(da);
                        (b * MM, t2 * MM)
                    }),
                };
                let e = 0.5 * MM;
                let mut corners = vec![(Vec2::new(r0a, 0.0), Corner::Chamfer(e)), (Vec2::new(r1, 0.0), Corner::Chamfer(e))];
                corners.extend(bore_wall(length, Corner::Chamfer(e)));
                let profile = dedup(corners_to_profile_closed(&corners));
                let samples = TurnSamples::new(Some(&bore.polar()), None, r1);
                let start = profile.iter().position(|q| (q.x - r1).abs() < 1e-7 && q.y > 0.5 * length).unwrap_or(0);
                let open: Vec<Vec2> = (0..profile.len()).map(|k| profile[(start + k) % profile.len()]).collect();
                part.add(slot, &samples.turn(&open, false, |_| 0.0));
                let mut holes = Vec::new();
                for (y, r0) in [(0.22 * length, r0a), (0.78 * length, r0b)] {
                    let (d, p) = set_screw_for(r0);
                    let depth = r1 - r0 - 0.3 * d - 0.4 * MM;
                    holes.push(BandHole::set_screw(0.0, y, d, p, depth));
                    holes.push(BandHole::set_screw(0.5 * PI, y, d, p, depth));
                }
                part.add(slot, &pierced_band(r1, e, length - e, &samples.angles(), &holes));
            }
            RigidStyle::OnePiece => {
                let w = self.clamp_width();
                for (y0, slit, r0) in [(0.0, 0.0, r0a), (length - w, PI, r0b)] {
                    ClampRing { inner: r0, outer: r1, y0, width: w, slits: vec![slit], screws: vec![0.5 * w], size }
                        .add_to(&mut part, slot, screw_slot, rng);
                }
                let mut corners = vec![(Vec2::new(r0a, w), Corner::Sharp), (Vec2::new(r1, w), Corner::Sharp)];
                corners.extend(bore_wall(length - w, Corner::Sharp));
                let profile = dedup(corners_to_profile_closed(&corners));
                part.add(slot, &TurnSamples::new(Some(&keyed_bore(r_small, None)), None, r1).turn(&profile, true, |_| 0.0));
            }
            RigidStyle::TwoPiece => {
                let w = self.clamp_width();
                let ring = |inner: f32, y0: f32, width: f32, screws: Vec<f32>| ClampRing {
                    inner,
                    outer: r1,
                    y0,
                    width,
                    slits: vec![0.0, PI],
                    screws,
                    size,
                };
                if da == db {
                    ring(r0a, 0.0, length, vec![0.5 * w, 1.5 * w, length - 1.5 * w, length - 0.5 * w])
                        .add_to(&mut part, slot, screw_slot, rng);
                } else {
                    ring(r0a, 0.0, mid, vec![0.5 * w, 1.5 * w]).add_to(&mut part, slot, screw_slot, rng);
                    ring(r0b, mid, mid, vec![mid - 1.5 * w, mid - 0.5 * w]).add_to(&mut part, slot, screw_slot, rng);
                }
            }
        }
        part.hulls(hull::ring(r_small, r1, 0.0, length, 8));
        part.symmetry(if self.style == RigidStyle::TwoPiece && da == db { Symmetry::cyclic(Vec3::Y, 2) } else { Symmetry::none() });
        part
    }
}

pub fn rigid_coupling(rng: &mut Rng) -> Part {
    RigidCoupling::sample(rng).build(rng)
}
