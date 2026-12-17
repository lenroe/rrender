use std::f32::consts::{PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::gears::{sample_module, tooth_rim};
use super::involute::Involute;
use super::shafts::{Keyway, keyed_shaft};
use super::tools::{Polar, TurnSamples, din6885, plate_hulls};
use super::wheel::{HubBore, Wheel, corners_to_profile_closed, dedup};
use super::{MM, gear_steel};
use crate::finish::{self, Grain};
use crate::mesh::{Corner, circle, circle_at, cylinder, gcd, plate, rounded, segments_for, tube};
use crate::{Part, hull};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stage {
    pub module: f32,
    pub sun: u32,
    pub planet: u32,
    pub planets: u32,
}

impl Stage {
    pub fn sample(rng: &mut Rng) -> Self {
        let module = sample_module(rng, 0.8, 3.0);
        loop {
            let sun = rng.count(&(12..31));
            let planet = rng.count(&(14..40));
            let planets = *rng.choose(&[3u32, 3, 4]);
            let ring = sun + 2 * planet;
            let d = ring as f32 * module;
            if (sun + ring).is_multiple_of(planets) && (40.0..230.0).contains(&d) {
                return Self { module, sun, planet, planets };
            }
        }
    }

    pub fn new(module: f32, sun: u32, planet: u32, planets: u32) -> Option<Self> {
        let s = Self { module, sun, planet, planets };
        (sun >= 12 && planet >= 12 && planets >= 2 && (sun + s.ring()).is_multiple_of(planets)).then_some(s)
    }

    pub fn ring(&self) -> u32 {
        self.sun + 2 * self.planet
    }

    pub fn carrier_radius(&self) -> f32 {
        0.5 * (self.sun + self.planet) as f32 * self.module * MM
    }

    pub fn planet_angle(&self, k: u32) -> f32 {
        TAU * k as f32 / self.planets as f32
    }

    pub fn planet_turn(&self, k: u32) -> f32 {
        let (zs, zp) = (self.sun as f32, self.planet as f32);
        let a = self.planet_angle(k);
        a + PI - PI / zp + a * zs / zp
    }

    pub fn ring_turn(&self) -> f32 {
        if self.planet % 2 == 1 { PI / self.ring() as f32 } else { 0.0 }
    }
}

#[derive(Clone, Debug)]
pub struct RingGear {
    pub stage: Stage,
    pub face_width: f32,
    pub rim: f32,
    pub flanged: bool,
    pub flange_width: f32,
    pub bolts: bool,
    pub bolt_count: u32,
    pub finish: (&'static str, Material),
}

impl RingGear {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::new(Stage::sample(rng), rng)
    }

    pub fn new(stage: Stage, rng: &mut Rng) -> Self {
        let m = stage.module * MM;
        let root = Self::tooth(stage).outer_radius();
        let rim = ((rng.range(&(3.0..6.0)) * m).max(4.0 * MM) + 0.04 * root) / MM;
        let flanged = rng.chance(0.4);
        let bolts = rng.chance(0.75);
        let face_width = (m * rng.range(&(8.0..14.0))).max(8.0 * MM) / MM;
        let bolt_count = *rng.choose(&[6u32, 8, 8, 12]);
        let flange_width = if flanged { (rng.range(&(6.0..12.0)) * MM + 0.08 * root) / MM } else { 0.0 };
        let finish = match rng.below(4) {
            0 => ("42CrMo4, nitrided", finish::phosphated(rng)),
            1 => ("C45, black oxide", finish::black_oxide(rng)),
            _ => gear_steel(rng),
        };
        Self { stage, face_width, rim, flanged, flange_width, bolts, bolt_count, finish }
    }

    fn tooth(stage: Stage) -> Involute {
        Involute { internal: true, ..Involute::spur(stage.ring(), stage.module * MM) }
    }

    pub fn outer_diameter(&self) -> f32 {
        2.0 * (Self::tooth(self.stage).outer_radius() + self.rim * MM)
    }

    pub fn tip_diameter(&self) -> f32 {
        2.0 * Self::tooth(self.stage).inner_radius()
    }

    pub fn width(&self) -> f32 {
        self.face_width * MM
    }

    pub fn bolt_circle(&self) -> Option<(f32, f32)> {
        let root = Self::tooth(self.stage).outer_radius();
        let rim = self.rim * MM;
        if self.flanged {
            let width = self.flange_width * MM;
            Some((root + rim + 0.5 * width, 2.0 * (0.22 * width + 1.0 * MM)))
        } else {
            self.bolts.then_some((root + 0.55 * rim, 2.0 * 0.25 * rim))
        }
    }

    pub fn build(&self, _rng: &mut Rng) -> Part {
        let (module, teeth) = (self.stage.module, self.stage.ring());
        let m = module * MM;
        let tooth = Self::tooth(self.stage);
        let root = tooth.outer_radius();
        let rim = self.rim * MM;
        let (flanged, bolts, count) = (self.flanged, self.bolts, self.bolt_count);
        let b = self.width();
        let c = 0.12 * m;
        let n = segments_for(root + rim);
        let outer = root + rim;
        let mut holes = vec![tooth.outline(6)];
        let (at, hole_r) = self.bolt_circle().map_or((0.0, 0.0), |(at, d)| (at, 0.5 * d));
        if bolts && !flanged {
            for k in 0..count {
                holes.push(circle_at(Vec2::from_angle(TAU * (k as f32 + 0.5) / count as f32) * at, hole_r, 24));
            }
        }
        let (material, finish) = self.finish.clone();
        let mut part = Part::new(
            "ring_gear",
            format!("Ring gear m{module} z{teeth} internal, b={:.0}{}, {material}", b / MM, if flanged { ", flanged" } else { "" }),
        );
        let slot = part.material(finish);
        part.add(slot, &plate(&circle(outer, n), &holes, 0.0, b, c));
        part.hulls(hull::ring(root, outer, 0.0, b, 12));
        if flanged {
            let width = at - outer;
            let flange_r = outer + 2.0 * width;
            let t = (0.3 * b).max(5.0 * MM);
            let mut fholes = vec![circle(outer - 0.5 * rim, n)];
            for k in 0..count {
                fholes.push(circle_at(Vec2::from_angle(TAU * (k as f32 + 0.5) / count as f32) * at, hole_r, 24));
            }
            part.add(slot, &plate(&circle(flange_r, segments_for(flange_r)), &fholes, 0.0, t, 0.6 * MM));
            part.hulls(hull::ring(outer, flange_r, 0.0, t, 12));
        }
        let around = if bolts || flanged { gcd(teeth, count) } else { teeth };
        let mid = Affine3A::from_translation(Vec3::new(0.0, 0.5 * b, 0.0));
        part.symmetry(if flanged {
            Symmetry::cyclic(Vec3::Y, around)
        } else {
            Symmetry::dihedral(Vec3::Y, around, Vec3::X).transformed(mid)
        });
        part
    }
}

pub fn ring_gear(rng: &mut Rng) -> Part {
    RingGear::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct PlanetGear {
    pub stage: Stage,
    pub helix: f32,
    pub face_width: f32,
    pub bore: f32,
    pub needle_bearing: bool,
    pub finish: (&'static str, Material),
}

impl PlanetGear {
    pub fn sample(rng: &mut Rng) -> Self {
        let stage = Stage::sample(rng);
        let helical = rng.chance(0.3);
        let helix = rng.range(&(10.0f32..25.0));
        let mut p = Self::new(stage, rng);
        p.helix = if helical { helix } else { 0.0 };
        p
    }

    pub fn new(stage: Stage, rng: &mut Rng) -> Self {
        let m = stage.module * MM;
        let rf = Involute::spur(stage.planet, m).inner_radius();
        let face_width = (m * rng.range(&(7.0..12.0))).max(6.0 * MM) / MM;
        let bore = 2.0 * (rf - 2.5 * m - 2.0 * MM).min(rf * rng.range(&(0.45..0.6))).max(3.0 * MM) / MM;
        let finish = gear_steel(rng);
        Self { stage, helix: 0.0, face_width, bore, needle_bearing: rng.chance(0.5), finish }
    }

    fn tooth(&self) -> Involute {
        let m = self.stage.module * MM;
        let teeth = self.stage.planet;
        if self.helix != 0.0 { Involute::helical(teeth, m, self.helix.to_radians()) } else { Involute::spur(teeth, m) }
    }

    pub fn tip_diameter(&self) -> f32 {
        2.0 * self.tooth().outer_radius()
    }

    pub fn width(&self) -> f32 {
        self.face_width * MM
    }

    pub fn pin_diameter(&self) -> f32 {
        let bore = 0.5 * self.bore * MM;
        if self.needle_bearing {
            let wall = (0.06 * bore).clamp(0.6 * MM, 1.2 * MM);
            let needle = (0.12 * bore).clamp(1.5 * MM, 3.5 * MM);
            2.0 * (bore - wall - needle)
        } else {
            2.0 * bore
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (module, teeth) = (self.stage.module, self.stage.planet);
        let m = module * MM;
        let helical = self.helix != 0.0;
        let helix = self.helix.to_radians();
        let tooth = self.tooth();
        let ra = tooth.outer_radius();
        let b = self.width();
        let bore = 0.5 * self.bore * MM;
        let wheel = Wheel {
            rim: tooth_rim(ra, b, m * rng.range(&(0.1..0.2))),
            teeth: Some(tooth.polar(if teeth < 20 { 10 } else { 7 })),
            rim_inner: bore + 1.0 * MM,
            web: (0.0, b),
            hub: (bore + 1.0 * MM, 0.0, b),
            bore: HubBore { radius: bore, key: None },
            holes: None,
            twist: helical.then(|| (helix.tan() / tooth.pitch_radius(), 0.5 * b)),
            throat: None,
            edge: 0.4 * MM,
            fillet: 0.4 * MM,
            set_screws: Vec::new(),
            set_screw: None,
        };
        let (material, finish) = self.finish.clone();
        let bearing = self.needle_bearing;
        let mut part = Part::new(
            "planet_gear",
            format!(
                "Planet gear m{module} z{teeth}{}, bore Ø{:.0}{}, {material}",
                if helical { format!(" β={:.0}°", self.helix) } else { String::new() },
                2.0 * bore / MM,
                if bearing { " with needle bearing" } else { "" }
            ),
        );
        let slot = part.material(finish);
        wheel.add_to(&mut part, slot);
        if bearing {
            let cup = part.material(finish::ground_steel(rng, Grain::U));
            let wall = (0.06 * bore).clamp(0.6 * MM, 1.2 * MM);
            let needle = (0.12 * bore).clamp(1.5 * MM, 3.5 * MM);
            let inner = bore - wall;
            let segments = segments_for(bore);
            part.add(cup, &tube(inner, bore + 0.01 * MM, 0.15 * MM, b - 0.15 * MM, 0.2 * wall, segments));
            let lip = 0.7 * needle;
            part.add(cup, &tube(inner - lip, inner + 0.05 * MM, 0.15 * MM, 0.15 * MM + wall, 0.2 * wall, segments));
            part.add(cup, &tube(inner - lip, inner + 0.05 * MM, b - 0.15 * MM - wall, b - 0.15 * MM, 0.2 * wall, segments));
            let rollers = part.material(finish::ground_steel(rng, Grain::V));
            let pitch_r = inner - 0.5 * needle;
            let count = ((TAU * pitch_r / (needle * 1.15)) as u32).max(6);
            let needle_shape = cylinder(0.5 * needle, 0.15 * MM + wall + 0.1 * MM, b - 0.15 * MM - wall - 0.1 * MM, 0.15 * needle, 16);
            for k in 0..count {
                let a = TAU * k as f32 / count as f32;
                part.add(
                    rollers,
                    &needle_shape.clone().transformed(Affine3A::from_translation(Vec3::new(pitch_r * a.cos(), 0.0, -pitch_r * a.sin()))),
                );
            }
        }
        part.symmetry(if bearing { Symmetry::none() } else { wheel.symmetry(teeth) });
        part
    }
}

pub fn planet_gear(rng: &mut Rng) -> Part {
    PlanetGear::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct SunGear {
    pub stage: Stage,
    pub face_width: f32,
    pub journal_length: f32,
    pub shaft_diameter: f32,
    pub shaft_length: f32,
    pub key_length: f32,
    pub key_inset: f32,
    pub finish: (&'static str, Material),
}

impl SunGear {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::new(Stage::sample(rng), rng)
    }

    pub fn new(stage: Stage, rng: &mut Rng) -> Self {
        let m = stage.module * MM;
        let rf = Self::tooth(stage).inner_radius();
        let face_width = (m * rng.range(&(8.0..14.0))).max(8.0 * MM) / MM;
        let journal = Self::journal_radius(stage);
        let journal_length = journal * rng.range(&(1.0..2.5)) / MM;
        let shaft_r = (journal * rng.range(&(0.75..1.0))).max(4.0 * MM).min(rf - 0.8 * MM);
        let shaft_len = (shaft_r * rng.range(&(3.0..7.0))).max(20.0 * MM);
        let e = (0.08 * journal).clamp(0.4 * MM, 1.0 * MM);
        let key_length = shaft_len * rng.range(&(0.5..0.8)) / MM;
        let key_inset = (e + rng.range(&(1.0..3.0)) * MM) / MM;
        let finish = match rng.below(3) {
            0 => ("16MnCr5, case hardened", finish::grained(Material::metal(Vec3::splat(0.42), 0.3), Grain::U, 0.5)),
            _ => gear_steel(rng),
        };
        Self {
            stage,
            face_width,
            journal_length,
            shaft_diameter: 2.0 * shaft_r / MM,
            shaft_length: shaft_len / MM,
            key_length,
            key_inset,
            finish,
        }
    }

    fn tooth(stage: Stage) -> Involute {
        let mut tooth = Involute::spur(stage.sun, stage.module * MM);
        if stage.sun < 17 {
            tooth.shift = 0.3;
        }
        tooth
    }

    fn journal_radius(stage: Stage) -> f32 {
        let m = stage.module * MM;
        let rf = Self::tooth(stage).inner_radius();
        (rf - 1.5 * m).max(0.6 * rf).min(rf - 0.5 * MM)
    }

    pub fn journal_diameter(&self) -> f32 {
        2.0 * Self::journal_radius(self.stage)
    }

    pub fn tip_diameter(&self) -> f32 {
        2.0 * Self::tooth(self.stage).outer_radius()
    }

    pub fn teeth_span(&self) -> (f32, f32) {
        let g0 = self.journal_length * MM;
        (g0, g0 + self.face_width * MM)
    }

    pub fn shaft_span(&self) -> (f32, f32) {
        let g1 = self.teeth_span().1;
        (g1, g1 + self.shaft_length * MM)
    }

    pub fn build(&self, _rng: &mut Rng) -> Part {
        let (module, teeth) = (self.stage.module, self.stage.sun);
        let m = module * MM;
        let tooth = Self::tooth(self.stage);
        let (ra, rf) = (tooth.outer_radius(), tooth.inner_radius());
        let c = 0.15 * m;
        let journal = Self::journal_radius(self.stage);
        let shaft_r = 0.5 * self.shaft_diameter * MM;
        let e = (0.08 * journal).clamp(0.4 * MM, 1.0 * MM);
        let (g0, g1) = self.teeth_span();
        let gear_profile = dedup(rounded(
            &[
                Vec2::new(0.0, 0.0),
                Vec2::new(journal, 0.0),
                Vec2::new(journal, g0),
                Vec2::new(rf - 0.3 * MM, g0),
                Vec2::new(ra - c, g0),
                Vec2::new(ra + 0.001 * MM, g0 + c),
                Vec2::new(ra + 0.001 * MM, g1 - c),
                Vec2::new(ra - c, g1),
                Vec2::new(rf - 0.3 * MM, g1),
                Vec2::new(0.0, g1),
            ],
            &[
                Corner::Sharp,
                Corner::Chamfer(e),
                Corner::Fillet(0.6 * MM),
                Corner::Sharp,
                Corner::Sharp,
                Corner::Sharp,
                Corner::Sharp,
                Corner::Sharp,
                Corner::Sharp,
                Corner::Sharp,
            ],
            false,
        ));
        let mut profile = Vec::new();
        for w in gear_profile.windows(2) {
            profile.push(w[0]);
            if w[0].y >= g0 - 1e-7 && w[1].y <= g1 + 1e-7 && w[0].x > ra - 2.0 * c && w[1].x > ra - 2.0 * c {
                for k in 1..3 {
                    profile.push(w[0].lerp(w[1], k as f32 / 3.0));
                }
            }
        }
        profile.push(gear_profile[gear_profile.len() - 1]);
        let samples = TurnSamples::new(None, Some(&tooth.polar(if teeth < 20 { 10 } else { 7 })), ra);
        let in_gear = |p: Vec2| p.y >= g0 - 1e-6 && p.y <= g1 + 1e-6 && p.x > journal + 1e-6;
        let gear = samples.turn_with(&profile, false, |i| (0.0, if in_gear(profile[i]) { 0.0 } else { 1.0 }));
        let top = self.shaft_span().1;
        let shaft_profile = dedup(rounded(
            &[Vec2::new(0.0, g1), Vec2::new(shaft_r, g1), Vec2::new(shaft_r, top), Vec2::new(0.0, top)],
            &[Corner::Sharp, Corner::Sharp, Corner::Chamfer(e), Corner::Sharp],
            false,
        ));
        let (kb, _, t1, _) = din6885(2.0 * shaft_r / MM);
        let key_y1 = top - self.key_inset * MM;
        let keyways = [Keyway { radius: shaft_r, y0: key_y1 - self.key_length * MM, y1: key_y1, width: kb * MM, depth: t1 * MM }];
        let shaft = keyed_shaft(&shaft_profile, false, &keyways);

        let (material, finish) = self.finish.clone();
        let mut part = Part::new("sun_gear", format!("Sun pinion shaft m{module} z{teeth}, shaft Ø{:.0}, {material}", 2.0 * shaft_r / MM));
        let slot = part.material(finish);
        part.add(slot, &gear);
        part.add(slot, &shaft);
        part.hull(hull::cylinder(journal, 0.0, g0));
        part.hull(hull::cylinder(ra, g0, g1));
        part.hull(hull::cylinder(shaft_r, g1, top));
        part.symmetry(Symmetry::none());
        part
    }
}

pub fn sun_gear(rng: &mut Rng) -> Part {
    SunGear::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct PlanetCarrier {
    pub stage: Stage,
    pub pin_diameter: f32,
    pub planet_width: f32,
    pub double: bool,
    pub radius: f32,
    pub lobed: bool,
    pub pins: bool,
    pub output_shaft: bool,
    pub hub_diameter: f32,
    pub hub_length: f32,
    pub shaft_length: f32,
    pub bore: HubBore,
    pub finish: (&'static str, Material),
}

impl PlanetCarrier {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::new(Stage::sample(rng), rng)
    }

    pub fn new(stage: Stage, rng: &mut Rng) -> Self {
        let m = stage.module * MM;
        let centre = stage.carrier_radius();
        let pin_r = (0.5 * stage.planet as f32 * m - 2.5 * m) * rng.range(&(0.3..0.45));
        let pin_r = pin_r.max(2.0 * MM);
        let width = (m * rng.range(&(8.0..12.0))).max(8.0 * MM);
        let double = rng.chance(0.45);
        let radius = centre + pin_r * rng.range(&(1.9..2.6)) + 1.5 * MM;
        let finish = match rng.below(4) {
            0 => ("EN-GJS-600, machined", finish::machined_cast_iron(rng, Grain::U)),
            _ => gear_steel(rng),
        };
        let lobed = rng.chance(0.5);
        let sun_clear = (0.5 * stage.sun as f32 * m + 1.5 * m).min(centre - pin_r - 2.0 * MM);
        let hub_r = sun_clear + rng.range(&(4.0..10.0)) * MM;
        let pins = rng.chance(0.65);
        let output_shaft = rng.chance(0.5);
        let hub_len = rng.range(&(0.6..1.2)) * hub_r;
        let bore = HubBore::sample(rng, hub_r, 0.9);
        let shaft_r = (0.6 * hub_r).max(6.0 * MM);
        let shaft_length = if output_shaft { shaft_r * rng.range(&(3.0..6.0)) / MM } else { 0.0 };
        Self {
            stage,
            pin_diameter: 2.0 * pin_r / MM,
            planet_width: width / MM,
            double,
            radius: radius / MM,
            lobed,
            pins,
            output_shaft,
            hub_diameter: 2.0 * hub_r / MM,
            hub_length: hub_len / MM,
            shaft_length,
            bore,
            finish,
        }
    }

    pub fn plate_thickness(&self) -> f32 {
        (0.35 * self.planet_width * MM).clamp(5.0 * MM, 14.0 * MM)
    }

    pub fn planet_span(&self) -> (f32, f32) {
        let t = self.plate_thickness();
        (t, t + self.planet_width * MM + 1.0 * MM)
    }

    pub fn pin_center(&self, k: u32) -> Vec2 {
        let p = Vec2::from_angle(self.stage.planet_angle(k)) * self.stage.carrier_radius();
        Vec2::new(p.x, -p.y)
    }

    pub fn output(&self) -> (f32, f32, f32) {
        let hub_r = 0.5 * self.hub_diameter * MM;
        if self.output_shaft {
            (2.0 * (0.6 * hub_r).max(6.0 * MM), -self.shaft_length * MM, 0.0)
        } else {
            (self.bore.diameter(), -self.hub_length * MM, self.plate_thickness())
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let Stage { module, sun, planet, planets } = self.stage;
        let m = module * MM;
        let centre = self.stage.carrier_radius();
        let planet_tip = 0.5 * (planet as f32 + 2.0) * m;
        let pin_r = 0.5 * self.pin_diameter * MM;
        let width = self.planet_width * MM;
        let double = self.double;
        let plate_t = self.plate_thickness();
        let radius = self.radius * MM;
        let e = 0.6 * MM;
        let n = segments_for(radius);
        let (material, finish) = self.finish.clone();
        let mut part = Part::new(
            "planet_carrier",
            format!(
                "Planet carrier, {planets} planets m{module} z{sun}/z{planet}{}, {material}",
                if double { ", double plate" } else { "" }
            ),
        );
        let slot = part.material(finish);
        let pin_at = |k: u32| Vec2::from_angle(TAU * k as f32 / planets as f32) * centre;
        let outline: Vec<Vec2> = if self.lobed {
            let mut pts = Vec::new();
            let mut corners = Vec::new();
            let lobe = pin_r * 2.4 + 1.0 * MM;
            let waist = (centre - lobe).max(0.6 * centre);
            for k in 0..planets {
                let a = TAU * k as f32 / planets as f32;
                let half = PI / planets as f32;
                for (angle, r, corner) in [
                    (a - 0.45 * half, centre + lobe * 0.9, Corner::Fillet(0.8 * lobe)),
                    (a + 0.45 * half, centre + lobe * 0.9, Corner::Fillet(0.8 * lobe)),
                    (a + half, waist, Corner::Fillet(0.6 * lobe)),
                ] {
                    pts.push(Vec2::from_angle(angle) * r);
                    corners.push(corner);
                }
            }
            rounded(&pts, &corners, true)
        } else {
            circle(radius, n)
        };
        let sun_clear = (0.5 * sun as f32 * m + 1.5 * m).min(centre - pin_r - 2.0 * MM);
        let hub_r = 0.5 * self.hub_diameter * MM;
        let mut holes: Vec<Vec<Vec2>> = Vec::new();
        for k in 0..planets {
            holes.push(circle_at(pin_at(k), pin_r, segments_for(pin_r).max(24)));
        }
        let gap = width + 1.0 * MM;
        let mut input_holes = holes.clone();
        input_holes.push(circle(sun_clear, segments_for(sun_clear).max(32)));
        let (y_in0, y_in1) = (gap + plate_t, gap + 2.0 * plate_t);
        if double {
            part.add(slot, &plate(&outline, &input_holes, y_in0, y_in1, e));
            for k in 0..planets {
                let a = TAU * (k as f32 + 0.5) / planets as f32;
                let half = (PI / planets as f32) - (planet_tip + 1.5 * MM) / centre;
                if half <= 0.05 {
                    continue;
                }
                let r_in = (centre - planet_tip * 0.55).max(hub_r + 1.0 * MM);
                let r_out = (centre + 0.6 * planet_tip).min(radius - 1.0 * MM).min(Polar::from_outline(&outline).radius_at(a) - 1.0 * MM);
                let mut bridge = Vec::new();
                for s in 0..=6 {
                    bridge.push(Vec2::from_angle(a - half + 2.0 * half * s as f32 / 6.0) * r_out);
                }
                for s in (0..=6).rev() {
                    bridge.push(Vec2::from_angle(a - half + 2.0 * half * s as f32 / 6.0) * r_in);
                }
                part.add(slot, &plate(&bridge, &[], plate_t - 0.02 * MM, y_in0 + 0.02 * MM, 0.5 * MM));
                part.hull(bridge.iter().flat_map(|q| [Vec3::new(q.x, plate_t, -q.y), Vec3::new(q.x, y_in0, -q.y)]).collect());
            }
            part.hulls(plate_hulls(&outline, y_in0, y_in1));
        }
        let output_shaft = self.output_shaft;
        let hub_len = self.hub_length * MM;
        let bore = self.bore;
        if !output_shaft {
            holes.push(bore.polar().outline());
        }
        part.add(slot, &plate(&outline, &holes, 0.0, plate_t, e));
        part.hulls(plate_hulls(&outline, 0.0, plate_t));
        if self.pins {
            let pin = part.material(finish::ground_steel(rng, Grain::U));
            let top = if double { y_in1 } else { plate_t + width + 1.0 * MM };
            for k in 0..planets {
                let p = pin_at(k);
                part.add(
                    pin,
                    &cylinder(pin_r, -0.2 * MM, top + 0.2 * MM, 0.15 * pin_r, segments_for(pin_r).max(24))
                        .transformed(Affine3A::from_translation(Vec3::new(p.x, 0.0, -p.y))),
                );
                part.hull(hull::transformed(
                    &hull::cylinder(pin_r, -0.2 * MM, top + 0.2 * MM),
                    Affine3A::from_translation(Vec3::new(p.x, 0.0, -p.y)),
                ));
            }
        }
        if output_shaft {
            let r = (0.6 * hub_r).max(6.0 * MM);
            let len = self.shaft_length * MM;
            let profile = dedup(rounded(
                &[Vec2::new(0.0, -len), Vec2::new(r, -len), Vec2::new(r, 0.0), Vec2::new(r + 2.0 * MM, 0.0), Vec2::new(0.0, 0.0)],
                &[Corner::Sharp, Corner::Chamfer(0.8 * MM), Corner::Fillet(1.0 * MM), Corner::Sharp, Corner::Sharp],
                false,
            ));
            let (kb, _, t1, _) = din6885(2.0 * r / MM);
            let keyway = Keyway { radius: r, y0: -len + 2.0 * MM, y1: -len + 2.0 * MM + 0.6 * len, width: kb * MM, depth: t1 * MM };
            part.add(slot, &keyed_shaft(&profile, false, &[keyway]));
            part.hull(hull::cylinder(r, -len, 0.0));
        } else {
            let profile = dedup(corners_to_profile_closed(&[
                (Vec2::new(bore.radius, -hub_len), Corner::Chamfer(e)),
                (Vec2::new(hub_r, -hub_len), Corner::Chamfer(e)),
                (Vec2::new(hub_r, 0.0), Corner::Fillet(1.0 * MM)),
                (Vec2::new(hub_r + 1.0 * MM, 0.0), Corner::Sharp),
                (Vec2::new(hub_r + 1.0 * MM, 0.5 * plate_t), Corner::Sharp),
                (Vec2::new(bore.radius, 0.5 * plate_t), Corner::Sharp),
            ]));
            part.add(slot, &TurnSamples::new(Some(&bore.polar()), None, hub_r).turn(&profile, true, |_| 0.0));
            part.hulls(hull::ring(bore.radius, hub_r, -hub_len, 0.0, 8));
        }
        part.symmetry(if output_shaft || bore.key.is_some() { Symmetry::none() } else { Symmetry::cyclic(Vec3::Y, planets) });
        part
    }
}

pub fn planet_carrier(rng: &mut Rng) -> Part {
    PlanetCarrier::sample(rng).build(rng)
}
