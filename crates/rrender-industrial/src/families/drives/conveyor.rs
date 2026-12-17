use std::f32::consts::{PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use crate::families::fluid::lathe::{Flats, Lathe, Thread, bands, segments};
use crate::families::transmission::tools::din6885;
use crate::families::transmission::{Chain, HubBore, Sprocket};
use crate::finish::{self, Grain};
use crate::mesh::{Corner, Shape, cuboid, cylinder, gcd, radial, revolve, revolve_closed, rounded, segments_for, torus, tube};
use crate::metric::MM;
use crate::{Joint, Part, hull};

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Axle {
    Hex { across: f32 },
    Round { d: f32, tapped: Option<f32>, flats: Option<f32> },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RollerTube {
    Steel,
    Stainless,
    Pvc,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum RollerDrive {
    None,
    Sprockets { teeth: u32, count: u32 },
    Grooves,
    PolyV { ribs: u32 },
}

#[derive(Clone, Debug)]
pub struct ConveyorRoller {
    pub diameter: f32,
    pub wall: f32,
    pub length: f32,
    pub tube: RollerTube,
    pub axle: Axle,
    pub protrusion: f32,
    pub drive: RollerDrive,
    pub plastic_ends: bool,
    pub bearing: (f32, f32, f32),
}

const ROLLER_TUBES: [((f32, f32), f32); 8] = [
    ((20.0, 1.0), 1.0),
    ((30.0, 1.2), 2.0),
    ((40.0, 1.5), 2.0),
    ((50.0, 1.5), 3.0),
    ((50.0, 2.0), 1.0),
    ((60.0, 2.0), 2.0),
    ((80.0, 2.0), 1.0),
    ((89.0, 3.0), 1.0),
];

impl ConveyorRoller {
    pub fn sample(rng: &mut Rng) -> Self {
        let (diameter, wall) = rng.weighted(&ROLLER_TUBES);
        let length = (rng.range(&(5.0..14.0)) * diameter).clamp(150.0, 650.0).round();
        Self::new(diameter, wall, length, rng)
    }

    pub fn new(diameter: f32, wall: f32, length: f32, rng: &mut Rng) -> Self {
        let (axle, bearing) = if diameter <= 30.0 {
            (Axle::Round { d: 8.0, tapped: Some(5.0), flats: None }, (8.0, 22.0, 7.0))
        } else if diameter < 70.0 {
            match rng.below(3) {
                0 => (Axle::Hex { across: 11.0 }, (11.0, 32.0, 9.0)),
                1 => (Axle::Round { d: 15.0, tapped: Some(8.0), flats: None }, (15.0, 32.0, 9.0)),
                _ => (Axle::Round { d: 15.0, tapped: None, flats: Some(12.0) }, (15.0, 32.0, 9.0)),
            }
        } else if rng.chance(0.5) {
            (Axle::Round { d: 20.0, tapped: Some(10.0), flats: None }, (20.0, 47.0, 14.0))
        } else {
            (Axle::Round { d: 20.0, tapped: None, flats: Some(14.0) }, (20.0, 47.0, 14.0))
        };
        let tube = rng.weighted(&[
            (RollerTube::Steel, 6.0),
            (RollerTube::Stainless, 2.0),
            (RollerTube::Pvc, if diameter <= 60.0 { 3.0 } else { 0.0 }),
        ]);
        let drive = match rng.below(10) {
            5..=7 if diameter >= 40.0 => {
                RollerDrive::Sprockets { teeth: sprocket_teeth(diameter), count: if rng.chance(0.6) { 2 } else { 1 } }
            }
            8 if diameter <= 60.0 => RollerDrive::Grooves,
            9 if (40.0..=60.0).contains(&diameter) => RollerDrive::PolyV { ribs: 9 },
            _ => RollerDrive::None,
        };
        let protrusion = (0.25 * diameter).clamp(8.0, 20.0).round();
        let plastic_ends = tube == RollerTube::Pvc || rng.chance(0.6);
        Self { diameter, wall, length, tube, axle, protrusion, drive, plastic_ends, bearing }
    }

    pub fn axle_ends(&self) -> f32 {
        (0.5 * self.length + self.protrusion) * MM
    }

    pub fn radius(&self) -> f32 {
        0.5 * self.diameter * MM
    }

    pub fn between_frames(&self) -> f32 {
        (self.length + 6.0) * MM
    }

    pub fn sprockets(&self) -> Vec<(f32, (f32, f32))> {
        let RollerDrive::Sprockets { teeth, count } = self.drive else { return Vec::new() };
        let chain = Chain::named("08B").expect("in the table");
        let d = chain.pitch_diameter(teeth);
        let w = 0.93 * chain.inner_width * MM;
        let gap = 8.0 * MM;
        let end = 0.5 * self.length * MM - 6.0 * MM;
        (0..count).map(|k| (d, (end - (k + 1) as f32 * w - k as f32 * gap, end - k as f32 * (w + gap)))).collect()
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (tube_name, tube_m) = match self.tube {
            RollerTube::Steel => ("zinc plated steel", finish::zinc_plated(rng)),
            RollerTube::Stainless => ("stainless", finish::stainless(rng, Grain::V)),
            RollerTube::Pvc => {
                let color = if rng.chance(0.6) { Vec3::new(0.42, 0.44, 0.45) } else { Vec3::new(0.05, 0.16, 0.42) };
                ("PVC", Material::plastic(color, rng.range(&(0.3..0.5))))
            }
        };
        let axle_name = match self.axle {
            Axle::Hex { across } => format!("hex {across:.0} axle"),
            Axle::Round { d, tapped: Some(m), .. } => format!("Ø{d:.0} axle, M{m:.0} tapped ends"),
            Axle::Round { d, flats: Some(f), .. } => format!("Ø{d:.0} axle, flats {f:.0}"),
            Axle::Round { d, .. } => format!("Ø{d:.0} axle"),
        };
        let drive_name = match self.drive {
            RollerDrive::None => String::new(),
            RollerDrive::Sprockets { teeth, count } => format!(", {count} × 08B sprocket z{teeth}"),
            RollerDrive::Grooves => ", round belt grooves".to_string(),
            RollerDrive::PolyV { ribs } => format!(", V-ribbed head {ribs} PJ"),
        };
        let mut part = Part::new(
            "conveyor_roller",
            format!("conveyor roller Ø{:.0}×{:.1}×{:.0}, {tube_name}, {axle_name}{drive_name}", self.diameter, self.wall, self.length),
        );
        let roll = part.joint("tube", Joint::revolute("roll", 0, 0, Vec3::Y, Vec3::ZERO, -PI..PI).held());
        let r = self.radius();
        let half = 0.5 * self.length * MM;
        let ri = r - self.wall * MM;
        let segs = segments_for(r).max(48);
        let tube_slot = part.material_on(roll, tube_m);
        let lip = 0.6 * self.wall * MM;
        let mut profile = vec![Vec2::new(ri - lip, -half + 2.0 * lip)];
        profile.extend(rounded(
            &[Vec2::new(ri - lip, -half), Vec2::new(r, -half), Vec2::new(r, half), Vec2::new(ri - lip, half)],
            &[Corner::Sharp, Corner::Fillet(1.2 * lip), Corner::Fillet(1.2 * lip)],
            false,
        ));
        profile.push(Vec2::new(ri - lip, half - 2.0 * lip));
        part.add(tube_slot, &revolve(&profile, segs));
        part.hull_on(roll, hull::cylinder(r, -half, half));
        let (cap_m, seal_m) = if self.plastic_ends {
            let color = *rng.choose(&[Vec3::splat(0.03), Vec3::new(0.5, 0.52, 0.5), Vec3::new(0.05, 0.12, 0.35)]);
            (finish::molded(rng, color), finish::molded(rng, Vec3::new(0.6, 0.25, 0.02)))
        } else {
            (finish::zinc_plated(rng), finish::molded(rng, Vec3::splat(0.03)))
        };
        let cap = part.material_on(roll, cap_m);
        let seal = part.material_on(roll, seal_m);
        let ring = part.material_on(roll, finish::ground_steel(rng, Grain::U));
        let inner_ring = part.material(finish::ground_steel(rng, Grain::U));
        let (rbore, rb, bw) = (0.5 * self.bearing.0 * MM, 0.5 * self.bearing.1 * MM, self.bearing.2 * MM);
        let face = half - 2.5 * MM;
        let back = face - bw - 3.0 * MM;
        let housing = rounded(
            &[
                Vec2::new(rb, back),
                Vec2::new(ri + 0.2 * MM, back),
                Vec2::new(ri + 0.2 * MM, face),
                Vec2::new(rb + 1.5 * MM, face + 0.8 * MM),
                Vec2::new(rb, face),
            ],
            &[Corner::Sharp, Corner::Sharp, Corner::Fillet(0.6 * MM), Corner::Fillet(0.5 * MM)],
            false,
        );
        let seal_in = rbore + 0.25 * (rb - rbore);
        for flip in [Affine3A::IDENTITY, Affine3A::from_rotation_x(PI)] {
            part.add(cap, &revolve_closed(&housing, segs).transformed(flip));
            part.add(ring, &tube(rb - 0.18 * (rb - rbore), rb, face - bw, face - 0.1 * MM, 0.3 * MM, segs).transformed(flip));
            part.add(seal, &tube(seal_in, rb - 0.17 * (rb - rbore), face - 0.7 * MM, face - 0.5 * MM, 0.2 * MM, segs).transformed(flip));
            part.add(
                inner_ring,
                &tube(rbore - 0.05 * MM, seal_in + 0.1 * MM, face - bw, face - 0.3 * MM, 0.3 * MM, segs).transformed(flip),
            );
        }
        self.build_axle(&mut part, rng);
        self.build_drive(&mut part, roll, rng);
        part.symmetry(self.symmetry());
        part
    }

    fn symmetry(&self) -> Symmetry {
        let axle = match self.axle {
            Axle::Hex { .. } => Some(6),
            Axle::Round { flats: Some(_), .. } => Some(2),
            Axle::Round { .. } => None,
        };
        match (self.drive, axle) {
            (RollerDrive::None, Some(n)) => Symmetry::dihedral(Vec3::Y, n, Vec3::X),
            (RollerDrive::None, None) => Symmetry::revolution_flip(Vec3::Y, Vec3::X),
            (RollerDrive::Sprockets { teeth, .. }, Some(n)) => Symmetry::cyclic(Vec3::Y, gcd(teeth, n)),
            (RollerDrive::Sprockets { teeth, .. }, None) => Symmetry::cyclic(Vec3::Y, teeth),
            (_, Some(n)) => Symmetry::cyclic(Vec3::Y, n),
            (_, None) => Symmetry::revolution(Vec3::Y),
        }
    }

    fn build_axle(&self, part: &mut Part, rng: &mut Rng) {
        let end = self.axle_ends();
        let steel = part.material(if rng.chance(0.6) { finish::zinc_plated(rng) } else { finish::machined_steel(rng, Grain::V) });
        let c = 0.6 * MM;
        match self.axle {
            Axle::Hex { across } => {
                let s = across * MM;
                let mut l = Lathe::at(0.0, -end);
                l.polygon(6, s, -end, end, (true, true)).to(0.0, end);
                let shape = l.shape(segments(0.6 * s));
                part.hulls(bands(&shape, &[-end, end]));
                part.add(steel, &shape);
            }
            Axle::Round { d, tapped, flats } => {
                let r = 0.5 * d * MM;
                let mut l;
                match tapped {
                    Some(m) => {
                        let t = Thread::metric(m, crate::metric::Metric::of(m).pitch);
                        let depth = 1.8 * m * MM;
                        l = Lathe::at(0.0, -end + depth);
                        l.female(&t, -end, -end + depth, Lathe::mouth(&t, -end)).bevel(r, -end, c).bevel(r, end, c);
                        l.female(&t, end, end - depth, Lathe::mouth(&t, end)).to(0.0, end - depth);
                    }
                    None => {
                        l = Lathe::at(0.0, -end);
                        l.bevel(r, -end, c).bevel(r, end, c).to(0.0, end);
                    }
                }
                if let Some(f) = flats {
                    let flat_l = (self.protrusion + 4.0) * MM;
                    for (y0, y1) in [(-end - MM, -end + flat_l), (end - flat_l, end + MM)] {
                        l.flats(Flats { sides: 2, apothem: 0.5 * f * MM, y0, y1, phase: 0.0, reach: f32::INFINITY });
                    }
                }
                part.hull(hull::cylinder(r, -end, end));
                part.add(steel, &l.shape(segments(r)));
            }
        }
    }

    fn build_drive(&self, part: &mut Part, roll: usize, rng: &mut Rng) {
        let r = self.radius();
        let half = 0.5 * self.length * MM;
        match self.drive {
            RollerDrive::None => {}
            RollerDrive::Sprockets { teeth, .. } => {
                let chain = Chain::named("08B").expect("in the table");
                let mut spec = Sprocket::new(chain, teeth, rng);
                spec.duplex = false;
                spec.hub_length = 0.0;
                spec.hub_diameter = self.diameter + 4.0;
                spec.bore = HubBore::plain(self.diameter - 0.4);
                spec.set_screws.clear();
                let sprocket = spec.build(rng);
                for (k, (_, (y0, _))) in self.sprockets().into_iter().enumerate() {
                    let turn = Affine3A::from_rotation_y(k as f32 * PI / teeth as f32);
                    part.append(&sprocket, Affine3A::from_translation(Vec3::Y * y0) * turn, roll);
                }
            }
            RollerDrive::Grooves | RollerDrive::PolyV { .. } => {
                let grooves = self.drive == RollerDrive::Grooves;
                let color = if rng.chance(0.7) { Vec3::splat(0.03) } else { Vec3::new(0.55, 0.57, 0.55) };
                let slot = part.material_on(roll, finish::molded(rng, color));
                let ro = r + if grooves { 4.0 * MM } else { 3.5 * MM };
                let y1 = half - 3.0 * MM;
                let y0 = y1 - if grooves { 42.0 * MM } else { 34.0 * MM };
                let mut pts = vec![Vec2::new(r - 0.2 * MM, y0), Vec2::new(ro, y0)];
                let mut corners = vec![Corner::Sharp, Corner::Chamfer(0.8 * MM)];
                if let RollerDrive::PolyV { ribs } = self.drive {
                    let (p, depth) = (2.34 * MM, 2.0 * MM);
                    let start = 0.5 * (y0 + y1) - 0.5 * p * ribs as f32;
                    for k in 0..=ribs {
                        let c = start + k as f32 * p;
                        pts.extend([Vec2::new(ro - depth, c), Vec2::new(ro, c + 0.5 * p)]);
                        corners.extend([Corner::Fillet(0.2 * MM), Corner::Fillet(0.3 * MM)]);
                    }
                } else {
                    for g in [0.3f32, 0.7] {
                        let (c, w) = (y0 + g * (y1 - y0), 3.0 * MM);
                        pts.extend([
                            Vec2::new(ro, c - 1.6 * w),
                            Vec2::new(ro - 0.9 * w, c - 0.5 * w),
                            Vec2::new(ro - 1.2 * w, c),
                            Vec2::new(ro - 0.9 * w, c + 0.5 * w),
                            Vec2::new(ro, c + 1.6 * w),
                        ]);
                        corners.extend([Corner::Fillet(0.6 * MM), Corner::Sharp, Corner::Sharp, Corner::Sharp, Corner::Fillet(0.6 * MM)]);
                    }
                }
                pts.extend([Vec2::new(ro, y1), Vec2::new(r - 0.2 * MM, y1)]);
                corners.extend([Corner::Chamfer(0.8 * MM), Corner::Sharp]);
                part.add(slot, &revolve_closed(&rounded(&pts, &corners, true), segments_for(ro).max(64)));
                part.hull_on(roll, hull::cylinder(ro, y0, y1));
            }
        }
    }
}

fn sprocket_teeth(diameter: f32) -> u32 {
    let chain = Chain::named("08B").expect("in the table");
    (9..60).find(|&z| chain.pitch_diameter(z) - chain.roller * MM > (diameter + 8.0) * MM).unwrap_or(60)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Lagging {
    None,
    Smooth { thickness: f32 },
    Diamond { thickness: f32 },
    Herringbone { thickness: f32 },
}

impl Lagging {
    fn thickness(self) -> f32 {
        match self {
            Lagging::None => 0.0,
            Lagging::Smooth { thickness } | Lagging::Diamond { thickness } | Lagging::Herringbone { thickness } => thickness,
        }
    }

    fn grooved(self) -> bool {
        matches!(self, Lagging::Diamond { .. } | Lagging::Herringbone { .. })
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum DrumAxle {
    Bare,
    Shaft { d: f32, journal: f32, keyed: bool },
    Fixed { d: f32, journal: f32 },
}

#[derive(Clone, Debug)]
pub struct ConveyorDrum {
    pub diameter: f32,
    pub wall: f32,
    pub face: f32,
    pub crown: f32,
    pub lagging: Lagging,
    pub disc: f32,
    pub inset: f32,
    pub hub: f32,
    pub hub_length: f32,
    pub hub_bore: f32,
    pub axle: DrumAxle,
    pub paint: Option<Vec3>,
}

impl ConveyorDrum {
    pub fn sample(rng: &mut Rng) -> Self {
        let diameter = *rng.choose(&[89.0f32, 108.0, 133.0, 159.0, 193.7, 219.1, 273.0, 323.9]);
        let face = (rng.range(&(1.4..3.2)) * diameter).clamp(200.0, 650.0).round();
        let axle = match rng.below(3) {
            0 => DrumAxle::Bare,
            1 => {
                let d = shaft_for(diameter);
                DrumAxle::Shaft { d, journal: (rng.range(&(1.5..3.0)) * d).round(), keyed: rng.chance(0.8) }
            }
            _ => {
                let d = shaft_for(diameter) - 5.0;
                DrumAxle::Fixed { d, journal: (rng.range(&(0.8..1.5)) * d).round() }
            }
        };
        Self::new(diameter, face, axle, rng)
    }

    pub fn new(diameter: f32, face: f32, axle: DrumAxle, rng: &mut Rng) -> Self {
        let wall = (0.035 * diameter).clamp(3.0, 10.0).round();
        let crown = if rng.chance(0.5) { (0.006 * diameter).max(1.0) } else { 0.0 };
        let lagging = match rng.below(8) {
            0..=2 => Lagging::None,
            3 => Lagging::Smooth { thickness: if diameter < 150.0 { 6.0 } else { 8.0 } },
            4 | 5 => Lagging::Diamond { thickness: if diameter < 150.0 { 8.0 } else { 10.0 } },
            _ => Lagging::Herringbone { thickness: if diameter < 150.0 { 8.0 } else { 10.0 } },
        };
        let hub_bore = match axle {
            DrumAxle::Fixed { d, .. } => bearing_outside(d),
            DrumAxle::Shaft { d, .. } => (1.55 * d).round(),
            DrumAxle::Bare => (1.55 * shaft_for(diameter)).round(),
        };
        let hub = (hub_bore + 2.0 * (0.25 * hub_bore).max(10.0)).round();
        let disc = (0.06 * diameter).clamp(8.0, 20.0).round();
        let inset = (0.04 * diameter).clamp(4.0, 15.0).round();
        let hub_length = (0.35 * hub_bore).max(15.0).round();
        let paint = rng.chance(0.75).then(|| finish::machine_color(rng));
        Self { diameter, wall, face, crown, lagging, disc, inset, hub, hub_length, hub_bore, axle, paint }
    }

    pub fn outer_radius(&self) -> f32 {
        (0.5 * (self.diameter + self.crown) + self.lagging.thickness()) * MM
    }

    pub fn hub_span(&self) -> f32 {
        (0.5 * self.face - self.inset + self.hub_length) * MM
    }

    pub fn axle_ends(&self) -> f32 {
        match self.axle {
            DrumAxle::Bare => self.hub_span(),
            DrumAxle::Shaft { journal, .. } | DrumAxle::Fixed { journal, .. } => self.hub_span() + journal * MM,
        }
    }

    fn grooves(&self) -> u32 {
        let around = TAU * self.outer_radius();
        (around / (60.0 * MM)).round().max(6.0) as u32
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (paint_name, shell_m) = match self.paint {
            Some(c) => ("painted", finish::paint(rng, c)),
            None => ("galvanized", finish::galvanized(rng)),
        };
        let lag_name = match self.lagging {
            Lagging::None => String::new(),
            Lagging::Smooth { thickness } => format!(", smooth rubber lagging {thickness:.0} mm"),
            Lagging::Diamond { thickness } => format!(", diamond grooved lagging {thickness:.0} mm"),
            Lagging::Herringbone { thickness } => format!(", herringbone lagging {thickness:.0} mm"),
        };
        let axle_name = match self.axle {
            DrumAxle::Bare => format!(", hubs bored {:.0} for locking assemblies", self.hub_bore),
            DrumAxle::Shaft { d, keyed, .. } => format!(", shaft Ø{d:.0}{}", if keyed { " keyed" } else { "" }),
            DrumAxle::Fixed { d, .. } => format!(", internal bearings on fixed axle Ø{d:.0}"),
        };
        let mut part = Part::new(
            "conveyor_drum",
            format!(
                "conveyor drum Ø{:.0}×{:.0}{}{lag_name}{axle_name}, {paint_name}",
                self.diameter,
                self.face,
                if self.crown > 0.0 { ", crowned" } else { "" }
            ),
        );
        let drum = match self.axle {
            DrumAxle::Fixed { .. } => part.joint("drum", Joint::revolute("roll", 0, 0, Vec3::Y, Vec3::ZERO, -PI..PI).held()),
            _ => 0,
        };
        let shell = part.material_on(drum, shell_m);
        let machined = part.material_on(drum, finish::machined_steel(rng, Grain::U));
        let r = 0.5 * self.diameter * MM;
        let ri = r - self.wall * MM;
        let half = 0.5 * self.face * MM;
        let crown = 0.5 * self.crown * MM;
        let segs = segments_for(r).max(96);
        let c = (0.3 * self.wall * MM).min(1.5 * MM);
        let rows = 24;
        let mut section = vec![Vec2::new(ri, -half), Vec2::new(r - c, -half)];
        section.extend((0..=rows).map(|k| {
            let y = -half + c + 2.0 * (half - c) * k as f32 / rows as f32;
            Vec2::new(r + crown_at(crown, y / half), y)
        }));
        section.extend([Vec2::new(r - c, half), Vec2::new(ri, half)]);
        part.add(shell, &revolve_closed(&section, segs));
        let disc = self.disc * MM;
        let (rh, rb) = (0.5 * self.hub * MM, 0.5 * self.hub_bore * MM);
        let hub_out = self.hub_span();
        let d1 = half - self.inset * MM;
        let d0 = d1 - disc;
        let hub_in = d0 - (0.5 * self.hub_length * MM).min(0.25 * self.face * MM);
        let disc_section =
            [Vec2::new(rh - 0.5 * MM, d0), Vec2::new(ri + 0.3 * MM, d0), Vec2::new(ri + 0.3 * MM, d1), Vec2::new(rh - 0.5 * MM, d1)];
        let hub_section = rounded(
            &[Vec2::new(rb, hub_in), Vec2::new(rh, hub_in), Vec2::new(rh, hub_out), Vec2::new(rb, hub_out)],
            &[Corner::Chamfer(1.0 * MM), Corner::Chamfer(1.5 * MM), Corner::Chamfer(1.5 * MM), Corner::Chamfer(1.0 * MM)],
            true,
        );
        let hub_segs = segments_for(rh).max(64);
        let (hub_sides, hub_faces) = crate::families::molded::split(&revolve_closed(&hub_section, hub_segs), |p| {
            Vec2::new(p.x, p.z).length() < rb + 0.2 * MM || p.y > hub_out - 0.3 * MM
        });
        for flip in [Affine3A::IDENTITY, Affine3A::from_rotation_x(PI)] {
            part.add(shell, &revolve_closed(&disc_section, segs).transformed(flip));
            let at_disc = flip * Affine3A::from_translation(Vec3::Y * d1);
            part.add(shell, &torus(ri, (0.5 * disc).min(4.0 * MM), segs, 8).transformed(at_disc));
            part.add(shell, &torus(rh, (0.25 * self.hub_length * MM).min(5.0 * MM), hub_segs, 8).transformed(at_disc));
            part.add(shell, &hub_sides.clone().transformed(flip));
            part.add(machined, &hub_faces.clone().transformed(flip));
            for h in hull::ring(rb, rh, hub_in, hub_out, 6) {
                part.hull_on(drum, hull::transformed(&h, flip));
            }
        }
        for h in hull::ring(ri, r + crown + self.lagging.thickness() * MM, -half, half, 10) {
            part.hull_on(drum, h);
        }
        self.build_lagging(&mut part, drum, rng);
        self.build_axle(&mut part, rng);
        let n = self.grooves();
        part.symmetry(match (self.axle, self.lagging) {
            (DrumAxle::Shaft { keyed: true, .. }, _) => Symmetry::none(),
            (DrumAxle::Fixed { .. }, Lagging::Diamond { .. }) => Symmetry::dihedral(Vec3::Y, gcd(n, 2), Vec3::X),
            (DrumAxle::Fixed { .. }, Lagging::Herringbone { .. }) => Symmetry::cyclic(Vec3::Y, gcd(n, 2)),
            (DrumAxle::Fixed { .. }, _) => Symmetry::dihedral(Vec3::Y, 2, Vec3::X),
            (_, Lagging::Diamond { .. }) => Symmetry::dihedral(Vec3::Y, n, Vec3::X),
            (_, Lagging::Herringbone { .. }) => Symmetry::cyclic(Vec3::Y, n),
            _ => Symmetry::revolution_flip(Vec3::Y, Vec3::X),
        });
        part
    }

    fn build_lagging(&self, part: &mut Part, drum: usize, rng: &mut Rng) {
        let t = self.lagging.thickness() * MM;
        if t <= 0.0 {
            return;
        }
        let shade = rng.range(&(0.02..0.035));
        let rubber = part.material_on(drum, finish::rubber(rng, Vec3::splat(shade)));
        let r = 0.5 * self.diameter * MM;
        let half = 0.5 * self.face * MM - 2.0 * MM;
        let crown = 0.5 * self.crown * MM;
        let ro = r + t;
        let depth = 0.6 * t;
        let pitch = TAU * ro / self.grooves() as f32;
        let width = 10.0 * MM;
        let pattern = self.lagging;
        let groove = |theta: f32, y: f32| -> f32 {
            let u = theta * ro;
            let along = |s: f32| ((s / pitch).rem_euclid(1.0) - 0.5).abs() * pitch;
            let d = match pattern {
                Lagging::Diamond { .. } => along(u + y).min(along(u - y)),
                Lagging::Herringbone { .. } => along(u + y.abs()),
                _ => return 0.0,
            };
            depth * ((0.5 * width - d) / (0.3 * width)).clamp(0.0, 1.0)
        };
        let step = 3.5 * MM;
        let (segs, k) = if pattern.grooved() {
            (((TAU * ro / step) as u32).clamp(140, 300) / 4 * 4, ((2.0 * half / step) as usize).clamp(40, 170))
        } else {
            (segments_for(ro).max(96), 24)
        };
        let rows: Vec<f32> = (0..=k).map(|i| -half + 2.0 * half * i as f32 / k as f32).collect();
        let c = 0.6 * t;
        let n = rows.len();
        let shape = radial(n + 2, segs, true, |theta, i| match i {
            0 => Vec2::new(r - 0.2 * MM, half),
            1 => Vec2::new(r - 0.2 * MM, -half),
            _ => {
                let y = rows[i - 2];
                let edge = ((half - y.abs()) / c).clamp(0.0, 1.0);
                Vec2::new(ro + crown_at(crown, y / half) - c * (1.0 - edge) - groove(theta, y) * edge, y)
            }
        });
        part.add(rubber, &shape);
    }

    fn build_axle(&self, part: &mut Part, rng: &mut Rng) {
        let (d, journal, keyed, fixed) = match self.axle {
            DrumAxle::Bare => return,
            DrumAxle::Shaft { d, journal, keyed } => (d, journal, keyed, false),
            DrumAxle::Fixed { d, journal } => (d, journal, false, true),
        };
        let steel = part.material(finish::machined_steel(rng, Grain::U));
        let r = 0.5 * d * MM;
        let end = self.axle_ends();
        let mut l = Lathe::at(0.0, -end);
        l.bevel(r, -end, 1.0 * MM).bevel(r, end, 1.0 * MM).to(0.0, end);
        if fixed {
            let f = 0.75 * d * MM;
            for (y0, y1) in [(-end - MM, -end + journal * MM), (end - journal * MM, end + MM)] {
                l.flats(Flats { sides: 2, apothem: 0.5 * f, y0, y1, phase: 0.0, reach: f32::INFINITY });
            }
        }
        part.hull(hull::cylinder(r, -end, end));
        part.add(steel, &l.shape(segments(r)));
        if keyed {
            let (b, h, t1, _) = din6885(d);
            let key = part.material(finish::machined_steel(rng, Grain::U));
            let (b, h) = (b * MM, h * MM);
            let length = ((journal - 6.0) * MM).max(1.5 * b);
            let (y1, x0) = (end - 3.0 * MM, r - t1 * MM);
            part.add(key, &key_shape(b, h, length, x0, y1 - length));
        }
    }
}

fn key_shape(b: f32, h: f32, length: f32, x0: f32, y0: f32) -> Shape {
    let mut s = cuboid(Vec3::new(x0, y0 + 0.5 * b, -0.5 * b), Vec3::new(x0 + h, y0 + length - 0.5 * b, 0.5 * b));
    let end = Affine3A::from_rotation_z(-0.5 * PI);
    for y in [y0 + 0.5 * b, y0 + length - 0.5 * b] {
        s.append(&cylinder(0.5 * b, 0.0, h, 0.2 * MM, 24).transformed(Affine3A::from_translation(Vec3::new(x0, y, 0.0)) * end));
    }
    s
}

fn crown_at(crown: f32, u: f32) -> f32 {
    crown * (1.0 - u * u)
}

fn shaft_for(diameter: f32) -> f32 {
    match diameter as u32 {
        0..=100 => 25.0,
        101..=140 => 30.0,
        141..=170 => 40.0,
        171..=230 => 50.0,
        _ => 60.0,
    }
}

fn bearing_outside(d: f32) -> f32 {
    match d as u32 {
        0..=20 => 47.0,
        21..=25 => 52.0,
        26..=30 => 62.0,
        31..=35 => 72.0,
        36..=40 => 80.0,
        41..=45 => 85.0,
        46..=50 => 90.0,
        _ => 110.0,
    }
}

pub fn conveyor_drum(rng: &mut Rng) -> Part {
    ConveyorDrum::sample(rng).build(rng)
}

pub fn conveyor_roller(rng: &mut Rng) -> Part {
    ConveyorRoller::sample(rng).build(rng)
}
