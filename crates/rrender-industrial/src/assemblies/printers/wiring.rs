use glam::{Vec2, Vec3};

use super::Kit;
use crate::Part;
use crate::cabling::bundle::{self, Strand};
use crate::cabling::kinds::{Jacket, Section};
use crate::cabling::path::{bundle_radius, length, rounded};
use crate::cabling::{Cable, End, Via, dress, layout};
use crate::families::electrical::ral;
use crate::metric::MM;

#[derive(Clone, Copy, Debug)]
pub(crate) enum Sleeve {
    Braid(Vec3),
    Spiral(Vec3),
}

#[derive(Clone, Debug)]
pub(crate) struct Wire {
    pub link: usize,
    pub cable: Cable,
    pub from: End,
    pub via: Vec<Via>,
    pub member: usize,
    pub needs: Vec<usize>,
    pub sleeve: Option<Sleeve>,
    pub up: Vec3,
}

impl Wire {
    pub fn new(link: usize, cable: Cable, from: End, via: &[Via], member: usize) -> Self {
        Self { link, cable, from, via: via.to_vec(), member, needs: Vec::new(), sleeve: None, up: Vec3::Y }
    }
}

#[derive(Clone, Debug)]
pub(crate) struct Cables {
    pub stepper: Cable,
    pub switch: Cable,
}

impl Cables {
    pub fn sample(rng: &mut rrender_model::Rng) -> Self {
        let d = rng.range(&(3.4..4.6)) * MM;
        let color = *rng.choose(&[ral::BLACK, ral::BLACK, ral::BLACK, Vec3::splat(0.3), Vec3::splat(0.75)]);
        let stepper = lead(format!("Stepper cable 4 × 0.2 mm², Ø{:.1} mm", d / MM), d, color, Jacket::Pvc);
        let d = rng.range(&(2.0..2.8)) * MM;
        let color = *rng.choose(&[ral::BLACK, ral::BLACK, Vec3::splat(0.75), Vec3::new(0.6, 0.02, 0.02)]);
        let switch = lead(format!("Endstop cable 3 × 0.14 mm², Ø{:.1} mm", d / MM), d, color, Jacket::Pvc);
        Self { stepper, switch }
    }
}

fn lying(lay: &crate::cabling::Lay, cable: &Cable) -> crate::cabling::Lay {
    match cable.section {
        Section::Ribbon { ways } => crate::cabling::Lay { floor: lay.floor.map(|f| f + 0.5 * ways as f32 * 1.27 * MM), ..*lay },
        _ => *lay,
    }
}

pub(crate) fn lead(name: impl Into<String>, diameter: f32, color: Vec3, jacket: Jacket) -> Cable {
    Cable { name: name.into(), jacket, min_bend: 4.0 * diameter, stiffness: 0.25, ..Cable::lead(diameter, color) }
}

impl Kit<'_> {
    pub fn wire(&mut self, wire: Wire) {
        self.wires.push(wire);
    }

    pub fn wire_board(&mut self, ebox: usize, entry: End, across: Vec3) {
        let wires = std::mem::take(&mut self.wires);
        let lay = self.lay;
        let depth = across.cross(entry.dir).normalize_or(Vec3::Z);
        let mouth = |rng: &mut rrender_model::Rng| {
            End::new(
                entry.at + across * rng.range(&(-12.0..12.0)) * MM + depth * rng.range(&(-4.0..4.0)) * MM - entry.dir * 8.0 * MM,
                entry.dir,
            )
        };
        let (fixed, moving): (Vec<Wire>, Vec<Wire>) =
            wires.into_iter().partition(|w| w.link == 0 && w.sleeve.is_none() && !matches!(w.cable.section, Section::Ribbon { .. }));
        for w in &moving {
            let to = mouth(self.rng);
            let mut via = w.via.clone();
            via.push(Via::at(entry.at + entry.dir * self.rng.range(&(0.04..0.1))).room(Vec3::splat(0.025)));
            let path = layout::route(w.from, &via, to, &w.cable, &lying(&lay, &w.cable), self.rng);
            self.lay_wire(w, &path, ebox);
        }
        if fixed.is_empty() {
            return;
        }
        let mean_r = fixed.iter().map(|w| 0.5 * w.cable.diameter).sum::<f32>() / fixed.len() as f32;
        let r_bundle = bundle_radius(fixed.len(), mean_r);
        let toward = fixed.iter().map(|w| w.from.at - entry.at).sum::<Vec3>();
        let toward = (toward - entry.dir * toward.dot(entry.dir)).normalize_or(across);
        let bend = entry.at + entry.dir * self.rng.range(&(0.03..0.07));
        let end = bend + toward * self.rng.range(&(0.05..0.14)) + entry.dir * self.rng.range(&(0.0..0.03));
        let inside = entry.at - entry.dir * 10.0 * MM;
        let girth = Cable { diameter: 2.0 * (1.4 * r_bundle + 2.0 * MM), ..fixed[0].cable.clone() };
        let spine = layout::settle(&rounded(&[end, bend, entry.at, inside], 4.0 * r_bundle + 8.0 * MM), &girth, &lay, [0.0, 0.0]);
        let spine_len = length(&spine);
        let strands: Vec<Strand> = fixed
            .iter()
            .map(|w| Strand {
                radius: 0.5 * w.cable.diameter,
                join: self.rng.range(&(0.0..0.3)) * spine_len,
                leave: spine_len,
                enter: Vec2::from_angle(self.rng.range(&(0.0..std::f32::consts::TAU))) * self.rng.range(&(0.0..1.0)) * r_bundle,
            })
            .collect();
        let last_join = strands.iter().map(|s| s.join).fold(0.0, f32::max);
        let ties = if self.lay.outlier(0.4, self.rng) {
            Vec::new()
        } else {
            let out = spine_len - length(&[entry.at, inside]) - 6.0 * MM;
            bundle::tie_stations(last_join + 8.0 * MM, out, self.rng.range(&(30.0..70.0)) * MM, &lay, self.rng)
        };
        let laid = bundle::lay(&spine, Vec3::Y, &strands, &ties, &lay, self.rng);
        let mut members = vec![ebox];
        for (w, path) in fixed.iter().zip(&laid.paths) {
            if path.len() < 2 {
                continue;
            }
            let into = (path[1] - path[0]).normalize_or(entry.dir);
            let breakout = layout::route(w.from, &w.via, End::new(path[0], -into), &w.cable, &lay, self.rng);
            let mut whole = breakout;
            whole.extend_from_slice(&path[1..]);
            self.lay_wire(w, &whole, ebox);
            members.push(w.member);
            members.extend_from_slice(&w.needs);
        }
        let mut part = Part::new("dressing", format!("ties on {} printer cables", fixed.len()));
        if self.rng.chance(0.2) && ties.len() >= 2 {
            let color = *self.rng.choose(&[Vec3::splat(0.02), Vec3::splat(0.8)]);
            let from = ties[0] - 5.0 * MM;
            let to = ties[ties.len() - 1] + 5.0 * MM;
            let along = crate::cabling::path::section(&spine, from, to);
            dress::spiral_wrap(&mut part, &along, r_bundle * 1.15, self.rng.range(&(12.0..20.0)) * MM, color, self.rng);
        } else {
            let color = self.rng.chance(0.7).then(|| *self.rng.choose(&[Vec3::new(0.82, 0.8, 0.72), Vec3::splat(0.025)]));
            for at in &laid.ties {
                dress::tie(&mut part, at, &[], color, &lay, self.rng);
            }
        }
        if !part.pieces.is_empty() {
            members.sort_unstable();
            members.dedup();
            self.a.dress(crate::assembly::Dressing::new(part, &members));
        }
    }

    fn lay_wire(&mut self, w: &Wire, path: &[Vec3], ebox: usize) {
        let lay = self.lay;
        let mut needs = vec![w.member, ebox];
        needs.extend_from_slice(&w.needs);
        let mut alone = vec![w.member];
        alone.extend_from_slice(&w.needs);
        let long = (length(path) * self.rng.range(&(0.3..0.7))).min(0.4);
        let hanging = layout::hang(w.from, long, &w.cable, &lying(&lay, &w.cable), self.rng);
        match w.sleeve {
            None => {
                for (path, needs, unless) in [(path, &needs, &[][..]), (&hanging[..], &alone, &[ebox][..])] {
                    let part = w.cable.laid(path, w.up, self.rng);
                    self.a.dress(crate::assembly::Dressing::new(part, needs).unless(unless).on_link(w.link));
                }
            }
            Some(sleeve) => {
                for (path, needs, unless) in [(path, &needs, &[][..]), (&hanging[..], &alone, &[ebox][..])] {
                    let mut part = Part::new("dressing", w.cable.name.clone());
                    loom(&mut part, path, &w.cable, sleeve, self.rng);
                    self.a.dress(crate::assembly::Dressing::new(part, needs).unless(unless).on_link(w.link));
                }
            }
        }
    }
}

pub(crate) fn loom(part: &mut Part, path: &[Vec3], cable: &Cable, sleeve: Sleeve, rng: &mut rrender_model::Rng) {
    let r = 0.5 * cable.diameter;
    match sleeve {
        Sleeve::Braid(color) => dress::braid(part, path, (r - 0.4 * MM) / 1.08, color, rng),
        Sleeve::Spiral(color) => {
            let inner = r - 1.1 * MM;
            Cable { diameter: 2.0 * inner, ..cable.clone() }.add(part, path, Vec3::Y, rng);
            dress::spiral_wrap(part, path, inner, rng.range(&(8.0..14.0)) * MM, color, rng);
        }
    }
}
