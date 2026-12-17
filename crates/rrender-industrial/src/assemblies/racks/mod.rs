mod cabinets;
mod frames;
mod ports;

pub use cabinets::{CabinetBuild, ServerCabinet};
pub use ports::racked_switch;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;

use super::fasteners::{self, along, screw_at};
use crate::assembly::{Assembly, AssemblyKind, Dressing};
use crate::cabling::path::length;
use crate::cabling::{Cable, CableExit, Lay, Via, layout};
use crate::detail::Detail;
use crate::families::networking::{RackRail, RackThread, RailHoles, U};
use crate::families::nuts::CageNut;
use crate::families::screws::Coating;
use crate::families::washers::CupWasher;
use crate::hull;

pub const KINDS: &[AssemblyKind] = &[
    AssemblyKind {
        name: "network_rack",
        description: "Wall-mounted network cabinet, 6–15 U: rails, patch panels with jacks, cable manager, switches, PDU, blanking panels, patch cords, side panels, door",
        generate: cabinets::network_rack,
    },
    AssemblyKind {
        name: "open_frame_rack",
        description: "Open two-post or four-post rack frame: uprights on feet or bolted frames, patch panels, cable managers, switches, shelves, PDU, patch cords",
        generate: frames::open_frame_rack,
    },
    AssemblyKind {
        name: "server_rack",
        description: "42–48 U server cabinet on feet or castors: rails, top-of-rack patch panels and switches, vertical PDUs and power cords, blanking panels, shelves, doors, roof",
        generate: cabinets::server_rack,
    },
    AssemblyKind {
        name: "populated_switch",
        description: "1U switch with RJ45 patch cords, transceivers with fiber cords, DAC cables and power cords in some of its ports",
        generate: ports::populated_switch,
    },
    AssemblyKind {
        name: "patch_panel_assembly",
        description: "Patch panel with keystone or fixed jacks, its cables run back to the lacing bar and tied, patch cords in front",
        generate: ports::patch_panel_assembly,
    },
];

pub(super) fn mostly_closed(a: &mut Assembly, m: usize, rest: f32) {
    let names: Vec<String> = a.parts[a.members[m].part].articulation.joints.iter().map(|j| j.name.clone()).collect();
    for name in names {
        a.joint_rest(m, &name, rest);
    }
}

pub(super) struct Rack {
    pub a: Assembly,
    pub origin: Affine3A,
    pub units: u32,
    pub rails: Vec<usize>,
    pub collide_devices: bool,
    taken: Vec<bool>,
    screw: usize,
    washer: Option<(usize, f32)>,
    cage: Option<usize>,
}

impl Rack {
    pub fn new(mut a: Assembly, origin: Affine3A, units: u32, rail: &RackRail, rails: Vec<usize>, rng: &mut Rng) -> Self {
        let thread = match rail.holes {
            RailHoles::Tapped(t) => t,
            RailHoles::Square => *rng.choose(&[RackThread::M6, RackThread::M6, RackThread::M6, RackThread::Unf10_32]),
        };
        let square = matches!(rail.holes, RailHoles::Square);
        let spec = thread.screw(square, rng);
        let screw = a.part_keyed(format!("{spec:?}"), || spec.build_with(Detail::Plain, rng));
        let washer = rng.chance(0.5).then(|| {
            let w = CupWasher::of(thread.size(), rng);
            (a.part_keyed(format!("{w:?}"), || w.build(rng)), w.seat())
        });
        let cage = square.then(|| {
            let coating = if rng.chance(0.7) { Coating::Zinc } else { Coating::BlackZincNickel };
            let nut = CageNut { size: thread.size(), rail: rail.thickness / crate::metric::MM, coating };
            a.part_keyed(format!("{nut:?}"), || nut.build_with(Detail::Plain, rng))
        });
        Self { a, origin, units, rails, collide_devices: true, taken: vec![false; units as usize], screw, washer, cage }
    }

    pub fn unit(&self, unit: u32) -> Affine3A {
        self.origin * Affine3A::from_translation(Vec3::Y * (unit - 1) as f32 * U)
    }

    pub fn free(&self, unit: u32, units: u32) -> bool {
        unit >= 1 && unit + units - 1 <= self.units && (unit..unit + units).all(|u| !self.taken[(u - 1) as usize])
    }

    pub fn free_units(&self) -> Vec<u32> {
        (1..=self.units).filter(|&u| !self.taken[(u - 1) as usize]).collect()
    }

    fn take(&mut self, unit: u32, units: u32) {
        for u in unit..unit + units {
            self.taken[(u - 1) as usize] = true;
        }
    }

    pub fn mount(&mut self, part: usize, unit: u32, units: u32, holes: &[Vec2], ear: f32, after: &[usize]) -> usize {
        let at = self.unit(unit);
        let mut deps: Vec<usize> = self.rails.iter().chain(after).copied().collect();
        if let Some(cage) = self.cage {
            for h in holes {
                deps.push(fasteners::place(&mut self.a, 0, cage, at * along(h.extend(0.0), Vec3::Z), &self.rails));
            }
        }
        let device = self.a.place(part, at, &deps);
        if self.collide_devices {
            self.a.collide_box(device);
        } else {
            self.a.uncollided(device);
        }
        self.fix(at, holes, ear, device);
        self.take(unit, units);
        device
    }

    pub fn insert(&mut self, sub: Assembly, unit: u32, units: u32, holes: &[Vec2], after: &[usize]) -> Vec<usize> {
        let at = self.unit(unit);
        let mut deps: Vec<usize> = self.rails.iter().chain(after).copied().collect();
        if let Some(cage) = self.cage {
            for h in holes {
                deps.push(fasteners::place(&mut self.a, 0, cage, at * along(h.extend(0.0), Vec3::Z), &self.rails));
            }
        }
        let members = self.a.insert(sub, at, 0, &deps);
        self.take(unit, units);
        members
    }

    fn fix(&mut self, at: Affine3A, holes: &[Vec2], ear: f32, device: usize) {
        for h in holes {
            let face = h.extend(ear);
            let mut deps = vec![device];
            let mut head = face;
            if let Some((w, seat)) = self.washer {
                deps = vec![fasteners::place(&mut self.a, 0, w, at * along(face, Vec3::Z), &deps)];
                head += Vec3::Z * seat;
            }
            fasteners::place(&mut self.a, 0, self.screw, at * screw_at(head, Vec3::NEG_Z), &deps);
        }
    }
}

pub(super) fn screw_holes(holes: &[Vec2], units: u32, all: bool) -> Vec<Vec2> {
    if all || units >= 2 {
        let top = holes.iter().map(|h| h.y).fold(f32::MIN, f32::max);
        let bottom = holes.iter().map(|h| h.y).fold(f32::MAX, f32::min);
        holes.iter().copied().filter(|h| all || h.y == top || h.y == bottom).collect()
    } else {
        let bottom = holes.iter().map(|h| h.y).fold(f32::MAX, f32::min);
        holes.iter().copied().filter(|h| h.y == bottom).collect()
    }
}

#[derive(Clone, Copy)]
pub(super) struct CordEnd {
    pub part: usize,
    pub at: Affine3A,
    pub exit: CableExit,
    pub link: usize,
}

impl CordEnd {
    fn exit(&self) -> CableExit {
        self.exit.placed(self.at)
    }

    fn across(&self) -> Vec3 {
        self.at.transform_vector3(Vec3::X)
    }
}

fn inside(exit: &CableExit) -> f32 {
    0.5 * exit.diameter
}

pub(super) fn cord(
    a: &mut Assembly,
    ends: [CordEnd; 2],
    after: [&[usize]; 2],
    via: &[Via],
    cable: &Cable,
    lay: &Lay,
    rng: &mut Rng,
) -> [usize; 2] {
    let pa = fasteners::place(a, ends[0].link, ends[0].part, ends[0].at, after[0]);
    let pb = fasteners::place(a, ends[1].link, ends[1].part, ends[1].at, after[1]);
    let (ea, eb) = (ends[0].exit(), ends[1].exit());
    let path = layout::route(ea.end(inside(&ea)), via, eb.end(inside(&eb)), cable, lay, rng);
    let up = ends[0].across();
    a.dress(Dressing::new(cable.laid(&path, up, rng), &[pa, pb]));
    let long = length(&path).min(1.2);
    for (end, exit, plug, other) in [(&ends[0], ea, pa, pb), (&ends[1], eb, pb, pa)] {
        let hanging = layout::hang(exit.end(inside(&exit)), long * rng.range(&(0.5..1.0)), cable, lay, rng);
        a.dress(Dressing::new(cable.laid(&hanging, end.across(), rng), &[plug]).unless(&[other]));
    }
    [pa, pb]
}

#[allow(clippy::too_many_arguments)]
pub(super) fn loose_cord(
    a: &mut Assembly,
    end: CordEnd,
    after: &[usize],
    free: Option<(usize, CableExit)>,
    long: f32,
    cable: &Cable,
    lay: &Lay,
    rng: &mut Rng,
) -> Vec<usize> {
    let plug = fasteners::place(a, end.link, end.part, end.at, after);
    let exit = end.exit();
    let rest = match (free, lay.floor) {
        (Some(_), Some(floor)) => lay.with_floor(floor + 0.6 * cable.diameter.max(5.0e-3)),
        _ => *lay,
    };
    let path = layout::hang(exit.end(inside(&exit)), long, cable, &rest, rng);
    let up = end.across();
    a.dress(Dressing::new(cable.laid(&path, up, rng), &[plug]));
    let mut plugs = vec![plug];
    if let Some((part, own)) = free {
        let tip = CableExit::at_end(&path, up, own.diameter);
        let tip = CableExit { at: tip.at * Affine3A::from_translation(Vec3::Z * inside(&own)), ..tip };
        let roll = if matches!(cable.section, crate::cabling::kinds::Section::Twin { .. }) {
            0.0
        } else {
            rng.range(&(0.0..std::f32::consts::TAU))
        };
        plugs.push(fasteners::place(a, 0, part, tip.mate(&own, roll), &[plug]));
    }
    plugs
}

pub(super) fn input_cord(a: &mut Assembly, pdu: usize, exit: CableExit, to: crate::cabling::End, lay: &Lay, rng: &mut Rng) -> Cable {
    let cable = Cable {
        name: format!("PDU input cable H07RN-F 3G2.5, Ø{:.1} mm", exit.diameter / crate::metric::MM),
        ..Cable::power_cord(exit.diameter, glam::Vec3::splat(0.02))
    };
    let path = layout::route(exit.end(inside(&exit)), &[], to, &cable, &Lay { inside: None, ..*lay }, rng);
    a.dress(Dressing::new(cable.laid(&path, exit.at.transform_vector3(Vec3::X), rng), &[pdu]));
    cable
}

pub(super) fn box_round(points: &[Vec3], r: f32) -> hull::Hull {
    let (lo, hi) = points.iter().fold((Vec3::MAX, Vec3::MIN), |(lo, hi), p| (lo.min(*p), hi.max(*p)));
    hull::cuboid(lo - Vec3::splat(r), hi + Vec3::splat(r))
}
