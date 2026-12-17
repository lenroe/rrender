mod cylinder;
mod hydraulic;
mod service;
mod terminal;

use std::ops::Range;

use glam::{Vec2, Vec3};
use rrender_model::Rng;

use crate::Part;
use crate::assemblies::fasteners::Fasteners;
use crate::assembly::{Assembly, AssemblyKind, Dressing};
use crate::cabling::kinds::TubeMaterial;
use crate::cabling::path::{bundle_radius, length, rounded, section};
use crate::cabling::{Cable, CableExit, End, Lay, Via, bundle, dress, layout};
use crate::detail::Detail;
use crate::families::fluid::lathe::Thread;
use crate::families::fluid::{FittingStud, PipeThread, PortThread};
use crate::families::pneumatics::PushIn;
use crate::families::screws::Coating;
use crate::metric::MM;

pub const KINDS: &[AssemblyKind] = &[
    AssemblyKind {
        name: "valve_terminal",
        description: "Valve terminal: manifold (bar or modular sub-bases) with 2–12 valves, end plates, fittings, silencers, multipin connector, on a DIN rail; tubes and the multipin cable bundled to the bench",
        generate: terminal::valve_terminal,
    },
    AssemblyKind {
        name: "service_unit",
        description: "Modular air service unit: shut-off valve, filter-regulator with gauge, lubricator, soft-start, joined by connector jaws, wall or panel bracket; supply and outlet tubes",
        generate: service::service_unit,
    },
    AssemblyKind {
        name: "cylinder_unit",
        description: "ISO 15552 cylinder with feet, flange or pivot mounting, rod clevis or eye with pin, fittings or flow controls, slot sensors with their cables or M8 pigtails; tubes tied together",
        generate: cylinder::cylinder_unit,
    },
    AssemblyKind {
        name: "hydraulic_block",
        description: "Hydraulic manifold or subplate with ISO 4401 valves on sandwich plates, cartridge valves, plugs, gauge, crimped hose fittings with their hoses, on a base plate; solenoid cables",
        generate: hydraulic::hydraulic_block,
    },
];

fn kit(rng: &mut Rng) -> Fasteners {
    Fasteners::sample(rng, &[(Coating::BlackOxide, 5.0), (Coating::Zinc, 3.0), (Coating::Stainless, 2.0)], Detail::Full)
}

pub(super) fn stud_for(t: PortThread) -> FittingStud {
    match t {
        PortThread::M3 => FittingStud { name: "M3".into(), thread: Thread::metric(3.0, 0.5), length: 3.5 * MM, hex: 6.0 * MM, seal: true },
        PortThread::M5 => FittingStud { name: "M5".into(), thread: Thread::metric(5.0, 0.8), length: 4.5 * MM, hex: 8.0 * MM, seal: true },
        PortThread::M7 => FittingStud { name: "M7".into(), thread: Thread::metric(7.0, 1.0), length: 6.0 * MM, hex: 10.0 * MM, seal: true },
        PortThread::G(p) => FittingStud {
            name: p.designation(PipeThread::G),
            thread: p.thread(PipeThread::G, true, 0.0, 1.0),
            length: p.length * MM * 0.8,
            hex: p.hex * MM,
            seal: true,
        },
    }
}

fn silencer_size(t: PortThread) -> usize {
    match t {
        PortThread::G(p) => (p.index() + 1).min(4),
        _ => 0,
    }
}

fn plug_size(t: PortThread) -> usize {
    match t {
        PortThread::G(p) => (2 * p.index()).min(12),
        _ => 0,
    }
}

fn tube_for(t: PortThread) -> f32 {
    MM * match t {
        PortThread::M3 | PortThread::M5 => 4.0,
        PortThread::M7 => 6.0,
        PortThread::G(p) => [6.0, 8.0, 10.0, 12.0, 16.0][p.index().min(4)],
    }
}

#[derive(Clone, Copy, Debug)]
struct Tubing {
    material: TubeMaterial,
    colors: [Vec3; 2],
}

impl Tubing {
    fn sample(rng: &mut Rng) -> Self {
        let material = if rng.chance(0.75) { TubeMaterial::Pu } else { TubeMaterial::Pa };
        let first = material.color(rng);
        let second = if rng.chance(0.25) { material.color(rng) } else { first };
        Self { material, colors: [first, second] }
    }

    fn tube(&self, od: f32, line: usize) -> Cable {
        Cable::tube(od, self.material, self.colors[line % 2])
    }
}

fn tube_end(exit: &CableExit) -> End {
    exit.end(0.6 * PushIn::new(exit.diameter).depth)
}

fn floor(a: &Assembly) -> f32 {
    a.members.iter().map(|m| a.parts[m.part].bounds().transform(&m.at).min.y).fold(f32::INFINITY, f32::min)
}

fn trail(from: End, via: &[Via], rest: f32, cable: &Cable, lay: &Lay, rng: &mut Rng) -> (Vec<Vec3>, Vec3) {
    let Some((last, before)) = via.split_last() else {
        return (layout::hang(from, rest, cable, lay, rng), from.at);
    };
    let jitter = Vec3::new(rng.range(&(-1.0..1.0)), rng.range(&(-1.0..1.0)), rng.range(&(-1.0..1.0)));
    let at = last.at + last.room * jitter;
    let prev = before.last().map_or(from.at, |v| v.at);
    let heading = (at - prev).normalize_or(from.dir);
    let mut path = layout::route(from, before, End::new(at, -heading), cable, lay, rng);
    let tail = layout::hang(End::new(at, heading), rest, cable, lay, rng);
    path.extend_from_slice(&tail[1..]);
    (layout::settle(&path, cable, lay, [1.5 * cable.diameter, 0.0]), at)
}

fn dress_leaving(a: &mut Assembly, path: &[Vec3], at: Vec3, cable: &Cable, needs: &[usize], unless: &[usize], rng: &mut Rng) {
    let k = (0..path.len()).min_by(|&i, &j| path[i].distance_squared(at).total_cmp(&path[j].distance_squared(at))).unwrap_or(0);
    let k = k.min(path.len().saturating_sub(2));
    if k > 0 {
        a.dress(Dressing::new(cable.laid(&path[..=k], Vec3::Y, rng), needs).unless(unless));
    }
    let Some(&next) = path.get(k + 1) else { return };
    let onward = CableExit::new(path[k], next - path[k], cable.diameter);
    a.dress(Dressing::new(cable.laid(&path[k..], Vec3::Y, rng), needs).unless(unless).external(onward, cable.clone()));
}

struct Run {
    from: End,
    via: Vec<Via>,
    cable: Cable,
    needs: Vec<usize>,
}

fn harness(a: &mut Assembly, runs: Vec<Run>, corners: &[Vec3], tie_pitch: f32, tail: Range<f32>, lay: &Lay, rng: &mut Rng) {
    if runs.is_empty() {
        return;
    }
    let mean_r = runs.iter().map(|r| 0.5 * r.cable.diameter).sum::<f32>() / runs.len() as f32;
    let stiffest = runs.iter().map(|r| r.cable.min_bend).fold(0.0, f32::max);
    let r_bundle = bundle_radius(runs.len(), mean_r);
    let guide = Cable { diameter: 2.0 * r_bundle, min_bend: stiffest.max(2.0 * r_bundle), stiffness: 0.6, ..runs[0].cable.clone() };
    let spine = layout::settle(&rounded(corners, 1.5 * guide.min_bend), &guide, lay, [0.0, 0.0]);
    let spine_len = length(&spine);
    let strands: Vec<bundle::Strand> = runs
        .iter()
        .map(|r| {
            let leave = if lay.outlier(0.4, rng) { spine_len * rng.range(&(0.55..0.95)) } else { spine_len };
            let enter = Vec2::from_angle(rng.range(&(0.0..std::f32::consts::TAU))) * r_bundle * rng.f32().sqrt();
            bundle::Strand { radius: 0.5 * r.cable.diameter, join: rng.range(&(0.0..(0.15 * spine_len).min(0.04))), leave, enter }
        })
        .collect();
    let ties = bundle::tie_stations(0.05 * spine_len + 15.0 * MM, 0.92 * spine_len, tie_pitch, lay, rng);
    let laid = bundle::lay(&spine, Vec3::Y, &strands, &ties, lay, rng);
    let up = -lay.down;
    let mut all = Vec::new();
    for (run, path) in runs.into_iter().zip(&laid.paths) {
        all.extend_from_slice(&run.needs);
        if path.len() < 2 {
            continue;
        }
        let into = (path[1] - path[0]).normalize_or(Vec3::X);
        let mut whole = layout::route(run.from, &run.via, End::new(path[0], -into), &run.cable, lay, rng);
        whole.extend_from_slice(&path[1..]);
        let n = whole.len();
        let heading = (whole[n - 1] - whole[n - 2]).normalize_or(into);
        let turn = if lay.outlier(0.15, rng) { rng.range(&(2.0..2.8)) } else { rng.range(&(-0.6..0.6)) };
        let heading = glam::Quat::from_axis_angle(up, turn * if rng.chance(0.5) { 1.0 } else { -1.0 }) * heading;
        let free = whole[n - 1];
        let tail = layout::hang(End::new(free, heading), rng.range(&tail), &run.cable, lay, rng);
        whole.extend_from_slice(&tail[1..]);
        let whole = layout::settle(&whole, &run.cable, lay, [1.5 * run.cable.diameter, 0.0]);
        dress_leaving(a, &whole, free, &run.cable, &run.needs, &[], rng);
    }
    all.sort_unstable();
    all.dedup();
    let mut part = Part::new("dressing", "Bundle ties");
    if lay.tidiness > 0.6 && rng.chance(0.3) {
        let from = strands.iter().map(|s| s.join).fold(0.0, f32::max) + 20.0 * MM;
        let to = strands.iter().map(|s| s.leave).fold(f32::MAX, f32::min) - 20.0 * MM;
        if to > from + 0.05 {
            let pitch = rng.range(&(12.0..25.0)) * MM;
            let wrap = section(&spine, from, to);
            let color = *rng.choose(&[Vec3::splat(0.02), Vec3::splat(0.02), Vec3::new(0.8, 0.8, 0.78)]);
            dress::spiral_wrap(&mut part, &wrap, 1.15 * r_bundle, pitch, color, rng);
        }
    } else {
        let color = rng.chance(0.7).then(|| *rng.choose(&[Vec3::new(0.82, 0.8, 0.72), Vec3::splat(0.025)]));
        for at in &laid.ties {
            dress::tie(&mut part, at, &[], color, lay, rng);
        }
    }
    if !part.pieces.is_empty() {
        a.dress(Dressing::new(part, &all));
    }
}
