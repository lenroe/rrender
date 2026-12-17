mod chips;
mod kits;

use std::f32::consts::PI;
use std::ops::Range;

use glam::{Affine3A, Quat, Vec2, Vec3};
use rrender_model::Rng;

use super::lying;
use crate::assembly::{Assembly, AssemblyKind};
use crate::metric::MM;
use crate::sdf::Sdf;
use crate::{Kind, Part, finish, hull};

pub const KINDS: &[AssemblyKind] = &[
    AssemblyKind {
        name: "parts_tray",
        description: "Molded tray with a grid of pockets, each holding a small part lying flat",
        generate: parts_tray,
    },
    AssemblyKind {
        name: "kit_tray",
        description: "Kit of parts for one assembly: a foam insert in a Euro kitting tray, or a kit blister tray",
        generate: kits::kit_tray,
    },
    AssemblyKind {
        name: "assortment_case",
        description: "Assortment box with screws, nuts, washers and pins sorted into compartments or insert boxes; hinged lid",
        generate: kits::assortment_case,
    },
    AssemblyKind {
        name: "chip_tray",
        description: "JEDEC matrix tray filled with ICs (QFP, TSOP, PLCC, QFN, BGA), one per pocket",
        generate: chips::chip_tray,
    },
    AssemblyKind {
        name: "tray_stack",
        description: "Stack of filled JEDEC trays with an empty cover tray, strapped",
        generate: chips::tray_stack,
    },
    AssemblyKind {
        name: "tape_and_reel",
        description: "Tape reel with carrier tape wound on, its free end's pockets holding SMD components",
        generate: chips::tape_and_reel,
    },
];

const BUDGET: usize = 1_100_000;

const FASTENERS: &[&str] = &["screws", "nuts", "washers", "pins"];

fn pick(rng: &mut Rng, families: &[&str], length: Range<f32>, tall: f32, triangles: usize) -> (Part, Quat, Vec3) {
    let kinds: Vec<&Kind> = families.iter().filter_map(|f| crate::family(f)).flat_map(|k| k.iter()).collect();
    let mut best: Option<(f32, (Part, Quat, Vec3))> = None;
    for _ in 0..80 {
        let part = rng.choose(&kinds).generate(rng);
        if !part.articulation.is_rigid() || part.triangle_count() > triangles {
            continue;
        }
        let (q, s) = lying(&part);
        let miss = (length.start - s.x).max(s.x - length.end).max(s.y - tall).max(0.0);
        if miss == 0.0 {
            return (part, q, s);
        }
        if best.as_ref().is_none_or(|(m, _)| miss < *m) {
            best = Some((miss, (part, q, s)));
        }
    }
    best.expect("a rigid part in the families").1
}

#[derive(Clone, Copy)]
struct Footprint2 {
    center: Vec2,
    half: Vec2,
    axes: [Vec2; 2],
}

impl Footprint2 {
    fn overlaps(&self, o: &Footprint2) -> bool {
        let d = o.center - self.center;
        self.axes.iter().chain(&o.axes).all(|&n| {
            let reach = |f: &Footprint2| f.half.x * f.axes[0].dot(n).abs() + f.half.y * f.axes[1].dot(n).abs();
            d.dot(n).abs() <= reach(self) + reach(o)
        })
    }
}

fn scatter(rng: &mut Rng, q: Quat, size: Vec3, count: usize, center: Vec2, room: Vec2, floor: f32) -> Vec<Affine3A> {
    let mut placed: Vec<Footprint2> = Vec::new();
    let mut frames = Vec::new();
    let half = 0.5 * Vec2::new(size.x, size.z);
    for _ in 0..count * 20 {
        if frames.len() == count {
            break;
        }
        let yaw = rng.range(&(0.0..PI));
        let turn = Quat::from_rotation_y(yaw);
        let ax = turn * Vec3::X;
        let az = turn * Vec3::Z;
        let axes = [Vec2::new(ax.x, ax.z), Vec2::new(az.x, az.z)];
        let extent = Vec2::new(half.x * axes[0].x.abs() + half.y * axes[1].x.abs(), half.x * axes[0].y.abs() + half.y * axes[1].y.abs());
        let free = 0.5 * room - extent;
        if free.min_element() < 0.0 {
            continue;
        }
        let at = center + Vec2::new(rng.range(&(-free.x..free.x + 1e-6)), rng.range(&(-free.y..free.y + 1e-6)));
        let f = Footprint2 { center: at, half: half + Vec2::splat(0.3 * MM), axes };
        if placed.iter().any(|o| o.overlaps(&f)) {
            continue;
        }
        placed.push(f);
        frames.push(Affine3A::from_rotation_translation(turn * q, Vec3::new(at.x, floor + 0.5 * size.y, at.y)));
    }
    frames
}

const TRAY_FAMILIES: &[&str] = &["screws", "nuts", "washers", "pins", "bearings", "seals", "transmission"];

fn parts_tray(rng: &mut Rng) -> Assembly {
    let (part, turn, size) = pick(rng, TRAY_FAMILIES, 8.0 * MM..70.0 * MM, 40.0 * MM, 80_000);
    let gap = rng.range(&(1.0..4.0)) * MM;
    let wall = rng.range(&(2.0..5.0)) * MM;
    let pocket = Vec3::new(size.x + 2.0 * gap, size.y * rng.range(&(0.6..1.0)), size.z + 2.0 * gap);
    let pitch = Vec3::new(pocket.x + wall, 0.0, pocket.z + wall);
    let columns = ((rng.range(&(0.12..0.3)) / pitch.x) as u32).clamp(2, 12);
    let rows = ((rng.range(&(0.1..0.25)) / pitch.z) as u32).clamp(2, 10);
    let rim = rng.range(&(5.0..12.0)) * MM;
    let floor = rng.range(&(1.5..3.0)) * MM;
    let height = pocket.y + floor;
    let outer = Vec3::new(columns as f32 * pitch.x - wall + 2.0 * rim, height, rows as f32 * pitch.z - wall + 2.0 * rim);

    let corner = Vec3::new(-0.5 * outer.x + rim + 0.5 * pocket.x, height, -0.5 * outer.z + rim + 0.5 * pocket.z);
    let center = |c: u32, r: u32| corner + Vec3::new(c as f32 * pitch.x, 0.0, r as f32 * pitch.z);
    let radius = (0.15 * pocket.x.min(pocket.z)).min(2.0 * MM);
    let block = Sdf::rounded_box(Vec3::new(0.0, 0.5 * height, 0.0), outer, rim.min(4.0 * MM));
    let cut = Sdf::rounded_box(corner + Vec3::new(0.0, 0.5 * floor, 0.0), Vec3::new(pocket.x, pocket.y + floor, pocket.z), radius)
        .repeat(Vec3::new(pitch.x, 0.0, 0.0), columns)
        .repeat(Vec3::new(0.0, 0.0, pitch.z), rows);
    let shape = (block - cut).mesh((0.25 * wall).clamp(0.5 * MM, 1.0 * MM));

    let (plastic, color) = match rng.below(6) {
        0..=2 => ("ESD black", Vec3::splat(rng.range(&(0.015..0.035)))),
        3 => ("blue", Vec3::new(0.05, 0.12, 0.35)),
        4 => ("gray", Vec3::splat(rng.range(&(0.25..0.45)))),
        _ => ("natural", Vec3::new(0.8, 0.8, 0.76)),
    };
    let mut tray = Part::new("parts_tray", format!("Parts tray {columns}×{rows}, {plastic}"));
    let slot = tray.material(finish::molded(rng, color));
    tray.add(slot, &shape);
    let (hx, hz) = (0.5 * outer.x, 0.5 * outer.z);
    for (min, max) in [
        (Vec3::new(-hx, 0.0, -hz), Vec3::new(hx, height, -hz + rim)),
        (Vec3::new(-hx, 0.0, hz - rim), Vec3::new(hx, height, hz)),
        (Vec3::new(-hx, 0.0, -hz), Vec3::new(-hx + rim, height, hz)),
        (Vec3::new(hx - rim, 0.0, -hz), Vec3::new(hx, height, hz)),
        (Vec3::new(-hx, 0.0, -hz), Vec3::new(hx, floor, hz)),
    ] {
        tray.hull(hull::cuboid(min, max));
    }

    let fill = (BUDGET / part.triangle_count().max(1)).min((columns * rows) as usize);
    let name = format!("Tray of {} × {}", fill, part.name);
    let mut a = Assembly::new("parts_tray", name);
    let tray_part = a.part(tray);
    let held = a.part(part);
    let base = a.place(tray_part, Affine3A::IDENTITY, &[]);
    for k in 0..fill as u32 {
        let (c, r) = (k % columns, k / columns);
        let spin = if rng.chance(0.5) { Quat::from_rotation_y(PI) } else { Quat::IDENTITY };
        let at = center(c, r) - Vec3::new(0.0, pocket.y, 0.0) + Vec3::new(0.0, 0.5 * size.y, 0.0);
        let m = a.place(held, Affine3A::from_rotation_translation(spin * turn, at), &[base]);
        a.uncollided(m);
    }
    a
}
