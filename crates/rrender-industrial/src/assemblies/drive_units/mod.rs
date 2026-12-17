mod closures;
mod reducer;
mod shafts;
mod units;
mod worm;

use glam::{Affine3A, Vec3};
use rrender_model::Rng;

use super::fasteners::{self, Fasteners};
use crate::Part;
use crate::assembly::{Assembly, AssemblyKind};
use crate::detail::Detail;
use crate::families::pins::ParallelKey;
use crate::families::screws::Coating;
use crate::families::transmission::{Keyway, SetScrewSeat};
use crate::metric::{Fit, MM, Metric};

pub const KINDS: &[AssemblyKind] = &[
    AssemblyKind {
        name: "helical_gear_reducer",
        description: "Helical or spur gear reducer, 1–3 stages, split cast housing: shafts, gears, keys, circlips, bearings, caps, seals, bolts",
        generate: reducer::helical_gear_reducer,
    },
    AssemblyKind {
        name: "worm_gear_reducer",
        description: "Worm gear reducer: worm on bearings in a one-piece housing, bronze wheel on the output shaft, bolted side cover",
        generate: worm::worm_gear_reducer,
    },
    AssemblyKind {
        name: "motor_pump_unit",
        description: "IEC motor and hydraulic gear pump on a bell housing with a jaw coupling, on a base plate",
        generate: units::motor_pump_unit,
    },
    AssemblyKind {
        name: "motor_gear_unit",
        description: "IEC foot motor and helical gear reducer on a base plate, lined up on a riser, joined by a jaw coupling",
        generate: units::motor_gear_unit,
    },
    AssemblyKind {
        name: "belt_drive",
        description: "Two shafts on UCP pillow blocks on a base plate, keyed V-belt or V-ribbed pulleys and their belts",
        generate: shafts::belt_drive,
    },
    AssemblyKind {
        name: "conveyor_drum_unit",
        description: "Conveyor drum on its shaft in two pillow blocks on a welded frame, locking assemblies, keyed drive end",
        generate: shafts::conveyor_drum_unit,
    },
];

fn bolt_for(hole: f32, largest_first: &[f32]) -> &'static Metric {
    let fits = |m: &&'static Metric| m.clearance_hole(Fit::Medium) <= hole + 0.3 * MM;
    largest_first.iter().map(|&s| Metric::of(s)).find(fits).unwrap_or(Metric::of(largest_first[largest_first.len() - 1]))
}

fn place_keys(a: &mut Assembly, rng: &mut Rng, link: usize, shaft: (usize, Affine3A), seats: &[Keyway]) -> Vec<(usize, f32)> {
    let (shaft_m, frame) = shaft;
    seats
        .iter()
        .map(|seat| {
            let key = ParallelKey::for_shaft(2.0 * seat.radius / MM, (seat.y1 - seat.y0) / MM);
            let part = a.part(key.build(rng));
            let mid = 0.5 * (seat.y0 + seat.y1);
            let local = Affine3A::from_cols(
                Vec3::Y.into(),
                Vec3::X.into(),
                Vec3::NEG_Z.into(),
                Vec3::new(seat.radius - seat.depth + 0.5 * (key.h * MM), mid, 0.0).into(),
            );
            let m = a.place_on(link, part, frame * local, &[shaft_m]);
            a.uncollided(m);
            (m, mid)
        })
        .collect()
}

fn kit(rng: &mut Rng) -> Fasteners {
    let coatings =
        [(Coating::Zinc, 4.0), (Coating::BlackOxide, 3.0), (Coating::Plain, 1.0), (Coating::ZincFlake, 1.0), (Coating::Stainless, 1.0)];
    let kit = Fasteners::sample(rng, &coatings, Detail::Hidden);
    Fasteners { hex: !rng.chance(0.5), ..kit }
}

pub(super) fn set_screws(
    a: &mut Assembly,
    rng: &mut Rng,
    kit: &Fasteners,
    link: usize,
    at: Affine3A,
    seats: &[SetScrewSeat],
    after: &[usize],
) -> Vec<usize> {
    seats
        .iter()
        .map(|seat| {
            let (spec, local) = seat.screw();
            let part = kit.part(a, rng, format!("{spec:?}"), |rng| spec.build(rng));
            fasteners::place(a, link, part, at * local, after)
        })
        .collect()
}

struct Pad {
    min: glam::Vec2,
    max: glam::Vec2,
    height: f32,
    bolts: Vec<(glam::Vec2, &'static Metric)>,
}

fn base_plate(rng: &mut Rng, min: glam::Vec2, max: glam::Vec2, t: f32, bolts: &[(glam::Vec2, &'static Metric)], pads: &[Pad]) -> Part {
    use crate::families::drives::{HoleKind, Plate, PlateHole};
    use crate::families::housings::{BasePlate, Finish, Machining};
    use crate::mesh::rounded_rect;
    use glam::Vec2;
    let c = 0.5 * (min + max);
    let size = max - min;
    let color = crate::finish::machine_color(rng);
    let paint = crate::finish::paint(rng, color);
    let mut top: Vec<Machining> = bolts
        .iter()
        .map(|&(p, size)| Machining::Tapped { at: p - c, size, depth: (1.5 * size.d * MM).min(t - 3.0 * size.pitch * MM) })
        .collect();
    let anchor = Metric::of(12.0).clearance_hole(crate::metric::Fit::Medium);
    for (sx, sz) in [(-1.0f32, -1.0f32), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
        top.push(Machining::Through { at: Vec2::new(sx * (0.5 * size.x - 16.0 * MM), sz * (0.5 * size.y - 16.0 * MM)), d: anchor });
    }
    let finish = Finish { name: "steel, painted", material: paint.clone() };
    let plate = BasePlate { width: size.x, depth: size.y, thickness: t, chamfer: 1.0 * MM, finish, top, bottom: Vec::new() };
    let mut part = plate.build(rng);
    part.transform(Affine3A::from_translation(Vec3::new(c.x, -t, c.y)));
    if !pads.is_empty() {
        part.name = format!("{} with {} welded pads", part.name, pads.len());
    }
    let pad_paint = part.material(paint);
    for pad in pads {
        let pc = 0.5 * (pad.min + pad.max);
        let holes = pad
            .bolts
            .iter()
            .map(|&(p, size)| PlateHole {
                at: Vec2::new(p.x - pc.x, pc.y - p.y),
                kind: HoleKind::Tapped { size, depth: Some(1.6 * size.d * MM) },
                from_top: true,
            })
            .collect();
        let block = Plate {
            outline: rounded_rect(pad.max - pad.min, 3.0 * MM),
            thickness: pad.height,
            chamfer: 1.0 * MM,
            recess: None,
            spigot: None,
            bore: 0.0,
            holes,
        };
        part.add(pad_paint, &block.shape(32).transformed(Affine3A::from_translation(Vec3::new(pc.x, -0.2 * MM, pc.y))));
        part.hull(crate::hull::cuboid(Vec3::new(pad.min.x, 0.0, pad.min.y), Vec3::new(pad.max.x, pad.height - 0.2 * MM, pad.max.y)));
    }
    part
}
