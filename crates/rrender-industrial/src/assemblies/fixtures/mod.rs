mod clamping;
mod custom;
mod jigs;
mod plate;
mod station;
mod vise;

use glam::{Affine3A, Vec2};

use crate::assemblies::fasteners::Fasteners;
use crate::assembly::AssemblyKind;
use crate::detail::Detail;
use crate::families::screws::Coating;

pub const KINDS: &[AssemblyKind] = &[
    AssemblyKind {
        name: "machine_vise",
        description: "Machine vise, precision or heavy: body, jaws, jaw plates and screws, spindle and handle; on its swivel base, with a workpiece",
        generate: vise::machine_vise,
    },
    AssemblyKind {
        name: "modular_fixture",
        description: "Modular fixture plate with rest buttons, locating pins, clamping straps and toggle clamps holding a workpiece",
        generate: plate::modular_fixture,
    },
    AssemblyKind {
        name: "welding_jig",
        description: "Welding jig: drilled base plate, stop blocks with screws and dowels, toggle clamps on risers holding two tubes in an L or T",
        generate: jigs::welding_jig,
    },
    AssemblyKind {
        name: "drill_jig",
        description: "Drill jig: base plate with locating pins, workpiece, pillars and a jig plate with drill bushings",
        generate: jigs::drill_jig,
    },
    AssemblyKind {
        name: "zero_point_station",
        description: "Zero-point clamping station: base plate with modules, pallet on its clamping pins, a workpiece or a vise on top",
        generate: station::zero_point_station,
    },
];

fn kit() -> Fasteners {
    Fasteners::new(Coating::BlackOxide, Detail::Full)
}

fn facing(dir: Vec2) -> Affine3A {
    Affine3A::from_rotation_y((-dir.y).atan2(dir.x))
}
