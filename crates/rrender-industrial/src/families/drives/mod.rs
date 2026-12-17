pub mod arms;
pub mod caps;
pub mod conveyor;
pub mod flanges;
pub mod vents;

pub use arms::{ArmStyle, TorqueArm};
pub use caps::{CapStyle, ShaftEndCap};
pub use conveyor::{Axle, ConveyorDrum, ConveyorRoller, DrumAxle, Lagging, RollerDrive, RollerTube};
pub use flanges::{AdapterFlange, BellHousing, FF_FLANGES, FT_FLANGES, Flange, HoleKind, Plate, PlateHole};
pub use vents::{Breather, BreatherStyle, GEAR_PORTS, GearPort, Reflector, SightGlass, SightGlassStyle};

use glam::Vec3;
use rrender_model::Material;
use rrender_model::Rng;

use crate::Kind;
use crate::finish::{self, Grain};

pub const KINDS: &[Kind] = &[
    Kind {
        name: "breather",
        description: "Gear unit breather: vent screw with cap, mushroom breather with filter, molded filler cap with dipstick",
        generate: vents::breather,
    },
    Kind {
        name: "oil_sight_glass",
        description: "Oil sight glass: screw-in (DIN 6163 type) or flanged, with reflector, or column level gauge on hollow bolts",
        generate: vents::sight_glass,
    },
    Kind {
        name: "adapter_flange",
        description: "Motor adapter flange between IEC 60072-1 FF/FT flanges: spigot, recess, tapped and through holes",
        generate: flanges::adapter_flange,
    },
    Kind {
        name: "bell_housing",
        description: "Pump bell housing (motor lantern): IEC B5 motor flange to SAE or round pump flange, coupling windows",
        generate: flanges::bell_housing,
    },
    Kind {
        name: "torque_arm",
        description: "Torque arm for shaft-mounted gear units: flat arm or turnbuckle link with rubber-bushed eyes",
        generate: arms::torque_arm,
    },
    Kind {
        name: "conveyor_drum",
        description: "Belt conveyor drum (pulley): crowned shell, end discs, hubs, shaft or fixed axle, rubber or ceramic lagging",
        generate: conveyor::conveyor_drum,
    },
    Kind {
        name: "conveyor_roller",
        description: "Conveyor roller: steel, stainless or PVC tube on bearings, hex or round axle, plain or sprocket-driven",
        generate: conveyor::conveyor_roller,
    },
    Kind {
        name: "shaft_end_cap",
        description: "Shaft end cap: press-in closure cap (DIN 443), shaft end retaining plate, bolted hollow-shaft cover",
        generate: caps::shaft_end_cap,
    },
];

fn casting(rng: &mut Rng, aluminium: f32) -> (&'static str, Material, Material) {
    if rng.chance(aluminium) {
        let skin = if rng.chance(0.35) {
            {
                let color = finish::machine_color(rng);
                finish::paint(rng, color)
            }
        } else {
            finish::cast_aluminium(rng)
        };
        ("EN AC-AlSi10Mg", skin, finish::aluminium(rng, Grain::U))
    } else {
        let skin = if rng.chance(0.8) {
            {
                let color = finish::machine_color(rng);
                finish::paint(rng, color)
            }
        } else {
            finish::cast_iron(rng)
        };
        ("EN-GJL-250", skin, finish::machined_cast_iron(rng, Grain::U))
    }
}

fn fitting_color(rng: &mut Rng) -> Vec3 {
    match rng.below(12) {
        0..=6 => Vec3::splat(rng.range(&(0.015..0.03))),
        7 | 8 => Vec3::new(0.55, 0.57, 0.55),
        9 => Vec3::new(0.5, 0.04, 0.03),
        10 => Vec3::new(0.03, 0.12, 0.4),
        _ => Vec3::new(0.72, 0.52, 0.02),
    }
}
