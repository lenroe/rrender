mod mounts;
mod rotary;
mod slides;
mod switches;

pub use mounts::{CouplingHousing, FoldBackHousing, MotorBracket, MotorPlate};
pub use rotary::{RotaryDrive, RotaryTableHousing, TableTop, Turntable};
pub use slides::{AxisEndPlate, BeltClamp, CarriagePlate, NutHousing, RailClamp};
pub use switches::{CableChainBracket, FlagStyle, SensorBracket, SwitchFlag};

use glam::{Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;

use super::electrical::{ServoMotor, Stepper};
use crate::Kind;
use crate::finish::{self, Grain};
use crate::mesh::Shape;
use crate::metric::{self, Fit, MM, Metric};
use crate::sdf::{Mesher, Sdf};

pub const KINDS: &[Kind] = &[
    Kind {
        name: "motor_plate",
        description: "Motor mounting or adapter plate for NEMA steppers and servo flanges: pilot bore, motor holes, mounting pattern",
        generate: mounts::motor_plate,
    },
    Kind {
        name: "motor_bracket",
        description: "Motor angle bracket: bent sheet steel or machined aluminium, slotted foot, optional gussets",
        generate: mounts::motor_bracket,
    },
    Kind {
        name: "coupling_housing",
        description: "Motor-to-screw coupling housing: square motor block or turned bell with flanges, coupling windows",
        generate: mounts::coupling_housing,
    },
    Kind {
        name: "fold_back_housing",
        description: "Belt fold-back housing of a side-mounted motor: machined tray with motor and screw bores, or its cover",
        generate: mounts::fold_back_housing,
    },
    Kind {
        name: "carriage_plate",
        description: "Carriage (table) plate over profile rail carriages: counterbored carriage screws, tapped grid, dowel holes",
        generate: slides::carriage_plate,
    },
    Kind {
        name: "nut_housing",
        description: "Ball or lead screw nut housing: machined block, nut bore with tapped flange holes, tapped top face",
        generate: slides::nut_housing,
    },
    Kind {
        name: "axis_end_plate",
        description: "End plate of a linear axis: bearing seat or screw bore, counterbored mounting holes, motor pattern",
        generate: slides::axis_end_plate,
    },
    Kind {
        name: "belt_clamp",
        description: "Timing belt end clamp: plate with a toothed channel (2GT, curvilinear, T, AT) and two or four screws",
        generate: slides::belt_clamp,
    },
    Kind {
        name: "rail_clamp",
        description: "Manual clamping element for profile rails: body over the rail, contact jaws, ratcheting hand lever",
        generate: slides::rail_clamp,
    },
    Kind {
        name: "switch_flag",
        description: "Switch flag or trip dog: bent vane for fork sensors, ramped dog for roller levers, target plate",
        generate: switches::switch_flag,
    },
    Kind {
        name: "sensor_bracket",
        description: "Bracket for M8–M30 proximity sensors: bent angle with slots, or a slit clamp block",
        generate: switches::sensor_bracket,
    },
    Kind {
        name: "cable_chain_bracket",
        description: "Cable chain end bracket: pin lugs into the chain's last link, flange with mounting holes",
        generate: switches::cable_chain_bracket,
    },
    Kind {
        name: "turntable",
        description: "Rotary table plate: radial or parallel T-slots (DIN 650) or a tapped grid, center bore, hub screws",
        generate: rotary::turntable,
    },
    Kind {
        name: "rotary_table_housing",
        description: "Rotary indexing table housing: bearing seat, worm shaft bore or belt lobe, motor flange, mounting holes",
        generate: rotary::rotary_table_housing,
    },
];

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Finish {
    Aluminium,
    Blasted,
    Anodized(Option<Vec3>),
    Steel,
    BlackOxide,
    ZincPlated,
    NickelPlated,
    Stainless,
    Painted(Vec3),
}

impl Finish {
    pub const BLACK: Finish = Finish::Anodized(Some(Vec3::new(0.035, 0.035, 0.038)));

    pub fn aluminium(rng: &mut Rng) -> Self {
        match rng.below(12) {
            0..=3 => Self::BLACK,
            4 | 5 => Self::Anodized(None),
            6 | 7 => Self::Aluminium,
            8 => Self::Blasted,
            9 => Self::Anodized(finish::anodize_color(rng)),
            10 => Self::Anodized(Some(Vec3::new(0.25, 0.012, 0.01))),
            _ => Self::Painted(finish::machine_color(rng)),
        }
    }

    pub fn steel(rng: &mut Rng) -> Self {
        match rng.below(10) {
            0..=3 => Self::BlackOxide,
            4 | 5 => Self::ZincPlated,
            6 => Self::NickelPlated,
            7 => Self::Steel,
            8 => Self::Stainless,
            _ => Self::Painted(finish::machine_color(rng)),
        }
    }

    pub fn sheet(rng: &mut Rng) -> Self {
        match rng.below(10) {
            0..=3 => Self::ZincPlated,
            4 | 5 => Self::Painted(Vec3::splat(rng.range(&(0.015..0.04)))),
            6 => Self::BlackOxide,
            7 => Self::Stainless,
            _ => Self::Painted(finish::machine_color(rng)),
        }
    }

    pub fn name(&self) -> &'static str {
        match self {
            Self::Aluminium => "aluminium",
            Self::Blasted => "aluminium, blasted",
            Self::Anodized(color) => finish::anodize_name(*color),
            Self::Steel => "steel",
            Self::BlackOxide => "steel, black oxide",
            Self::ZincPlated => "steel, zinc plated",
            Self::NickelPlated => "steel, nickel plated",
            Self::Stainless => "stainless steel",
            Self::Painted(_) => "painted",
        }
    }

    pub fn material(&self, rng: &mut Rng, grain: Grain) -> Material {
        match *self {
            Self::Aluminium => finish::aluminium(rng, grain),
            Self::Blasted => finish::blasted_aluminium(rng),
            Self::Anodized(color) => finish::anodized(rng, color),
            Self::Steel => finish::machined_steel(rng, grain),
            Self::BlackOxide => finish::black_oxide(rng),
            Self::ZincPlated => finish::zinc_plated(rng),
            Self::NickelPlated => finish::nickel(rng),
            Self::Stainless => finish::stainless(rng, grain),
            Self::Painted(color) => finish::paint(rng, color),
        }
    }
}

type NemaRow = (u32, f32, f32, f32, f32, f32, f32, f32);
const NEMA: [NemaRow; 6] = [
    (8, 20.3, 16.0, 1.5, 16.0, 2.0, 4.0, 15.0),
    (11, 28.2, 22.0, 2.0, 23.0, 2.5, 5.0, 20.0),
    (14, 35.2, 22.0, 2.0, 26.0, 3.0, 5.0, 24.0),
    (17, 42.3, 22.0, 2.0, 31.0, 3.0, 5.0, 24.0),
    (23, 56.4, 38.1, 1.6, 47.1, 5.0, 6.35, 21.0),
    (34, 86.0, 73.0, 2.0, 69.6, 5.0, 14.0, 32.0),
];

#[derive(Clone, Debug, PartialEq)]
pub struct MotorFlange {
    pub name: String,
    pub square: f32,
    pub pilot: f32,
    pub pilot_height: f32,
    pub holes: [Vec3; 4],
    pub screw: f32,
    pub tapped: bool,
    pub shaft: f32,
    pub shaft_length: f32,
}

impl MotorFlange {
    pub fn nema(size: u32) -> Self {
        let &(_, square, pilot, ph, spacing, screw, shaft, shaft_l) =
            NEMA.iter().find(|r| r.0 == size).unwrap_or_else(|| panic!("NEMA {size}: 8, 11, 14, 17, 23 or 34"));
        let c = 0.5 * spacing * MM;
        Self {
            name: format!("NEMA {size}"),
            square: square * MM,
            pilot: pilot * MM,
            pilot_height: ph * MM,
            holes: [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)].map(|(y, z)| Vec3::new(0.0, y * c, z * c)),
            screw: screw * MM,
            tapped: size <= 17,
            shaft: shaft * MM,
            shaft_length: shaft_l * MM,
        }
    }

    pub fn of_stepper(stepper: &Stepper) -> Self {
        let mut f = Self::nema(stepper.frame.size);
        f.shaft = stepper.shaft_d;
        f.pilot = stepper.pilot_diameter();
        f.holes = stepper.holes();
        f
    }

    pub fn of_servo(servo: &ServoMotor) -> Self {
        let hole = servo.hole_diameter();
        let screw = metric::SIZES.iter().rev().find(|m| m.clearance_hole(Fit::Medium) <= hole + 1e-5).map_or(4.0, |m| m.d);
        Self {
            name: format!("servo {}", servo.flange),
            square: servo.flange as f32 * MM,
            pilot: servo.pilot_diameter(),
            pilot_height: 3.0 * MM,
            holes: servo.holes(),
            screw: screw * MM,
            tapped: false,
            shaft: servo.shaft_diameter(),
            shaft_length: servo.shaft_length(),
        }
    }

    pub fn servo(flange: u32, rng: &mut Rng) -> Self {
        Self::of_servo(&ServoMotor::flange(flange, rng))
    }

    pub fn sample(rng: &mut Rng) -> Self {
        if rng.chance(0.3) {
            Self::servo(*rng.choose(&[40, 60, 60, 80, 100]), rng)
        } else {
            Self::nema(*rng.choose(&[8, 11, 14, 17, 17, 17, 23, 23, 34]))
        }
    }

    pub fn metric(&self) -> &'static Metric {
        Metric::of(self.screw / MM)
    }

    pub fn hole_radius(&self) -> f32 {
        self.holes.iter().map(|h| Vec2::new(h.y, h.z).length()).fold(0.0, f32::max)
    }
}

pub(crate) fn mesh(sdf: &Sdf, size: f32) -> Shape {
    Mesher { cell: (size / 160.0).clamp(0.3 * MM, 1.0 * MM), tolerance: 0.12 }.mesh(sdf)
}

fn screw_for(rng: &mut Rng, t: f32) -> &'static Metric {
    metric::sample_size(rng, 3.0, (t / MM * 0.6).clamp(3.0, 10.0))
}
