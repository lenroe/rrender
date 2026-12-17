mod clamps;
mod locators;
mod plates;
mod vise;
mod zero_point;

pub use clamps::{ScrewJack, StepBlock, StrapClamp, StrapForm, SwingArm, SwingBody, SwingClamp};
pub use locators::{LocatingBlock, LocatorForm, RestButton, RestHead, VBlock};
pub use plates::{FixturePlate, GridHole, PlateMaterial, PlatePattern, TSlotTable};
pub use vise::{
    HandleStyle, JawFace, MachineVise, ViseBody, ViseHandle, ViseJaw, ViseJawPlate, ViseSpindle, ViseStyle, ViseSwivelBase, gib_screw,
    low_head,
};
pub use zero_point::{ClampingPin, ZeroPointModule, ZeroPointPallet, ZeroPointSize};

use glam::{Affine3A, Vec3};

use crate::Kind;
use crate::metric::MM;

pub const KINDS: &[Kind] = &[
    Kind {
        name: "vise_body",
        description: "Machine vise body: precision (ground, side ledges, cast-in or bolted fixed jaw) or heavy (rails, lugs, front bearing)",
        generate: vise::vise_body,
    },
    Kind {
        name: "vise_jaw",
        description: "Machine vise jaw: the moving jaw with its nut, or a bolt-on fixed jaw",
        generate: vise::vise_jaw,
    },
    Kind {
        name: "vise_jaw_plate",
        description: "Vise jaw plate: ground smooth, cross-serrated, V-grooved, stepped or soft aluminium, counterbored screws",
        generate: vise::vise_jaw_plate,
    },
    Kind {
        name: "vise_spindle",
        description: "Machine vise spindle: trapezoidal thread, collars and journal, square drive end",
        generate: vise::vise_spindle,
    },
    Kind {
        name: "vise_handle",
        description: "Vise handle with square socket: crank with revolving grip, lever with ball, or sliding T-bar",
        generate: vise::vise_handle,
    },
    Kind {
        name: "vise_swivel_base",
        description: "Vise swivel base: graduated round plate with an annular T-slot, pivot and clamping lugs",
        generate: vise::vise_swivel_base,
    },
    Kind {
        name: "strap_clamp",
        description: "Clamping strap: flat with slot (DIN 6314), forked (DIN 6315), gooseneck (DIN 6316), serrated step clamp",
        generate: clamps::strap_clamp,
    },
    Kind {
        name: "swing_clamp",
        description: "Hydraulic swing clamp, flange or block body, with clamping arm and contact bolt; the arm swings and strokes",
        generate: clamps::swing_clamp,
    },
    Kind { name: "step_block", description: "Serrated step block for strap clamps", generate: clamps::step_block },
    Kind {
        name: "screw_jack",
        description: "Screw jack (adjustable support) with swivel or flat pad and lock nut; the spindle turns out",
        generate: clamps::screw_jack,
    },
    Kind {
        name: "fixture_plate",
        description: "Modular fixture plate: tapped grid with dowel bores or bushings, or a System 16/28 welding table plate",
        generate: plates::fixture_plate,
    },
    Kind {
        name: "t_slot_table",
        description: "T-slot clamping plate, cast iron, DIN 650 slots, ribbed underneath",
        generate: plates::t_slot_table,
    },
    Kind {
        name: "zero_point_module",
        description: "Zero-point clamping module, round or square, built-in or surface mounted, pneumatic release",
        generate: zero_point::zero_point_module,
    },
    Kind {
        name: "clamping_pin",
        description: "Zero-point clamping pin (retention knob) with its fastening screw",
        generate: zero_point::clamping_pin,
    },
    Kind {
        name: "zero_point_pallet",
        description: "Zero-point pallet: plate with clamping pin seats underneath and a tapped grid on top",
        generate: zero_point::zero_point_pallet,
    },
    Kind {
        name: "rest_button",
        description: "Rest button and support pin (DIN 6321 C style): flat, spherical or serrated head, press-fit or threaded",
        generate: locators::rest_button,
    },
    Kind {
        name: "v_block",
        description: "Vee block: precision ground with clamp slots, or a fixture vee locator",
        generate: locators::v_block,
    },
    Kind {
        name: "locating_block",
        description: "Fixture locator: stop block, angle stop, or adjustable stop with screw, doweled and screwed",
        generate: locators::locating_block,
    },
];

fn along_x() -> Affine3A {
    Affine3A::from_rotation_z(-std::f32::consts::FRAC_PI_2)
}

fn along_z() -> Affine3A {
    Affine3A::from_rotation_x(std::f32::consts::FRAC_PI_2)
}

fn on_plane(center: Vec3, normal: Vec3, axis: Vec3, at: f32) -> bool {
    normal.dot(axis) > 0.985 && (center.dot(axis) - at).abs() < 0.3 * MM
}

fn trapezoid(u: f32, pitch: f32, lo: f32, hi: f32, k: f32) -> f32 {
    let rp = 0.5 * (lo + hi);
    let x = (u - 0.5).abs() * pitch;
    let r = rp + (0.25 * pitch - x) / 15f32.to_radians().tan();
    let smooth_max = |a: f32, b: f32| {
        let h = (0.5 + 0.5 * (a - b) / k).clamp(0.0, 1.0);
        b + (a - b) * h + k * h * (1.0 - h)
    };
    -smooth_max(-smooth_max(r, lo), -hi)
}
