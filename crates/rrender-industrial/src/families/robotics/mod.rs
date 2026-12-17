mod actuators;
mod changers;
mod cycloidal;
mod dress;
mod flanges;
mod grippers;
mod strain_wave;

pub use crate::cabling::kinds::{CONDUIT_SIZES, ConduitSize};
pub use actuators::{ActuatorFinish, ActuatorStyle, JointActuator};
pub use changers::{ChangerFinish, ToolChanger};
pub use cycloidal::{CycloidalDisc, CycloidalReducer, DiscStyle, ReducerInput};
pub use dress::ConduitClamp;
pub use flanges::{FlangeShape, ISO_9409, Iso9409, ToolFlange, ToolSide};
pub use grippers::{AngularGripper, FingerTip, GripperDrive, GripperFinger, JawPattern, ParallelGripper};
pub use strain_wave::{
    CircularSpline, FlexKind, Flexspline, STRAIN_WAVE_SIZES, StrainWave, StrainWaveUnit, UnitInput, WaveGenerator, WaveHub,
};

use glam::{Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;

use crate::finish::{self, Grain};
use crate::hole::Bore;
use crate::mesh::{Shape, revolve, segments_for};
use crate::metric::MM;
use crate::{Kind, metric};

pub const KINDS: &[Kind] = &[
    Kind {
        name: "circular_spline",
        description: "Strain wave gear circular spline (sizes 14–50): rigid ring, 2 teeth more than the flexspline, tapped holes",
        generate: strain_wave::circular_spline,
    },
    Kind {
        name: "flexspline",
        description: "Strain wave gear flexspline: thin cup or silk hat, fine external teeth, diaphragm boss with bolt holes",
        generate: strain_wave::flexspline,
    },
    Kind {
        name: "wave_generator",
        description: "Strain wave gear wave generator: elliptical cam plug in a thin flexible ball bearing, Oldham or keyed hub",
        generate: strain_wave::wave_generator,
    },
    Kind {
        name: "strain_wave_gear",
        description: "Housed strain wave gear unit: cross roller bearing, output flange, input shaft or hollow shaft",
        generate: strain_wave::strain_wave_gear,
    },
    Kind {
        name: "cycloidal_disc",
        description: "Cycloid disc of a cycloidal or RV reducer: epitrochoid lobes, eccentric bore, output pin or crank holes",
        generate: cycloidal::cycloidal_disc,
    },
    Kind {
        name: "cycloidal_reducer",
        description: "Two-stage cycloidal reducer: pin ring case with mounting flange, output flange, hollow or input pinion",
        generate: cycloidal::cycloidal_reducer,
    },
    Kind {
        name: "joint_actuator",
        description: "Cobot joint actuator module: motor, strain wave gear and brake in one housing, output flange, connectors",
        generate: actuators::joint_actuator,
    },
    Kind {
        name: "tool_flange",
        description: "ISO 9409-1 tool flange adapter: centering spigot, pin hole, counterbored robot pattern, tool pattern",
        generate: flanges::tool_flange,
    },
    Kind {
        name: "parallel_gripper",
        description: "Parallel gripper, pneumatic or electric: guided base jaws, sensor slots, air ports or connector",
        generate: grippers::parallel_gripper,
    },
    Kind {
        name: "angular_gripper",
        description: "Angular gripper: two jaws pivoting on a cam or wedge drive, pneumatic",
        generate: grippers::angular_gripper,
    },
    Kind {
        name: "gripper_finger",
        description: "Gripper finger for a base jaw: straight, stepped, prism (V) or padded tip, aluminium, steel or printed",
        generate: grippers::gripper_finger,
    },
    Kind {
        name: "tool_changer_master",
        description: "Robot tool changer, master side: ball-lock piston, alignment pins, air passages, ISO 9409 mounting",
        generate: changers::tool_changer_master,
    },
    Kind {
        name: "tool_changer_tool",
        description: "Robot tool changer, tool plate: locking ring, pin bushings, air passages, tool mounting pattern",
        generate: changers::tool_changer_tool,
    },
    Kind {
        name: "dress_pack_clamp",
        description: "Dress pack conduit clamp: split holder for corrugated conduit on a base or swivel mount",
        generate: dress::dress_pack_clamp,
    },
];

pub fn bolt_circle(count: u32, radius: f32, phase: f32) -> Vec<Vec2> {
    (0..count).map(|k| Vec2::from_angle(phase + std::f32::consts::TAU * k as f32 / count as f32) * radius).collect()
}

pub(crate) fn tapped(d: f32, depth: f32) -> Bore {
    let m = metric::Metric::of(d);
    if d >= 4.0 { Bore::tapped(d * MM, m.pitch * MM, depth) } else { Bore::blind(0.5 * m.tap_drill(), depth, 0.05 * d * MM) }
}

pub(crate) fn centering_recess(r: f32, y: f32, depth: f32) -> Shape {
    revolve(&[Vec2::new(r, y), Vec2::new(r, y - depth), Vec2::new(0.0, y - depth)], segments_for(r))
}

pub fn robot_finish(rng: &mut Rng) -> (&'static str, Material) {
    let (name, c) = *rng.choose(&[
        ("orange", Vec3::new(0.80, 0.24, 0.01)),
        ("orange", Vec3::new(0.85, 0.32, 0.02)),
        ("yellow", Vec3::new(0.78, 0.55, 0.0)),
        ("red", Vec3::new(0.55, 0.03, 0.02)),
        ("white", Vec3::new(0.78, 0.78, 0.75)),
        ("light gray", Vec3::new(0.6, 0.62, 0.6)),
        ("blue", Vec3::new(0.03, 0.12, 0.42)),
        ("green", Vec3::new(0.05, 0.3, 0.12)),
        ("black", Vec3::splat(0.03)),
    ]);
    let color = (c * rng.range(&(0.92..1.06))).min(Vec3::ONE);
    let m = Material::plastic(color, rng.range(&(0.2..0.38))).clearcoat(rng.range(&(0.3..0.8)), rng.range(&(0.05..0.15)));
    (name, m)
}

pub(crate) fn hardened(rng: &mut Rng) -> Material {
    finish::ground_steel(rng, Grain::U)
}
