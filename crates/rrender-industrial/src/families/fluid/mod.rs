mod air;
pub mod block;
mod couplings;
mod cylinders;
mod fittings;
mod flanges;
pub mod lathe;
mod valves;

pub use air::{FlowControlValve, HydraulicPump, PressureSwitch, Silencer};
pub use couplings::{HOSES, Hose, HoseEnd, HoseFitting, PushInFitting, PushInStyle, QuickCoupling, metric_stud, pipe_stud};
pub use cylinders::{
    CompactCylinder, CylinderEnd, CylinderFinish, HYDRAULIC, HydraulicCylinder, HydraulicSize, ISO_6432, ISO_15552, ISO_21287, Iso6432,
    Iso15552, Iso21287, MiniCylinder, MiniRear, Pivot, PneumaticCylinder, RodThread,
};
pub use fittings::{
    CompressionFitting, CompressionStyle, DIN_908, FittingStud, GreaseNipple, NippleThread, PipeFitting, PlugSeal, PlugSize, PlugStyle,
    ScrewPlug, ThreadedFitting,
};
pub use flanges::{CLAMP_RANGES, CLAMP_TUBES, FLANGE_TYPES, HoseClamp, PipeFlange, SaeFlange, TubeClamp};
pub use valves::{BallValve, CETOP, Cetop, CheckValve, DirectionalValve, NeedleValve, SolenoidValve};

use glam::Vec3;
use rrender_model::Rng;

use crate::Kind;
use crate::finish::{self, Grain};
use crate::metric::MM;
use lathe::{Thread, ThreadForm};

pub const KINDS: &[Kind] = &[
    Kind {
        name: "compression_fitting",
        description: "24° cone compression fitting (ISO 8434-1): straight, stud, elbow, tee, bulkhead; nuts and cutting rings",
        generate: fittings::compression_fitting,
    },
    Kind {
        name: "threaded_fitting",
        description: "BSP (ISO 228-1, ISO 7-1) or NPT pipe fitting: nipples, reducers, bushes, plugs, caps, sockets, elbows, tees",
        generate: fittings::threaded_fitting,
    },
    Kind {
        name: "push_in_fitting",
        description: "Push-in pneumatic fitting: straight, elbow, tee, Y, bulkhead; release collets",
        generate: couplings::push_in_fitting,
    },
    Kind {
        name: "hose_fitting",
        description: "Crimped fitting of an EN 853 hydraulic hose: ferrule, nipple, swivel nut or stud; straight and elbows",
        generate: couplings::hose_fitting,
    },
    Kind {
        name: "quick_coupling",
        description: "Hydraulic quick coupling (ISO 7241 A/B, ISO 16028 flat face): coupler, nipple or both coupled",
        generate: couplings::quick_coupling,
    },
    Kind {
        name: "screw_plug",
        description: "Hex socket screw plug with collar (DIN 908) or taper thread (DIN 906), hex head plug (DIN 910)",
        generate: fittings::screw_plug,
    },
    Kind {
        name: "grease_nipple",
        description: "Grease nipple (DIN 71412): straight (A), 45° (B), 90° (C)",
        generate: fittings::grease_nipple,
    },
    Kind {
        name: "pipe_flange",
        description: "Pipe flange (EN 1092-1): weld neck, slip-on, hubbed, threaded, blind; raised or flat face",
        generate: flanges::pipe_flange,
    },
    Kind {
        name: "sae_flange",
        description: "SAE four-bolt flange (ISO 6162-1/-2, code 61/62): threaded flange, flange clamp, split flange half",
        generate: flanges::sae_flange,
    },
    Kind {
        name: "hose_clamp",
        description: "Worm-drive hose clamp (DIN 3017): perforated band, housing, slotted hex screw; W1, W2, W4",
        generate: flanges::hose_clamp,
    },
    Kind {
        name: "tube_clamp",
        description: "Tube clamp (DIN 3015-1): plastic halves with ribbed bore, cover and weld plates, bolts",
        generate: flanges::tube_clamp,
    },
    Kind {
        name: "pneumatic_cylinder",
        description: "Pneumatic cylinder (ISO 15552): profile or tie-rod barrel, end caps with ports and cushioning, rod with nut",
        generate: cylinders::pneumatic_cylinder,
    },
    Kind {
        name: "compact_cylinder",
        description: "Compact pneumatic cylinder (ISO 21287): square body, ports, mounting threads, circlipped caps",
        generate: cylinders::compact_cylinder,
    },
    Kind {
        name: "mini_cylinder",
        description: "Mini round pneumatic cylinder (ISO 6432): stainless barrel, nose thread and nut, pivot eye",
        generate: cylinders::mini_cylinder,
    },
    Kind {
        name: "hydraulic_cylinder",
        description: "Hydraulic cylinder: tie-rod (ISO 6020-2) or welded mill type, rod clevis or eye, rear clevis or eye",
        generate: cylinders::hydraulic_cylinder,
    },
    Kind {
        name: "directional_valve",
        description: "Directional control valve (ISO 4401 NG6/NG10): cast body, solenoids with DIN plugs, override pins",
        generate: valves::directional_valve,
    },
    Kind {
        name: "ball_valve",
        description: "Two-piece brass or stainless ball valve, BSP ends, lever or butterfly handle",
        generate: valves::ball_valve,
    },
    Kind {
        name: "check_valve",
        description: "Inline check valve, brass with a cast flow arrow or steel hydraulic, BSP female ends",
        generate: valves::check_valve,
    },
    Kind {
        name: "needle_valve",
        description: "Needle valve: bar-stock body with ports, bonnet, stem, knurled knob or T bar",
        generate: valves::needle_valve,
    },
    Kind {
        name: "solenoid_valve",
        description: "2/2-way solenoid valve: brass body, armature tube, epoxy coil with nut, DIN plug",
        generate: valves::solenoid_valve,
    },
    Kind {
        name: "hydraulic_pump",
        description: "Gear pump or motor, orbital motor: flanges, ports, bolts, keyed or tapered shaft",
        generate: air::hydraulic_pump,
    },
    Kind {
        name: "silencer",
        description: "Pneumatic silencer: sintered bronze, plastic or sintered PE on M5 to G1/2",
        generate: air::silencer,
    },
    Kind {
        name: "flow_control_valve",
        description: "One-way flow control valve: banjo with push-in arm and needle screw or knob, or inline",
        generate: air::flow_control_valve,
    },
    Kind {
        name: "pressure_switch",
        description: "Pressure switch: hex and thread, body, M12 connector, DIN plug or display head",
        generate: air::pressure_switch,
    },
];

pub const NUT_TURN: f32 = 3.1;

pub fn slot_on(part: &mut crate::Part, link: usize, slot: usize) -> usize {
    let m = part.pieces[slot].material.clone();
    part.material_on(link, m)
}

#[derive(Clone, Copy, Debug)]
pub struct Pipe {
    pub name: &'static str,
    pub g: f32,
    pub g_tpi: f32,
    pub npt: f32,
    pub npt_tpi: f32,
    pub hex: f32,
    pub length: f32,
}

pub const PIPES: &[Pipe] = &[
    Pipe { name: "1/8", g: 9.728, g_tpi: 28.0, npt: 10.287, npt_tpi: 27.0, hex: 14.0, length: 7.0 },
    Pipe { name: "1/4", g: 13.157, g_tpi: 19.0, npt: 13.716, npt_tpi: 18.0, hex: 19.0, length: 10.0 },
    Pipe { name: "3/8", g: 16.662, g_tpi: 19.0, npt: 17.145, npt_tpi: 18.0, hex: 22.0, length: 10.5 },
    Pipe { name: "1/2", g: 20.955, g_tpi: 14.0, npt: 21.336, npt_tpi: 14.0, hex: 27.0, length: 13.5 },
    Pipe { name: "3/4", g: 26.441, g_tpi: 14.0, npt: 26.67, npt_tpi: 14.0, hex: 32.0, length: 14.5 },
    Pipe { name: "1", g: 33.249, g_tpi: 11.0, npt: 33.401, npt_tpi: 11.5, hex: 41.0, length: 17.0 },
    Pipe { name: "1-1/4", g: 41.91, g_tpi: 11.0, npt: 42.164, npt_tpi: 11.5, hex: 50.0, length: 19.0 },
    Pipe { name: "1-1/2", g: 47.803, g_tpi: 11.0, npt: 48.26, npt_tpi: 11.5, hex: 55.0, length: 19.0 },
    Pipe { name: "2", g: 59.614, g_tpi: 11.0, npt: 60.325, npt_tpi: 11.5, hex: 70.0, length: 23.0 },
];

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PipeThread {
    G,
    R,
    Rp,
    Npt,
}

impl Pipe {
    pub fn sample(rng: &mut Rng, min: usize, max: usize) -> &'static Pipe {
        let weights = [3.0, 4.0, 3.5, 3.0, 1.6, 1.0, 0.5, 0.4, 0.3];
        let max = max.min(PIPES.len() - 1);
        &PIPES[min + rng.weighted_index(&weights[min..=max])]
    }

    pub fn index(&self) -> usize {
        PIPES.iter().position(|p| p.name == self.name).unwrap_or(0)
    }

    pub fn thread(&self, kind: PipeThread, male: bool, gauge_y: f32, toward: f32) -> Thread {
        let taper = match kind {
            PipeThread::R | PipeThread::Npt if male => -toward / 32.0,
            PipeThread::Npt => toward / 32.0,
            _ => 0.0,
        };
        let (form, d, tpi) =
            if kind == PipeThread::Npt { (ThreadForm::Npt, self.npt, self.npt_tpi) } else { (ThreadForm::Whitworth, self.g, self.g_tpi) };
        Thread { form, d: d * MM, pitch: 25.4 / tpi * MM, taper, gauge_y }
    }

    pub fn designation(&self, kind: PipeThread) -> String {
        match kind {
            PipeThread::G => format!("G{}", self.name),
            PipeThread::R => format!("R{}", self.name),
            PipeThread::Rp => format!("Rp{}", self.name),
            PipeThread::Npt => format!("{} NPT", self.name),
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub enum PortThread {
    M3,
    M5,
    M7,
    G(&'static Pipe),
}

impl PartialEq for PortThread {
    fn eq(&self, other: &Self) -> bool {
        self.name() == other.name()
    }
}

impl PortThread {
    pub fn g(name: &str) -> Self {
        Self::G(PIPES.iter().find(|p| p.name == name).unwrap_or_else(|| panic!("no pipe size {name}")))
    }

    pub fn name(&self) -> String {
        match self {
            Self::M3 => "M3".into(),
            Self::M5 => "M5".into(),
            Self::M7 => "M7".into(),
            Self::G(p) => p.designation(PipeThread::G),
        }
    }

    pub fn diameter(&self) -> f32 {
        self.thread(false).d
    }

    pub fn thread(&self, male: bool) -> Thread {
        match self {
            Self::M3 => Thread::metric(3.0, 0.5),
            Self::M5 => Thread::metric(5.0, 0.8),
            Self::M7 => Thread::metric(7.0, 1.0),
            Self::G(p) => p.thread(PipeThread::G, male, 0.0, if male { -1.0 } else { 1.0 }),
        }
    }

    pub fn depth(&self) -> f32 {
        match self {
            Self::M3 => 3.5 * MM,
            Self::M5 => 5.0 * MM,
            Self::M7 => 7.0 * MM,
            Self::G(p) => (p.length + 1.0) * MM,
        }
    }

    pub fn seat(&self) -> f32 {
        match self {
            Self::G(p) => 0.5 * (p.hex + 1.0) * MM,
            _ => 0.5 * self.diameter() + 2.0 * MM,
        }
    }

    pub fn hex(&self) -> f32 {
        match self {
            Self::M3 => 5.5 * MM,
            Self::M5 => 8.0 * MM,
            Self::M7 => 10.0 * MM,
            Self::G(p) => p.hex * MM,
        }
    }
}

pub fn hydraulic_finish(rng: &mut Rng) -> Finish {
    match rng.below(20) {
        0..=9 => ("zinc-nickel", finish::zinc_nickel(rng, false)),
        10..=14 => ("yellow zinc", finish::yellow_zinc(rng)),
        15..=16 => ("zinc plated", finish::zinc_plated(rng)),
        _ => ("stainless 316", finish::stainless(rng, Grain::U)),
    }
    .into()
}

pub fn brass_finish(rng: &mut Rng) -> Finish {
    if rng.chance(0.7) { ("nickel-plated brass", finish::nickel(rng)) } else { ("brass", finish::brass(rng, Grain::U)) }.into()
}

pub use crate::finish::Named as Finish;

#[derive(Clone, Debug)]
pub struct Port {
    pub at: Vec3,
    pub dir: Vec3,
    pub name: String,
    pub d: f32,
    pub male: bool,
}

impl Port {
    pub fn female(at: Vec3, dir: Vec3, name: impl Into<String>, t: &Thread) -> Self {
        Self { at, dir, name: name.into(), d: t.d, male: false }
    }

    pub fn male(at: Vec3, dir: Vec3, name: impl Into<String>, t: &Thread) -> Self {
        Self { at, dir, name: name.into(), d: t.d, male: true }
    }

    pub fn tube(at: Vec3, dir: Vec3, od: f32) -> Self {
        Self { at, dir, name: format!("tube {}", (od / MM * 10.0).round() / 10.0), d: od, male: false }
    }
}

pub fn lerp(range: std::ops::Range<f32>, u: f32) -> f32 {
    range.start + (range.end - range.start) * u
}

pub fn collet_color(rng: &mut Rng) -> Vec3 {
    rng.weighted(&[
        (Vec3::new(0.02, 0.12, 0.5), 4.0),
        (Vec3::splat(0.02), 3.0),
        (Vec3::new(0.75, 0.25, 0.01), 2.0),
        (Vec3::new(0.55, 0.55, 0.53), 1.0 / 3.0),
        (Vec3::new(0.5, 0.03, 0.02), 1.0 / 3.0),
        (Vec3::new(0.02, 0.25, 0.08), 1.0 / 3.0),
    ])
}
