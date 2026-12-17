pub mod beds;
pub mod cooling;
pub mod electronics;
pub mod extruders;
pub mod hotends;
pub mod motion;
pub mod spools;

pub use beds::{BedHeater, BuildSheet, HeatedBed, SheetSurface};
pub use cooling::{BLOWER_SIZES, BlowerFan, CoolingDuct, DuctStyle};
pub use electronics::{DisplayStyle, DisplayUnit, EnclosedPsu, Endstop, EndstopStyle, PsuModel};
pub use extruders::{Extruder, ExtruderGear, ExtruderStyle};
pub use hotends::{
    CouplerThread, HeatBlock, HeatBreak, HeatBreakStyle, Hotend, HotendHeatsink, HotendStyle, Nozzle, NozzleMaterial, SiliconeSock,
    Thermistor,
};
pub use motion::{EccentricSpacer, VWheel, WheelStyle, plain_wheel_spacer};
pub use spools::{FilamentSpool, SPOOL_SIZES, SpoolBody};

use glam::Vec3;
use rrender_model::Material;
use rrender_model::Rng;

use crate::Kind;
use crate::finish::{self, Grain};
use crate::mesh::{Shape, revolve, revolve_closed, segments_for};
use crate::metric::{self, MM};
use crate::sdf::{Mesher, Sdf};

pub const KINDS: &[Kind] = &[
    Kind {
        name: "hotend",
        description: "FFF hotend: groove-mount, high-flow or bolt-on, heat sink, heat break, heater block, nozzle, heater, sock",
        generate: hotends::hotend,
    },
    Kind {
        name: "nozzle",
        description: "M6 printer nozzle, standard, long or short: brass, hardened steel, plated copper or stainless, 0.2–1.2 mm",
        generate: hotends::nozzle,
    },
    Kind {
        name: "heat_break",
        description: "Hotend heat break: M6/M7 with thin neck, bimetal, PTFE-lined or all-metal M6 throat",
        generate: hotends::heat_break,
    },
    Kind {
        name: "heat_block",
        description: "Hotend heater block, standard, tall or bolt-on: aluminium or plated copper, heater and thermistor bores, clamp slit",
        generate: hotends::heat_block,
    },
    Kind {
        name: "silicone_sock",
        description: "Silicone sock for a standard, tall or bolt-on heater block",
        generate: hotends::silicone_sock,
    },
    Kind {
        name: "hotend_heatsink",
        description: "Hotend heat sink: turned fins with groove mount and collet, or finned bolt-on block",
        generate: hotends::hotend_heatsink,
    },
    Kind {
        name: "thermistor",
        description: "Hotend temperature sensor: 3 mm cartridge thermistor (10–15 mm) or glass bead in PTFE sleeving",
        generate: hotends::thermistor,
    },
    Kind {
        name: "vslot_wheel",
        description: "V-wheel for V-groove profiles: solid or mini POM, or heavy-duty polycarbonate, with its two bearings",
        generate: motion::vslot_wheel,
    },
    Kind {
        name: "eccentric_spacer",
        description: "Eccentric hex spacer with offset boss, for setting a V-wheel against its rail",
        generate: motion::eccentric_spacer,
    },
    Kind {
        name: "heated_bed",
        description: "Heated bed 120–350 mm: FR4 PCB, aluminium PCB, or aluminium plate with silicone heater; levelling holes",
        generate: beds::heated_bed,
    },
    Kind {
        name: "build_sheet",
        description: "Build sheet: spring steel with smooth or textured PEI, or borosilicate or coated glass",
        generate: beds::build_sheet,
    },
    Kind {
        name: "filament_spool",
        description: "Filament spool 0.25–2.3 kg, plastic, clear or cardboard, filament wound on, label",
        generate: spools::filament_spool,
    },
    Kind {
        name: "blower_fan",
        description: "Radial blower fan 5015, 4010 or 4020: volute housing, forward-curved impeller, mounting ears",
        generate: cooling::blower_fan,
    },
    Kind {
        name: "cooling_duct",
        description: "Printed cooling duct: blower duct to the nozzle, or fan shroud for a round heat sink",
        generate: cooling::cooling_duct,
    },
    Kind {
        name: "extruder",
        description: "Filament extruder for NEMA 17: aluminium lever (single or dual gear) or geared dual-gear housing",
        generate: extruders::extruder,
    },
    Kind {
        name: "extruder_gear",
        description: "Extruder drive gear: knurled with hobbed groove, or dual-drive with spur teeth",
        generate: extruders::extruder_gear,
    },
    Kind {
        name: "display_unit",
        description: "Printer display: 128×64 or 20×4 LCD with rotary knob, or touch screen; in a case or bare board",
        generate: electronics::display_unit,
    },
    Kind {
        name: "endstop",
        description: "Endstop: microswitch on a board or in a housing (plain or roller lever), or slotted optical sensor",
        generate: electronics::endstop,
    },
    Kind {
        name: "enclosed_psu",
        description: "Enclosed switching power supply 24 V 150–360 W: aluminium base, slotted cover, terminal block",
        generate: electronics::enclosed_psu,
    },
];

pub const FILAMENTS: [f32; 2] = [1.75 * MM, 2.85 * MM];

fn sample_filament(rng: &mut Rng) -> f32 {
    if rng.chance(0.85) { FILAMENTS[0] } else { FILAMENTS[1] }
}

fn filament_bore(filament: f32) -> f32 {
    if filament < 2.0 * MM { 2.0 * MM } else { 3.2 * MM }
}

pub fn printed(rng: &mut Rng, color: Vec3) -> Material {
    let layer = *rng.choose(&[0.1, 0.15, 0.2, 0.2, 0.2, 0.25, 0.3]) * MM;
    let m = Material::plastic((color * rng.range(&(0.92..1.05))).min(Vec3::ONE), rng.range(&(0.3..0.55)));
    finish::tool_marks(m, Grain::U, rng.range(&(0.2..0.45)), layer, rng.range(&(0.1..0.25)), 0.5)
}

pub fn print_color(rng: &mut Rng) -> (&'static str, Vec3) {
    *rng.choose(&[
        ("black", Vec3::splat(0.02)),
        ("black", Vec3::splat(0.03)),
        ("galaxy black", Vec3::splat(0.025)),
        ("gray", Vec3::splat(0.2)),
        ("silver", Vec3::splat(0.4)),
        ("white", Vec3::new(0.78, 0.78, 0.75)),
        ("orange", Vec3::new(0.85, 0.22, 0.02)),
        ("red", Vec3::new(0.55, 0.02, 0.02)),
        ("blue", Vec3::new(0.02, 0.1, 0.45)),
        ("green", Vec3::new(0.05, 0.35, 0.06)),
        ("yellow", Vec3::new(0.8, 0.6, 0.02)),
        ("purple", Vec3::new(0.2, 0.04, 0.35)),
    ])
}

fn silicone(rng: &mut Rng, color: Vec3) -> Material {
    let shade = rng.range(&(0.92..1.06));
    finish::rubber(rng, (color * shade).min(Vec3::ONE))
}

pub fn meshed(sdf: &Sdf, cell: f32) -> Shape {
    Mesher { cell, tolerance: 0.15 }.mesh(sdf)
}

fn thread_shell(d: f32, pitch: f32, y0: f32, y1: f32, core: f32, runout: [bool; 2]) -> Shape {
    let minor = metric::external_minor(d, pitch);
    let mut s = metric::external_thread(d, pitch, y0, y1, |r, y| {
        let mut r = r;
        if runout[0] {
            r = r.min(minor + (y - y0));
        }
        if runout[1] {
            r = r.min(minor + (y1 - y));
        }
        r
    });
    let segments = segments_for(0.5 * d);
    let ends = [if runout[0] { minor } else { 0.5 * d }, if runout[1] { minor } else { 0.5 * d }];
    s.append(&metric::annulus(core, ends[0], y0, false, segments));
    s.append(&metric::annulus(core, ends[1], y1, true, segments));
    if core > 0.0 {
        s.append(&revolve(&[glam::Vec2::new(core, y1), glam::Vec2::new(core, y0)], segments));
    }
    s
}

fn turned(outside: &[glam::Vec2], bore: f32, segments: u32) -> Shape {
    let mut section = outside.to_vec();
    if bore > 0.0 {
        let (bottom, top) = (outside[0].y, outside[outside.len() - 1].y);
        section.insert(0, glam::Vec2::new(bore, bottom));
        section.push(glam::Vec2::new(bore, top));
        revolve_closed(&section, segments)
    } else {
        section.insert(0, glam::Vec2::new(0.0, outside[0].y));
        section.push(glam::Vec2::new(0.0, outside[outside.len() - 1].y));
        revolve(&section, segments)
    }
}
