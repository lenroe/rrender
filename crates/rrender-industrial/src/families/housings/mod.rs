pub mod build;
mod cast_valve;
mod castings;
mod enclosures;
mod machined;
mod panels;
mod profiles;
mod sheet_metal;
pub mod spec;

pub use cast_valve::CastValveBody;
pub use castings::{
    CastFinish, END_CAP_BEARINGS, END_SHIELD_BEARINGS, END_SHIELD_SPIGOTS, EndCap, GEARBOX_BEARINGS, GearboxHousing, MotorEndShield,
    PUMP_SIZES, PumpHousing, VALVE_SIZES, ValveBody,
};
pub use enclosures::{BoxMaterial, Entry, JunctionBox, PlasticHousing, Wall, WallBox};
pub use machined::{
    BSPP, BasePlate, Bspp, Fins, FlangedSleeve, HeatSink, Machining, ManifoldBlock, ManifoldPort, RoundSpacer, spacer_finish,
};
pub use panels::{AccessPanel, CoverHandle, CoverPanel, GuardInfill, GuardPanel, LaserPlate, PlateFinish, PlateShape, TrayCover};
pub use profiles::{
    CornerBracket, Extrusion, MODULE, Profile, ProfileEndCap, Punching, Section, SlotLine, SlotSystem, SteelProfile, TNut, Tabs,
    V_HALF_OPENING, VSlotProfile, WeldedFrame,
};
pub use sheet_metal::{BracketStyle, SheetBracket, SheetFlange};
pub use spec::{BoltHole, Cut, Finish};

use glam::Vec3;
use rrender_model::Material;
use rrender_model::Rng;

use crate::Kind;
use crate::finish::{self, Grain};
use crate::metric::{self, Fit, MM};

pub const KINDS: &[Kind] = &[
    Kind {
        name: "sheet_bracket",
        description: "Bent sheet metal bracket: L, U, Z, hat or gusseted angle, with holes and slots",
        generate: sheet_metal::bracket,
    },
    Kind {
        name: "laser_plate",
        description: "Laser-cut plate with holes, slots and cut-outs: rectangular, round, gusset, L",
        generate: panels::laser_plate,
    },
    Kind {
        name: "cover_panel",
        description: "Cover or access panel: bent sheet tray, or flat plate with screws and gasket",
        generate: panels::cover_panel,
    },
    Kind {
        name: "guard_panel",
        description: "Machine guard panel (ISO 14120): mesh, perforated sheet or polycarbonate in a tube frame",
        generate: panels::guard_panel,
    },
    Kind {
        name: "extrusion_profile",
        description: "Aluminium extrusion profile, slot 6, 8 or 10 system or 20 mm V-groove, sawn to length, core bores tapped",
        generate: profiles::extrusion_profile,
    },
    Kind { name: "t_nut", description: "T-slot nut for aluminium profiles, sliding or roll-in", generate: profiles::t_nut },
    Kind { name: "corner_bracket", description: "Die-cast angle bracket for aluminium profiles", generate: profiles::corner_bracket },
    Kind { name: "profile_end_cap", description: "Molded end cap for aluminium profiles", generate: profiles::profile_end_cap },
    Kind {
        name: "steel_profile",
        description: "Structural steel section cut to length: angle, UPN channel, IPE beam, hollow section",
        generate: profiles::steel_profile,
    },
    Kind {
        name: "welded_frame",
        description: "Welded frame of square or rectangular tube, mitred, with welds",
        generate: profiles::welded_frame,
    },
    Kind {
        name: "base_plate",
        description: "Machined base plate: pockets, tapped hole patterns, counterbores, dowel holes",
        generate: machined::base_plate,
    },
    Kind { name: "heat_sink", description: "Extruded aluminium heat sink with fins, or pin fin", generate: machined::heat_sink },
    Kind { name: "spacer", description: "Turned spacer (distance sleeve) or flanged sleeve", generate: machined::spacer },
    Kind {
        name: "enclosure",
        description: "Junction box or small enclosure (IEC 60529): molded polymer, die-cast aluminium, sheet steel with door",
        generate: enclosures::enclosure,
    },
    Kind { name: "bearing_cap", description: "Bearing end cap with spigot, closed or with a shaft seal", generate: castings::bearing_cap },
    Kind {
        name: "motor_end_shield",
        description: "Motor end shield (IEC 60034): spigot, bearing seat, ribs, bolt lugs",
        generate: castings::motor_end_shield,
    },
    Kind {
        name: "gearbox_housing",
        description: "Split gearbox housing, lower half: half bearing bores, bosses, ribs, split flange, drain plug",
        generate: castings::gearbox_housing,
    },
    Kind {
        name: "valve_body",
        description: "Valve body, bonnet off: globe or gate, flanged (EN 1092-1) or threaded ends, as unions or one cored casting",
        generate: castings::valve_body,
    },
    Kind {
        name: "pump_housing",
        description: "End-suction pump volute casing with suction, discharge and rear flanges",
        generate: castings::pump_housing,
    },
];

fn sheet_finish(rng: &mut Rng) -> (&'static str, Material) {
    match rng.below(10) {
        0..=2 => ("zinc plated", finish::zinc_plated(rng)),
        3 | 4 => ("galvanized", finish::galvanized(rng)),
        5 => ("stainless 1.4301", finish::stainless(rng, Grain::U)),
        6..=8 => {
            let color = finish::machine_color(rng);
            ("powder coated", finish::powder_coat(rng, color))
        }
        _ => ("aluminium", finish::blasted_aluminium(rng)),
    }
}

fn mill_scale(rng: &mut Rng) -> Material {
    let shade = rng.range(&(0.07..0.13));
    Material { metallic: rng.range(&(0.4..0.7)), ..Material::plastic(Vec3::new(shade, shade * 1.03, shade * 1.1), rng.range(&(0.5..0.7))) }
        .with_finish(rrender_model::FinishLayer {
            color: Some(Vec3::new(0.16, 0.15, 0.14)),
            roughness: Some(0.8),
            threshold: 0.4,
            softness: 0.35,
            ..rrender_model::FinishLayer::new(rrender_model::Mask::Noise, rng.log_range(&(0.01..0.05))).strength(0.4)
        })
}

fn laser_edge(rng: &mut Rng, bright: bool) -> Material {
    if bright {
        Material::metal(Vec3::splat(rng.range(&(0.45..0.6))), rng.range(&(0.35..0.5)))
    } else {
        let shade = rng.range(&(0.05..0.1));
        Material { metallic: 0.6, ..Material::plastic(Vec3::new(shade, shade, shade * 1.15), rng.range(&(0.4..0.6))) }
    }
}

fn polycarbonate(rng: &mut Rng) -> Material {
    let tint = if rng.chance(0.75) { Vec3::new(0.95, 0.97, 0.97) } else { Vec3::new(0.75, 0.6, 0.45) };
    Material { transmission: 1.0, ior: 1.585, ..Material::plastic(tint, rng.range(&(0.0..0.04))) }
}

fn clearance(d: f32) -> f32 {
    metric::size(d).map_or(1.1 * d, |m| m.clearance_hole(Fit::Medium) / MM)
}
