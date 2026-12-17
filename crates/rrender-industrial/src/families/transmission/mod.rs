pub mod bevel;
mod couplings;
mod drives;
mod gears;
pub mod involute;
mod linear;
mod planetary;
mod pulleys;
pub mod shafts;
pub mod tools;
mod units;
pub mod wheel;
mod worm;

pub use bevel::BevelGear;
pub use couplings::{
    BELLOWS_SIZES, BellowsCoupling, DISC_SIZES, DiscCoupling, Grip, HubFinish, JAW_SIZES, JawCoupling, JawHub, JawSpider, OLDHAM_SIZES,
    OldhamCoupling, OldhamDisc, RIGID_BORES, RigidCoupling, RigidStyle, SpiderGrade, coupling_bore,
};
pub use drives::{
    Cam, ChainTensioner, IdlerPulley, IdlerStyle, Lever, LockingAssembly, RollerChain, TAPER_BUSHES, TaperBush, TaperBushSize,
};
pub use gears::{Gear, GearMaterial, Rack};
pub use linear::{BALL_SCREWS, BallNut, BallScrew, Journal, LeadScrew, LeadScrewNut, LeadScrewSteel, NutMaterial, NutStyle, TR};
pub use planetary::{PlanetCarrier, PlanetGear, RingGear, Stage, SunGear};
pub use pulleys::{
    CHAINS, Chain, GT2, POLY_V, PolyVPulley, PolyVSection, PulleyBody, Sprocket, TIMING, TimingProfile, TimingPulley, V_GROOVES,
    VBeltPulley, VGroove, belt_center_distance, belt_length,
};
pub use shafts::{CirclipGroove, CollarFinish, CollarStyle, Keyway, Shaft, ShaftCollar, ShaftSteel, Spline, SplineHub, SplinedShaft};
pub use units::{
    Brake, BrakeFinish, FREEWHEELS, Freewheel, Gearbox, GearboxFinish, Gearmotor, PlanetaryGearbox, ServoGearmotor, WormGearbox,
    WormGearmotor,
};
pub use wheel::{HubBore, SetScrewSeat};
pub use worm::{Worm, WormSet, WormWheel, WormWheelMaterial};

use glam::Vec3;
use rrender_model::Material;
use rrender_model::Rng;

use crate::Kind;
use crate::finish::{self, Grain, blotches};
use crate::metric::MM;

pub const KINDS: &[Kind] = &[
    Kind {
        name: "spur_gear",
        description: "Spur gear, ISO 54 module, involute teeth (ISO 53), hub, bore and keyway",
        generate: gears::spur_gear,
    },
    Kind { name: "helical_gear", description: "Helical gear, ISO 54 normal module, left or right hand", generate: gears::helical_gear },
    Kind { name: "gear_rack", description: "Gear rack, ISO 54 module, square section, counterbored holes", generate: gears::gear_rack },
    Kind { name: "bevel_gear", description: "Straight bevel or miter gear (ISO 23509), hub and bore", generate: bevel::bevel_gear },
    Kind { name: "worm", description: "Worm shaft, ZA thread of 1–4 starts (DIN 3975), keyed journal", generate: worm::worm },
    Kind { name: "worm_wheel", description: "Worm wheel with throated helical teeth, bronze rim or plastic", generate: worm::worm_wheel },
    Kind {
        name: "ring_gear",
        description: "Planetary ring gear with internal teeth, bolt holes or flange",
        generate: planetary::ring_gear,
    },
    Kind { name: "planet_gear", description: "Planet gear, spur or helical, with needle bearing bore", generate: planetary::planet_gear },
    Kind { name: "sun_gear", description: "Sun pinion shaft of a planetary stage, keyed input shaft", generate: planetary::sun_gear },
    Kind {
        name: "planet_carrier",
        description: "Planet carrier, single or double plate, pins, hub or output shaft",
        generate: planetary::planet_carrier,
    },
    Kind { name: "sprocket", description: "Roller chain sprocket (ISO 606), simplex or duplex, plate or hub", generate: pulleys::sprocket },
    Kind {
        name: "v_belt_pulley",
        description: "Narrow V-belt pulley (DIN 2211), SPZ to SPC, 1–4 grooves",
        generate: pulleys::v_belt_pulley,
    },
    Kind { name: "poly_v_pulley", description: "V-ribbed belt pulley (ISO 9982), PH to PL", generate: pulleys::poly_v_pulley },
    Kind {
        name: "timing_pulley",
        description: "Timing belt pulley, curvilinear (ISO 13050), T or AT, with flanges",
        generate: pulleys::timing_pulley,
    },
    Kind {
        name: "shaft",
        description: "Machined shaft: plain, stepped or hollow, keyways (DIN 6885), circlip grooves, centre holes",
        generate: shafts::shaft,
    },
    Kind {
        name: "splined_shaft",
        description: "Splined shaft, ISO 14 straight-sided or DIN 5480 involute",
        generate: shafts::splined_shaft,
    },
    Kind { name: "spline_hub", description: "Splined hub, plain or flanged, ISO 14 or DIN 5480", generate: shafts::spline_hub },
    Kind {
        name: "shaft_collar",
        description: "Shaft collar: DIN 705 set collar or one- or two-piece clamp collar",
        generate: shafts::shaft_collar,
    },
    Kind { name: "jaw_coupling_hub", description: "Jaw coupling hub, set screw or clamp", generate: couplings::jaw_coupling_hub },
    Kind {
        name: "jaw_coupling_spider",
        description: "Jaw coupling spider, polyurethane or NBR star",
        generate: couplings::jaw_coupling_spider,
    },
    Kind { name: "jaw_coupling", description: "Jaw coupling assembled: two hubs and the spider", generate: couplings::jaw_coupling },
    Kind {
        name: "bellows_coupling",
        description: "Metal bellows coupling with aluminium clamp hubs",
        generate: couplings::bellows_coupling,
    },
    Kind {
        name: "disc_coupling",
        description: "Disc coupling: lobed flange hubs, stainless disc pack, alternate bolts",
        generate: couplings::disc_coupling,
    },
    Kind {
        name: "oldham_coupling",
        description: "Oldham coupling: two hubs and a plastic centre disc",
        generate: couplings::oldham_coupling,
    },
    Kind {
        name: "rigid_coupling",
        description: "Rigid coupling: set screw sleeve, one- or two-piece clamp",
        generate: couplings::rigid_coupling,
    },
    Kind { name: "lead_screw", description: "Trapezoidal lead screw (DIN 103), cut or with machined ends", generate: linear::lead_screw },
    Kind {
        name: "lead_screw_nut",
        description: "Lead screw nut, bronze or plastic, flanged, round or hexagon",
        generate: linear::lead_screw_nut,
    },
    Kind {
        name: "ball_screw",
        description: "Ball screw shaft (ISO 3408), gothic arch groove, machined ends",
        generate: linear::ball_screw,
    },
    Kind { name: "ball_nut", description: "Flanged ball nut (DIN 69051), return tubes or end caps, wipers", generate: linear::ball_nut },
    Kind {
        name: "locking_assembly",
        description: "Keyless locking assembly: slit cone rings, thrust rings, screws",
        generate: drives::locking_assembly,
    },
    Kind { name: "taper_bushing", description: "Taper bush, keyed bore, grub screw half holes", generate: drives::taper_bushing },
    Kind { name: "roller_chain", description: "Roller chain piece (ISO 606), simplex or duplex", generate: drives::roller_chain },
    Kind { name: "idler_pulley", description: "Idler pulley on a ball bearing: flat, flanged or V", generate: drives::idler_pulley },
    Kind {
        name: "chain_tensioner",
        description: "Chain tensioner: pivot block, arm and idler sprocket",
        generate: drives::chain_tensioner,
    },
    Kind { name: "cam", description: "Disc cam or eccentric on a keyed hub", generate: drives::cam },
    Kind { name: "lever", description: "Lever arm with keyed hub boss and pin eye", generate: drives::lever },
    Kind { name: "freewheel", description: "Sprag freewheel in ball bearing dimensions (CSK, -P, -PP)", generate: units::freewheel },
    Kind { name: "brake", description: "Spring-applied electromagnetic brake with rotor and the cable's boss", generate: units::brake },
    Kind { name: "gearbox", description: "Worm gearbox or inline planetary gearbox", generate: units::gearbox },
    Kind { name: "gearmotor", description: "Worm gearmotor with AC motor, or planetary servo gearmotor", generate: units::gearmotor },
];

pub fn sintered_steel(rng: &mut Rng) -> Material {
    let shade = rng.range(&(0.38..0.5));
    Material::metal(Vec3::splat(shade), rng.range(&(0.42..0.58))).with_finish(blotches(
        rng.log_range(&(0.002..0.008)),
        0.45,
        Some(Vec3::splat(shade * 0.75)),
        Some(0.65),
    ))
}

pub fn gear_steel(rng: &mut Rng) -> (&'static str, Material) {
    match rng.below(10) {
        0..=3 => ("C45", finish::machined_steel(rng, Grain::U)),
        4 | 5 => ("C45, black oxide", finish::black_oxide(rng)),
        6 | 7 => ("16MnCr5, phosphated", finish::phosphated(rng)),
        _ => {
            let shade = rng.range(&(0.36..0.46));
            ("16MnCr5, case hardened", finish::grained(Material::metal(Vec3::splat(shade), rng.range(&(0.25..0.4))), Grain::U, 0.5))
        }
    }
}

pub fn gear_plastic(rng: &mut Rng) -> (&'static str, Material) {
    let (name, color, roughness) = match rng.below(9) {
        0..=2 => ("POM", Vec3::new(0.80, 0.80, 0.76), rng.range(&(0.25..0.4))),
        3 | 4 => ("POM", Vec3::splat(rng.range(&(0.015..0.03))), rng.range(&(0.25..0.4))),
        5 | 6 => ("PA6", Vec3::new(0.78, 0.73, 0.60), rng.range(&(0.35..0.5))),
        7 => ("PA66", Vec3::splat(rng.range(&(0.02..0.035))), rng.range(&(0.35..0.55))),
        _ => ("PA12", Vec3::new(0.86, 0.85, 0.80), rng.range(&(0.4..0.55))),
    };
    (name, Material::plastic(color, roughness).clearcoat(rng.range(&(0.0..0.3)), 0.25))
}

pub fn cast_body(rng: &mut Rng) -> (&'static str, Material) {
    if rng.chance(0.5) {
        ("EN-GJL-250", finish::machined_cast_iron(rng, Grain::U))
    } else {
        ("EN-GJL-250, phosphated", finish::phosphated(rng))
    }
}

pub fn hub_aluminium(rng: &mut Rng) -> (&'static str, Material) {
    match rng.below(4) {
        0 | 1 => ("aluminium", finish::aluminium(rng, Grain::U)),
        2 => ("aluminium, anodized", finish::anodized(rng, None)),
        _ => {
            let black = Vec3::splat(rng.range(&(0.025..0.05)));
            ("aluminium, black anodized", finish::anodized(rng, Some(black)))
        }
    }
}

pub fn cast_bronze(rng: &mut Rng) -> Material {
    if rng.chance(0.8) { finish::bronze(rng, false) } else { finish::brass(rng, Grain::U) }
}
