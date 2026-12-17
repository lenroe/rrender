mod ball;
mod linear;
mod mounted;
mod plain;
mod roller;
mod rolling;
pub mod toolkit;

pub use ball::{AngularContact, SelfAligning, ThrustBall};
pub use linear::{
    BallScrewSupport, CamFollower, GuideCarriage, GuideRail, GuideRailFinish, LinearBushing, LinearBushingStyle, LinearModule, LinearShaft,
    ShaftFinish,
};
pub use mounted::{AdapterSleeve, MountedHousing, MountedUnit, PlummerBlockHousing};
pub use plain::{Lining, PolymerBushing, PolymerGrade, RodEnd, RodEndFinish, SeriesE, SinteredBushing, SphericalPlain, WrappedBushing};
pub use roller::{CrossedRollerBearing, Cylindrical, Needle, NeedleStyle, SphericalRoller, Tapered, TaperedPiece};
pub use rolling::{Boundary, Closure, DeepGroove};

use glam::Vec3;
use rrender_model::Material;
use rrender_model::Rng;

use crate::Kind;
use crate::finish::{self, Grain, f0};
use crate::metric::MM;

pub const KINDS: &[Kind] = &[
    Kind {
        name: "deep_groove_ball_bearing",
        description: "Deep groove ball bearing, 60/62/63/69/6xx series (ISO 15): open, shielded (ZZ) or sealed (2RS)",
        generate: rolling::deep_groove,
    },
    Kind {
        name: "angular_contact_ball_bearing",
        description: "Angular contact ball bearing, 72xx/73xx B, AC, C (ISO 15), window cage",
        generate: ball::angular_contact,
    },
    Kind {
        name: "self_aligning_ball_bearing",
        description: "Self-aligning ball bearing, 12xx/13xx/22xx/23xx (ISO 15), spherical outer raceway",
        generate: ball::self_aligning,
    },
    Kind {
        name: "cylindrical_roller_bearing",
        description: "Cylindrical roller bearing, NU/NJ/N/NUP 2, 3, 22, 23 series (ISO 15)",
        generate: roller::cylindrical,
    },
    Kind {
        name: "tapered_roller_bearing",
        description: "Tapered roller bearing, 302/303/320/322/323 series (ISO 355): complete, cone or cup",
        generate: roller::tapered,
    },
    Kind {
        name: "spherical_roller_bearing",
        description: "Spherical roller bearing, 222/223/213 series (ISO 15), steel or brass cages, W33 groove",
        generate: roller::spherical_roller,
    },
    Kind {
        name: "needle_roller_bearing",
        description: "Needle roller bearing (ISO 3245): drawn cup HK/BK, machined NK/NA49, needle cage K",
        generate: roller::needle,
    },
    Kind {
        name: "thrust_ball_bearing",
        description: "Single direction thrust ball bearing, 511xx-514xx (ISO 104)",
        generate: ball::thrust_ball,
    },
    Kind {
        name: "crossed_roller_bearing",
        description: "Crossed roller bearing (RB, RU): split or integral rings, rollers crosswise, mounting holes",
        generate: roller::crossed_roller_bearing,
    },
    Kind {
        name: "sintered_bushing",
        description: "Sintered bronze (or iron) bushing, cylindrical or flanged (ISO 2795)",
        generate: plain::sintered_bushing,
    },
    Kind {
        name: "wrapped_bushing",
        description: "Wrapped composite bushing with PTFE lining and split line, plain or flanged (ISO 3547)",
        generate: plain::wrapped_bushing,
    },
    Kind {
        name: "polymer_bushing",
        description: "Polymer plain bushing, sleeve or flanged (dry running)",
        generate: plain::polymer_bushing,
    },
    Kind {
        name: "spherical_plain_bearing",
        description: "Spherical plain bearing GE..E/ES (ISO 12240-1), fractured outer ring",
        generate: plain::spherical_plain,
    },
    Kind { name: "rod_end", description: "Rod end SI/SA..E, female or male thread (ISO 12240-4), grease nipple", generate: plain::rod_end },
    Kind {
        name: "mounted_bearing_unit",
        description: "Mounted bearing unit UCP/UCF/UCFL 2xx: insert bearing in painted cast housing, grease nipple",
        generate: mounted::mounted_unit,
    },
    Kind {
        name: "plummer_block_housing",
        description: "Split plummer block housing, SN 5 series sizes, with cap bolts, seals and lubrication fitting",
        generate: mounted::plummer_block,
    },
    Kind {
        name: "adapter_sleeve",
        description: "Adapter sleeve H 2xx/3xx with KM lock nut and MB lock washer",
        generate: mounted::adapter_sleeve,
    },
    Kind {
        name: "cam_follower",
        description: "Cam follower (stud type KR) or track roller (yoke type NATR), crowned or cylindrical, sealed",
        generate: linear::cam_follower,
    },
    Kind {
        name: "guide_rail",
        description: "Profile rail guide rail, four-row or miniature, counterbored holes at pitch",
        generate: linear::guide_rail,
    },
    Kind {
        name: "guide_carriage",
        description: "Profile rail carriage, block or flanged, end caps, seals and grease nipple",
        generate: linear::guide_carriage,
    },
    Kind {
        name: "linear_bushing",
        description: "Linear ball bushing LM..UU, long, round or square flanged (ISO 10285)",
        generate: linear::linear_bushing,
    },
    Kind { name: "linear_shaft", description: "Hardened and ground linear shaft h6, cut to length", generate: linear::linear_shaft },
    Kind {
        name: "linear_module",
        description: "Linear module (ball screw or belt actuator) with carriage, end blocks and stepper motor",
        generate: linear::linear_module,
    },
    Kind {
        name: "ball_screw_support",
        description: "Ball screw support unit, fixed side (BK) or floating side (BF)",
        generate: linear::ball_screw_support,
    },
];

fn ground(rng: &mut Rng, stainless: bool) -> Material {
    if stainless {
        finish::grained(Material::metal(f0::STAINLESS * rng.range(&(0.95..1.02)), rng.range(&(0.06..0.14))), Grain::U, 0.4)
    } else {
        finish::ground_steel(rng, Grain::U)
    }
}

fn turned(rng: &mut Rng, stainless: bool) -> Material {
    let color = if stainless { f0::STAINLESS } else { f0::STEEL } * rng.range(&(0.8..0.9));
    finish::grained(Material::metal(color, rng.range(&(0.28..0.42))), Grain::U, rng.range(&(0.4..0.7)))
}

fn polished(rng: &mut Rng, stainless: bool) -> Material {
    let color = if stainless { f0::STAINLESS } else { f0::STEEL * 1.04 };
    Material::metal(color.min(Vec3::ONE), rng.range(&(0.02..0.06)))
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Cage {
    Steel,
    Brass,
    Polyamide,
    Phenolic,
}

impl Cage {
    fn material(self, rng: &mut Rng) -> Material {
        match self {
            Cage::Steel => {
                let tint = *rng.choose(&[Vec3::ONE, Vec3::new(1.0, 0.97, 0.9), Vec3::new(0.85, 0.85, 0.86)]);
                Material::metal(f0::STEEL * tint * rng.range(&(0.7..0.85)), rng.range(&(0.35..0.5)))
            }
            Cage::Brass => finish::brass(rng, Grain::U),
            Cage::Polyamide => Material::plastic(Vec3::splat(rng.range(&(0.015..0.035))), rng.range(&(0.35..0.55))),
            Cage::Phenolic => Material::plastic(Vec3::new(0.32, 0.17, 0.08) * rng.range(&(0.7..1.1)), rng.range(&(0.3..0.45))),
        }
    }

    fn suffix(self) -> &'static str {
        match self {
            Cage::Steel => "",
            Cage::Brass => "M",
            Cage::Polyamide => "TN9",
            Cage::Phenolic => "TP",
        }
    }
}

fn seal_rubber(rng: &mut Rng) -> Material {
    let color = match rng.below(20) {
        0..=10 => Vec3::splat(rng.range(&(0.015..0.03))),
        11 | 12 => Vec3::new(0.02, 0.09, 0.32),
        13 | 14 => Vec3::new(0.62, 0.2, 0.02),
        15 | 16 => Vec3::new(0.12, 0.05, 0.025),
        17 => Vec3::new(0.45, 0.04, 0.03),
        18 => Vec3::new(0.03, 0.14, 0.05),
        _ => Vec3::splat(0.25),
    };
    let shade = rng.range(&(0.9..1.1));
    finish::rubber(rng, color * shade)
}

fn shield_steel(rng: &mut Rng, stainless: bool) -> Material {
    if stainless || rng.chance(0.15) {
        finish::stainless(rng, Grain::U)
    } else if rng.chance(0.4) {
        finish::zinc_plated(rng)
    } else {
        finish::grained(Material::metal(f0::STEEL * rng.range(&(0.85..0.95)), rng.range(&(0.2..0.32))), Grain::U, 0.5)
    }
}

fn housing_paint(rng: &mut Rng) -> Material {
    if rng.chance(0.12) {
        return finish::cast_iron(rng);
    }
    let color = match rng.below(10) {
        0..=3 => Vec3::new(0.3, 0.32, 0.33),
        4 => Vec3::new(0.55, 0.57, 0.56),
        5 | 6 => Vec3::new(0.04, 0.12, 0.3),
        7 => Vec3::splat(0.025),
        8 => Vec3::new(0.05, 0.18, 0.1),
        _ => finish::machine_color(rng),
    };
    let m = Material::plastic(color * rng.range(&(0.9..1.08)), rng.range(&(0.45..0.7)));
    m.with_finish(rrender_model::FinishLayer {
        roughness: Some(0.8),
        threshold: 0.45,
        softness: 0.3,
        ..rrender_model::FinishLayer::new(rrender_model::Mask::Noise, 0.0015).strength(0.5)
    })
}

fn nipple_finish(rng: &mut Rng) -> Material {
    match rng.below(10) {
        0..=3 => finish::zinc_plated(rng),
        4..=6 => finish::yellow_zinc(rng),
        7 | 8 => finish::brass(rng, Grain::None),
        _ => finish::stainless(rng, Grain::None),
    }
}
