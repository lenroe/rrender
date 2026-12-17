mod cotters;
mod dowels;
mod inserts;
mod keys;
mod rings;
mod rivets;
mod spring_pins;
pub mod tools;

pub use super::screws::Coating;
pub use cotters::{RClip, SplitPin};
pub use dowels::{ClevisPin, DowelForm, DowelPin, GroovedPin, Grooves, TaperPin};
pub use inserts::{CoilInsert, InsertStyle, PlasticInsert, Standoff, StandoffStyle};
pub use keys::{KeyForm, ParallelKey, WoodruffKey};
pub use rings::{Circlip, EClip};
pub use rivets::{BlindRivet, RivetFlange, SolidRivet};
pub use spring_pins::{CoiledSpringPin, Duty, SlottedSpringPin};

use glam::{Affine3A, Vec3};
use rrender_model::Symmetry;

use crate::Kind;
use crate::metric::MM;

pub const KINDS: &[Kind] = &[
    Kind {
        name: "dowel_pin",
        description: "Parallel dowel pin (ISO 2338), hardened and ground (ISO 8734), with extraction thread (ISO 8735)",
        generate: dowels::dowel_pin,
    },
    Kind { name: "taper_pin", description: "Taper pin 1:50 (ISO 2339), with extraction thread (ISO 8736)", generate: dowels::taper_pin },
    Kind {
        name: "grooved_pin",
        description: "Grooved pin, full, half, third-length and taper grooves (ISO 8740–8745)",
        generate: dowels::grooved_pin,
    },
    Kind { name: "clevis_pin", description: "Clevis pin with head (ISO 2341 A, and B with split-pin hole)", generate: dowels::clevis_pin },
    Kind {
        name: "slotted_spring_pin",
        description: "Slotted spring pin, heavy (ISO 8752) and light duty (ISO 13337)",
        generate: spring_pins::slotted_spring_pin,
    },
    Kind {
        name: "coiled_spring_pin",
        description: "Coiled spring pin, 2¼ turns of strip (ISO 8750)",
        generate: spring_pins::coiled_spring_pin,
    },
    Kind { name: "split_pin", description: "Split pin (ISO 1234): half-round wire bent double with an eye", generate: cotters::split_pin },
    Kind { name: "r_clip", description: "Spring cotter, R-clip (DIN 11024)", generate: cotters::r_clip },
    Kind { name: "solid_rivet", description: "Solid rivet, round (DIN 660) or countersunk head (DIN 661)", generate: rivets::solid_rivet },
    Kind {
        name: "blind_rivet",
        description: "Blind rivet with mandrel, open or closed end, dome or countersunk (ISO 15973–15984)",
        generate: rivets::blind_rivet,
    },
    Kind { name: "shaft_circlip", description: "Retaining ring for shafts (DIN 471)", generate: rings::shaft_circlip },
    Kind { name: "bore_circlip", description: "Retaining ring for bores (DIN 472)", generate: rings::bore_circlip },
    Kind { name: "e_clip", description: "E-clip, retaining washer for shafts (DIN 6799)", generate: rings::e_clip },
    Kind { name: "parallel_key", description: "Parallel key, forms A, B and C (ISO 773, DIN 6885)", generate: keys::parallel_key },
    Kind { name: "woodruff_key", description: "Woodruff key (ISO 3912, DIN 6888)", generate: keys::woodruff_key },
    Kind { name: "coil_insert", description: "Helical coil thread insert, tanged or tangless (DIN 8140)", generate: inserts::coil_insert },
    Kind {
        name: "plastic_insert",
        description: "Heat-set and press-in brass threaded inserts for plastics",
        generate: inserts::plastic_insert,
    },
    Kind {
        name: "standoff",
        description: "Hex standoff female-female or male-female, round spacers and standoffs",
        generate: inserts::standoff,
    },
];

fn at_height(symmetry: Symmetry, y: f32) -> Symmetry {
    symmetry.transformed(Affine3A::from_translation(Vec3::new(0.0, y, 0.0)))
}
