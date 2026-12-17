pub mod art;
pub mod blisters;
pub mod board;
pub mod carton_labels;
pub mod cartons;
pub mod font;
pub mod graphics;
pub mod tin_labels;
pub mod tins;

pub use blisters::{BlisterPack, BlisterStyle, Cavity, Pills};
pub use cartons::{CartonStyle, Closure, FoldingCarton};
pub use tins::{Tin, TinStyle};

use crate::Kind;

pub const KINDS: &[Kind] = &[
    Kind {
        name: "folding_carton",
        description: "Printed folding carton: cereal, tea, medicine, cosmetics and tissue boxes, gable-top and aseptic brick drink cartons, sleeve-and-tray boxes; tuck ends, glued flaps, invented labels",
        generate: cartons::folding_carton,
    },
    Kind {
        name: "tin",
        description: "Tinplate packaging: beaded food cans with paper labels, ring-pull cans, sardine tins, hinged mint tins, round cookie tins, tea caddies and polish tins; double seams and lithographed labels",
        generate: tins::tin,
    },
    Kind {
        name: "blister_pack",
        description: "Blister packs: pharmaceutical tablet and capsule cards with printed foil, retail hanging card blisters, PET clamshells and hanging-tab packs holding hardware or cells",
        generate: blisters::blister_pack,
    },
];
