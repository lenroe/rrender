mod caps;
mod clips;
mod containers;
mod plates;
mod strips;
mod trays;

pub use caps::{CapForm, ProtectiveCap, TubeEndCap, TubeSection};
pub use clips::{PanelClip, PushRivet};
pub use containers::{AdhesiveBottle, BOTTLE_SIZES, Cartridge, CartridgeKind, OilCan, OilCanKind};
pub use plates::{Nameplate, NameplateMaterial};
pub use strips::{EDGE_SHEET_RANGES, EdgeProtection, FoamPad, FoamShape, HeatShrink, HeatShrinkForm};
pub use trays::{Pocket, Tray, TrayStyle};

use crate::Kind;

pub use crate::finish::Named as Finish;

pub const KINDS: &[Kind] = &[
    Kind {
        name: "push_rivet",
        description: "Plastic push rivet, dome or flat head, two or four legs, the pin sliding",
        generate: clips::push_rivet,
    },
    Kind { name: "panel_clip", description: "Fir-tree or arrow panel clip with umbrella head", generate: clips::panel_clip },
    Kind {
        name: "protective_cap",
        description: "LDPE protective cap (plain, ribbed, pull tab), tapered plug or flanged plug",
        generate: caps::protective_cap,
    },
    Kind { name: "tube_end_cap", description: "Ribbed PE tube insert, square, rectangular or round", generate: caps::tube_end_cap },
    Kind {
        name: "edge_protection",
        description: "Edge protection U profile, cut length, with lips, steel core or sealing bulb",
        generate: strips::edge_protection,
    },
    Kind {
        name: "foam_pad",
        description: "Foam pad or damping strip, PU, PE, EPDM or neoprene, self-adhesive or plain",
        generate: strips::foam_pad,
    },
    Kind {
        name: "heat_shrink",
        description: "Heat shrink tubing (flat or round) or PVC insulation sleeve, cut piece",
        generate: strips::heat_shrink,
    },
    Kind {
        name: "nameplate",
        description: "Rating plate of aluminium, stainless or plastic with corner holes and a printed texture",
        generate: plates::nameplate,
    },
    Kind {
        name: "adhesive_bottle",
        description: "Threadlocker bottle (10, 50, 250 ml) with nozzle cap",
        generate: containers::adhesive_bottle,
    },
    Kind {
        name: "cartridge",
        description: "Sealant cartridge 310 ml, grease cartridge 400 g (DIN 1284) or 2K cartridge 50 ml",
        generate: containers::cartridge,
    },
    Kind { name: "oil_can", description: "Pump oiler with rigid spout, or plastic precision oiler", generate: containers::oil_can },
];
