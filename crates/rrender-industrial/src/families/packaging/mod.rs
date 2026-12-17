pub mod assortment;
pub mod blister;
pub mod jedec;
pub mod kitting;
pub mod loft;
pub mod reels;

pub use assortment::{AssortmentBox, AssortmentInsert, Layout};
pub use blister::{BlisterCavity, BlisterSheet, BlisterTray, Footprint};
pub use jedec::{JedecTray, Seat, TRAY_PACKAGES, TrayPackage};
pub use kitting::{Cutout, FoamColor, FoamInsert, KittingTray, Outline};
pub use reels::{CarrierTape, ReelColor, TAPE_WIDTHS, TapeKind, TapeReel, Winding};

use crate::Kind;

pub const KINDS: &[Kind] = &[
    Kind {
        name: "jedec_tray",
        description: "JEDEC matrix tray 322.6×135.9 mm for one IC outline: pocket grid, ledges or pedestals, hold-downs, pin-1 chamfer",
        generate: jedec::jedec_tray,
    },
    Kind {
        name: "blister_tray",
        description: "Thermoformed blister tray, PET, PS or HIPS: a grid of drafted cavities or a kit, stacking ledges, skirt",
        generate: blister::blister_tray,
    },
    Kind {
        name: "kitting_tray",
        description: "Low Euro stacking tray for kitting, 300×200 to 600×400: drafted walls, stacking rim and foot, ribs, hand openings",
        generate: kitting::kitting_tray,
    },
    Kind {
        name: "foam_insert",
        description: "Laminated PE foam insert (shadow board), one color or two-tone, cutouts shaped to parts with finger notches",
        generate: kitting::foam_insert,
    },
    Kind {
        name: "assortment_box",
        description: "Assortment box: PP base with compartments or an insert grid, hinged clear or colored lid, latches, handle",
        generate: assortment::assortment_box,
    },
    Kind {
        name: "assortment_insert",
        description: "Insert box for an assortment box: drafted PP cup on grid cells, scoop floor, grip tab",
        generate: assortment::assortment_insert,
    },
    Kind {
        name: "tape_reel",
        description: "Tape reel (EIA-481-D) 7, 13 or 15 in: windowed flanges, hub, 13 mm arbor hole with drive slots",
        generate: reels::tape_reel,
    },
];
