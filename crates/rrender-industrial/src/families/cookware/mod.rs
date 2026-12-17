pub mod bowl;
pub mod decor;
pub mod handles;
pub mod hardware;
pub mod kettle;
pub mod lid;
pub mod mug;
pub mod pan;
pub mod plate;
pub mod pot;
pub mod shell;
pub mod surface;
pub mod ware;

pub use bowl::{Bowl, BowlStyle};
pub use kettle::{Bail, Kettle, KettleHandle, KettleStyle, Rear, Strap};
pub use mug::{HandleShape, Mug, MugStyle};
pub use pan::{FryingPan, PanStyle};
pub use plate::{Plate, PlateForm, PlateStyle};
pub use pot::{Pot, PotGrip, PotStyle};

use rrender_model::Rng;

use crate::Kind;

pub const KINDS: &[Kind] = &[
    Kind {
        name: "pot",
        description: "Saucepan, stockpot, Dutch oven or casserole: clad stainless, enamelled iron or steel, copper, spun aluminium or earthenware; riveted, welded or cast handles, lids with knobs and vents",
        generate: pot::pot,
    },
    Kind {
        name: "frying_pan",
        description: "Frying pan 20–30 cm: non-stick, ceramic, clad stainless, seasoned or enamelled cast iron, carbon steel, copper, grill or crêpe pan; pour spouts, riveted or cast handle with hang hole",
        generate: pan::frying_pan,
    },
    Kind {
        name: "kettle",
        description: "Kettle: whistling stovetop, enamel, gooseneck pour-over, electric on a power base, copper or cast iron tetsubin with hobnails; spout, lid with knob, bail, strap, rear or side handle",
        generate: kettle::kettle,
    },
    Kind {
        name: "plate",
        description: "Plate: rimmed, coupe, square, scalloped or soup in porcelain or stoneware, melamine or enamelled camp plate; foot ring, glaze breaks and pooling, gold or printed rims, sprigs, bands and checks",
        generate: plate::plate,
    },
    Kind {
        name: "bowl",
        description: "Bowl: rice, donburi, cereal, serving, mixing, melamine, enamel or stainless; foot ring, raw clay foot, reactive and speckled glazes, painted bands and fluting",
        generate: bowl::bowl,
    },
    Kind {
        name: "mug",
        description: "Mug: straight, diner, tapered, bellied, hand-thrown, enamel camp, barrel or faceted; pulled and strap handles, dipped glaze, raw foot and printed decoration",
        generate: mug::mug,
    },
];

fn range(rng: &mut Rng, lo: f32, hi: f32) -> f32 {
    rng.range(&(lo..hi))
}

pub(crate) fn designation(head: String, words: &[&str]) -> String {
    words.iter().filter(|w| !w.is_empty()).fold(head, |s, w| format!("{s}, {w}"))
}
