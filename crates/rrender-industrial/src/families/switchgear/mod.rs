mod fans;
mod markers;
mod plates;
mod rail;
mod signals;
mod wiring;

pub use fans::{FAN_FRAMES, FanFrame, FilterFan, Grille};
pub use markers::TerminalMarker;
pub use plates::{CabinetPlate, CabinetPlateFinish, CabinetPlateHole};
pub use rail::{EndBracket, EndBracketStyle, EndPlate, FuseStyle, FuseTerminal};
pub use signals::{StackLight, StackMount, TierColor};
pub use wiring::CombBusbar;

use crate::Kind;

pub const KINDS: &[Kind] = &[
    Kind {
        name: "end_bracket",
        description: "Terminal end bracket for TS35 rail: plastic with clamping screw, screwless snap-on, or steel",
        generate: rail::end_bracket,
    },
    Kind { name: "end_plate", description: "End cover plate closing the open side of a terminal block row", generate: rail::end_plate },
    Kind {
        name: "fuse_terminal",
        description: "Fuse terminal block (5×20 mm, hinged lever) or DIN-rail fuse holder (10×38 mm, swing-out carrier)",
        generate: rail::fuse_terminal,
    },
    Kind {
        name: "comb_busbar",
        description: "Insulated comb busbar for modular devices, 1–4 phases, pin or fork type, cut to length",
        generate: wiring::comb_busbar,
    },
    Kind {
        name: "terminal_marker",
        description: "Snap-in marker strip for terminal blocks (5 or 10 tags), printed",
        generate: markers::terminal_marker,
    },
    Kind {
        name: "cabinet_plate",
        description: "Enclosure mounting plate, sheet steel 2–3 mm, folded edges, drilled and tapped for rails and ducts or perforated",
        generate: plates::cabinet_plate,
    },
    Kind {
        name: "filter_fan",
        description: "Enclosure filter fan or outlet filter (92–292 mm cut-out): louvered grille, filter mat, fan housing",
        generate: fans::filter_fan,
    },
    Kind {
        name: "stack_light",
        description: "Signal tower (Ø40–70 mm) of 1–5 lens tiers, optional buzzer, on a foot or a pole; or a signal beacon",
        generate: signals::stack_light,
    },
];
