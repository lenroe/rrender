mod clamps;
mod doors;
mod feet;
mod fixtures;
mod handles;
mod knobs;
mod levers;
pub mod shapes;

pub use clamps::{ToggleClamp, ToggleKind};
pub use doors::{DrawLatch, Hinge, HingeForm, LockDrive, QuarterTurnLock};
pub use feet::{
    Castor, CastorMount, CastorWheel, LevellingFoot, MountEnd, MountShape, MountSize, MountType, RUBBER_MOUNT_SIZES, RubberMount, Tread,
};
pub use fixtures::{
    DRILL_BUSHING_SIZES, DrillBushing, IndexingPlunger, LocatingPin, PLUNGER_SIZES, PinHandle, PlungerHandle, PlungerSize, QuickReleasePin,
};
pub use handles::{PullHandle, PullHandleForm};
pub use knobs::{BALL_KNOB_SIZES, BallKnob, KnobMount, STAR_KNOB_SIZES, StarKnob, StarKnobSize};
pub use levers::{CLAMPING_LEVER_SIZES, ClampingLever, Handwheel, WheelMaterial};
pub use shapes::Finish;

use crate::Kind;

pub const KINDS: &[Kind] = &[
    Kind {
        name: "star_knob",
        description: "Star knob (DIN 6336) or cross knob (DIN 6335) with insert, stud or tapped bore",
        generate: knobs::star_knob,
    },
    Kind {
        name: "ball_knob",
        description: "Ball knob (DIN 319), plastic with insert or steel with tapped bore",
        generate: knobs::ball_knob,
    },
    Kind {
        name: "handwheel",
        description: "Handwheel (DIN 950), spoked or disc, plain or keyed bore, revolving handle (DIN 98)",
        generate: levers::handwheel,
    },
    Kind {
        name: "clamping_lever",
        description: "Adjustable clamping lever, die-cast or plastic, with threaded stud or bush",
        generate: levers::clamping_lever,
    },
    Kind {
        name: "pull_handle",
        description: "Bow handle of round bar or oval profile, or tube handle on posts, with tapped ends",
        generate: handles::pull_handle,
    },
    Kind {
        name: "levelling_foot",
        description: "Levelling foot: threaded spindle, hex and lock nut on a ball-jointed steel, stainless or PA base",
        generate: feet::levelling_foot,
    },
    Kind {
        name: "castor",
        description: "Castor, fixed or swivel, plate or threaded stem, with brake; rubber, PU or PA wheel",
        generate: feet::castor,
    },
    Kind {
        name: "rubber_mount",
        description: "Anti-vibration mount or rubber buffer, types A to E, cylindrical, waisted or conical",
        generate: feet::rubber_mount,
    },
    Kind {
        name: "hinge",
        description: "Hinge: sheet-metal butt hinge, block hinge or aluminium profile hinge; the leaves turn",
        generate: doors::hinge,
    },
    Kind { name: "draw_latch", description: "Draw latch (toggle latch) with wire bail; lever and bail swing", generate: doors::draw_latch },
    Kind {
        name: "quarter_turn_lock",
        description: "Quarter-turn lock: flanged housing, panel nut, cam; slot, triangle, square, double-bit or wing drive",
        generate: doors::quarter_turn_lock,
    },
    Kind {
        name: "toggle_clamp",
        description: "Toggle clamp, vertical, horizontal or push-pull, with spindle and pad; the linkage moves",
        generate: clamps::toggle_clamp,
    },
    Kind {
        name: "indexing_plunger",
        description: "Indexing plunger: threaded body with hex, hardened pin, knob or pull ring",
        generate: fixtures::indexing_plunger,
    },
    Kind {
        name: "quick_release_pin",
        description: "Ball-lock pin with button, T-handle, L-handle or ring",
        generate: fixtures::quick_release_pin,
    },
    Kind {
        name: "locating_pin",
        description: "Locating pin, round or diamond, ball or cone nose, press-fit or threaded",
        generate: fixtures::locating_pin,
    },
    Kind { name: "drill_bushing", description: "Drill bushing, headless (DIN 179) or headed (DIN 172)", generate: fixtures::drill_bushing },
];
