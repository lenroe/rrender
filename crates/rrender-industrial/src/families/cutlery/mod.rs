pub mod fork;
pub mod grip;
pub mod handle;
pub mod knife;
pub mod ladle;
pub mod metal;
pub mod shape;
pub mod spoon;
pub mod turner;
pub mod whisk;

pub use fork::{Fork, ForkStyle};
pub use grip::{Grip, GripStock, Mount};
pub use handle::{Border, Handle, Pattern};
pub use knife::{BladeForm, Knife, KnifeForm, Serration};
pub use ladle::{Ladle, LadleStyle};
pub use metal::Plating;
pub use spoon::{BowlShape, Spoon, SpoonStyle};
pub use turner::{Turner, TurnerStyle};
pub use whisk::{Whisk, WhiskHandle, WhiskStyle};

use crate::Kind;

pub const KINDS: &[Kind] = &[
    Kind {
        name: "fork",
        description: "Fork: modern, bistro, Old English, fiddle, thread, reed, beaded, shell or hammered flatware, bone or riveted handles, carved wood, disposable",
        generate: fork::fork,
    },
    Kind {
        name: "spoon",
        description: "Spoon: table, tea or serving flatware in many patterns and bowl shapes, wooden cooking, horn or disposable",
        generate: spoon::spoon,
    },
    Kind {
        name: "knife",
        description: "Knife: monobloc or stamped table knife, bone or horn hafted, serrated riveted steak knife, fish knife or butter knife",
        generate: knife::knife,
    },
    Kind {
        name: "ladle",
        description: "Ladle: stamped or two-piece stainless, tube handled, silver serving, carved wood, moulded nylon or enamelled",
        generate: ladle::ladle,
    },
    Kind {
        name: "turner",
        description: "Turner: slotted steel, fish turner, offset spatula, nylon, silicone head, wooden spatula or pierced fish slice",
        generate: turner::turner,
    },
    Kind {
        name: "whisk",
        description: "Whisk: balloon, French, flat, ball-tip, coil or twisted-wire, with steel, wood or plastic handle",
        generate: whisk::whisk,
    },
];

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Size {
    Table,
    Small,
    Serving,
}

impl Size {
    pub fn fork_length(self) -> (f32, f32) {
        match self {
            Self::Table => (183.0, 215.0),
            Self::Small => (150.0, 182.0),
            Self::Serving => (215.0, 265.0),
        }
    }

    pub fn fork_name(self) -> &'static str {
        match self {
            Self::Table => "Table fork",
            Self::Small => "Dessert fork",
            Self::Serving => "Serving fork",
        }
    }

    pub fn spoon_name(self, cooking: bool) -> &'static str {
        match (self, cooking) {
            (_, true) => "Cooking spoon",
            (Self::Table, _) => "Table spoon",
            (Self::Small, _) => "Teaspoon",
            (Self::Serving, _) => "Serving spoon",
        }
    }
}
