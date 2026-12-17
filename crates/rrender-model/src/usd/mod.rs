//! A self-contained reader for USD layers (`.usda`, `.usdc`, `.usdz`) and the composed scene they describe.

mod crate_file;
mod layer;
mod lz4;
mod package;
mod scene;
mod stage;
mod text;
mod value;

pub use crate_file::read_crate;
pub use layer::{Layer, Spec, SpecKind};
pub use package::Package;
pub use scene::{Animation, Dome, NamedCamera, Pose, UsdScene, load};
pub use text::read_text;
pub use value::{LayerOffset, ListOp, Reference, Specifier, Value};
