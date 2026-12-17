//! Scene building for rrender: dataset stages, randomized scenes, physics drops, BOP export, scanned objects and demo scenes.

pub mod assets;
pub mod bop;
mod cables;
mod demos;
pub mod objaverse;
mod parts;
#[cfg(feature = "physics")]
pub mod physics;
pub mod random;
pub mod random_scene;
pub mod stage;
pub mod stages;
pub mod tools;
pub mod usd;

pub use demos::{DemoScene, SCENES, find};
