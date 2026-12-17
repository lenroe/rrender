//! GPU path tracer on wgpu: scenes, rendering, ground-truth outputs and sensor simulation.

mod bvh;
mod context;
pub mod demo;
#[cfg(feature = "oidn")]
mod denoise;
mod frame;
mod gpu;
mod render;
pub mod scene;
pub mod sensor;
pub mod timing;

pub use context::Context;
#[cfg(feature = "oidn")]
pub use denoise::{DenoiseInput, Denoiser};
pub use frame::{Frame, camera_encode};
pub use render::{Outputs, RenderSettings, Renderer, ViewMode};
pub use scene::{
    Camera, Checkpoint, Distortion, Environment, HdrImage, Instance, InstanceId, Light, MaterialId, MeshId, ModelId, ModelPart, Scene,
};

pub use glam;
pub use wgpu;

#[derive(Debug)]
pub enum Error {
    Gpu(String),
    Io(std::io::Error),
    Image(image::ImageError),
    Exr(String),
    MissingOutput(&'static str),
    Denoise(String),
    InvalidInput(String),
    Model(rrender_model::Error),
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Error::Gpu(e) => write!(f, "GPU error: {e}"),
            Error::Io(e) => write!(f, "I/O error: {e}"),
            Error::Image(e) => write!(f, "image error: {e}"),
            Error::Exr(e) => write!(f, "EXR error: {e}"),
            Error::MissingOutput(o) => write!(f, "output `{o}` was not rendered (see RenderSettings::outputs)"),
            Error::Denoise(e) => write!(f, "denoiser error: {e}"),
            Error::InvalidInput(e) => write!(f, "invalid input: {e}"),
            Error::Model(e) => e.fmt(f),
        }
    }
}

impl std::error::Error for Error {}

impl From<std::io::Error> for Error {
    fn from(e: std::io::Error) -> Self {
        Error::Io(e)
    }
}

impl From<image::ImageError> for Error {
    fn from(e: image::ImageError) -> Self {
        Error::Image(e)
    }
}

impl From<rrender_model::Error> for Error {
    fn from(e: rrender_model::Error) -> Self {
        Error::Model(e)
    }
}

pub type Result<T> = std::result::Result<T, Error>;
