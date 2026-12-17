//! Plain data for 3D content: meshes, materials, textures, articulations, and the OBJ, glTF and USD loaders.

mod aabb;
pub mod articulation;
pub mod color;
#[cfg(feature = "gltf")]
pub mod gltf;
pub mod import;
mod material;
mod mesh;
mod model;
#[cfg(feature = "obj")]
pub mod obj;
mod random;
mod simplify;
mod symmetry;
mod texture;
#[cfg(feature = "usd")]
pub mod usd;

pub use aabb::Aabb;
pub use articulation::{Articulation, Joint, JointKind, Links, Mimic};
pub use material::{AlphaMode, FinishLayer, MAX_FINISH_LAYERS, Mask, Material};
pub use mesh::Mesh;
pub use model::{Hull, Model, Piece};
pub use random::Rng;
pub use symmetry::Symmetry;
pub use texture::{Texture, TextureId};

#[derive(Debug)]
pub enum Error {
    Io(std::io::Error),
    Image(image::ImageError),
    Gltf(String),
    Obj(String),
    Usd(String),
    InvalidInput(String),
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Error::Io(e) => write!(f, "I/O error: {e}"),
            Error::Image(e) => write!(f, "image error: {e}"),
            Error::Gltf(e) => write!(f, "glTF error: {e}"),
            Error::Obj(e) => write!(f, "OBJ error: {e}"),
            Error::Usd(e) => write!(f, "USD error: {e}"),
            Error::InvalidInput(e) => write!(f, "invalid input: {e}"),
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

pub type Result<T> = std::result::Result<T, Error>;

pub fn par_map<T: Sync, R: Send>(items: &[T], f: impl Fn(&T) -> R + Sync) -> Vec<R> {
    use std::sync::atomic::{AtomicUsize, Ordering};
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get()).min(items.len());
    if threads <= 1 {
        return items.iter().map(f).collect();
    }
    let next = AtomicUsize::new(0);
    let mut done: Vec<(usize, R)> = std::thread::scope(|s| {
        let workers: Vec<_> = (0..threads)
            .map(|_| {
                s.spawn(|| {
                    let mut done = Vec::new();
                    loop {
                        let i = next.fetch_add(1, Ordering::Relaxed);
                        let Some(item) = items.get(i) else { return done };
                        done.push((i, f(item)));
                    }
                })
            })
            .collect();
        workers.into_iter().flat_map(|w| w.join().unwrap_or_else(|e| std::panic::resume_unwind(e))).collect()
    });
    done.sort_by_key(|&(i, _)| i);
    done.into_iter().map(|(_, r)| r).collect()
}

#[cfg(test)]
mod tests {
    #[test]
    fn par_map_keeps_order() {
        let items: Vec<u64> = (0..1000).collect();
        let out = super::par_map(&items, |&i| i * i);
        assert_eq!(out, items.iter().map(|i| i * i).collect::<Vec<_>>());
        assert!(super::par_map(&[] as &[u64], |&i| i).is_empty());
    }
}
