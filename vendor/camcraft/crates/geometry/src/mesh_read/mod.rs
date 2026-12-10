//! Mesh file readers: STL (binary and ASCII, from a slice or a file) and
//! Wavefront OBJ, with their facet and vertex caps (#3639). The readers
//! use no ECS and no app type, so each crate over `camcraft-geometry` can
//! read a mesh file. `camcraft-app` wraps them in its import facade.
//!
//! Provenance: the public STL and OBJ file layouts; our own readers, moved
//! from `camcraft-app` without a change of behaviour.

pub mod obj;
pub mod stl;
mod stl_ascii;

#[cfg(test)]
mod tests;

/// Hard cap on facets per model. 30M facets is the M5.3 E door: the
/// roadmap's 10M+ models walk through with room for the mesh to ride the
/// undo history as an Arc (one allocation, not one per revision) - at
/// 72-byte facets, 30M is a 2.16 GiB peak, under the 128 GiB machine's
/// comfort and under the app's file cap (a 30M-facet binary STL is
/// ~1.5 GiB of disk).
pub const MAX_FACETS: usize = 30_000_000;
/// Hard cap on OBJ vertex definitions.
pub const MAX_VERTICES: usize = 5_000_000;

/// Why a reader refused a mesh file. The texts are those of the app's
/// `ImportError`, which wraps each variant one to one.
#[derive(Debug, thiserror::Error)]
pub enum MeshReadError {
    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),
    #[error("file is empty")]
    Empty,
    #[error("model exceeds the import limit")]
    TooLarge,
    #[error("corrupt STL: {0}")]
    Stl(String),
    #[error("corrupt OBJ: {0}")]
    Obj(String),
}
