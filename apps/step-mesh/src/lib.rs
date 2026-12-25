// SPDX-License-Identifier: Apache-2.0
//! From a STEP file to what a finite-element mesher needs: each body's exact B-rep record, and a closed surface
//! mesh of second-order triangles that knows the CAD face of every triangle and whose middle nodes lie on the
//! geometry.
//!
//! [`read_step`] reads the bodies and where the file's assembly places them, [`mesh()`] meshes one body, and
//! [`Mesh`] says whether the result is closed, valid and near the body's volume. [`export`] writes it all.
//!
//! Lengths are in millimetres. The crate only uses what solidcore makes public, and both Rattle and Rust compile
//! it: the same source over the Rust version of solidcore is what the port is compared with.

#[cfg_attr(target_feature = "sse2", path = "closed.rustc.rs")]
mod closed;
mod edge;
pub mod export;
mod mesh;
mod model;
mod vector;
#[cfg_attr(target_feature = "sse2", path = "whole.rustc.rs")]
mod whole;

pub use mesh::{Mesh, MeshOptions};
pub use model::{Failure, Measures, Model, Part, read_step};
pub use vector::Point;
pub use whole::mesh;

/// Why something could not be done, in words.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Error(pub String);

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for Error {}

/// A result with this crate's [`Error`].
pub type Result<T> = std::result::Result<T, Error>;

fn failed(why: impl std::fmt::Display) -> Error {
    Error(why.to_string())
}
