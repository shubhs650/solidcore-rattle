// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! # solidcore
//!
//! A boundary-representation (B-rep) solid modeling kernel in safe Rust: a port of
//! NVIDIA's SMLib (`source/SMLib` and `source/SM_API` of
//! <https://github.com/NVIDIA-Omniverse/usd-brep>, commit `c9c5979`, Apache-2.0).
//!
//! Solids are exact: topology (shells, faces, loops, edges, vertices) is bound to
//! analytic and NURBS geometry. Every ported unit is checked side by side against the
//! upstream C++ through `solidcore-ffi`: identical topology and values within `1e-9`
//! relative.
//!
//! ## Design
//!
//! - **No global state.** All tolerances, the deterministic RNG and caches live in a
//!   [`Kernel`] value that is passed to operations (upstream's `SmContext`).
//! - **Arena topology.** A [`Brep`] owns flat arenas of records addressed by typed ids
//!   ([`FaceId`], [`EdgeId`], ...), never pointers.
//! - **Errors are values.** Every fallible operation returns [`Result`] with a
//!   [`SolidError`] naming the operation and entity involved; library code never panics
//!   on input-derived data.
//! - **Deterministic and portable.** No clock, no address-dependent ordering, no
//!   `unsafe`; builds for `wasm32-unknown-unknown`.
//!
//! ## Public paths
//!
//! Consumer entry points are explicitly re-exported from their named modules, for
//! example [`topology::brep::faces`], [`topology::face::uv_domain`] and
//! [`blend::fillet_law::FilletLaw`]. These paths are the supported API and
//! remain available when implementation partitions change. Numbered `p1`, `p2`,
//! etc. modules remain public for compatibility; prefer the named-module exports
//! for new code. A stable path does not imply that every algorithm branch is
//! implemented; operations retain their documented errors and limitations.
//!
//! ## Modules
//!
//! Foundation: [`math`], [`error`], [`kernel`], [`limits`], [`topology`], [`geom`]. Algorithm layers (filled
//! in as units are ported, see the port's unit plan): [`nurbs`], [`curve`],
//! [`surface`], [`intersect`], [`boolean`], [`blend`], [`offset`], [`heal`], [`mass`],
//! [`query`], [`sweep`], [`primitive`]; [`dogbone`], the reliefs a router cuts into inside corners.
#![forbid(unsafe_code)]
#![allow(unused_imports)]

pub use ::solidcore_brep8::*;

#[cfg(any(test, feature = "test-support"))]
pub mod error;
#[cfg(any(test, feature = "test-support"))]
pub mod kernel;
#[cfg(any(test, feature = "test-support"))]
pub mod limits;
#[cfg(any(test, feature = "test-support"))]
pub mod math;
#[cfg(any(test, feature = "test-support"))]
pub mod topology;

#[cfg(any(test, feature = "test-support"))]
pub mod attempts;
#[cfg(any(test, feature = "test-support"))]
pub mod beside;
#[cfg(any(test, feature = "test-support"))]
pub mod blend;
#[cfg(any(test, feature = "test-support"))]
pub mod boolean;
#[cfg(any(test, feature = "test-support"))]
pub mod curve;
#[cfg(any(test, feature = "test-support"))]
pub mod eval;
#[cfg(any(test, feature = "test-support"))]
pub mod geom;
#[cfg(any(test, feature = "test-support"))]
pub mod heal;
#[cfg(any(test, feature = "test-support"))]
pub mod intersect;
#[cfg(any(test, feature = "test-support"))]
pub mod mass;
#[cfg(any(test, feature = "test-support"))]
pub mod nurbs;
#[cfg(any(test, feature = "test-support"))]
pub mod offset;
#[cfg(any(test, feature = "test-support"))]
pub mod primitive;
#[cfg(any(test, feature = "test-support"))]
pub mod prism;
#[cfg(any(test, feature = "test-support"))]
pub mod profile;
#[cfg(any(test, feature = "test-support"))]
pub mod query;
#[cfg(any(test, feature = "test-support"))]
pub mod surface;
#[cfg(any(test, feature = "test-support"))]
pub mod sweep;

pub use beside::{count_apart, work_out_beside, works_alone, Beside};
pub use error::EntityRef;
pub use error::Result;
pub use error::SolidError;
pub use heal::face_props::Tri;
pub use kernel::Caches;
pub use kernel::CancelToken;
pub use kernel::Kernel;
pub use kernel::KernelOptions;
pub use kernel::Rng;
pub use kernel::Tolerances;
pub use math::Point2;
pub use math::Point3;
pub use math::Transform;
pub use math::Vec2;
pub use math::Vec3;
pub use topology::Brep;
pub use topology::BrepId;
pub use topology::EdgeId;
pub use topology::FaceId;
pub use topology::LoopId;
pub use topology::ShellId;
pub use topology::VertexId;

/// The traits that give a type of a lower crate its further methods. A user of those needs `use methods::*`.
pub mod methods {
    pub use ::solidcore_brep8::methods::*;
}
