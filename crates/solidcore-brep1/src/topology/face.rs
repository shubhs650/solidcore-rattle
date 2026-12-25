// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::face` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry8::topology::face::*;

pub mod p1;
pub mod p2;
pub mod p3;
pub mod p4;
pub use p2::faceuses;
pub use p2::loops;
pub use p2::surface;
pub use p2::tolerance;
pub use p2::uv_domain;
pub use p4::edges;
