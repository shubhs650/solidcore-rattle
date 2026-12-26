// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::face` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::topology::face::*;
pub(crate) use ::solidcore_geometry1::topology::face::*;
pub(crate) use ::solidcore_geometry3::topology::face::*;
pub(crate) use ::solidcore_geometry4::topology::face::*;

pub mod p2;
pub mod p3;
pub mod p4;
pub use p2::faceuses;
pub use p2::loops;
pub use p2::surface;
pub use p2::tolerance;
pub use p2::uv_domain;
pub use p4::edges;
