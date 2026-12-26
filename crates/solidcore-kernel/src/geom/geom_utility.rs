// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `geom::geom_utility` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_base::geom::geom_utility::*;
pub use ::solidcore_geom::geom::geom_utility::*;

pub mod p1;
pub mod p2;

// Supported public paths; numbered modules are implementation partitions.
pub use p1::line_plane_point;
pub use p2::ContinuityType;
