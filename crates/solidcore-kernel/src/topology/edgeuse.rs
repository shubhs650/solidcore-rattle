// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::edgeuse` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_geometry4::topology::edgeuse::*;
pub use ::solidcore_geometry6::topology::edgeuse::*;
pub use ::solidcore_geometry7::topology::edgeuse::*;
pub use ::solidcore_geometry8::topology::edgeuse::*;
pub use ::solidcore_brep1::topology::edgeuse::*;
pub use ::solidcore_brep2::topology::edgeuse::*;

pub mod p1;
pub mod p2;
pub mod p3;

// Supported public paths; numbered modules are implementation partitions.
pub use p3::{evaluate_binormal, get_or_create_uv_trim_curve, BinormalOptions};
