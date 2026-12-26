// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `heal::stitch` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep1::heal::stitch::*;
pub use ::solidcore_brep2::heal::stitch::*;
pub use ::solidcore_brep3::heal::stitch::*;
pub use ::solidcore_brep4::heal::stitch::*;
pub use ::solidcore_brep5::heal::stitch::*;
pub use ::solidcore_brep6::heal::stitch::*;
pub use ::solidcore_brep7::heal::stitch::*;

pub mod bounds;
pub mod p1;
pub mod p2;

// Supported public paths; numbered modules are implementation partitions.
pub use p1::api_stitch_into_solid;
