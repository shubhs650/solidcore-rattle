// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::face` has in this crate, besides all that the crates below have under this name.

pub use ::solidcore_brep6::topology::face::*;

pub mod curve_on;

// Supported public paths; numbered modules are implementation partitions.
pub use p1::delete_inner_loop_with_kernel_callbacks;
pub use p2::{faceuses, loops, surface, tolerance, uv_domain, PPF_AREA, PPF_AREA_FIRST_MOMENTS};
pub use p4::edges;
