// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `topology::face` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::topology::face::*;
pub(crate) use ::solidcore_geometry1::topology::face::*;
pub(crate) use ::solidcore_geometry3::topology::face::*;
pub(crate) use ::solidcore_geometry4::topology::face::*;
pub(crate) use ::solidcore_geometry6::topology::face::*;
pub(crate) use ::solidcore_geometry7::topology::face::*;
pub(crate) use ::solidcore_geometry8::topology::face::*;
pub(crate) use ::solidcore_brep1::topology::face::*;
pub(crate) use ::solidcore_brep2::topology::face::*;

pub mod p1;
pub mod p2;
pub mod p3;
pub mod p4;

// Supported public paths; numbered modules are implementation partitions.
pub use p1::delete_inner_loop_with_kernel_callbacks;
pub(crate) use p2::faceuses;
pub(crate) use p2::loops;
pub(crate) use p2::surface;
pub(crate) use p2::tolerance;
pub(crate) use p2::uv_domain;
pub use p2::PPF_AREA;
pub use p2::PPF_AREA_FIRST_MOMENTS;
pub(crate) use p4::edges;
