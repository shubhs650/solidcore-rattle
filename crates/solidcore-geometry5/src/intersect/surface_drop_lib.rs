// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_drop_lib` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::intersect::surface_drop_lib::*;
pub(crate) use ::solidcore_geometry3::intersect::surface_drop_lib::*;
pub(crate) use ::solidcore_geometry4::intersect::surface_drop_lib::*;

pub mod boundary_moves;
pub mod clamped_sliver;
pub mod p1;
pub(crate) mod p2 {
    pub(crate) use ::solidcore_base::intersect::surface_drop_lib::p2::*;
    pub(crate) use ::solidcore_geometry4::intersect::surface_drop_lib::p2::*;
}
pub mod p3;

pub use p1::DropPt;
