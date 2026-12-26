// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `intersect::surface_drop_lib` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::intersect::surface_drop_lib::*;
pub(crate) use ::solidcore_geometry3::intersect::surface_drop_lib::*;
pub(crate) use ::solidcore_geometry4::intersect::surface_drop_lib::*;
pub(crate) use ::solidcore_geometry5::intersect::surface_drop_lib::*;
pub(crate) use ::solidcore_geometry6::intersect::surface_drop_lib::*;
pub(crate) use ::solidcore_geometry7::intersect::surface_drop_lib::*;
pub(crate) use ::solidcore_geometry8::intersect::surface_drop_lib::*;

pub(crate) mod boundary_moves {
    pub(crate) use ::solidcore_geometry4::intersect::surface_drop_lib::boundary_moves::*;
    pub(crate) use ::solidcore_geometry5::intersect::surface_drop_lib::boundary_moves::*;
    pub(crate) use ::solidcore_geometry6::intersect::surface_drop_lib::boundary_moves::*;
    pub(crate) use ::solidcore_geometry8::intersect::surface_drop_lib::boundary_moves::*;
}
pub(crate) mod clamped_sliver {
    pub(crate) use ::solidcore_geometry4::intersect::surface_drop_lib::clamped_sliver::*;
    pub(crate) use ::solidcore_geometry5::intersect::surface_drop_lib::clamped_sliver::*;
    pub(crate) use ::solidcore_geometry6::intersect::surface_drop_lib::clamped_sliver::*;
    pub(crate) use ::solidcore_geometry8::intersect::surface_drop_lib::clamped_sliver::*;
}
pub(crate) mod cylinder_section {
    pub(crate) use ::solidcore_geometry3::intersect::surface_drop_lib::cylinder_section::*;
    pub(crate) use ::solidcore_geometry6::intersect::surface_drop_lib::cylinder_section::*;
    pub(crate) use ::solidcore_geometry8::intersect::surface_drop_lib::cylinder_section::*;
}
pub mod knot_lines;
pub(crate) mod p1 {
    pub(crate) use ::solidcore_base::intersect::surface_drop_lib::p1::*;
    pub(crate) use ::solidcore_geometry4::intersect::surface_drop_lib::p1::*;
    pub(crate) use ::solidcore_geometry5::intersect::surface_drop_lib::p1::*;
    pub(crate) use ::solidcore_geometry6::intersect::surface_drop_lib::p1::*;
    pub(crate) use ::solidcore_geometry8::intersect::surface_drop_lib::p1::*;
}
pub(crate) mod p2 {
    pub(crate) use ::solidcore_base::intersect::surface_drop_lib::p2::*;
    pub(crate) use ::solidcore_geometry4::intersect::surface_drop_lib::p2::*;
    pub(crate) use ::solidcore_geometry6::intersect::surface_drop_lib::p2::*;
    pub(crate) use ::solidcore_geometry8::intersect::surface_drop_lib::p2::*;
}
pub(crate) mod p3 {
    pub(crate) use ::solidcore_base::intersect::surface_drop_lib::p3::*;
    pub(crate) use ::solidcore_geometry4::intersect::surface_drop_lib::p3::*;
    pub(crate) use ::solidcore_geometry5::intersect::surface_drop_lib::p3::*;
    pub(crate) use ::solidcore_geometry6::intersect::surface_drop_lib::p3::*;
    pub(crate) use ::solidcore_geometry7::intersect::surface_drop_lib::p3::*;
    pub(crate) use ::solidcore_geometry8::intersect::surface_drop_lib::p3::*;
}

pub(crate) use p1::DropPt;
