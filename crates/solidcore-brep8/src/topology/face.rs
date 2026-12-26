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
pub(crate) use ::solidcore_brep3::topology::face::*;
pub(crate) use ::solidcore_brep5::topology::face::*;
pub(crate) use ::solidcore_brep6::topology::face::*;

pub mod curve_on;
pub(crate) mod p1 {
    pub(crate) use ::solidcore_geometry1::topology::face::p1::*;
    pub(crate) use ::solidcore_brep1::topology::face::p1::*;
    pub(crate) use ::solidcore_brep2::topology::face::p1::*;
    pub(crate) use ::solidcore_brep3::topology::face::p1::*;
    pub(crate) use ::solidcore_brep6::topology::face::p1::*;
}
pub(crate) mod p2 {
    pub(crate) use ::solidcore_base::topology::face::p2::*;
    pub(crate) use ::solidcore_geometry3::topology::face::p2::*;
    pub(crate) use ::solidcore_geometry4::topology::face::p2::*;
    pub(crate) use ::solidcore_geometry6::topology::face::p2::*;
    pub(crate) use ::solidcore_geometry8::topology::face::p2::*;
    pub(crate) use ::solidcore_brep1::topology::face::p2::*;
    pub(crate) use ::solidcore_brep2::topology::face::p2::*;
    pub(crate) use ::solidcore_brep3::topology::face::p2::*;
    pub(crate) use ::solidcore_brep6::topology::face::p2::*;
}
pub(crate) mod p3 {
    pub(crate) use ::solidcore_geometry1::topology::face::p3::*;
    pub(crate) use ::solidcore_geometry4::topology::face::p3::*;
    pub(crate) use ::solidcore_geometry6::topology::face::p3::*;
    pub(crate) use ::solidcore_geometry7::topology::face::p3::*;
    pub(crate) use ::solidcore_geometry8::topology::face::p3::*;
    pub(crate) use ::solidcore_brep1::topology::face::p3::*;
    pub(crate) use ::solidcore_brep3::topology::face::p3::*;
    pub(crate) use ::solidcore_brep6::topology::face::p3::*;
}
pub(crate) mod p4 {
    pub(crate) use ::solidcore_geometry4::topology::face::p4::*;
    pub(crate) use ::solidcore_geometry6::topology::face::p4::*;
    pub(crate) use ::solidcore_brep1::topology::face::p4::*;
    pub(crate) use ::solidcore_brep3::topology::face::p4::*;
    pub(crate) use ::solidcore_brep5::topology::face::p4::*;
    pub(crate) use ::solidcore_brep6::topology::face::p4::*;
}

// Supported public paths; numbered modules are implementation partitions.
pub(crate) use p1::delete_inner_loop_with_kernel_callbacks;
pub(crate) use p2::{faceuses, loops, surface, tolerance, uv_domain, PPF_AREA, PPF_AREA_FIRST_MOMENTS};
pub(crate) use p4::edges;
