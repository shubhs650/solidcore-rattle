// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_geom` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::fillet_geom::*;
pub(crate) use ::solidcore_blend2::blend::fillet_geom::*;
pub(crate) use ::solidcore_blend3::blend::fillet_geom::*;

pub(crate) mod p1 {
    pub(crate) use ::solidcore_blend1::blend::fillet_geom::p1::*;
    pub(crate) use ::solidcore_blend2::blend::fillet_geom::p1::*;
    pub(crate) use ::solidcore_blend3::blend::fillet_geom::p1::*;
    pub(crate) use crate::blend::ids::FilStatus;
    pub(crate) use crate::blend::ids::FilletCornerType;
    pub(crate) use crate::blend::ids::FilletErrorType;
    pub(crate) use crate::blend::ids::FilletGeomId;
    pub(crate) use crate::blend::ids::FilletVertexType;
    pub(crate) use crate::error::SM_ERR_BAD_INTERSECTIONS;
}
pub mod p2;
pub mod p3;
pub mod p4;
pub(crate) mod p5 {
    pub(crate) use ::solidcore_blend2::blend::fillet_geom::p5::*;
    pub(crate) use ::solidcore_blend3::blend::fillet_geom::p5::*;
}
pub mod p6;
pub(crate) mod tangent_end_rib {
    pub(crate) use ::solidcore_blend1::blend::fillet_geom::tangent_end_rib::*;
    pub(crate) use ::solidcore_blend3::blend::fillet_geom::tangent_end_rib::*;
}

// Supported public paths; numbered modules are implementation partitions.
pub(crate) use p1::{FilletCornerType, FilletErrorType};
