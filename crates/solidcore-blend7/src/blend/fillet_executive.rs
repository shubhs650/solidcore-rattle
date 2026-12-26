// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_executive` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::fillet_executive::*;
pub(crate) use ::solidcore_blend2::blend::fillet_executive::*;
pub(crate) use ::solidcore_blend3::blend::fillet_executive::*;
pub(crate) use ::solidcore_blend4::blend::fillet_executive::*;
pub(crate) use ::solidcore_blend5::blend::fillet_executive::*;
pub(crate) use ::solidcore_blend6::blend::fillet_executive::*;

pub mod api;
pub(crate) mod p1 {
    pub(crate) use ::solidcore_blend1::blend::fillet_executive::p1::*;
    pub(crate) use ::solidcore_blend2::blend::fillet_executive::p1::*;
    pub(crate) use ::solidcore_blend3::blend::fillet_executive::p1::*;
    pub(crate) use ::solidcore_blend6::blend::fillet_executive::p1::*;
    pub(crate) use crate::blend::fillet_executive::supported::is_radius_supported;
    pub(crate) use crate::blend::fillet_executive::supported::SUPPORTED_TOLERANCES;
    pub(crate) use crate::blend::fillet_law::BSPLINE_FILLET_LAW_TYPE;
    pub(crate) use crate::blend::fillet_law::FILLET_LAW_TYPE;
    pub(crate) use crate::blend::fillet_law::LINEAR_FILLET_LAW_TYPE;
    pub(crate) use crate::blend::fillet_standard_solver::p1::FilletLaw;
    pub(crate) use crate::blend::fillet_standard_solver::p1::FilletLawKind;
}
pub(crate) mod p2 {
    pub(crate) use ::solidcore_blend2::blend::fillet_executive::p2::*;
    pub(crate) use ::solidcore_blend3::blend::fillet_executive::p2::*;
    pub(crate) use ::solidcore_blend5::blend::fillet_executive::p2::*;
    pub(crate) use ::solidcore_blend6::blend::fillet_executive::p2::*;
}
pub(crate) mod p3 {
    pub(crate) use ::solidcore_blend1::blend::fillet_executive::p3::*;
    pub(crate) use ::solidcore_blend2::blend::fillet_executive::p3::*;
    pub(crate) use ::solidcore_blend3::blend::fillet_executive::p3::*;
    pub(crate) use ::solidcore_blend6::blend::fillet_executive::p3::*;
    pub(crate) use crate::error::blend::FitKind;
    pub(crate) use crate::error::blend::FitSize;
    pub(crate) use crate::error::blend::NoRoomReason;
}
pub mod session;
pub(crate) use solidcore_kernel::blend::fillet_executive::supported;

// Supported public paths; numbered modules are implementation partitions.
pub(crate) use p1::{FilletLaw, FilletLawKind};
pub(crate) use p3::{FitKind, FitSize, NoRoomReason};
