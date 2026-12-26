// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_solver` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_blend1::blend::fillet_solver::*;
pub(crate) use ::solidcore_blend2::blend::fillet_solver::*;
pub(crate) use ::solidcore_blend3::blend::fillet_solver::*;

pub(crate) mod curve_blend_sih {
    pub(crate) use ::solidcore_blend1::blend::fillet_solver::curve_blend_sih::*;
    pub(crate) use ::solidcore_blend2::blend::fillet_solver::curve_blend_sih::*;
    pub(crate) use ::solidcore_blend3::blend::fillet_solver::curve_blend_sih::*;
}
pub(crate) mod p1 {
    pub(crate) use ::solidcore_blend1::blend::fillet_solver::p1::*;
    pub(crate) use ::solidcore_blend2::blend::fillet_solver::p1::*;
    pub(crate) use ::solidcore_blend3::blend::fillet_solver::p1::*;
    pub(crate) use crate::blend::fillet_geom::p1::FilStatus;
    pub(crate) use crate::blend::ids::FilletSolverType;
}
pub(crate) mod p2 {
    pub(crate) use ::solidcore_blend1::blend::fillet_solver::p2::*;
    pub(crate) use ::solidcore_blend2::blend::fillet_solver::p2::*;
    pub(crate) use ::solidcore_blend3::blend::fillet_solver::p2::*;
    pub(crate) use crate::blend::fillet_exact::rational::FilletGeomParts;
}
pub(crate) mod p3 {
    pub(crate) use ::solidcore_blend1::blend::fillet_solver::p3::*;
    pub(crate) use ::solidcore_blend3::blend::fillet_solver::p3::*;
}
pub mod p4;
pub mod p5;

pub(crate) mod surfaces {
    pub(crate) use ::solidcore_blend1::blend::fillet_solver::surfaces::*;
    pub(crate) use ::solidcore_blend3::blend::fillet_solver::surfaces::*;
}
pub(crate) mod trace_reach {
    pub(crate) use ::solidcore_blend1::blend::fillet_solver::trace_reach::*;
    pub(crate) use ::solidcore_blend3::blend::fillet_solver::trace_reach::*;
}

// Supported public paths; numbered modules are implementation partitions.
pub(crate) use p1::{FilletSurfaceGenerator, FilletSurfaceGeneratorType};
