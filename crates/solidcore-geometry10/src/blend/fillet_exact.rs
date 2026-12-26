// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `blend::fillet_exact` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::blend::fillet_exact::*;
pub(crate) use ::solidcore_geometry3::blend::fillet_exact::*;
pub(crate) use ::solidcore_geometry6::blend::fillet_exact::*;
pub(crate) use ::solidcore_geometry9::blend::fillet_exact::*;

pub(crate) mod class {
    pub(crate) use ::solidcore_base::blend::fillet_exact::class::*;
    pub(crate) use ::solidcore_geometry3::blend::fillet_exact::class::*;
    pub(crate) use ::solidcore_geometry6::blend::fillet_exact::class::*;
    pub(crate) use ::solidcore_geometry9::blend::fillet_exact::class::*;
}
pub mod rational;
