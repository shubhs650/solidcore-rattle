// Modified from solidcore (Apache-2.0) by tools/port. See NOTICE and docs/PORTING-RULES.md.
//! What `nurbs` has in this crate, besides all that the crates below have under this name.

pub(crate) use ::solidcore_base::nurbs::*;
pub(crate) use ::solidcore_geom::nurbs::*;

pub mod basis_adv;
pub mod basis_basic;
pub mod bezier;
pub mod crv_adv;
pub mod crv_basic;
pub mod crv_common;
pub mod crv_deviation;
pub mod crv_fit;
pub mod crv_geom;
pub mod crv_nurb;
pub mod crv_offset;
pub mod crv_proportion;
pub mod crv_tool;
pub mod fit_arrays;
pub mod funcs_adv;
pub mod funcs_basic;
pub mod geom;
pub mod index;
pub mod knots;
pub mod math;
pub mod nurbs_crv;
pub mod nurbs_srf;
pub mod srf_adv;
pub mod srf_basic;
pub mod srf_common;
pub mod srf_fit;
pub mod srf_nurb;
pub mod srf_offset;
pub mod srf_tool;
